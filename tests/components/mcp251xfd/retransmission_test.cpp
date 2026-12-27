#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <vector>

#include "register_delegate.h"

namespace esphome::mcp251xfd::testing {

namespace {

// Reconfigures a reset chip, as on a chip reset, and returns the register word written at address.
uint32_t reconfigured_register(TestMCP251XFD &controller, RegisterDelegate &spi, uint16_t address, uint32_t now) {
  spi.reset();
  controller.poll(now);
  return encode_value_le<uint32_t>(spi.registers.data() + address);
}

uint32_t fifo_con_word(RegisterDelegate &spi, uint8_t fifo) {
  return encode_value_le<uint32_t>(spi.registers.data() + fifo_con_address(fifo));
}

canbus::CanFrame make_frame(uint8_t value) {
  canbus::CanFrame frame{};
  frame.can_id = 0x123;
  frame.can_data_length_code = 1;
  frame.data[0] = value;
  return frame;
}

}  // namespace

TEST(MCP251XFDTransmissions, WritesTxatAndRtxatForEachAttemptsSetting) {
  struct Case {
    RetransmissionAttempts attempts;
    uint8_t txat;
  };
  const std::array<Case, 3> cases{{
      {RetransmissionAttempts::RETRANSMISSION_ATTEMPTS_DISABLED, 0},
      {RetransmissionAttempts::RETRANSMISSION_ATTEMPTS_THREE_ATTEMPTS, 1},
      {RetransmissionAttempts::RETRANSMISSION_ATTEMPTS_UNLIMITED, 2},
  }};
  for (const auto &test : cases) {
    SCOPED_TRACE(static_cast<unsigned>(test.txat));
    RegisterDelegate spi;
    TestMCP251XFD controller(&spi, CanMode::CAN_MODE_NORMAL, CanClock::CAN_CLOCK_40MHZ, test.attempts);

    spi.reset();
    controller.poll(100);
    EXPECT_NE(encode_value_le<uint32_t>(spi.registers.data() + REG_CON) & CON_RTXAT_ENABLE, 0U);

    if (test.txat == 2) {
      // Unlimited keeps one depth-8 TX FIFO and the RX FIFO on FIFO 2.
      const uint32_t tx_fifo_con = encode_value_le<uint32_t>(spi.registers.data() + REG_TX_FIFO_CON);
      EXPECT_EQ((tx_fifo_con >> FIFO_TXAT_SHIFT) & 0x3U, test.txat);
      EXPECT_EQ((tx_fifo_con >> 24) & 0x1FU, TX_FIFO_DEPTH - 1);
      EXPECT_EQ((fifo_con_word(spi, FIRST_RX_FIFO) >> 24) & 0x1FU, CLASSIC_RX_FIFO_DEPTH - 1);
      EXPECT_EQ(spi.registers[REG_FLTCON], FILTER_ENABLE | FIRST_RX_FIFO);
    } else {
      // Bounded retransmissions use eight depth-1 mailboxes, lowest first and highest priority first.
      for (uint8_t fifo = FIRST_TX_FIFO; fifo < FIRST_TX_FIFO + TX_FIFO_DEPTH; fifo++) {
        const uint32_t word = fifo_con_word(spi, fifo);
        EXPECT_EQ((word >> FIFO_TXAT_SHIFT) & 0x3U, test.txat);
        EXPECT_EQ((word >> 24) & 0x1FU, 0U);
        EXPECT_NE(word & FIFO_TX_ENABLE, 0U);
        EXPECT_EQ((word >> FIFO_TX_PRIORITY_SHIFT) & 0x1FU,
                  static_cast<uint32_t>(TX_FIFO_DEPTH - 1 - (fifo - FIRST_TX_FIFO)));
      }
      EXPECT_EQ((fifo_con_word(spi, 9) >> 24) & 0x1FU, CLASSIC_RX_FIFO_DEPTH - 1);
      EXPECT_EQ(spi.registers[REG_FLTCON], FILTER_ENABLE | 9);
    }
  }
}

TEST(MCP251XFDTransmissions, ClassicModeAlsoWritesTxat) {
  RegisterDelegate spi;
  TestMCP251XFD controller(&spi, CanMode::CAN_MODE_CLASSIC, CanClock::CAN_CLOCK_40MHZ,
                           RetransmissionAttempts::RETRANSMISSION_ATTEMPTS_THREE_ATTEMPTS);

  const uint32_t tx_fifo_con = reconfigured_register(controller, spi, REG_TX_FIFO_CON, 100);
  EXPECT_EQ((tx_fifo_con >> FIFO_TXAT_SHIFT) & 0x3U, 1U);
  EXPECT_EQ((tx_fifo_con >> 24) & 0x1FU, 0U);
  const uint32_t rx_fifo_con = fifo_con_word(spi, 9);
  EXPECT_EQ((rx_fifo_con >> 24) & 0x1FU, CLASSIC_RX_FIFO_DEPTH - 1);
  EXPECT_EQ(spi.registers[REG_FLTCON], FILTER_ENABLE | 9);
}

TEST(MCP251XFDTransmissions, ReportsAndClearsTxAttemptsExhausted) {
  RegisterDelegate spi;
  TestMCP251XFD controller(&spi);
  spi.registers[REG_TX_FIFO_STA] = FIFO_TXATIF | FIFO_NOT_FULL_NOT_EMPTY;

  EXPECT_EQ(controller.poll(100), canbus::CAN_EVENT_TX_ATTEMPTS_EXHAUSTED);
  EXPECT_EQ(spi.registers[REG_TX_FIFO_STA], FIFO_NOT_FULL_NOT_EMPTY);
  ASSERT_EQ(spi.writes.size(), 1u);
  EXPECT_EQ(spi.writes[0].address, REG_TX_FIFO_STA);
  EXPECT_EQ(spi.writes[0].data, (std::vector<uint8_t>{static_cast<uint8_t>(~FIFO_TXATIF)}));

  // Clearing FIFOSTA clears the INT flag too, so the next poll reports nothing.
  EXPECT_EQ(controller.poll(200), 0);
}

TEST(MCP251XFDTransmissions, FailedTxStatusReadLeavesAttemptsExhaustedPendingForRetry) {
  RegisterDelegate spi;
  TestMCP251XFD controller(&spi);
  // Run the mode check now; its successful read would clear the warning under test.
  controller.poll(0);
  spi.registers[REG_TX_FIFO_STA] = FIFO_TXATIF;
  spi.corrupt_next_reads(REG_TX_FIFO_STA);

  EXPECT_EQ(controller.poll(100), canbus::CAN_EVENT_TX_ATTEMPTS_EXHAUSTED);
  EXPECT_EQ(spi.registers[REG_TX_FIFO_STA], FIFO_TXATIF);
  EXPECT_EQ(spi.writes_to(REG_TX_FIFO_STA), 0u);
  EXPECT_TRUE(controller.status_has_warning());

  EXPECT_EQ(controller.poll(200), canbus::CAN_EVENT_TX_ATTEMPTS_EXHAUSTED);
  EXPECT_EQ(spi.registers[REG_TX_FIFO_STA], 0);
  EXPECT_EQ(spi.writes_to(REG_TX_FIFO_STA), 1u);
  EXPECT_FALSE(controller.status_has_warning());
}

TEST(MCP251XFDTransmissions, LoadsMailboxesInSendOrderAndReportsBusyWhenAllLoaded) {
  RegisterDelegate spi;
  TestMCP251XFD controller(&spi, CanMode::CAN_MODE_NORMAL, CanClock::CAN_CLOCK_40MHZ,
                           RetransmissionAttempts::RETRANSMISSION_ATTEMPTS_THREE_ATTEMPTS);

  // Only the first frame is released; later frames are loaded UINC-only until it completes.
  for (uint8_t value = 0; value < 3; value++) {
    canbus::CanFrame frame = make_frame(value);
    EXPECT_EQ(controller.send_message(&frame), canbus::ERROR_OK);
  }
  ASSERT_EQ(spi.writes.size(), 6u);
  for (uint8_t mailbox = 0; mailbox < 3; mailbox++) {
    EXPECT_EQ(spi.writes[2 * mailbox].address, static_cast<uint16_t>(RAM_START + mailbox * CLASSIC_MESSAGE_SIZE));
    EXPECT_EQ(spi.writes[2 * mailbox + 1].address, fifo_con_address(FIRST_TX_FIFO + mailbox) + 1);
    EXPECT_EQ(spi.writes[2 * mailbox + 1].data,
              (std::vector<uint8_t>{mailbox == 0 ? (FIFO_INCREMENT | FIFO_TX_REQUEST) : FIFO_INCREMENT}));
  }

  // Hardware freeing FIFO 1 must not let a later frame jump the queue: allocation is by mask,
  // not by scanning CiFIFOSTA.
  spi.registers[fifo_sta_address(FIRST_TX_FIFO)] = FIFO_NOT_FULL_NOT_EMPTY;
  canbus::CanFrame frame = make_frame(3);
  EXPECT_EQ(controller.send_message(&frame), canbus::ERROR_OK);
  EXPECT_EQ(spi.writes[spi.writes.size() - 2].address, static_cast<uint16_t>(RAM_START + 3 * CLASSIC_MESSAGE_SIZE));
  EXPECT_EQ(spi.writes.back().data, (std::vector<uint8_t>{FIFO_INCREMENT}));

  // Fill the remaining mailboxes; a ninth frame has nowhere to go.
  for (uint8_t value = 4; value < TX_FIFO_DEPTH; value++) {
    canbus::CanFrame next = make_frame(value);
    EXPECT_EQ(controller.send_message(&next), canbus::ERROR_OK);
  }
  const size_t writes_before = spi.writes.size();
  EXPECT_EQ(controller.send_message(&frame), canbus::ERROR_ALLTXBUSY);
  EXPECT_EQ(spi.writes.size(), writes_before);
}

TEST(MCP251XFDTransmissions, ReleasesNextMailboxOnlyAfterPreviousCompletes) {
  RegisterDelegate spi;
  TestMCP251XFD controller(&spi, CanMode::CAN_MODE_NORMAL, CanClock::CAN_CLOCK_40MHZ,
                           RetransmissionAttempts::RETRANSMISSION_ATTEMPTS_THREE_ATTEMPTS);
  for (uint8_t value = 0; value < 2; value++) {
    canbus::CanFrame frame = make_frame(value);
    EXPECT_EQ(controller.send_message(&frame), canbus::ERROR_OK);
  }
  // FIFO 1 still full: the event poll does not release FIFO 2.
  spi.registers[fifo_sta_address(FIRST_TX_FIFO)] = 0;
  size_t writes_before = spi.writes.size();
  EXPECT_EQ(controller.poll(100), 0);
  EXPECT_EQ(spi.writes.size(), writes_before);

  // FIFO 1 not full again: release FIFO 2 with TXREQ only, no reload and no UINC.
  spi.registers[fifo_sta_address(FIRST_TX_FIFO)] = FIFO_NOT_FULL_NOT_EMPTY;
  EXPECT_EQ(controller.poll(200), 0);
  ASSERT_EQ(spi.writes.size(), writes_before + 1u);
  EXPECT_EQ(spi.writes.back().address, fifo_con_address(FIRST_TX_FIFO + 1) + 1);
  EXPECT_EQ(spi.writes.back().data, (std::vector<uint8_t>{FIFO_TX_REQUEST}));

  // The freed FIFO 1 is the lowest free mailbox, so the next frame loads there, still gated.
  canbus::CanFrame frame = make_frame(2);
  EXPECT_EQ(controller.send_message(&frame), canbus::ERROR_OK);
  EXPECT_EQ(spi.writes[spi.writes.size() - 2].address, static_cast<uint16_t>(RAM_START));
  EXPECT_EQ(spi.writes.back().data, (std::vector<uint8_t>{FIFO_INCREMENT}));

  // Once FIFO 2 completes, that gated frame in FIFO 1 is released.
  spi.registers[fifo_sta_address(FIRST_TX_FIFO + 1)] = FIFO_NOT_FULL_NOT_EMPTY;
  EXPECT_EQ(controller.poll(300), 0);
  EXPECT_EQ(spi.writes.back().address, fifo_con_address(FIRST_TX_FIFO) + 1);
  EXPECT_EQ(spi.writes.back().data, (std::vector<uint8_t>{FIFO_TX_REQUEST}));
}

TEST(MCP251XFDTransmissions, ExhaustedActiveMailboxIsResetAndNextIsReleased) {
  RegisterDelegate spi;
  TestMCP251XFD controller(&spi, CanMode::CAN_MODE_NORMAL, CanClock::CAN_CLOCK_40MHZ,
                           RetransmissionAttempts::RETRANSMISSION_ATTEMPTS_THREE_ATTEMPTS);
  for (uint8_t value = 0; value < 2; value++) {
    canbus::CanFrame frame = make_frame(value);
    EXPECT_EQ(controller.send_message(&frame), canbus::ERROR_OK);
  }
  spi.registers[fifo_sta_address(FIRST_TX_FIFO)] = FIFO_TXATIF;

  EXPECT_EQ(controller.poll(100), canbus::CAN_EVENT_TX_ATTEMPTS_EXHAUSTED);
  ASSERT_EQ(spi.writes.size(), 7u);
  EXPECT_EQ(spi.writes[4].address, fifo_con_address(FIRST_TX_FIFO) + 1);
  EXPECT_EQ(spi.writes[4].data, (std::vector<uint8_t>{FIFO_RESET}));
  EXPECT_EQ(spi.writes[5].address, fifo_sta_address(FIRST_TX_FIFO));
  EXPECT_EQ(spi.writes[5].data, (std::vector<uint8_t>{static_cast<uint8_t>(~FIFO_TXATIF)}));
  EXPECT_EQ(spi.writes[6].address, fifo_con_address(FIRST_TX_FIFO + 1) + 1);
  EXPECT_EQ(spi.writes[6].data, (std::vector<uint8_t>{FIFO_TX_REQUEST}));
  EXPECT_EQ(spi.registers[fifo_sta_address(FIRST_TX_FIFO)], 0);
}

TEST(MCP251XFDTransmissions, InterruptPinGatesMailboxAdvanceAndLoopReleases) {
  RegisterDelegate spi;
  TestMCP251XFD controller(&spi, CanMode::CAN_MODE_NORMAL, CanClock::CAN_CLOCK_40MHZ,
                           RetransmissionAttempts::RETRANSMISSION_ATTEMPTS_THREE_ATTEMPTS);
  InternalGPIOPin pin;
  controller.set_interrupt_pin(&pin);
  spi.reset();
  controller.poll(100);  // reconfigures the reset chip
  EXPECT_EQ(spi.registers[REG_INT + 2], INT_RX_ENABLE | INT_TX_ENABLE);
  EXPECT_EQ(spi.registers[REG_INT + 3], INT_TX_ATTEMPT_ENABLE);
  for (uint8_t fifo = FIRST_TX_FIFO; fifo < FIRST_TX_FIFO + TX_FIFO_DEPTH; fifo++)
    EXPECT_EQ(spi.registers[fifo_con_address(fifo)] & 0xFF, FIFO_TX_ENABLE);

  // The first frame is released and arms its interrupts; the second stays gated and unarmed.
  canbus::CanFrame first = make_frame(0);
  ASSERT_EQ(controller.send_message(&first), canbus::ERROR_OK);
  EXPECT_EQ(spi.writes[spi.writes.size() - 2].address, fifo_con_address(FIRST_TX_FIFO) + 1);
  EXPECT_EQ(spi.writes[spi.writes.size() - 2].data, (std::vector<uint8_t>{FIFO_INCREMENT | FIFO_TX_REQUEST}));
  EXPECT_EQ(spi.writes.back().address, fifo_con_address(FIRST_TX_FIFO));
  EXPECT_EQ(spi.writes.back().data,
            (std::vector<uint8_t>{FIFO_TX_ENABLE | FIFO_TX_NOT_FULL_ENABLE | FIFO_TX_ATTEMPT_ENABLE}));
  canbus::CanFrame second = make_frame(1);
  ASSERT_EQ(controller.send_message(&second), canbus::ERROR_OK);
  EXPECT_EQ(spi.writes.back().data, (std::vector<uint8_t>{FIFO_INCREMENT}));
  EXPECT_EQ(spi.registers[fifo_con_address(FIRST_TX_FIFO + 1)] & 0xFF, FIFO_TX_ENABLE);

  // INT released (high): even with FIFO 1 transmitted, a send does no mailbox SPI work.
  pin.set_inverted(true);
  spi.registers[fifo_sta_address(FIRST_TX_FIFO)] = FIFO_NOT_FULL_NOT_EMPTY;
  const size_t before = spi.writes.size();
  canbus::CanFrame third = make_frame(2);
  EXPECT_EQ(controller.send_message(&third), canbus::ERROR_OK);
  ASSERT_EQ(spi.writes.size(), before + 2u);
  EXPECT_EQ(spi.writes.back().data, (std::vector<uint8_t>{FIFO_INCREMENT}));

  // INT asserted (low): the next send releases FIFO 2 (TXREQ only, then re-arms it) and loads
  // the new frame gated in the freed FIFO 1, behind FIFO 2.
  pin.set_inverted(false);
  const size_t gate_writes = spi.writes.size();
  canbus::CanFrame fourth = make_frame(3);
  EXPECT_EQ(controller.send_message(&fourth), canbus::ERROR_OK);
  ASSERT_EQ(spi.writes.size(), gate_writes + 5u);
  EXPECT_EQ(spi.writes[gate_writes].address, fifo_con_address(FIRST_TX_FIFO));
  EXPECT_EQ(spi.writes[gate_writes].data, (std::vector<uint8_t>{FIFO_TX_ENABLE}));
  EXPECT_EQ(spi.writes[gate_writes + 1].address, fifo_con_address(FIRST_TX_FIFO + 1) + 1);
  EXPECT_EQ(spi.writes[gate_writes + 1].data, (std::vector<uint8_t>{FIFO_TX_REQUEST}));
  EXPECT_EQ(spi.writes[gate_writes + 2].address, fifo_con_address(FIRST_TX_FIFO + 1));
  EXPECT_EQ(spi.writes[gate_writes + 2].data,
            (std::vector<uint8_t>{FIFO_TX_ENABLE | FIFO_TX_NOT_FULL_ENABLE | FIFO_TX_ATTEMPT_ENABLE}));
  EXPECT_EQ(spi.writes[gate_writes + 3].address, static_cast<uint16_t>(RAM_START));
  EXPECT_EQ(spi.writes[gate_writes + 4].data, (std::vector<uint8_t>{FIFO_INCREMENT}));

  // loop() itself releases the next mailbox once INT asserts, without waiting for the event poll.
  spi.registers[fifo_sta_address(FIRST_TX_FIFO + 1)] = FIFO_NOT_FULL_NOT_EMPTY;
  const size_t loop_writes = spi.writes.size();
  {
    LoopBlockingGuard{nullptr, nullptr, 1000};
    controller.loop();
  }
  bool released = false;
  for (size_t i = loop_writes; i < spi.writes.size(); i++) {
    if (spi.writes[i].address == fifo_con_address(FIRST_TX_FIFO) + 1 &&
        spi.writes[i].data == std::vector<uint8_t>{FIFO_TX_REQUEST})
      released = true;
  }
  EXPECT_TRUE(released);
}

TEST(MCP251XFDTransmissions, ResetsOnlyStalledMailboxOnTxAttemptsExhausted) {
  RegisterDelegate spi;
  TestMCP251XFD controller(&spi, CanMode::CAN_MODE_NORMAL, CanClock::CAN_CLOCK_40MHZ,
                           RetransmissionAttempts::RETRANSMISSION_ATTEMPTS_THREE_ATTEMPTS);
  spi.registers[fifo_sta_address(3)] = FIFO_TXATIF;

  EXPECT_EQ(controller.poll(100), canbus::CAN_EVENT_TX_ATTEMPTS_EXHAUSTED);
  ASSERT_EQ(spi.writes.size(), 2u);
  EXPECT_EQ(spi.writes[0].address, fifo_con_address(3) + 1);
  EXPECT_EQ(spi.writes[0].data, (std::vector<uint8_t>{FIFO_RESET}));
  EXPECT_EQ(spi.writes[1].address, fifo_sta_address(3));
  EXPECT_EQ(spi.writes[1].data, (std::vector<uint8_t>{static_cast<uint8_t>(~FIFO_TXATIF)}));
  EXPECT_EQ(spi.registers[fifo_sta_address(3)], 0);

  EXPECT_EQ(controller.poll(200), 0);
}

TEST(MCP251XFDTransmissions, FailedMailboxStatusReadLeavesAttemptsExhaustedPendingForRetry) {
  RegisterDelegate spi;
  TestMCP251XFD controller(&spi, CanMode::CAN_MODE_NORMAL, CanClock::CAN_CLOCK_40MHZ,
                           RetransmissionAttempts::RETRANSMISSION_ATTEMPTS_THREE_ATTEMPTS);
  controller.poll(0);
  // Corrupt the last mailbox scanned, so no later successful read clears the warning.
  spi.registers[fifo_sta_address(8)] = FIFO_TXATIF;
  spi.corrupt_next_reads(fifo_sta_address(8));

  EXPECT_EQ(controller.poll(100), canbus::CAN_EVENT_TX_ATTEMPTS_EXHAUSTED);
  EXPECT_EQ(spi.registers[fifo_sta_address(8)], FIFO_TXATIF);
  EXPECT_EQ(spi.writes_to(fifo_con_address(8) + 1), 0u);
  EXPECT_TRUE(controller.status_has_warning());

  EXPECT_EQ(controller.poll(200), canbus::CAN_EVENT_TX_ATTEMPTS_EXHAUSTED);
  EXPECT_EQ(spi.registers[fifo_sta_address(8)], 0);
  EXPECT_EQ(spi.writes_to(fifo_con_address(8) + 1), 1u);
  EXPECT_FALSE(controller.status_has_warning());
}

TEST(MCP251XFDTransmissions, MailboxModeReceivesOnFifo9) {
  RegisterDelegate spi;
  TestMCP251XFD controller(&spi, CanMode::CAN_MODE_NORMAL, CanClock::CAN_CLOCK_40MHZ,
                           RetransmissionAttempts::RETRANSMISSION_ATTEMPTS_THREE_ATTEMPTS);
  spi.reset();
  controller.poll(100);  // reconfigures the reset chip into mailbox layout

  EXPECT_EQ(spi.registers[REG_FLTCON], FILTER_ENABLE | 9);
  constexpr uint32_t offset = TX_FIFO_DEPTH * CLASSIC_MESSAGE_SIZE;
  spi.queue_rx_message(offset, 8, 8, fifo_sta_address(9));

  canbus::CanFrame frame{};
  ASSERT_EQ(controller.read_message(&frame), canbus::ERROR_OK);
  EXPECT_EQ(frame.payload_length(), 8);
  EXPECT_EQ(frame.data[7], 8);
  EXPECT_EQ(spi.writes_to(fifo_con_address(9) + 1), 1u);
}

}  // namespace esphome::mcp251xfd::testing
