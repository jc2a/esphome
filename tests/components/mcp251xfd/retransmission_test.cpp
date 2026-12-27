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
    const uint32_t tx_fifo_con = encode_value_le<uint32_t>(spi.registers.data() + REG_TX_FIFO_CON);
    EXPECT_EQ((tx_fifo_con >> FIFO_TXAT_SHIFT) & 0x3U, test.txat);
    // The depth-8 FIFO is unchanged, and RTXAT must be set or TXAT is ignored.
    EXPECT_EQ((tx_fifo_con >> 24) & 0x1FU, TX_FIFO_DEPTH - 1);
    EXPECT_NE(encode_value_le<uint32_t>(spi.registers.data() + REG_CON) & CON_RTXAT_ENABLE, 0U);
  }
}

TEST(MCP251XFDTransmissions, ClassicModeAlsoWritesTxat) {
  RegisterDelegate spi;
  TestMCP251XFD controller(&spi, CanMode::CAN_MODE_CLASSIC, CanClock::CAN_CLOCK_40MHZ,
                           RetransmissionAttempts::RETRANSMISSION_ATTEMPTS_THREE_ATTEMPTS);

  const uint32_t tx_fifo_con = reconfigured_register(controller, spi, REG_TX_FIFO_CON, 100);
  EXPECT_EQ((tx_fifo_con >> FIFO_TXAT_SHIFT) & 0x3U, 1U);
  EXPECT_EQ((tx_fifo_con >> 24) & 0x1FU, TX_FIFO_DEPTH - 1);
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

}  // namespace esphome::mcp251xfd::testing
