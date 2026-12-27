#pragma once

#include "esphome/components/canbus/canbus.h"
#include "esphome/components/spi/spi.h"
#include "esphome/core/gpio.h"
#include "esphome/core/helpers.h"
#include "mcp251xfd_defs.h"

namespace esphome::mcp251xfd {

class MCP251XFD : public canbus::Canbus,
                  public spi::SPIDevice<spi::BIT_ORDER_MSB_FIRST, spi::CLOCK_POLARITY_LOW, spi::CLOCK_PHASE_LEADING,
                                        spi::DATA_RATE_8MHZ> {
 public:
  MCP251XFD(CanClock clock, CanMode mode, uint32_t nominal_bit_timing, uint32_t data_bit_timing,
            uint32_t transmitter_delay_compensation, RetransmissionAttempts retransmission_attempts)
      : nominal_bit_timing_(nominal_bit_timing),
        data_bit_timing_(data_bit_timing),
        transmitter_delay_compensation_(transmitter_delay_compensation),
        mcp_clock_(clock),
        mcp_mode_(mode),
        retransmission_attempts_(retransmission_attempts) {}

  void dump_config() override;
  void loop() override;
  // Shared INT pin, active low: RX-not-empty, and in mailbox mode the active mailbox's
  // not-full / attempts-exhausted. Polled as a level; it does not wake the loop.
  void set_interrupt_pin(InternalGPIOPin *pin) { this->interrupt_pin_ = pin; }
  canbus::CanStatus get_status() override;

 protected:
  InternalGPIOPin *interrupt_pin_{nullptr};
  uint32_t nominal_bit_timing_;
  uint32_t data_bit_timing_;
  uint32_t transmitter_delay_compensation_;
  uint32_t last_trec_{0};
  RateLimiter<FAULT_LOG_INTERVAL_MS> fault_log_;
  RateLimiter<MODE_RECOVERY_INTERVAL_MS> mode_check_;
  // Latched flags are polled, so these count observations rather than exact losses.
  uint32_t rx_overrun_count_{0};
  uint32_t bus_error_count_{0};
  CanClock mcp_clock_;
  CanMode mcp_mode_;
  RetransmissionAttempts retransmission_attempts_;
  uint8_t last_error_flags_{0};
  // Mailbox mode only: bit (fifo - FIRST_TX_FIFO) set for a frame loaded UINC-only (pending)
  // or released with TXREQ (active). At most one mailbox is active at a time.
  uint8_t tx_pending_{0};
  uint8_t tx_active_{0};
  bool comm_fault_active_{false};
  bool mode_fault_active_{false};

  bool setup_internal() override;
  canbus::CanEventFlags get_events() override;
  canbus::Error send_message(canbus::CanFrame *frame) override;
  canbus::Error read_message(canbus::CanFrame *frame) override;

  // Resets and configures the chip; SPI must be registered.
  bool configure_();
  bool reset_();
  bool configure_clock_();
  bool set_mode_(CanMode mode, uint16_t timeout_ms = 100);
  bool wait_for_register_(uint16_t address, uint8_t mask, uint8_t expected, uint16_t timeout_ms = 100);
  bool read_registers_(uint16_t address, uint8_t *data, size_t length);
  bool read_register_(uint16_t address, uint32_t &value);
  bool set_comm_fault_(const LogString *reason);
  bool recover_mode_if_needed_(bool bus_off, bool retry_due);
  // Writes length bytes that follow two free bytes at transfer, which hold the command.
  void write_transfer_(uint16_t address, uint8_t *transfer, size_t length);
  void write_registers_(uint16_t address, const uint8_t *data, size_t length);
  void write_register_(uint16_t address, uint32_t value);
  void write_byte_(uint16_t address, uint8_t value);
  bool validate_fifo_address_(uint32_t offset, uint32_t start, uint32_t depth, uint16_t &address);
  // Bounded retransmissions use one mailbox per frame, so a stalled frame can be
  // FRESET without discarding the other queued frames; unlimited keeps one FIFO,
  // where a stalled head would block the frames behind it. Mailboxes are gated:
  // only the oldest loaded frame gets TXREQ, so frames transmit in send order
  // without storing them in software.
  bool mailboxes_() const {
    return this->retransmission_attempts_ != RetransmissionAttempts::RETRANSMISSION_ATTEMPTS_UNLIMITED;
  }
  uint8_t rx_fifo_() const { return this->mailboxes_() ? FIRST_TX_FIFO + TX_FIFO_DEPTH : FIRST_RX_FIFO; }
  canbus::Error send_mailbox_(uint8_t *transfer, size_t length);
  // INT-gated: does no SPI work while INT is inactive (or there is no pin).
  void check_mailboxes_();
  // Unconditional: checks the active mailbox and releases the next pending one.
  void advance_mailboxes_();
  void release_mailbox_(uint8_t fifo);
  void drop_mailbox_(uint8_t fifo);
  void set_mailbox_interrupts_(uint8_t fifo, bool enable);
  bool reset_mailbox_(uint8_t fifo);
  void recover_mailboxes_();
  int first_set_mailbox_(uint8_t mask) const;
  int lowest_free_mailbox_() const;
  bool classic_() const {
#ifndef USE_CANBUS_FD
    // Only CLASSIC buses leave CAN FD off
    return true;
#else
    return this->mcp_mode_ == CanMode::CAN_MODE_CLASSIC;
#endif
  }
  uint32_t message_size_() const { return this->classic_() ? CLASSIC_MESSAGE_SIZE : MESSAGE_SIZE; }
  uint32_t rx_fifo_depth_() const { return this->classic_() ? CLASSIC_RX_FIFO_DEPTH : RX_FIFO_DEPTH; }
};

}  // namespace esphome::mcp251xfd
