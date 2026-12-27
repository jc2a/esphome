#include "mcp251xfd.h"

#include <algorithm>
#include <array>
#include <cinttypes>
#include <cstring>

#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/progmem.h"

namespace esphome::mcp251xfd {

ESPHOME_LOG_TAG(TAG, "mcp251xfd");

// Indexed by CanMode, which is the CON REQOP/OPMOD value.
PROGMEM_STRING_TABLE(CanModeStrings, "NORMAL", "SLEEP", "LOOPBACK", "LISTENONLY", "CONFIGURATION", "EXTERNAL LOOPBACK",
                     "CLASSIC", "UNKNOWN");
// Indexed by RetransmissionAttempts (the CiFIFOCONm TXAT value).
PROGMEM_STRING_TABLE(RetransmissionAttemptsStrings, "DISABLED", "THREE_ATTEMPTS", "UNLIMITED");

bool MCP251XFD::setup_internal() {
  this->spi_setup();
  return this->configure_();
}

bool MCP251XFD::configure_() {
  // Reset clears the FIFOs, so any gated frames are gone with them.
  this->tx_pending_ = 0;
  this->tx_active_ = 0;

  // A 4 MHz oscillator starts without the PLL. Keep SPI below 0.85 * SYSCLK / 2 until it locks.
  const uint32_t operating_data_rate = this->data_rate_;
  const bool slow_start = this->mcp_clock_ == CanClock::CAN_CLOCK_4MHZ && operating_data_rate > 1000000;
  if (slow_start) {
    this->spi_teardown();
    this->set_data_rate(1000000);
    this->spi_setup();
  }
  const bool clock_ready = this->reset_() && this->configure_clock_();
  // Restore the rate even on failure, so a later reconfiguration starts from it
  if (slow_start) {
    this->spi_teardown();
    this->set_data_rate(operating_data_rate);
    this->spi_setup();
  }
  if (!clock_ready)
    return false;

  // Leave TEF, TXQ, automatic RTR responses and timestamps disabled. ESI follows the controller's error state.
  // RTXAT is set so CiFIFOCONm.TXAT is honoured; UNLIMITED (TXAT=2) keeps the previous behaviour.
  std::array<uint8_t, MAX_REGISTER_WRITE_SIZE> config_data;
  uint8_t *out = put_le32(config_data.data(), (static_cast<uint32_t>(CanMode::CAN_MODE_CONFIGURATION) << 24) |
                                                  CON_ISO_CRC_ENABLE | CON_RTXAT_ENABLE);
  out = put_le32(out, this->nominal_bit_timing_);
  out = put_le32(out, this->data_bit_timing_);
  put_le32(out, this->transmitter_delay_compensation_);
  this->write_registers_(REG_CON, config_data.data(), config_data.size());

  // NBTCFG, DBTCFG and TDC follow CON
  std::array<uint8_t, 12> timing_data;
  if (!this->read_registers_(REG_NBTCFG, timing_data.data(), timing_data.size()) ||
      std::memcmp(timing_data.data(), config_data.data() + 4, timing_data.size()) != 0) {
    ESP_LOGE(TAG, "Bit timing register verification failed");
    return false;
  }

  // Enable the local overflow summary for polling; only RX-not-empty is enabled on the INT pin.
  const uint32_t payload_size = this->classic_() ? FIFO_PAYLOAD_8 : FIFO_PAYLOAD_64;

  // TXAT[1:0] already fits the field. A mailbox takes one frame, so its FifoSize is 0 and
  // the RAM layout is unchanged: eight TX slots, then the RX FIFO.
  const uint32_t txat = static_cast<uint32_t>(this->retransmission_attempts_) << FIFO_TXAT_SHIFT;
  if (this->mailboxes_()) {
    // FIFO 1 gets the highest TXPRI (7) and each later mailbox one less, so hardware
    // priority matches allocation order if more than one TXREQ is ever pending.
    // (With equal priorities the datasheet transmits the highest-index FIFO first,
    // which would reverse that order.)
    for (uint8_t fifo = FIRST_TX_FIFO; fifo < FIRST_TX_FIFO + TX_FIFO_DEPTH; fifo++) {
      this->write_register_(
          fifo_con_address(fifo),
          payload_size | FIFO_TX_ENABLE | txat |
              (static_cast<uint32_t>(TX_FIFO_DEPTH - 1 - (fifo - FIRST_TX_FIFO)) << FIFO_TX_PRIORITY_SHIFT));
    }
  } else {
    this->write_register_(REG_TX_FIFO_CON, payload_size | ((TX_FIFO_DEPTH - 1) << 24) | FIFO_TX_ENABLE | txat);
  }

  this->write_register_(fifo_con_address(this->rx_fifo_()),
                        payload_size | ((this->rx_fifo_depth_() - 1) << 24) | FIFO_RX_OVERFLOW_ENABLE |
                            (this->interrupt_pin_ != nullptr ? FIFO_RX_NOT_EMPTY_ENABLE : 0));

  // Filter 0 accepts both standard and extended IDs and routes them to the RX FIFO.
  const std::array<uint8_t, 8> zeros{};
  this->write_registers_(REG_FLTOBJ0, zeros.data(), zeros.size());
  this->write_byte_(REG_FLTCON, FILTER_ENABLE | this->rx_fifo_());

  if (!this->set_mode_(this->mcp_mode_) || !this->wait_for_register_(REG_TX_FIFO_CON + 1, FIFO_RESET, 0) ||
      !this->wait_for_register_(fifo_con_address(this->rx_fifo_()) + 1, FIFO_RESET, 0)) {
    // Back to Configuration, so a later mode check sees the reset and retries all of the setup
    this->set_mode_(CanMode::CAN_MODE_CONFIGURATION);
    return false;
  }

  if (this->interrupt_pin_ != nullptr) {
    this->interrupt_pin_->setup();
    // INT is shared with the RX path; only INT is assumed available (INT0/INT1 may not be
    // wired). In mailbox mode the TX enables make completion and exhaustion assert INT
    // too, but per-mailbox TFNRFNIE/TXATIE are armed only for the active mailbox
    // (set_mailbox_interrupts_()).
    this->write_byte_(REG_INT + 2, INT_RX_ENABLE | (this->mailboxes_() ? INT_TX_ENABLE : 0));
    if (this->mailboxes_())
      this->write_byte_(REG_INT + 3, INT_TX_ATTEMPT_ENABLE);
  }

  ESP_LOGV(TAG, "Setup complete");
  return true;
}

void MCP251XFD::dump_config() {
  canbus::Canbus::dump_config();
  ESP_LOGCONFIG(TAG,
                "MCP251XFD (CAN FD):\n"
                "  Oscillator: %u MHz\n"
                "  Mode: %s\n"
                "  Nominal Bit Timing: 0x%08" PRIX32 "\n"
                "  Data Bit Timing: 0x%08" PRIX32 "\n"
                "  Transmitter Delay Compensation: 0x%08" PRIX32 "\n"
                "  Retransmission Attempts: %s",
                static_cast<uint8_t>(this->mcp_clock_), LOG_STR_ARG(CanModeStrings::get_log_str(this->mcp_mode_)),
                this->nominal_bit_timing_, this->data_bit_timing_, this->transmitter_delay_compensation_,
                LOG_STR_ARG(RetransmissionAttemptsStrings::get_log_str(this->retransmission_attempts_)));
  LOG_PIN("  CS Pin: ", this->cs_);
  LOG_PIN("  Interrupt Pin: ", this->interrupt_pin_);
}

bool MCP251XFD::reset_() {
  // Configuration mode waits for the bus to go idle, so a reset does not cut a frame on the bus.
  if (!this->set_mode_(CanMode::CAN_MODE_CONFIGURATION, 250)) {
    ESP_LOGW(TAG, "Config mode not confirmed before reset");
  }

  const std::array<uint8_t, 2> command{INSTRUCTION_RESET, 0};
  this->enable();
  this->write_array(command);
  this->disable();
  delay(10);

  return this->set_mode_(CanMode::CAN_MODE_CONFIGURATION);
}

bool MCP251XFD::configure_clock_() {
  uint8_t ready = OSC_READY;
  if (this->mcp_clock_ == CanClock::CAN_CLOCK_4MHZ) {
    // Keep the reset CLKO divider; only PLLEN changes.
    this->write_byte_(REG_OSC, OSC_CLKODIV_10 | OSC_PLL_ENABLE);
    ready |= OSC_PLL_READY;
  }
  return this->wait_for_register_(REG_OSC + 1, ready, ready);
}

bool MCP251XFD::wait_for_register_(uint16_t address, uint8_t mask, uint8_t expected, uint16_t timeout_ms) {
  for (uint16_t attempt = 0; attempt < timeout_ms; attempt++) {
    uint8_t value;
    if (!this->read_registers_(address, &value, 1))
      return false;
    if ((value & mask) == expected)
      return true;
    delay(1);
  }
  ESP_LOGW(TAG, "Timeout waiting for register 0x%03X", address);
  return false;
}

bool MCP251XFD::set_mode_(CanMode mode, uint16_t timeout_ms) {
  // The rest of this byte is ABAT and TXBWS, which the driver leaves clear.
  this->write_byte_(REG_CON + 3, static_cast<uint8_t>(mode));
  return this->wait_for_register_(REG_CON + 2, CON_MODE_MASK << CON_MODE_SHIFT,
                                  static_cast<uint8_t>(mode) << CON_MODE_SHIFT, timeout_ms);
}

bool MCP251XFD::read_registers_(uint16_t address, uint8_t *data, size_t length) {
  std::array<uint8_t, 3> command;
  put_be16(command.data(), (INSTRUCTION_READ_CRC << 8) | address);
  command[2] = address >= RAM_START && address < RAM_START + RAM_SIZE ? length / 4 : length;

  // Errata DS80000792, section 1: SPI pauses during a RAM read can cost a frame (SERRIF), so each read is one
  // transfer. Plain READ can return corrupt data, so READ_CRC is retried on a mismatch.
  // ESP32 SPI DMA writes in 4-byte units, so the buffer is aligned and padded.
  alignas(4) std::array<uint8_t, (MAX_READ_SIZE + 5 + 3) & ~size_t{3}> transfer;
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    std::fill_n(std::copy(command.begin(), command.end(), transfer.begin()), length + 2, 0);

    this->enable();
    this->transfer_array(transfer.data(), length + command.size() + 2);
    this->disable();

    uint16_t crc = crc16be(command.data(), command.size(), 0xFFFF, 0x8005);
    crc = crc16be(transfer.data() + command.size(), length, crc, 0x8005);
    const size_t crc_offset = command.size() + length;
    const uint16_t received_crc = encode_uint16(transfer[crc_offset], transfer[crc_offset + 1]);
    if (crc == received_crc) {
      std::memcpy(data, transfer.data() + command.size(), length);
      // The only place the driver's own warning clears; the canbus base owns the bus-off one.
      if (this->comm_fault_active_) {
        this->comm_fault_active_ = false;
        if (!this->bus_off_)
          this->status_clear_warning();
      }
      return true;
    }
  }
  return this->set_comm_fault_(LOG_STR("SPI CRC mismatch"));
}

bool MCP251XFD::set_comm_fault_(const LogString *reason) {
  this->comm_fault_active_ = true;
  this->status_set_warning(reason);
  return false;
}

bool MCP251XFD::read_register_(uint16_t address, uint32_t &value) {
  std::array<uint8_t, 4> data;
  if (!this->read_registers_(address, data.data(), data.size()))
    return false;
  value = encode_value_le<uint32_t>(data.data());
  return true;
}

bool MCP251XFD::recover_mode_if_needed_(bool bus_off, bool retry_due) {
  // OPMOD is in byte 2 of CON and REQOP in byte 3. A refused request leaves REQOP pending, which stalls TX.
  std::array<uint8_t, 2> con;
  if (!this->read_registers_(REG_CON + 2, con.data(), con.size()))
    return false;
  const uint8_t current_mode = (con[0] >> CON_MODE_SHIFT) & CON_MODE_MASK;
  const uint8_t requested_mode = con[1] & CON_MODE_MASK;
  const uint8_t target_mode = static_cast<uint8_t>(this->mcp_mode_);
  if (current_mode == target_mode && requested_mode == target_mode) {
    if (this->mode_fault_active_) {
      this->mode_fault_active_ = false;
      ESP_LOGI(TAG, "Mode %s restored", LOG_STR_ARG(CanModeStrings::get_log_str(target_mode)));
    }
    return true;
  }

  const bool first_attempt = !this->mode_fault_active_;
  if (first_attempt) {
    this->mode_fault_active_ = true;
    ESP_LOGW(TAG, "Unexpected mode %s, requested %s, expected %s",
             LOG_STR_ARG(CanModeStrings::get_log_str(current_mode)),
             LOG_STR_ARG(CanModeStrings::get_log_str(requested_mode)),
             LOG_STR_ARG(CanModeStrings::get_log_str(target_mode)));
  } else if (!retry_due) {
    // The first fault is fixed at once; the check interval spaces out later attempts.
    return true;
  }
  // The driver never requests Configuration mode and leaves it there, so this is a chip reset, which cleared the bit
  // timing, FIFOs and filter. NBTCFG cannot show it: its reset value is also the common 500 kbps timing.
  constexpr uint8_t configuration = static_cast<uint8_t>(CanMode::CAN_MODE_CONFIGURATION);
  const bool chip_reset = current_mode == configuration && requested_mode == configuration;
  // A reset chip reports bus-off (TXBO) until it is configured again, so only a running controller waits it out
  if (bus_off && !chip_reset) {
    // Retry as soon as the bus recovers rather than on the next interval
    this->mode_check_.mark(App.get_loop_component_start_time() - MODE_RECOVERY_INTERVAL_MS);
    return true;
  }
  this->mode_check_.mark(App.get_loop_component_start_time());

  if (chip_reset) {
    ESP_LOGW(TAG, "Configuration lost, reconfiguring");
    this->configure_();
    return true;
  }
  // A direct request keeps the FIFOs, as after a TX MAB underflow (errata DS80000792). The controller refuses some
  // direct changes, such as LOOPBACK to CLASSIC, so a retry goes through Configuration, which resets the FIFOs.
  if (first_attempt || this->set_mode_(CanMode::CAN_MODE_CONFIGURATION))
    this->write_byte_(REG_CON + 3, target_mode);
  return true;
}

void MCP251XFD::write_transfer_(uint16_t address, uint8_t *transfer, size_t length) {
  put_be16(transfer, (INSTRUCTION_WRITE << 8) | address);
  // One buffered transfer keeps the CS-low window tight (errata DS80000792, section 1).
  this->enable();
  this->write_array(transfer, length + 2);
  this->disable();
}

void MCP251XFD::write_registers_(uint16_t address, const uint8_t *data, size_t length) {
  std::array<uint8_t, 2 + MAX_REGISTER_WRITE_SIZE> transfer;
  std::memcpy(transfer.data() + 2, data, length);
  this->write_transfer_(address, transfer.data(), length);
}

void MCP251XFD::write_register_(uint16_t address, uint32_t value) {
  std::array<uint8_t, 4> data;
  put_le32(data.data(), value);
  this->write_registers_(address, data.data(), data.size());
}

void MCP251XFD::write_byte_(uint16_t address, uint8_t value) { this->write_registers_(address, &value, 1); }

bool MCP251XFD::validate_fifo_address_(uint32_t offset, uint32_t start, uint32_t depth, uint16_t &address) {
  const uint32_t message_size = this->message_size_();
  if (offset < start || offset >= start + depth * message_size || (offset - start) % message_size != 0) {
    return this->set_comm_fault_(LOG_STR("Invalid FIFO address"));
  }
  address = RAM_START + offset;
  return true;
}

canbus::Error MCP251XFD::send_message(canbus::CanFrame *frame) {
  if (this->is_failed() || this->mcp_mode_ == CanMode::CAN_MODE_LISTENONLY)
    return canbus::ERROR_FAILTX;
  if (frame->can_data_length_code > MESSAGE_DLC_MASK)
    return canbus::ERROR_FAILTX;

  // The object follows the two write command bytes, so it goes out without a copy.
  std::array<uint8_t, 2 + MAX_MESSAGE_SIZE> transfer;
  const uint32_t id =
      frame->use_extended_id ? (frame->can_id >> 18) | ((frame->can_id & EXTENDED_ID_LOW_MASK) << 11) : frame->can_id;
  uint32_t flags = frame->can_data_length_code;
  assign_bits(flags, MESSAGE_IDE, frame->use_extended_id);
  assign_bits(flags, MESSAGE_RTR, frame->remote_transmission_request);
#ifdef USE_CANBUS_FD
  assign_bits(flags, MESSAGE_FDF, frame->fd);
  assign_bits(flags, MESSAGE_BRS, frame->bit_rate_switch);
#endif
  uint8_t *payload = put_le32(put_le32(transfer.data() + 2, id), flags);
  const size_t payload_length = frame->remote_transmission_request ? 0 : frame->payload_length();
  // RAM writes must contain whole words. Unused bytes in the last word are zero.
  const size_t padded_length = (payload_length + 3) & ~size_t{3};
  std::memcpy(payload, frame->data, payload_length);
  std::fill(payload + payload_length, payload + padded_length, 0);
  const size_t length = MESSAGE_HEADER_SIZE + padded_length;

  if (this->mailboxes_()) {
    // A burst caller may have freed the active mailbox since the last loop tick; release
    // the next frame before loading this one, but only if INT says there is something to do.
    this->check_mailboxes_();
    return this->send_mailbox_(transfer.data(), length);
  }

  std::array<uint8_t, 8> fifo;
  if (!this->read_registers_(REG_TX_FIFO_STA, fifo.data(), fifo.size()))
    return canbus::ERROR_FAILTX;
  if ((fifo[0] & FIFO_NOT_FULL_NOT_EMPTY) == 0)
    return canbus::ERROR_ALLTXBUSY;

  uint16_t address;
  if (!this->validate_fifo_address_(encode_value_le<uint32_t>(fifo.data() + 4), 0, TX_FIFO_DEPTH, address))
    return canbus::ERROR_FAILTX;
  this->write_transfer_(address, transfer.data(), length);
  this->write_byte_(REG_TX_FIFO_CON + 1, FIFO_INCREMENT | FIFO_TX_REQUEST);
  return canbus::ERROR_OK;
}

int MCP251XFD::first_set_mailbox_(uint8_t mask) const {
  for (uint8_t index = 0; index < TX_FIFO_DEPTH; index++) {
    if ((mask & static_cast<uint8_t>(1U << index)) != 0)
      return static_cast<int>(FIRST_TX_FIFO + index);
  }
  return 0;
}

int MCP251XFD::lowest_free_mailbox_() const {
  const uint8_t used = static_cast<uint8_t>(this->tx_pending_ | this->tx_active_);
  for (uint8_t index = 0; index < TX_FIFO_DEPTH; index++) {
    if ((used & static_cast<uint8_t>(1U << index)) == 0)
      return static_cast<int>(FIRST_TX_FIFO + index);
  }
  return 0;
}

void MCP251XFD::set_mailbox_interrupts_(uint8_t fifo, bool enable) {
  if (this->interrupt_pin_ == nullptr)
    return;
  // Byte 0 carries only enables here (TXEN, TFNRFNIE, TXATIE); UINC/TXREQ/FRESET live in
  // byte 1. TFNIF is a level, set whenever the FIFO is not full, so these enables are armed
  // only for the active mailbox: pending and free mailboxes must not hold INT low.
  this->write_byte_(fifo_con_address(fifo),
                    FIFO_TX_ENABLE | (enable ? (FIFO_TX_NOT_FULL_ENABLE | FIFO_TX_ATTEMPT_ENABLE) : 0));
}

void MCP251XFD::release_mailbox_(uint8_t fifo) {
  if (fifo == 0)
    return;
  const uint8_t bit = static_cast<uint8_t>(1U << (fifo - FIRST_TX_FIFO));
  this->tx_pending_ = static_cast<uint8_t>(this->tx_pending_ & ~bit);
  // TXREQ only: UINC already incremented the mailbox when the frame was loaded, and setting
  // it again would advance the head/tail of a depth-1 mailbox.
  this->write_byte_(fifo_con_address(fifo) + 1, FIFO_TX_REQUEST);
  this->tx_active_ = static_cast<uint8_t>(this->tx_active_ | bit);
  this->set_mailbox_interrupts_(fifo, true);
}

void MCP251XFD::drop_mailbox_(uint8_t fifo) {
  const uint8_t bit = static_cast<uint8_t>(1U << (fifo - FIRST_TX_FIFO));
  this->tx_pending_ = static_cast<uint8_t>(this->tx_pending_ & ~bit);
  this->tx_active_ = static_cast<uint8_t>(this->tx_active_ & ~bit);
  this->set_mailbox_interrupts_(fifo, false);
  if (this->tx_active_ == 0)
    if (const int next = this->first_set_mailbox_(this->tx_pending_); next != 0)
      this->release_mailbox_(static_cast<uint8_t>(next));
}

bool MCP251XFD::reset_mailbox_(uint8_t fifo) {
  // TXREQ is already clear after exhaustion; writing FRESET alone also leaves it
  // and UINC clear, and drops only this mailbox's frame.
  this->write_byte_(fifo_con_address(fifo) + 1, FIFO_RESET);
  if (!this->wait_for_register_(fifo_con_address(fifo) + 1, FIFO_RESET, 0))
    return false;  // Leave TXATIF set so the next poll retries.
  this->write_byte_(fifo_sta_address(fifo), static_cast<uint8_t>(~FIFO_TXATIF));
  return true;
}

void MCP251XFD::loop() {
  // Release the next mailbox as soon as the previous one completes or exhausts its
  // attempts, without waiting for the 100 ms event poll. Only the INT level is checked
  // here; the SPI read happens in advance_mailboxes_(), and only while INT is asserted.
  // The pin does not wake the loop, so a queued frame can wait up to one main-loop tick
  // (16 ms) after the bus frees, plus the parent loop's work; without a pin the fallback
  // is the 100 ms event poll. Releasing several mailboxes at once would close most of
  // that gap: TXPRI already encodes send order, so the hardware would transmit them in
  // order. That multi-active burst is a possible later optimisation, not needed yet.
  this->check_mailboxes_();
  canbus::Canbus::loop();
  this->check_mailboxes_();
}

void MCP251XFD::check_mailboxes_() {
  if (!this->mailboxes_() || (this->tx_pending_ == 0 && this->tx_active_ == 0))
    return;
  // Promoting a pending frame needs no SPI read, so do it even while INT is inactive.
  if (this->tx_active_ == 0) {
    this->advance_mailboxes_();
    return;
  }
  // INT is active low and shared with the RX path. Without a pin there is no gate, and
  // polling SPI every loop would cost a transfer per tick, so get_events() advances
  // instead at its 100 ms cadence.
  if (this->interrupt_pin_ == nullptr || this->interrupt_pin_->digital_read())
    return;
  this->advance_mailboxes_();
}

void MCP251XFD::advance_mailboxes_() {
  if (this->tx_active_ == 0) {
    // Nothing released, e.g. a release was lost; promote the oldest loaded frame.
    if (const int fifo = this->first_set_mailbox_(this->tx_pending_); fifo != 0)
      this->release_mailbox_(static_cast<uint8_t>(fifo));
    return;
  }
  // One frame is released at a time, so only the lowest active mailbox can be in flight.
  const uint8_t fifo = static_cast<uint8_t>(this->first_set_mailbox_(this->tx_active_));
  uint8_t status;
  if (!this->read_registers_(fifo_sta_address(fifo), &status, 1))
    return;  // State untouched; the next check retries.
  if ((status & FIFO_TXATIF) != 0) {
    if (this->reset_mailbox_(fifo))
      this->drop_mailbox_(fifo);
    return;
  }
  if ((status & FIFO_NOT_FULL_NOT_EMPTY) != 0) {
    // The frame was transmitted: a depth-1 mailbox is not full again. (Also covers a
    // lost UINC write, which left the mailbox empty.)
    this->drop_mailbox_(fifo);
  }
}

canbus::Error MCP251XFD::send_mailbox_(uint8_t *transfer, size_t length) {
  // A depth-1 mailbox always holds its frame at its own slot. Allocation is by mask, not
  // by scanning CiFIFOSTA: a freed low mailbox must not take a later frame ahead of frames
  // already loaded in higher mailboxes. The oldest frame is released at once; later frames
  // are loaded UINC-only and released one at a time by check_mailboxes_(), preserving
  // send order.
  const int fifo = this->lowest_free_mailbox_();
  if (fifo == 0)
    return canbus::ERROR_ALLTXBUSY;
  this->write_transfer_(static_cast<uint16_t>(RAM_START + (fifo - FIRST_TX_FIFO) * this->message_size_()), transfer,
                        length);
  const uint8_t bit = static_cast<uint8_t>(1U << (fifo - FIRST_TX_FIFO));
  if (this->tx_active_ == 0 && this->tx_pending_ == 0) {
    this->write_byte_(fifo_con_address(static_cast<uint8_t>(fifo)) + 1, FIFO_INCREMENT | FIFO_TX_REQUEST);
    this->tx_active_ = static_cast<uint8_t>(this->tx_active_ | bit);
    this->set_mailbox_interrupts_(static_cast<uint8_t>(fifo), true);
  } else {
    this->write_byte_(fifo_con_address(static_cast<uint8_t>(fifo)) + 1, FIFO_INCREMENT);
    this->tx_pending_ = static_cast<uint8_t>(this->tx_pending_ | bit);
  }
  return canbus::ERROR_OK;
}

void MCP251XFD::recover_mailboxes_() {
  // Safety net for get_events(): the active mailbox is normally recovered by
  // check_mailboxes_() first, but scan every mailbox so a TXATIF the masks missed is
  // still reset.
  for (uint8_t fifo = FIRST_TX_FIFO; fifo < FIRST_TX_FIFO + TX_FIFO_DEPTH; fifo++) {
    uint8_t status;
    if (!this->read_registers_(fifo_sta_address(fifo), &status, 1) || !(status & FIFO_TXATIF))
      continue;
    if (this->reset_mailbox_(fifo))
      this->drop_mailbox_(fifo);
    // On a failed wait, leave TXATIF set so the next poll retries.
  }
}

canbus::Error MCP251XFD::read_message(canbus::CanFrame *frame) {
  // INT stays low until the RX FIFO is empty, so a high pin means there is nothing to read.
  if (this->interrupt_pin_ != nullptr && this->interrupt_pin_->digital_read())
    return canbus::ERROR_NOMSG;
  std::array<uint8_t, 8> fifo;
  if (!this->read_registers_(fifo_sta_address(this->rx_fifo_()), fifo.data(), fifo.size()))
    return canbus::ERROR_FAIL;
  if ((fifo[0] & FIFO_NOT_FULL_NOT_EMPTY) == 0)
    return canbus::ERROR_NOMSG;

  uint16_t address;
  if (!this->validate_fifo_address_(encode_value_le<uint32_t>(fifo.data() + 4), TX_FIFO_DEPTH * this->message_size_(),
                                    this->rx_fifo_depth_(), address))
    return canbus::ERROR_FAIL;

  // Most frames carry at most 8 bytes, so read the header and 8 data bytes first and read the rest of a longer
  // CAN FD payload straight into the frame, rather than always reading the whole 72-byte object.
  std::array<uint8_t, MESSAGE_HEADER_SIZE + canbus::CAN_MAX_DATA_LENGTH> message;
  if (!this->read_registers_(address, message.data(), message.size()))
    return canbus::ERROR_FAIL;
  const bool fd = (message[4] & MESSAGE_FDF) != 0;
#ifdef USE_CANBUS_FD
  // CAN FD lengths above 8 are 8 plus whole words, as RAM reads need.
  const uint8_t length = fd ? canbus::can_dlc_to_len(message[4] & MESSAGE_DLC_MASK) : 0;
  if (length > canbus::CAN_MAX_DATA_LENGTH &&
      !this->read_registers_(address + message.size(), frame->data + canbus::CAN_MAX_DATA_LENGTH,
                             length - canbus::CAN_MAX_DATA_LENGTH))
    return canbus::ERROR_FAIL;
#endif
  this->write_byte_(fifo_con_address(this->rx_fifo_()) + 1, FIFO_INCREMENT);
  if (fd && this->classic_())
    return canbus::ERROR_FAIL;

  const uint32_t id = encode_value_le<uint32_t>(message.data());
  frame->use_extended_id = (message[4] & MESSAGE_IDE) != 0;
  if (frame->use_extended_id) {
    frame->can_id = ((id & canbus::CAN_STANDARD_ID_MAX) << 18) | ((id >> 11) & EXTENDED_ID_LOW_MASK);
  } else {
    frame->can_id = id & canbus::CAN_STANDARD_ID_MAX;
  }
  // In a CAN FD frame the RTR position is the reserved RRS bit
  frame->remote_transmission_request = !fd && (message[4] & MESSAGE_RTR);
#ifdef USE_CANBUS_FD
  // The base clears the other CAN FD flags before each read
  frame->fd = fd;
  if (fd) {
    frame->bit_rate_switch = (message[4] & MESSAGE_BRS) != 0;
    frame->error_state_indicator = (message[5] & MESSAGE_ESI) != 0;
  }
#endif
  frame->can_data_length_code = message[4] & MESSAGE_DLC_MASK;
  const size_t payload_length = std::min<size_t>(frame->payload_length(), canbus::CAN_MAX_DATA_LENGTH);
  // A remote request carries no data, so zero its bytes rather than keep the previous frame's
  if (frame->remote_transmission_request) {
    std::memset(frame->data, 0, payload_length);
  } else {
    std::memcpy(frame->data, message.data() + MESSAGE_HEADER_SIZE, payload_length);
  }
  return canbus::ERROR_OK;
}

canbus::CanStatus MCP251XFD::get_status() {
  canbus::CanStatus status{};
  if (!this->is_failed())
    this->read_register_(REG_TREC, this->last_trec_);
  status.rx_error_counter = this->last_trec_;
  status.tx_error_counter = this->last_trec_ >> 8;
  status.bus_off = ((this->last_trec_ >> 16) & ERROR_BUS_OFF) != 0;
  status.rx_overrun_count = this->rx_overrun_count_;
  status.bus_error_count = this->bus_error_count_;
  return status;
}

canbus::CanEventFlags MCP251XFD::get_events() {
  const uint32_t now = App.get_loop_component_start_time();
  // A refused mode request sets no flag, so the mode is also checked on an interval.
  const bool mode_check_due = this->mode_check_.ready(now);

  std::array<uint8_t, 2> interrupt_flags;
  const bool comm_fault_persisted = this->comm_fault_active_;
  if (!this->read_registers_(REG_INT, interrupt_flags.data(), interrupt_flags.size())) {
    // A chip reset turns the PLL off, which leaves a 4 MHz SYSCLK too slow for the SPI rate, so every read fails;
    // a fault that outlived an earlier poll tells that apart from one burst of noise
    if (this->mcp_clock_ == CanClock::CAN_CLOCK_4MHZ && mode_check_due && comm_fault_persisted) {
      this->mode_check_.mark(now);
      ESP_LOGW(TAG, "SPI reads failing, reconfiguring");
      this->configure_();
    }
    return (this->last_error_flags_ & ERROR_BUS_OFF) != 0 ? canbus::CAN_EVENT_BUS_OFF : canbus::CanEventFlags{};
  }
  // Only the handled flags, so a stray latched one cannot force a TREC read on every poll
  const uint8_t controller_flags =
      interrupt_flags[1] & (INT_SYSTEM_ERROR | INT_CAN_ERROR | INT_INVALID_MESSAGE | INT_RX_OVERFLOW | INT_TXATIF);
  // Keep polling TREC through error recovery.
  const bool trec_needed = controller_flags != 0 || this->last_error_flags_ != 0 || (this->last_trec_ >> 16) != 0;
  const bool trec_read = trec_needed && this->read_register_(REG_TREC, this->last_trec_);
  const uint8_t error_flags = trec_read ? this->last_trec_ >> 16 : this->last_error_flags_;
  uint8_t events = 0;
  const bool was_passive = (this->last_error_flags_ & (ERROR_RX_PASSIVE | ERROR_TX_PASSIVE)) != 0;
  const bool is_passive = (error_flags & (ERROR_RX_PASSIVE | ERROR_TX_PASSIVE)) != 0;
  const bool is_bus_off = (error_flags & ERROR_BUS_OFF) != 0;
  if (was_passive != is_passive)
    events |= is_passive ? canbus::CAN_EVENT_PASSIVE : canbus::CAN_EVENT_ACTIVE;
  if (is_bus_off)
    events |= canbus::CAN_EVENT_BUS_OFF;
  this->last_error_flags_ = error_flags;

  if (controller_flags & INT_RX_OVERFLOW) {
    uint8_t fifo_status;
    if (this->read_registers_(fifo_sta_address(this->rx_fifo_()), &fifo_status, 1) && (fifo_status & FIFO_RX_OVERFLOW))
      this->write_byte_(fifo_sta_address(this->rx_fifo_()), static_cast<uint8_t>(~FIFO_RX_OVERFLOW));
    events |= canbus::CAN_EVENT_RX_QUEUE_FULL;
    this->rx_overrun_count_++;
  }
  if (controller_flags & (INT_CAN_ERROR | INT_INVALID_MESSAGE))
    this->bus_error_count_++;

  if (this->mailboxes_() && this->interrupt_pin_ == nullptr) {
    // No INT gate: fall back to the event poll's cadence for both completion and exhaustion.
    this->advance_mailboxes_();
  }

  if (controller_flags & INT_TXATIF) {
    if (this->mailboxes_()) {
      this->recover_mailboxes_();
    } else {
      uint8_t fifo_status;
      if (this->read_registers_(REG_TX_FIFO_STA, &fifo_status, 1) && (fifo_status & FIFO_TXATIF))
        this->write_byte_(REG_TX_FIFO_STA, static_cast<uint8_t>(~FIFO_TXATIF));
    }
    events |= canbus::CAN_EVENT_TX_ATTEMPTS_EXHAUSTED;
  }

  uint8_t direct_flags = controller_flags & (INT_SYSTEM_ERROR | INT_CAN_ERROR | INT_INVALID_MESSAGE);
  // Leave CERRIF pending when its error-state read failed, so the next poll retries it.
  if (!trec_read)
    direct_flags &= ~INT_CAN_ERROR;
  uint8_t mode_flags = interrupt_flags[0] & INT_MODE_CHANGE;
  const bool mode_check_needed = mode_check_due || mode_flags != 0 || (controller_flags & INT_SYSTEM_ERROR);
  if (mode_check_needed &&
      ((trec_needed && !trec_read) || !this->recover_mode_if_needed_(is_bus_off, mode_check_due))) {
    mode_flags = 0;
    direct_flags &= ~INT_SYSTEM_ERROR;
  } else if (mode_check_due && !is_bus_off) {
    // While bus-off the check repeats each poll, so a retry follows as soon as the bus recovers.
    this->mode_check_.mark(now);
  }
  if (mode_flags != 0 || direct_flags != 0) {
    // Both bytes have write-zero-to-clear flags; ones preserve unrelated and newly latched flags.
    const std::array<uint8_t, 2> clear_flags{static_cast<uint8_t>(~mode_flags), static_cast<uint8_t>(~direct_flags)};
    this->write_registers_(REG_INT, clear_flags.data(), clear_flags.size());
  }
  if ((controller_flags & INT_SYSTEM_ERROR) && this->fault_log_.allow(now)) {
    ESP_LOGW(TAG, "Controller system error, RX errors=%u, TX errors=%u", static_cast<uint8_t>(this->last_trec_),
             static_cast<uint8_t>(this->last_trec_ >> 8));
  }

  return static_cast<canbus::CanEventFlags>(events);
}

}  // namespace esphome::mcp251xfd
