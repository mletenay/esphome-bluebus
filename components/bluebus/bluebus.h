#pragma once

#if defined(USE_ESP32) || defined(USE_ESP8266)

#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/sensor/sensor.h"

#ifdef USE_ESP32
#include <driver/gptimer.h>
#endif
#include <vector>

namespace esphome {
namespace bluebus {

/*
 * Frame (19 bit slots, each split in 3 thirds, ~32 ms total):
 *   slots 0..7   master query byte, MSB first:  a a b c c c f p
 *                  bccc = address 1..15, f = 1 poll / 0 recognition, p = even parity
 *   slot  8      stop bit (always "0")
 *   slot  9      bus idle (powered)
 *   slots 10..17 device reply byte, MSB first (device draws ~160 mA = "1")
 *   slot  18     bus idle, frame finished
 *
 * Master bit encoding (bus pulled to 0 V at the start of every master bit):
 *   "1" = 2/3 low + 1/3 high,  "0" = 1/3 low + 2/3 high.
 * The bus is sampled 12x per bit (tick = bit_third / 4). Measured on Mhouse
 * ECSBus photocells, the device answers right after the master's stop bit:
 * slots 9..16 = 8 data bits, slot 17 = stop bit, one current pulse per bit
 * starting ~3 ticks into the slot, PWM-coded like the master: short (~4-5 ticks)
 * = "0", long (~8-9 ticks) = "1". Data byte: high nibble = rolling value,
 * low nibble = high nibble XOR key. Key bit 3 is always set; key bits 0-2 =
 * status (seen: 0 = RX alone / no TX, 3 = RX synced to its TX).
 * The high nibble is a counter: with the beam clear it advances 3..9 every
 * frame; blocked, it repeatedly stalls or creeps (steps 0, +1, -1).
 * Beam clear = status == clear_code AND the last clear_frames steps were all
 * outside {-1, 0, +1}.
 * Each pulse is measured edge to edge and assigned to a slot by its start tick.
 * Valid = a pulse in each of slots 9..16, no duplicates, key bit 3 set,
 * and if a stop pulse is present it is short.
 * Decoded status nibble = (reply ^ (reply >> 4) ^ address) & 0x0F.
 */

struct BlueBusFrame {
  uint8_t query;
  uint8_t reply;
  uint8_t pulses;   // number of pulses seen (8 expected)
  bool valid;       // see decoding rules above
  uint8_t p_start[12];  // trace: start tick of each pulse (frame-absolute, 12 ticks/bit, slot n = 12n..12n+11)
  uint8_t p_len[12];    // trace: length of each pulse in ticks
  uint8_t trace_count;
};

class BlueBusDevice {
 public:
  void set_address(uint8_t a) { this->address_ = a; }
  uint8_t get_address() const { return this->address_; }
  void set_clear_code(uint8_t c) { this->clear_code_ = c; }
  void set_clear_frames(uint8_t n) { this->clear_frames_ = n < 2 ? 2 : (n > MAX_WINDOW ? MAX_WINDOW : n); }
  void set_signal_sensor(sensor::Sensor *s) { this->signal_ = s; }
  void set_max_missed(uint8_t n) { this->max_missed_ = n; }
  void set_obstacle_sensor(binary_sensor::BinarySensor *s) { this->obstacle_ = s; }
  void set_online_sensor(binary_sensor::BinarySensor *s) { this->online_ = s; }
  void set_status_sensor(sensor::Sensor *s) { this->status_ = s; }

  void publish_initial();
  void handle_frame(bool valid, uint8_t status, uint8_t counter);
  void force_offline();
  bool is_online() const { return this->is_online_; }
  bool is_obstacle() const { return this->is_obstacle_; }

 protected:
  void set_state_(bool online, bool obstacle);

  uint8_t address_{1};
  uint8_t clear_code_{3};  // status code meaning "RX synced to TX"; anything else = obstacle
  static constexpr uint8_t MAX_WINDOW = 16;
  uint8_t clear_frames_{6};  // consecutive "advancing" counter steps needed for beam clear
  uint8_t deltas_[MAX_WINDOW]{};
  uint8_t delta_idx_{0};
  uint8_t delta_count_{0};
  int16_t last_counter_{-1};
  int16_t last_signal_{-1};
  sensor::Sensor *signal_{nullptr};
  uint8_t max_missed_{3};
  uint8_t missed_{0};
  int16_t last_status_{-1};
  bool is_online_{false};
  bool is_obstacle_{true};
  bool published_{false};
  binary_sensor::BinarySensor *obstacle_{nullptr};
  binary_sensor::BinarySensor *online_{nullptr};
  sensor::Sensor *status_{nullptr};
};

class BlueBusComponent : public Component {
 public:
  void set_tx_pin(InternalGPIOPin *p) { this->tx_pin_ = p; }
  void set_rx_pin(InternalGPIOPin *p) { this->rx_pin_ = p; }
  void set_bit_third_us(uint32_t us) { this->bit_third_us_ = us; }
  void set_reply_threshold(uint8_t n) { this->reply_threshold_ = n; }
  void set_trace(bool t) { this->trace_ = t; }
  void set_check_parity(bool c) { this->check_parity_ = c; }
  void set_rediscover_interval(uint32_t ms) { this->rediscover_interval_ = ms; }
  void register_device(BlueBusDevice *d) {
    this->devices_.push_back(d);
    this->configured_mask_ |= (1u << d->get_address());
  }

  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

  /// Re-run the recognition phase (all addresses 1..15, twice each).
  void start_discovery() { this->discovery_request_ = true; }
  /// Bit mask (bit n = address n) of devices that answered the last recognition.
  uint16_t get_found_mask() const { return this->found_mask_; }
  /// True if any configured photocell reports an obstacle or is offline.
  bool any_obstacle() const;

 protected:
#ifdef USE_ESP32
  static bool timer_isr_(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *arg);
  gptimer_handle_t timer_{nullptr};
#endif
#ifdef USE_ESP8266
  static void timer_isr_8266_();
  static BlueBusComponent *instance_;  // timer1 callback has no user argument
#endif
  bool start_timer_();
  void run_timer_();
  bool read_rx_();
  void tick_();
  void begin_frame_();
  void end_frame_();
  void set_bus_(bool powered);
  void push_pulse_();
  void process_frame_(const BlueBusFrame &f);

  static constexpr uint8_t SUBS = 12;          // timer ticks per bit
  static constexpr uint8_t SUB_ZERO_HIGH = 4;  // "0": bus back up after 1/3
  static constexpr uint8_t SUB_ONE_HIGH = 8;   // "1": bus back up after 2/3
  static constexpr uint8_t STOP_SLOT = 8;
  static constexpr uint8_t FIRST_REPLY_SLOT = 10;
  static constexpr uint8_t LAST_REPLY_SLOT = 17;
  static constexpr uint8_t LAST_SLOT = 18;
  static constexpr uint8_t DISCOVERY_STEPS = 30;  // 15 addresses x 2
  static constexpr uint8_t RING_SIZE = 32;        // power of two

  InternalGPIOPin *tx_pin_{nullptr};
  InternalGPIOPin *rx_pin_{nullptr};
  uint32_t bit_third_us_{560};
  uint8_t reply_threshold_{7};  // pulse >= this many ticks = "1"
  static constexpr uint8_t MIN_PULSE = 3;  // shorter runs are fragments, ignored
  static constexpr uint8_t CAPTURE_START = 8 * 12 + 4;  // trace from end of stop bit
  static constexpr uint8_t REPLY_START = 9 * 12 - 3;  // slot k of a pulse = (start - REPLY_START) / 12 + 9
  bool trace_{false};
  uint32_t rediscover_interval_{10000};

  // --- ISR state (only touched from the timer ISR unless volatile) ---
  uint32_t tx_gpio_{0};
  uint32_t rx_gpio_{0};
  bool tx_inverted_{false};
  bool rx_inverted_{false};
  uint8_t slot_{0};
  uint8_t sub_{0};
  uint8_t bit_{0};
  uint8_t query_{0};
  uint8_t reply_{0};
  uint8_t run_{0};
  uint8_t run_start_{0};
  uint8_t p_start_[12];
  uint8_t p_len_[12];
  uint8_t trace_count_{0};
  uint8_t pulses_{0};
  bool glitch_{false};
  uint16_t seen_{0};  // bit k = pulse found in slot 9+k (k = 0..8)
  uint16_t longs_{0};
  bool check_parity_{true};
  bool valid_{false};
  uint8_t poll_addr_{0};
  uint8_t disc_step_{0};
  volatile bool discovering_{true};
  volatile bool discovery_request_{false};
  volatile bool discovery_done_{false};
  volatile uint16_t found_mask_{0};
  volatile uint16_t poll_mask_{0};
  uint16_t configured_mask_{0};

  // ISR -> loop single-producer/single-consumer ring
  BlueBusFrame ring_[RING_SIZE];
  volatile uint8_t ring_head_{0};
  volatile uint8_t ring_tail_{0};
  volatile uint32_t ring_overflows_{0};

  // --- loop state ---
  std::vector<BlueBusDevice *> devices_;
  int16_t last_status_[16];
  uint32_t last_frame_ms_{0};
  uint32_t last_discovery_ms_{0};
  bool running_{false};
};

}  // namespace bluebus
}  // namespace esphome

#endif  // USE_ESP32 || USE_ESP8266
