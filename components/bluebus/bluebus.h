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
 * Frame: 19 bit slots of 3 thirds each (bit = 3 x bit_third = 1.68 ms, ~32 ms total),
 * sampled 12x per bit (tick = bit_third / 4 = 140 us).
 *
 *   slots 0..7   master query byte, MSB first: a a b c c c f p
 *                  bccc = address 1..15, f = 1 poll / 0 recognition, p = even parity
 *   slot  8      master stop bit ("0")
 *   slots 9..16  device reply byte, MSB first
 *   slot  17     device stop bit (short pulse)
 *   slot  18     idle
 *
 * Master bit: bus pulled to 0 V at the start of the slot, back up after 1/3 ("0")
 * or 2/3 ("1").
 * Device bit: one current pulse per slot starting ~3 ticks in; short (~4-5 ticks)
 * = "0", long (~8-9 ticks) = "1". Pulses are measured edge to edge and assigned
 * to a slot by their start tick, so the device's slightly slow clock doesn't matter.
 * A reply is valid when slots 9..16 each hold exactly one pulse, the stop pulse
 * (if seen) is short, and key bit 3 is set.
 *
 * Reply byte (measured on Mhouse PH1 and PH100):
 *   high nibble = rolling counter, low nibble = counter XOR key
 *   key bit 3 always set; key bits 0..2 = status
 *     PH100: 3 = beam clear, 0 = beam blocked or no TX
 *     PH1:   3 = RX synced to its TX (stays 3 when blocked), 0 = no TX
 * Counter: clear -> runs forwards (PH1 +3..+9, PH100 +1..+5 per frame);
 * blocked -> PH1 stalls / creeps (0, +-1), PH100 runs backwards.
 * Beam clear = status == clear_code, clear_frames steps collected, at most one
 * stall (step 0, or backwards: -1..-6) among them and average step >= min_signal / 10.
 * A single invalid frame keeps the step history; max_missed invalid frames in a
 * row mark the device offline (obstacle ON) and clear the history.
 *
 * Self-test on every frame: while the master holds the bus at 0 V no current can
 * flow, so RX must read "no current" late in each low phase; RX showing current
 * there means OK2/wiring is stuck. In the idle slot the bus is powered but nobody
 * replies, so RX showing current there means overload or a short on the bus.
 */

struct BlueBusFrame {
  uint8_t query;
  uint8_t reply;
  uint8_t pulses;      // reply pulses seen (9 expected: 8 data + stop)
  bool valid;          // see decoding rules above
  uint8_t fault;       // FAULT_* bits from the self-test
  uint8_t width[9];    // pulse length in ticks per reply slot 9..17 (0 = none), for the trace log
};

static constexpr uint8_t FAULT_RX_STUCK = 1;  // RX showed current while the bus was at 0 V
static constexpr uint8_t FAULT_OVERLOAD = 2;  // RX showed current in the idle slot

class BlueBusDevice {
 public:
  void set_address(uint8_t a) { this->address_ = a; }
  uint8_t get_address() const { return this->address_; }
  void set_clear_code(uint8_t c) { this->clear_code_ = c; }
  void set_clear_frames(uint8_t n) { this->clear_frames_ = n < 2 ? 2 : (n > MAX_WINDOW ? MAX_WINDOW : n); }
  void set_signal_sensor(sensor::Sensor *s) { this->signal_ = s; }
  void set_min_signal(uint8_t s) { this->min_signal_ = s; }
  void set_quality_sensor(sensor::Sensor *s) { this->quality_ = s; }
  void set_max_missed(uint8_t n) { this->max_missed_ = n; }
  void set_obstacle_sensor(binary_sensor::BinarySensor *s) { this->obstacle_ = s; }
  void set_online_sensor(binary_sensor::BinarySensor *s) { this->online_ = s; }
  void set_status_sensor(sensor::Sensor *s) { this->status_ = s; }

  void publish_initial();
  void handle_frame(bool valid, uint8_t status, uint8_t counter);
  void force_offline();
  void publish_quality();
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
  uint8_t min_signal_{25};  // minimum average counter step x 10 for "clear"
  uint8_t max_missed_{3};
  uint8_t missed_{0};
  int16_t last_status_{-1};
  uint32_t polls_{0};        // poll frames since the last quality report
  uint32_t valid_polls_{0};  // ... of which valid
  bool is_online_{false};
  bool is_obstacle_{true};
  bool published_{false};
  sensor::Sensor *signal_{nullptr};
  sensor::Sensor *quality_{nullptr};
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
  void set_rediscover_interval(uint32_t ms) { this->rediscover_interval_ = ms; }
  void set_power_cycle_after(uint8_t n) { this->power_cycle_after_ = n; }
  void set_bus_fault_sensor(binary_sensor::BinarySensor *s) { this->bus_fault_ = s; }
  void register_device(BlueBusDevice *d) {
    this->devices_.push_back(d);
    this->configured_mask_ |= (1u << d->get_address());
  }

  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

  /// Re-run the full recognition phase (all addresses 1..15, twice each).
  void start_discovery() { this->discovery_request_ = true; }
  /// Switch the bus off for 1 s and on again (reboots the photocells), then re-run recognition.
  void power_cycle();
  /// Bit mask (bit n = address n) of devices that answered recognition.
  uint16_t get_found_mask() const { return this->found_mask_; }
  /// True if any configured photocell reports an obstacle or is offline.
  bool any_obstacle() const;
  /// True while the self-test reports a stuck RX line or an overloaded bus.
  bool has_bus_fault() const { return this->bus_fault_state_; }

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
  void update_bus_fault_(uint8_t fault);
  void check_rediscovery_(uint32_t now);

  static constexpr uint8_t SUBS = 12;          // timer ticks per bit
  static constexpr uint8_t SUB_ZERO_HIGH = 4;  // "0": bus back up after 1/3
  static constexpr uint8_t SUB_ONE_HIGH = 8;   // "1": bus back up after 2/3
  static constexpr uint8_t SUB_SELFTEST = SUB_ZERO_HIGH - 1;  // late in every master low phase
  static constexpr uint8_t SUB_IDLE_TEST = 6;  // middle of the idle slot
  static constexpr uint8_t STOP_SLOT = 8;
  static constexpr uint8_t LAST_SLOT = 18;
  static constexpr uint8_t DISCOVERY_STEPS = 30;  // 15 addresses x 2
  static constexpr uint8_t RING_SIZE = 32;        // power of two
  static constexpr uint8_t MIN_PULSE = 3;         // shorter runs are fragments, ignored
  static constexpr uint8_t CAPTURE_START = 8 * 12 + 4;  // start measuring after the master stop bit
  static constexpr uint8_t REPLY_START = 9 * 12 - 3;    // reply slot of a pulse = (start - REPLY_START) / 12
  static constexpr uint8_t FAULT_FRAMES = 3;            // faulty frames in a row -> bus_fault ON
  static constexpr uint8_t CLEAN_FRAMES = 10;           // clean frames in a row -> bus_fault OFF

  enum BusMode : uint8_t { BUS_RUN = 0, BUS_OFF = 1, BUS_IDLE = 2 };

  InternalGPIOPin *tx_pin_{nullptr};
  InternalGPIOPin *rx_pin_{nullptr};
  uint32_t bit_third_us_{560};
  uint8_t reply_threshold_{7};  // pulse >= this many ticks = "1"
  bool trace_{false};
  uint32_t rediscover_interval_{10000};
  uint8_t power_cycle_after_{3};  // failed rediscoveries before a power cycle (0 = never)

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
  uint8_t width_[9]{};
  uint8_t pulses_{0};
  uint8_t stuck_samples_{0};
  bool overload_sample_{false};
  bool glitch_{false};
  uint16_t seen_{0};  // bit k = pulse found in slot 9+k (k = 0..8)
  uint16_t longs_{0};
  bool valid_{false};
  bool recog_frame_{false};   // current frame is a recognition query
  bool interleave_{false};    // targeted recognition: every other frame
  uint8_t poll_addr_{0};
  uint8_t disc_step_{0};
  uint16_t recog_mask_{0};    // addresses being re-recognised between polls
  uint8_t recog_step_{0};
  uint8_t recog_steps_{0};
  volatile uint8_t bus_mode_{BUS_RUN};
  volatile bool discovering_{true};
  volatile bool discovery_request_{false};
  volatile bool discovery_done_{false};
  volatile uint16_t rediscover_request_{0};
  volatile bool rediscover_busy_{false};
  volatile bool rediscover_done_{false};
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
  binary_sensor::BinarySensor *bus_fault_{nullptr};
  bool bus_fault_state_{false};
  uint8_t fault_run_{0};
  uint8_t clean_run_{0};
  uint8_t last_fault_{0};
  uint8_t failed_rediscoveries_{0};
  bool power_cycled_{false};  // at most one automatic power cycle per offline episode
  uint32_t last_frame_ms_{0};
  uint32_t last_discovery_ms_{0};
  uint32_t reported_overflows_{0};
  bool running_{false};
};

}  // namespace bluebus
}  // namespace esphome

#endif  // USE_ESP32 || USE_ESP8266
