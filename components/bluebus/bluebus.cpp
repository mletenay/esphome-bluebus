#if defined(USE_ESP32) || defined(USE_ESP8266)

#include "bluebus.h"
#include "esphome/core/log.h"

#ifdef USE_ESP32
#include "hal/gpio_hal.h"
#endif
#ifdef USE_ESP8266
#include <Arduino.h>  // timer1_*, GPOS/GPOC/GPI registers
#endif

namespace esphome {
namespace bluebus {

static const char *const TAG = "bluebus";

static inline __attribute__((always_inline)) uint8_t parity8(uint8_t x) {
  x ^= x >> 4;
  x ^= x >> 2;
  x ^= x >> 1;
  return x & 1;
}


// ---------------------------------------------------------------------------
// BlueBusDevice
// ---------------------------------------------------------------------------

void BlueBusDevice::publish_initial() {
  // Fail-safe start: offline + obstacle until the first valid answer.
  this->set_state_(false, true);
}

void BlueBusDevice::set_state_(bool online, bool obstacle) {
  if (this->published_ && online == this->is_online_ && obstacle == this->is_obstacle_)
    return;
  if (this->published_ && online != this->is_online_) {
    if (online) {
      ESP_LOGI(TAG, "Photocell @%u online", this->address_);
    } else {
      ESP_LOGW(TAG, "Photocell @%u OFFLINE (no reply)", this->address_);
    }
  }
  if (this->published_ && online && obstacle != this->is_obstacle_)
    ESP_LOGI(TAG, "Photocell @%u %s", this->address_, obstacle ? "INTERRUPTED" : "clear");
  this->is_online_ = online;
  this->is_obstacle_ = obstacle;
  this->published_ = true;
  if (this->online_ != nullptr)
    this->online_->publish_state(online);
  if (this->obstacle_ != nullptr)
    this->obstacle_->publish_state(obstacle);
}

void BlueBusDevice::handle_frame(bool valid, uint8_t status, uint8_t counter) {
  this->polls_++;
  if (valid) {
    this->valid_polls_++;
    this->missed_ = 0;
    if (status != this->last_status_) {
      ESP_LOGD(TAG, "Photocell @%u status %u", this->address_, status);
      if (this->status_ != nullptr)
        this->status_->publish_state(status);
    }
    this->last_status_ = status;

    // Beam: the counter (high nibble) must keep running forwards. Clear: average
    // step >= min_signal/10 and at most one stall (step 0 or backwards) in the window.
    // PH1: +3..+9 clear, stalls when blocked. PH100: +1..+5 clear (the +1 steps
    // are normal), runs backwards when blocked (and status drops to 0 as well).
    if (this->last_counter_ >= 0) {
      this->deltas_[this->delta_idx_] = (uint8_t) ((counter - this->last_counter_) & 0x0F);
      this->delta_idx_ = (this->delta_idx_ + 1) % this->clear_frames_;
      if (this->delta_count_ < this->clear_frames_)
        this->delta_count_++;
    }
    this->last_counter_ = counter;
    uint16_t sum = 0;
    uint8_t stalls = 0;
    for (uint8_t i = 0; i < this->delta_count_; i++) {
      const uint8_t d = this->deltas_[i];
      sum += d;
      if (d == 0 || d >= 10)  // standing still or running backwards (-1..-6)
        stalls++;
    }
    const bool window_full = this->delta_count_ == this->clear_frames_;
    // signal = average counter step x 10 (PH1 ~50-60 clear, PH100 ~35 clear)
    const int16_t signal = this->delta_count_ ? (int16_t) (sum * 10 / this->delta_count_) : 0;
    if (window_full && this->signal_ != nullptr && signal != this->last_signal_)
      this->signal_->publish_state(signal);
    if (window_full)
      this->last_signal_ = signal;

    const bool synced = status == this->clear_code_;
    const bool beam = window_full && stalls <= 1 && signal >= this->min_signal_;
    this->set_state_(true, !(synced && beam));
    return;
  }
  // A missed frame only breaks the counter chain (no step across the gap); the
  // window keeps its last steps, so one garbled frame doesn't flip the state.
  // max_missed in a row -> offline -> obstacle.
  this->last_counter_ = -1;
  if (this->missed_ < 255)
    this->missed_++;
  if (this->missed_ >= this->max_missed_)
    this->force_offline();
}

void BlueBusDevice::force_offline() {
  this->last_status_ = -1;
  this->last_counter_ = -1;
  this->delta_count_ = 0;
  this->delta_idx_ = 0;
  this->set_state_(false, true);
}

void BlueBusDevice::publish_quality() {
  if (this->quality_ != nullptr)
    this->quality_->publish_state(this->polls_ ? 100.0f * this->valid_polls_ / this->polls_ : 0.0f);
  this->polls_ = 0;
  this->valid_polls_ = 0;
}

// ---------------------------------------------------------------------------
// BlueBusComponent - timer ISR
// ---------------------------------------------------------------------------

#ifdef USE_ESP32
bool IRAM_ATTR BlueBusComponent::timer_isr_(gptimer_handle_t, const gptimer_alarm_event_data_t *, void *arg) {
  static_cast<BlueBusComponent *>(arg)->tick_();
  return false;
}

// Same register-level access ESPHome's own ISR pin code uses (inline, IRAM-safe).
static const gpio_hal_context_t BLUEBUS_GPIO_HAL = {.dev = GPIO_HAL_GET_HW(GPIO_PORT_0)};

void IRAM_ATTR BlueBusComponent::set_bus_(bool powered) {
  gpio_hal_set_level(&BLUEBUS_GPIO_HAL, (gpio_num_t) this->tx_gpio_, (powered ^ this->tx_inverted_) ? 1 : 0);
}

bool IRAM_ATTR BlueBusComponent::read_rx_() {
  return (gpio_hal_get_level(&BLUEBUS_GPIO_HAL, (gpio_num_t) this->rx_gpio_) != 0) ^ this->rx_inverted_;
}
#endif

#ifdef USE_ESP8266
BlueBusComponent *BlueBusComponent::instance_ = nullptr;

void IRAM_ATTR BlueBusComponent::timer_isr_8266_() { BlueBusComponent::instance_->tick_(); }

// GPIO0..15 only (GPIO16 lives in the RTC block; rejected in config validation).
void IRAM_ATTR BlueBusComponent::set_bus_(bool powered) {
  if (powered ^ this->tx_inverted_) {
    GPOS = (1u << this->tx_gpio_);
  } else {
    GPOC = (1u << this->tx_gpio_);
  }
}

bool IRAM_ATTR BlueBusComponent::read_rx_() { return ((GPI >> this->rx_gpio_) & 1u) ^ this->rx_inverted_; }
#endif

static inline __attribute__((always_inline)) uint8_t nth_set_bit(uint16_t mask, uint8_t n) {
  for (uint8_t a = 1; a <= 15; a++) {
    if (mask & (1u << a)) {
      if (n == 0)
        return a;
      n--;
    }
  }
  return 0;
}

static inline __attribute__((always_inline)) uint8_t count_bits(uint16_t mask) {
  uint8_t n = 0;
  for (; mask; mask &= mask - 1)
    n++;
  return n;
}

void IRAM_ATTR BlueBusComponent::begin_frame_() {
  if (this->discovery_request_) {
    this->discovery_request_ = false;
    this->discovering_ = true;
    this->disc_step_ = 0;
    this->found_mask_ = 0;
    this->recog_mask_ = 0;
    this->rediscover_busy_ = false;
  }
  if (!this->discovering_ && this->poll_mask_ == 0) {
    // Nothing to poll -> keep scanning.
    this->discovering_ = true;
    this->disc_step_ = 0;
    this->found_mask_ = 0;
  }
  if (!this->discovering_ && this->recog_mask_ == 0 && this->rediscover_request_ != 0) {
    // targeted recognition of the given addresses, twice each, between normal polls
    this->recog_mask_ = this->rediscover_request_;
    this->rediscover_request_ = 0;
    this->recog_step_ = 0;
    this->recog_steps_ = (uint8_t) (2 * count_bits(this->recog_mask_));
  }

  uint8_t addr;
  if (this->discovering_) {
    addr = (this->disc_step_ >> 1) + 1;
    this->recog_frame_ = true;
  } else if (this->recog_mask_ != 0 && (this->interleave_ = !this->interleave_)) {
    addr = nth_set_bit(this->recog_mask_, this->recog_step_ >> 1);
    this->recog_frame_ = true;
  } else {
    const uint16_t mask = this->poll_mask_;
    do {
      this->poll_addr_ = this->poll_addr_ >= 15 ? 1 : this->poll_addr_ + 1;
    } while ((mask & (1u << this->poll_addr_)) == 0);
    addr = this->poll_addr_;
    this->recog_frame_ = false;
  }

  uint8_t q = (uint8_t) ((addr & 0x0F) << 2) | (this->recog_frame_ ? 0 : 0x02);
  q |= parity8(q);  // even parity over the whole byte
  this->query_ = q;
  this->stuck_samples_ = 0;
  this->overload_sample_ = false;
}

void IRAM_ATTR BlueBusComponent::end_frame_() {
  if (this->recog_frame_) {
    if (this->valid_)
      this->found_mask_ |= (1u << ((this->query_ >> 2) & 0x0F));
    if (this->discovering_) {
      if (++this->disc_step_ >= DISCOVERY_STEPS) {
        this->discovering_ = false;
        this->poll_mask_ = this->found_mask_ | this->configured_mask_;
        this->discovery_done_ = true;
      }
    } else if (++this->recog_step_ >= this->recog_steps_) {
      this->recog_mask_ = 0;
      this->rediscover_busy_ = false;
      this->rediscover_done_ = true;
    }
  }

  const uint8_t head = this->ring_head_;
  const uint8_t next = (head + 1) & (RING_SIZE - 1);
  if (next == this->ring_tail_) {
    this->ring_overflows_++;
    return;
  }
  BlueBusFrame &f = this->ring_[head];
  f.query = this->query_;
  f.reply = this->reply_;
  f.pulses = this->pulses_;
  f.valid = this->valid_;
  f.fault = (this->stuck_samples_ >= 5 ? FAULT_RX_STUCK : 0) | (this->overload_sample_ ? FAULT_OVERLOAD : 0);
  for (uint8_t i = 0; i < 9; i++)
    f.width[i] = this->width_[i];
  __atomic_thread_fence(__ATOMIC_RELEASE);  // frame data visible before the new head
  this->ring_head_ = next;
}

void IRAM_ATTR BlueBusComponent::push_pulse_() {
  if (this->run_ >= MIN_PULSE && this->run_start_ >= REPLY_START) {
    const uint8_t k = (uint8_t) ((this->run_start_ - REPLY_START) / SUBS);  // 0 = slot 9
    if (k <= 8) {
      if (this->seen_ & (1u << k))
        this->glitch_ = true;  // two pulses in one slot
      this->seen_ |= (1u << k);
      this->width_[k] = this->run_;
      if (this->run_ >= this->reply_threshold_)
        this->longs_ |= (1u << k);
      if (this->pulses_ < 255)
        this->pulses_++;
    }
  }
  this->run_ = 0;
}

void IRAM_ATTR BlueBusComponent::tick_() {
  if (this->slot_ == 0 && this->sub_ == 0 && this->bus_mode_ != BUS_RUN) {
    // power cycle in progress: hold the bus off / on without frames (only entered between frames)
    this->set_bus_(this->bus_mode_ == BUS_IDLE);
    return;
  }

  const uint8_t slot = this->slot_;
  const uint8_t sub = this->sub_;

  if (slot <= STOP_SLOT) {
    // ---- master bits: bus at 0 V from slot start, back up after 1/3 ("0") or 2/3 ("1") ----
    if (sub == 0) {
      if (slot == 0)
        this->begin_frame_();
      this->bit_ = slot < STOP_SLOT ? (this->query_ >> (7 - slot)) & 1 : 0;
      this->set_bus_(false);
    } else if (sub == SUB_SELFTEST) {
      if (!this->read_rx_())  // current shown while the bus is at 0 V
        this->stuck_samples_++;
    }
    if (sub == (this->bit_ ? SUB_ONE_HIGH : SUB_ZERO_HIGH))
      this->set_bus_(true);
  }
  if (slot >= STOP_SLOT && (slot > STOP_SLOT || sub >= SUB_ZERO_HIGH)) {
    // ---- reply: measure every current pulse edge to edge ----
    const uint8_t abs_tick = (uint8_t) (slot * SUBS + sub);
    if (abs_tick == CAPTURE_START) {
      this->reply_ = 0;
      this->seen_ = 0;
      this->longs_ = 0;
      this->pulses_ = 0;
      this->run_ = 0;
      this->glitch_ = false;
      for (auto &w : this->width_)
        w = 0;
    }
    const bool current = !this->read_rx_();  // LOW = current flowing
    if (slot == LAST_SLOT && sub == SUB_IDLE_TEST && current)
      this->overload_sample_ = true;
    if (current) {
      if (this->run_ == 0)
        this->run_start_ = abs_tick;
      if (this->run_ < 255)
        this->run_++;
    } else if (this->run_ != 0) {
      this->push_pulse_();
    }
    if (slot == LAST_SLOT && sub == SUBS - 1) {
      if (this->run_ != 0)
        this->push_pulse_();
      uint8_t data = 0;
      for (uint8_t k = 0; k < 8; k++)
        data = (uint8_t) ((data << 1) | ((this->longs_ >> k) & 1u));
      this->reply_ = data;
      bool ok = (this->seen_ & 0xFF) == 0xFF && !this->glitch_;
      if ((this->seen_ & 0x100) && (this->longs_ & 0x100))
        ok = false;  // stop bit must be short
      if (ok)
        ok = (((data >> 4) ^ data) & 0x08) != 0;  // key = hi ^ lo always has bit 3 set
      this->valid_ = ok;
      this->end_frame_();
    }
  }

  if (++this->sub_ >= SUBS) {
    this->sub_ = 0;
    if (++this->slot_ > LAST_SLOT)
      this->slot_ = 0;
  }
}

// ---------------------------------------------------------------------------
// BlueBusComponent - main loop side
// ---------------------------------------------------------------------------

#ifdef USE_ESP32
bool BlueBusComponent::start_timer_() {
  gptimer_config_t cfg = {};
  cfg.clk_src = GPTIMER_CLK_SRC_DEFAULT;
  cfg.direction = GPTIMER_COUNT_UP;
  cfg.resolution_hz = 1000000;  // 1 us
  if (gptimer_new_timer(&cfg, &this->timer_) != ESP_OK) {
    ESP_LOGE(TAG, "gptimer_new_timer failed");
    return false;
  }
  gptimer_event_callbacks_t cbs = {};
  cbs.on_alarm = BlueBusComponent::timer_isr_;
  gptimer_alarm_config_t alarm = {};
  alarm.alarm_count = this->bit_third_us_ / 4;  // 12 ticks per bit
  alarm.reload_count = 0;
  alarm.flags.auto_reload_on_alarm = true;
  if (gptimer_register_event_callbacks(this->timer_, &cbs, this) != ESP_OK ||
      gptimer_set_alarm_action(this->timer_, &alarm) != ESP_OK || gptimer_enable(this->timer_) != ESP_OK) {
    ESP_LOGE(TAG, "gptimer setup failed");
    return false;
  }
  return true;
}

void BlueBusComponent::run_timer_() { gptimer_start(this->timer_); }
#endif

#ifdef USE_ESP8266
bool BlueBusComponent::start_timer_() {
  if (BlueBusComponent::instance_ != nullptr) {
    ESP_LOGE(TAG, "Only one bluebus instance is supported on ESP8266");
    return false;
  }
  if (this->tx_gpio_ > 15 || this->rx_gpio_ > 15) {
    ESP_LOGE(TAG, "GPIO16 cannot be used on ESP8266");
    return false;
  }
  BlueBusComponent::instance_ = this;
  return true;
}

void BlueBusComponent::run_timer_() {
  // timer1: 80 MHz / 16 = 5 MHz -> 5 ticks per us, auto-reload, 12 interrupts per bit.
  timer1_isr_init();
  timer1_attachInterrupt(BlueBusComponent::timer_isr_8266_);
  timer1_enable(TIM_DIV16, TIM_EDGE, TIM_LOOP);
  timer1_write(this->bit_third_us_ * 5 / 4);
}
#endif

void BlueBusComponent::setup() {
  this->tx_pin_->setup();
  this->rx_pin_->setup();
  this->tx_gpio_ = this->tx_pin_->get_pin();
  this->rx_gpio_ = this->rx_pin_->get_pin();
  this->tx_inverted_ = this->tx_pin_->is_inverted();
  this->rx_inverted_ = this->rx_pin_->is_inverted();

  for (auto *d : this->devices_)
    d->publish_initial();
  if (this->bus_fault_ != nullptr)
    this->bus_fault_->publish_state(false);

  // Power the bus and let the photocells boot before talking to them.
  this->tx_pin_->digital_write(true);

  if (!this->start_timer_()) {
    this->mark_failed();
    return;
  }

  this->set_timeout(1000, [this]() {
    this->slot_ = 0;
    this->sub_ = 0;
    this->discovering_ = true;
    this->disc_step_ = 0;
    this->last_frame_ms_ = millis();
    this->last_discovery_ms_ = millis();
    this->running_ = true;
    this->run_timer_();
    ESP_LOGI(TAG, "Bus powered, starting recognition");
  });

  this->set_interval("quality", 60000, [this]() {
    for (auto *d : this->devices_)
      d->publish_quality();
  });
}

void BlueBusComponent::power_cycle() {
  if (!this->running_ || this->bus_mode_ != BUS_RUN)
    return;
  ESP_LOGW(TAG, "Power-cycling the bus");
  this->bus_mode_ = BUS_OFF;  // the ISR switches the bus off at the next frame boundary
  this->set_timeout("bus_on", 1000, [this]() { this->bus_mode_ = BUS_IDLE; });
  this->set_timeout("bus_run", 2000, [this]() {
    this->rediscover_request_ = 0;
    this->start_discovery();
    this->last_frame_ms_ = millis();
    this->last_discovery_ms_ = millis();
    this->bus_mode_ = BUS_RUN;
  });
}

void BlueBusComponent::process_frame_(const BlueBusFrame &f) {
  const uint8_t addr = (f.query >> 2) & 0x0F;
  const bool poll = (f.query & 0x02) != 0;
  const uint8_t key = ((f.reply >> 4) ^ f.reply) & 0x0F;
  const uint8_t status = key & 0x07;

  if (this->trace_) {
    // reply pulse length in ticks (140 us) per slot 9..17; "." = no pulse
    char buf[9 * 4 + 1];  // " 255" max per slot
    size_t pos = 0;
    for (uint8_t i = 0; i < 9; i++) {
      if (f.width[i] == 0) {
        pos += snprintf(buf + pos, sizeof(buf) - pos, " .");
      } else {
        pos += snprintf(buf + pos, sizeof(buf) - pos, " %u", f.width[i]);
      }
    }
    ESP_LOGD(TAG, "%s @%u q=%02X r=%02X key=%X n=%u %s%s%s |%s", poll ? "poll " : "recog", addr, f.query, f.reply, key,
             f.pulses, f.valid ? "ok  " : (f.pulses == 0 ? "none" : "BAD "),
             (f.fault & FAULT_RX_STUCK) ? " RX-STUCK" : "", (f.fault & FAULT_OVERLOAD) ? " OVERLOAD" : "", buf);
  }

  this->update_bus_fault_(f.fault);

  if (!poll)
    return;
  for (auto *d : this->devices_) {
    if (d->get_address() == addr)
      d->handle_frame(f.valid, status, f.reply >> 4);
  }
}

void BlueBusComponent::update_bus_fault_(uint8_t fault) {
  if (fault) {
    this->clean_run_ = 0;
    if (this->fault_run_ < 255)
      this->fault_run_++;
    this->last_fault_ = fault;
  } else {
    this->fault_run_ = 0;
    if (this->clean_run_ < 255)
      this->clean_run_++;
  }
  bool state = this->bus_fault_state_;
  if (!state && this->fault_run_ >= FAULT_FRAMES) {
    state = true;
    if (this->last_fault_ & FAULT_RX_STUCK) {
      ESP_LOGE(TAG, "Bus fault: RX shows current while the bus is off (OK2 stuck on or RX wiring)");
    } else {
      ESP_LOGE(TAG, "Bus fault: RX shows current in the idle slot (bus overloaded or shorted)");
    }
  } else if (state && this->clean_run_ >= CLEAN_FRAMES) {
    state = false;
    ESP_LOGI(TAG, "Bus fault cleared");
  }
  if (state != this->bus_fault_state_) {
    this->bus_fault_state_ = state;
    if (this->bus_fault_ != nullptr)
      this->bus_fault_->publish_state(state);
  }
}

void BlueBusComponent::check_rediscovery_(uint32_t now) {
  if (this->bus_mode_ != BUS_RUN || this->discovering_ || this->discovery_request_ || this->rediscover_busy_ ||
      now - this->last_discovery_ms_ <= this->rediscover_interval_)
    return;
  uint16_t offline = 0;
  for (auto *d : this->devices_) {
    if (!d->is_online())
      offline |= (1u << d->get_address());
  }
  if (offline == 0) {
    this->failed_rediscoveries_ = 0;
    this->power_cycled_ = false;
    return;
  }
  this->last_discovery_ms_ = now;
  if (this->power_cycle_after_ != 0 && !this->power_cycled_ &&
      ++this->failed_rediscoveries_ > this->power_cycle_after_) {
    this->power_cycled_ = true;
    this->failed_rediscoveries_ = 0;
    this->power_cycle();
    return;
  }
  // A photocell that lost power needs recognition again; ask only for the missing
  // addresses, interleaved with normal polling of the others.
  ESP_LOGD(TAG, "Re-recognising offline photocells (mask 0x%04X)", offline);
  this->rediscover_busy_ = true;
  this->rediscover_request_ = offline;
}

void BlueBusComponent::loop() {
  if (!this->running_)
    return;
  const uint32_t now = millis();

  bool got_frame = false;
  while (this->ring_tail_ != this->ring_head_) {
    const uint8_t tail = this->ring_tail_;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    BlueBusFrame f = this->ring_[tail];
    this->ring_tail_ = (tail + 1) & (RING_SIZE - 1);
    this->process_frame_(f);
    got_frame = true;
  }
  if (got_frame)
    this->last_frame_ms_ = now;

  if (this->discovery_done_) {
    this->discovery_done_ = false;
    this->last_discovery_ms_ = now;
    const uint16_t found = this->found_mask_;
    if (found == 0) {
      ESP_LOGW(TAG, "Recognition finished: no devices answered");
    } else {
      for (uint8_t a = 1; a <= 15; a++) {
        if (found & (1u << a))
          ESP_LOGI(TAG, "Recognition: device found at address %u%s", a,
                   (this->configured_mask_ & (1u << a)) ? "" : " (not configured)");
      }
    }
    for (auto *d : this->devices_) {
      if (!(found & (1u << d->get_address())))
        ESP_LOGW(TAG, "Configured photocell @%u did not answer recognition", d->get_address());
    }
  }
  if (this->rediscover_done_) {
    this->rediscover_done_ = false;
    this->last_discovery_ms_ = now;
  }

  // Watchdog: frames stopped arriving (power cycle, ISR starved, timer dead) -> fail safe.
  if (now - this->last_frame_ms_ > 250) {
    for (auto *d : this->devices_)
      d->force_offline();
  }

  this->check_rediscovery_(now);

  if (this->ring_overflows_ != this->reported_overflows_) {
    this->reported_overflows_ = this->ring_overflows_;
    ESP_LOGW(TAG, "Frame buffer overflow (%u) - loop() too slow", (unsigned) this->reported_overflows_);
  }
}

bool BlueBusComponent::any_obstacle() const {
  for (auto *d : this->devices_) {
    if (d->is_obstacle() || !d->is_online())
      return true;
  }
  return false;
}

void BlueBusComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "BlueBus master:");
  LOG_PIN("  TX (bus power) pin: ", this->tx_pin_);
  LOG_PIN("  RX (reply) pin: ", this->rx_pin_);
  ESP_LOGCONFIG(TAG, "  Bit: %u us (third %u us), frame ~%u ms, reply pulse >= %u ticks = 1%s",
                (unsigned) (this->bit_third_us_ * 3), (unsigned) this->bit_third_us_,
                (unsigned) (this->bit_third_us_ * 3 * 19 / 1000), this->reply_threshold_,
                this->trace_ ? ", TRACE on" : "");
  ESP_LOGCONFIG(TAG, "  Rediscover every %u ms, power cycle after %u failed attempts%s",
                (unsigned) this->rediscover_interval_, this->power_cycle_after_,
                this->power_cycle_after_ ? "" : " (disabled)");
  LOG_BINARY_SENSOR("  ", "Bus fault", this->bus_fault_);
  for (auto *d : this->devices_)
    ESP_LOGCONFIG(TAG, "  Photocell address %u", d->get_address());
  if (this->is_failed())
    ESP_LOGE(TAG, "  Hardware timer setup FAILED");
}

}  // namespace bluebus
}  // namespace esphome

#endif  // USE_ESP32 || USE_ESP8266
