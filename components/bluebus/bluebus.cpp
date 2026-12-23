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
  if (valid) {
    this->missed_ = 0;
    if (this->status_ != nullptr && status != this->last_status_)
      this->status_->publish_state(status);
    this->last_status_ = status;

    // Beam: the counter (high nibble) must keep advancing by 2..14 every frame.
    if (this->last_counter_ >= 0) {
      this->deltas_[this->delta_idx_] = (uint8_t) ((counter - this->last_counter_) & 0x0F);
      this->delta_idx_ = (this->delta_idx_ + 1) % this->clear_frames_;
      if (this->delta_count_ < this->clear_frames_)
        this->delta_count_++;
    }
    this->last_counter_ = counter;
    uint16_t sum = 0;
    bool stalled = false;
    for (uint8_t i = 0; i < this->delta_count_; i++) {
      const uint8_t d = this->deltas_[i];
      sum += d;
      if (d <= 1 || d == 15)
        stalled = true;
    }
    const bool window_full = this->delta_count_ == this->clear_frames_;
    // signal = average counter step x 10 (diagnostic; ~50-60 clear, ~10 blocked)
    const int16_t signal = this->delta_count_ ? (int16_t) (sum * 10 / this->delta_count_) : 0;
    if (window_full && this->signal_ != nullptr && signal != this->last_signal_)
      this->signal_->publish_state(signal);
    if (window_full)
      this->last_signal_ = signal;

    const bool synced = status == this->clear_code_;
    const bool beam = window_full && !stalled;
    this->set_state_(true, !(synced && beam));
    return;
  }
  // a gap breaks the counter history
  this->last_counter_ = -1;
  this->delta_count_ = 0;
  this->delta_idx_ = 0;
  if (this->missed_ < 255)
    this->missed_++;
  if (this->missed_ >= this->max_missed_)
    this->force_offline();
}

void BlueBusDevice::force_offline() {
  this->last_status_ = -1;
  this->set_state_(false, true);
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

void IRAM_ATTR BlueBusComponent::begin_frame_() {
  if (this->discovery_request_) {
    this->discovery_request_ = false;
    this->discovering_ = true;
    this->disc_step_ = 0;
    this->found_mask_ = 0;
  }

  uint8_t addr;
  uint8_t flag;
  if (!this->discovering_ && this->poll_mask_ == 0) {
    // Nothing to poll -> keep scanning.
    this->discovering_ = true;
    this->disc_step_ = 0;
    this->found_mask_ = 0;
  }
  if (this->discovering_) {
    addr = (this->disc_step_ >> 1) + 1;
    flag = 0;
  } else {
    const uint16_t mask = this->poll_mask_;
    do {
      this->poll_addr_ = this->poll_addr_ >= 15 ? 1 : this->poll_addr_ + 1;
    } while ((mask & (1u << this->poll_addr_)) == 0);
    addr = this->poll_addr_;
    flag = 1;
  }

  uint8_t q = (uint8_t) ((addr & 0x0F) << 2) | (uint8_t) (flag << 1);
  q |= parity8(q);  // even parity over the whole byte
  this->query_ = q;
}

void IRAM_ATTR BlueBusComponent::end_frame_() {
  if (this->discovering_) {
    if (this->valid_)
      this->found_mask_ |= (1u << ((this->query_ >> 2) & 0x0F));
    if (++this->disc_step_ >= DISCOVERY_STEPS) {
      this->discovering_ = false;
      this->poll_mask_ = this->found_mask_ | this->configured_mask_;
      this->discovery_done_ = true;
    }
  }

  const uint8_t head = this->ring_head_;
  const uint8_t next = (head + 1) & (RING_SIZE - 1);
  if (next == this->ring_tail_) {
    this->ring_overflows_++;
    return;
  }
  this->ring_[head].query = this->query_;
  this->ring_[head].reply = this->reply_;
  this->ring_[head].pulses = this->pulses_;
  this->ring_[head].valid = this->valid_;
  this->ring_[head].trace_count = this->trace_count_;
  for (uint8_t i = 0; i < 12; i++) {
    this->ring_[head].p_start[i] = this->p_start_[i];
    this->ring_[head].p_len[i] = this->p_len_[i];
  }
  this->ring_head_ = next;
}

void IRAM_ATTR BlueBusComponent::push_pulse_() {
  // record every run (glitches too) for the trace
  if (this->trace_count_ < 12) {
    this->p_start_[this->trace_count_] = this->run_start_;
    this->p_len_[this->trace_count_] = this->run_;
    this->trace_count_++;
  }
  if (this->run_ >= MIN_PULSE && this->run_start_ >= REPLY_START) {
    const uint8_t k = (uint8_t) ((this->run_start_ - REPLY_START) / SUBS);  // 0 = slot 9
    if (k <= 8) {
      if (this->seen_ & (1u << k))
        this->glitch_ = true;  // two pulses in one slot
      this->seen_ |= (1u << k);
      if (this->run_ >= this->reply_threshold_)
        this->longs_ |= (1u << k);
      if (this->pulses_ < 255)
        this->pulses_++;
    }
  }
  this->run_ = 0;
}

void IRAM_ATTR BlueBusComponent::tick_() {
  const uint8_t slot = this->slot_;
  const uint8_t sub = this->sub_;

  if (slot <= STOP_SLOT) {
    // ---- master bits: bus at 0 V from slot start, back up after 1/3 ("0") or 2/3 ("1") ----
    if (sub == 0) {
      if (slot == 0)
        this->begin_frame_();
      this->bit_ = slot < STOP_SLOT ? (this->query_ >> (7 - slot)) & 1 : 0;
      this->set_bus_(false);
    } else if (sub == (this->bit_ ? SUB_ONE_HIGH : SUB_ZERO_HIGH)) {
      this->set_bus_(true);
    }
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
      this->trace_count_ = 0;
    }
    if (!this->read_rx_()) {  // LOW = current flowing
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
      if (ok && this->check_parity_)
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
  for (auto &s : this->last_status_)
    s = -1;

  this->tx_pin_->setup();
  this->rx_pin_->setup();
  this->tx_gpio_ = this->tx_pin_->get_pin();
  this->rx_gpio_ = this->rx_pin_->get_pin();
  this->tx_inverted_ = this->tx_pin_->is_inverted();
  this->rx_inverted_ = this->rx_pin_->is_inverted();

  for (auto *d : this->devices_)
    d->publish_initial();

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
}

void BlueBusComponent::process_frame_(const BlueBusFrame &f) {
  const uint8_t addr = (f.query >> 2) & 0x0F;
  const bool poll = (f.query & 0x02) != 0;
  const bool valid = f.valid;
  const uint8_t status = ((f.reply >> 4) ^ f.reply) & 0x07;  // status = low 3 bits of key (hi ^ lo)

  if (this->trace_) {
    // every current run as start/len in ticks (140 us); bit slot k spans ticks 12k..12k+11,
    // master query = slots 0-8, reply expected from slot 9/10 on
    char buf[12 * 8 + 1];
    size_t pos = 0;
    for (uint8_t i = 0; i < f.trace_count && i < 12; i++)
      pos += snprintf(buf + pos, sizeof(buf) - pos, " %u/%u", f.p_start[i], f.p_len[i]);
    buf[pos] = 0;
    ESP_LOGD(TAG, "%s @%u q=%02X r=%02X key=%X n=%u %s |%s", poll ? "poll " : "recog", addr, f.query, f.reply,
             ((f.reply >> 4) ^ f.reply) & 0xF, f.pulses, f.valid ? "ok " : (f.pulses == 0 ? "none" : "BAD"), buf);
  }

  if (!poll) {
    if (valid)
      ESP_LOGV(TAG, "Recognition: @%u answered 0x%02X", addr, f.reply);
    return;
  }

  // Log status changes for every address (also unconfigured ones) so you can
  // find out which bit means "interrupted" by blocking the beam.
  const int16_t st = valid ? status : -1;
  if (st != this->last_status_[addr]) {
    if (valid) {
      ESP_LOGD(TAG, "@%u reply=0x%02X key=%X status=%u", addr, f.reply, ((f.reply >> 4) ^ f.reply) & 0xF, status);
    } else {
      ESP_LOGD(TAG, "@%u %s (%u pulses)", addr, f.pulses == 0 ? "no reply" : "garbled reply", f.pulses);
    }
    this->last_status_[addr] = st;
  }

  for (auto *d : this->devices_) {
    if (d->get_address() == addr)
      d->handle_frame(valid, status, f.reply >> 4);
  }
}

void BlueBusComponent::loop() {
  if (!this->running_)
    return;
  const uint32_t now = millis();

  bool got_frame = false;
  while (this->ring_tail_ != this->ring_head_) {
    const uint8_t tail = this->ring_tail_;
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

  // Watchdog: frames stopped arriving (ISR starved / timer dead) -> fail safe.
  if (now - this->last_frame_ms_ > 250) {
    for (auto *d : this->devices_)
      d->force_offline();
  }

  // A photocell that lost power needs recognition again; retry periodically.
  if (!this->discovering_ && !this->discovery_request_ && now - this->last_discovery_ms_ > this->rediscover_interval_) {
    for (auto *d : this->devices_) {
      if (!d->is_online()) {
        ESP_LOGD(TAG, "Photocell @%u offline -> re-running recognition", d->get_address());
        this->start_discovery();
        this->last_discovery_ms_ = now;
        break;
      }
    }
  }

  static uint32_t reported_overflows = 0;
  if (this->ring_overflows_ != reported_overflows) {
    reported_overflows = this->ring_overflows_;
    ESP_LOGW(TAG, "Frame buffer overflow (%u) - loop() too slow", (unsigned) reported_overflows);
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
  for (auto *d : this->devices_)
    ESP_LOGCONFIG(TAG, "  Photocell address %u", d->get_address());
  if (this->is_failed())
    ESP_LOGE(TAG, "  Hardware timer setup FAILED");
}

}  // namespace bluebus
}  // namespace esphome

#endif  // USE_ESP32 || USE_ESP8266
