# BlueBus / ECSBus photocells on ESP32 (ESPHome)

ESP32 acts as the BlueBus master: it powers the 2‑wire bus, sends a query to
each photocell every ~32 ms and reads the answer from the current the device
draws. Protocol per serge-45's hackster.io analysis; this is an independent
ESP32 re-implementation driven by a hardware timer (gptimer ISR).

## Files

```
components/bluebus/__init__.py   ESPHome config schema / codegen
components/bluebus/bluebus.h     component + device classes
components/bluebus/bluebus.cpp   ISR bus driver, decoding, sensors
bluebus-photocells.yaml          example node (ESP32)
```

Add the component straight from GitHub:

```yaml
external_components:
  - source: github://mletenay/esphome-bluebus
    components: [bluebus]
```

or copy `components/` next to your YAML and use `source: {type: local, path: components}`.

* **ESP32:** uses a `gptimer` hardware timer. It needs the esp-idf framework,
  which is ESPHome's default. The component turns on the gptimer "ISR
  cache-safe" option itself.
* **ESP8266:** uses hardware `timer1` and direct GPIO register access.
  * GPIO16 (D0) is rejected. For a D1 mini use D5 for TX and D6 for RX.
    Avoid D3, D4 and D8, which are boot pins.
  * `timer1` is the same timer the Arduino core uses for `analogWrite`,
    `esp8266_pwm`, servo and tone. Don't use those on the same node.
  * Flash writes (OTA, saving preferences) pause interrupts briefly. The bus
    may glitch then, and the photocells read *offline → obstacle* for a moment.
    That's fine on a bench. For the real gate, use the ESP32.

## Protocol summary

| slots  | content                                                          |
|--------|------------------------------------------------------------------|
| 0–7    | master byte `aa b ccc f p` MSB first (bccc = address, f = 1 poll / 0 recognition, p = even parity) |
| 8      | stop bit "0"                                                     |
| 9–16   | device reply byte: one ~160 mA current pulse per bit, starting ~3 ticks into the slot. Short (~4–5 of 12 ticks) = 0, long (~8–9) = 1 |
| 17     | device stop bit (short pulse) |
| 18     | idle                                                             |

Bit = 1.68 ms (3 × 560 µs). Master "1" = bus at 0 V for 2/3 of the bit. Master
"0" = 0 V for 1/3 of the bit.
Each pulse is measured edge to edge and assigned to a slot by its start, so device clock drift doesn't matter. A reply is valid when slots 9–16 each have one pulse, key bit 3 is set, and the stop pulse (if seen) is short. These rules were measured on Mhouse ECSBus photocells and differ from the Arduino BlueBus analysis, which put the reply one slot later. Reply byte: the high nibble is a rolling value. The low nibble = high nibble XOR a key. Key bit 3 is always set, and key bits 0–2 are the status: **0** = RX sees no TX, **3** = RX synced to its TX (beam clear or blocked). The beam itself shows in the high nibble, which works as a counter. With the beam clear it advances 3–9 every frame. When blocked, it keeps stalling or creeping (steps of 0, +1, −1). `obstacle` is OFF only when status = `clear_code` **and** the last `clear_frames` steps were all 2 or more. A stall turns it ON immediately. An offline photocell is also an obstacle.
At start‑up (and whenever a configured cell is offline, every
`rediscover_interval`) it runs recognition: addresses 1–15, twice each, ~1 s.
After that it polls the found and configured addresses round‑robin.

## Hardware (two optocouplers, bus side isolated from the ESP32)

Bus side is a separate **12 V** supply (GND12). ESP32 side is 3.3 V (GND).
Tested on Mhouse PH100 (ECSBus) photocells.

```
 +12V ──┬──────────────┬───────────────┬────────────┐
        │              │ E             │            │
        │ C          Q2 BC557B ◄─B─┬─[2.2k]─────────┤   R_be: base–emitter
       OK1 (PC817)     │ C         │                │
        │ E            │           └─[1k]──┐        │
        ├── Q1 gate  [2.2k]                │     [4.7Ω]
        │              │                   │        │   shunt 9.4 Ω
      [4.7k]        OK2 LED anode          │     [4.7Ω]  (2 × 4.7 Ω)
        │           OK2 LED cathode ─► GND12        │
      GND12                                ├────────┴──── BUS+ ──► photocells
                                           │
                                     [2.2k]‖[2.2k]  bus discharge (1.1k)
                                           │
 BUS– ◄── photocells ──────────────────────┴──── Q1 drain
                                                 Q1 FQP30N06L (N-MOSFET)
                                                 Q1 source ─► GND12

 ESP32 side:
   GPIO25 (tx_pin) ──[330Ω]──► OK1 LED anode,  OK1 cathode ─► GND
   3.3V ──[4.7k]──┬─► GPIO26 (rx_pin)
                  └── OK2 collector,  OK2 emitter ─► GND
```

* **TX path:** GPIO HIGH → OK1 conducts → Q1 gate ≈ 11 V (OK1 as emitter
  follower, 4.7k pull-down) → Q1 connects BUS– to GND12 → bus powered.
  GPIO LOW / ESP32 reset → bus unpowered. The ESP then sees no replies, so
  every cell goes *offline → obstacle* (fail-safe).
  Polarity matters: OK1 **collector to +12 V, emitter to the gate**. Reversed,
  the gate only reaches ~1 V and the bus never powers up.
* **RX path:** the shunt voltage, divided by 1k / 2.2k, drives Q2. It turns
  on at ≈ 93 mA. Idle current (TX + RX pair plus discharge) is ~66 mA, so
  Q2 sits at V_BE ≈ 0.39 V. A reply pulse (~140–170 mA) turns it on hard →
  OK2 LED → GPIO26 pulled LOW = "1". With more devices on the bus, recheck
  that idle V_BE stays below ~0.45 V.
* **Discharge resistor:** pulls the bus down during the 0 V phases. It must
  be about 1k (2 × 2.2k in parallel keeps 0.25 W resistors cool). A 10k
  here makes the bus fall too slowly and replies go missing.
* **Protection:** for field wiring to a gate post add a 0.5 A polyfuse in
  BUS+ and a 15 V TVS across the bus terminals (P6KE15A / SMBJ15A, band to
  BUS+).

TX and RX photocell of one pair get the **same jumper setting**. ECSBus (Mhouse)
and BlueBus (Nice) use the same scheme, but verify bus voltage on your old
Mhouse control board if unsure (powering the cells at 12 V is what the
Arduino analysis used).

## Commissioning

1. Flash with `logger: level: DEBUG`, nothing connected to the bus yet. Scope
   the bus: there should be a 19‑slot burst every ~32 ms.
2. Connect the photocell pair. The log should show
   `Recognition: device found at address N`.
3. Check `Photocell @N status S` in the log: with TX and RX both connected it
   should be 3 (Mhouse PH100). Set `clear_code` if yours differs. Block and
   unblock the beam and watch `INTERRUPTED` / `clear`.
4. Use `obstacle` in the gate logic. It is ON when the beam is interrupted
   **or** the cell is offline (after `max_missed` unanswered polls). It
   recovers on its own. Nothing is latched.

## Tuning knobs

| option               | default | meaning |
|----------------------|---------|---------|
| `bit_third`          | 560us   | 1/3 of a bit; whole frame = 57 × this |
| `reply_threshold`    | 7       | reply pulse of ≥ N ticks (140 µs) = 1. The device sends ~4–5 ticks for 0 and ~8–9 for 1 |
| `clear_code` (per device) | 3  | key status meaning the RX is synced to its TX |
| `clear_frames` (per device) | 6 | consecutive advancing frames needed for beam clear |
| `trace`              | false   | log every frame: key, pulse count `n`, ok/BAD/none and the reply pulse lengths in ticks (`.` = none) |
| `rediscover_interval`| 10s     | how often to re-run recognition while a configured cell is offline |
| `max_missed`         | 3       | per device, unanswered polls before offline |

`id(bb).start_discovery()` re-scans on demand. `id(bb).any_obstacle()` returns
true if any configured cell is blocked or offline. You can use it as a
condition before starting to close.
