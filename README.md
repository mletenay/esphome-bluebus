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
bluebus-d1mini-test.yaml         bench test node (Wemos D1 mini / ESP8266)
```

Copy `components/` next to your gate YAML and add the `external_components:`
and `bluebus:` blocks to it.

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
| 9–16   | device reply byte: one ~160 mA current pulse per bit, starting ~3 ticks into the slot. Short (~4–5 of 12 ticks) = 0, long (~8–9) = 1. Odd parity |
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

```
                       +12V
                        │
              4.7k      │
   ┌───────/\/\/\───────┤
   │                    │ S
   │               ┌────┴────┐  Q1 P-MOSFET (AO3401 / IRF9Z34N / FQP27P06…)
   ├───────── G ───┤         │
   │               └────┬────┘
   │                    │ D  = node "A"
   │ C                  │
  OK1 (PC817) out       ├─────────────┐
   │ E                  │             │ E
  GND12              [4.7 Ω]  shunt   Q2 PNP (PN2907A / BC327 / 2N2907)
                        │  B ─[1k]──┐ │
                        ├───────────┘ │ C
  node "B" = BUS+ ──────┤             └──[2.2k]──► OK2 LED anode
                        │                          OK2 LED cathode ─► GND12
                     [1k 0.5W] bus discharge
                        │
  BUS– ────────────── GND12

 ESP32 side:
   GPIO25 (tx_pin) ──[330Ω]──► OK1 LED anode,  OK1 cathode ─► GND
   3.3V ──[4.7k]──┬─► GPIO26 (rx_pin)
                  └── OK2 collector,  OK2 emitter ─► GND
```

* **TX path:** GPIO HIGH → OK1 conducts → Q1 gate pulled to 0 V → bus powered.
  GPIO LOW / ESP32 reset → bus unpowered. The ESP then sees no replies, so
  every cell goes *offline → obstacle* (fail-safe).
* **RX path:** a reply current of ~160 mA × 4.7 Ω ≈ 0.75 V turns on Q2 →
  OK2 LED → GPIO26 pulled LOW = "1".
  The idle current of all bus devices, plus 12 mA from the discharge resistor,
  must stay well below 0.55 V / 4.7 Ω ≈ 115 mA. With many devices, use a
  smaller shunt (3.3–3.9 Ω).
* **Discharge resistor:** a P-MOSFET only pulls the bus up. The 1 k pulls it
  down during the 0 V phases, together with the devices' own load. Check on a
  scope that the bus drops close to 0 V within ~50–100 µs. If it doesn't,
  lower the resistor or use a push-pull stage.
* **Opto speed:** a PC817 with a 4.7 k gate pull-up adds roughly 50–150 µs
  turn-off delay. That stretches the 0 V pulses a little. It's tolerable at
  560 µs thirds, but it's the first thing to scope if the cells don't answer.
  A faster opto (TLP2361, 6N137, H11L1), a 2.2 k pull-up or a smaller-gate
  MOSFET helps.
* **Protection:** add a 1 A polyfuse in BUS+ and a 15 V TVS (SMBJ15A) across
  the bus terminals. Field wiring to a gate post picks up surges.

TX and RX photocell of one pair get the **same jumper setting**. ECSBus (Mhouse)
and BlueBus (Nice) use the same scheme, but verify bus voltage on your old
Mhouse control board if unsure (powering the cells at 12 V is what the
Arduino analysis used).

## Commissioning

1. Flash with `logger: level: DEBUG`, nothing connected to the bus yet. Scope
   the bus: there should be a 19‑slot burst every ~32 ms.
2. Connect the photocell pair. The log should show
   `Recognition: device found at address N`.
3. Block / unblock the beam and watch `@N reply=.. key=.. status=..`. Set
   `clear_code` to the status shown while the beam is clear (3 on Mhouse PH100).
4. Use `obstacle` in the gate logic. It is ON when the beam is interrupted
   **or** the cell is offline (after `max_missed` unanswered polls). It
   recovers on its own. Nothing is latched.

## Tuning knobs

| option               | default | meaning |
|----------------------|---------|---------|
| `bit_third`          | 560us   | 1/3 of a bit; whole frame = 57 × this |
| `reply_threshold`    | 7       | reply pulse of ≥ N ticks (140 µs) = 1. The device sends ~4–5 ticks for 0 and ~8–9 for 1 |
| `check_parity`       | true    | reject replies whose key (hi⊕lo) lacks bit 3 |
| `clear_code` (per device) | 3  | key status meaning the RX is synced to its TX |
| `clear_frames` (per device) | 6 | consecutive advancing frames needed for beam clear |
| `trace`              | false   | log every frame: pulse count `n`, pulse lengths `w`, ok/BAD/none |
| `rediscover_interval`| 10s     | how often to re-run recognition while a configured cell is offline |
| `max_missed`         | 3       | per device, unanswered polls before offline |

`id(bb).start_discovery()` re-scans on demand. `id(bb).any_obstacle()` returns
true if any configured cell is blocked or offline. You can use it as a
condition before starting to close.
