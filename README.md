# nRF24_multipro — ESP32 port

Based on goebish's `nRF24_multipro` multi-protocol nRF24L01 transmitter
(https://github.com/goebish/nrf24_multipro), GPLv3. The zip you uploaded
already had AVR (original) and a partial ESP8266 build in it, but **no ESP32
support at all** — as uploaded it will not compile for ESP32 (it falls
straight into the AVR branch, which pokes AVR-only registers like
`PORTD`/`TCNT1` that don't exist on ESP32). This is a proper ESP32 branch
added alongside the existing ones, plus two real bugs fixed along the way.

Only 3 files were touched: `nRF24_multipro.ino`, `softSPI.ino`,
`iface_nrf24l01.h`. All 14 protocol files (Bayang, CG023, CX10, H7, H8_3D,
HiSky, KN, MJX, SymaX, V2x2, XN297_emu, YD717, FQ777-124) and the frsky
telemetry files are untouched — they were already hardware-agnostic (they
only call the generic `spi_*`/`NRF24L01_*`/`CE_*`/`CS_*` functions), so
nothing needed to change there.

## What "ESP32 support" means here

Same control model as the original AVR board: you feed a **PPM signal**
(1000–2000us servo-style, from a PPM encoder module / trainer port / a
standard PPM-output RC transmitter) into `PPM_pin`, and the board acts as
the RF back-end, exactly like the original. It is not a WiFi joystick — I
kept scope to a correct, faithful port rather than bolting on the
half-broken WiFi-web-control code that was in the ESP8266 branch (see "bugs
found" below for why I didn't carry that pattern over).

## Default ESP32 wiring (edit the `#elif defined(ESP32)` block in
`nRF24_multipro.ino` if your board differs)

| Signal    | ESP32 GPIO |
|-----------|-----------|
| PPM in    | 15        |
| MOSI      | 23        |
| SCK       | 18        |
| MISO      | 19        |
| CE        | 4         |
| CS        | 5         |
| LED       | 2         |

Power the nRF24L01 module from **3.3V** (it is not 5V tolerant); add a
100–470uF cap across its VCC/GND if you get flaky transmit (common issue,
same as on AVR boards).

## What changed for ESP32 specifically

- **Hardware SPI instead of bit-banged SPI.** The AVR build bit-bangs SPI
  by hand (`softSPI.ino`) because classic AVR chips are slow. ESP32 has a
  real SPI peripheral, so this uses it directly at 8MHz, configured once in
  `setup()` (frequency/mode/bit order) rather than per-transfer — this is
  where you actually get the "extra processing power / fast processor"
  benefit you asked for: SPI transfers to the nRF24L01 (register writes,
  32-byte payload writes) that took many microseconds of bit-banging now
  take a fraction of that, giving more headroom for protocol timing.
- **PPM decoding via `micros()`** instead of AVR's `Timer1`/`TCNT1`
  registers (which don't exist on ESP32). Uses a simple rising-edge-to-
  rising-edge period measurement, which is the standard, simpler way to
  decode PPM and gives an equivalent result to the AVR code's two-step
  timer trick.
- **True hardware RNG** (`esp_random()`) for the transmitter ID instead of
  reading noise off an analog pin — better randomness, and ESP32's analog
  pins/ADC behave differently from AVR's anyway.
- **EEPROM emulation** (`EEPROM.begin()`/`.commit()`), same pattern the
  ESP8266 branch already used, since ESP32's EEPROM library emulates EEPROM
  in flash the same way.
- **Interrupt-safe channel updates** via a proper ESP32 spinlock
  (`portENTER_CRITICAL`/`portMUX_TYPE`) instead of the AVR-style global
  `noInterrupts()/interrupts()`, which is not recommended on ESP32.
- Added a portable `_BV()` macro fallback (`iface_nrf24l01.h`) since several
  protocol files use it and it's not guaranteed to exist outside AVR.

## Bugs found and fixed (not ESP32-specific — these affected every build)

1. **Transmitter ID was never actually randomized.** In `set_txid()`, the
   "renew ID" path read the ID back from EEPROM and wrote the *same* bytes
   right back, instead of generating a new random ID first:
   ```cpp
   // before (bug): reads old ID, writes it right back — does nothing
   EEPROM.write(ee_TXID0+i, transmitterID[i]);
   // after (fixed): actually generates a new ID first
   transmitterID[i] = GET_RANDOM_BYTE();
   EEPROM.write(ee_TXID0+i, transmitterID[i]);
   ```
   This meant the "rudder left at boot" gesture to bind a fresh transmitter
   ID silently did nothing on every build (AVR included).

2. **The AVR-only `ISR_ppm()` (using `TCNT1`/`TCCR1`) was guarded with
   `#ifndef ESP8266`**, meaning it would also try to compile — and clash
   with the new ESP32 `ISR_ppm()` — on an ESP32 build. Fixed to
   `#if !defined(ESP8266) && !defined(ESP32)`. Same fix applied to the
   `setup()`/`loop()` guards.

3. Noted but not touched: the existing ESP8266 branch's `spi_write()`
   toggles CS on every single byte transfer, while every caller (register
   writes, TX/RX payload, etc.) *also* wraps its own `CS_off`/`CS_on`
   around a sequence of several `spi_write()` calls. Toggling CS between
   bytes drops the nRF24L01 out of the current SPI command, so any
   multi-byte operation on that ESP8266 build (multi-byte register writes,
   32-byte payload writes/reads) is effectively broken. The ESP32 branch
   here does it the correct way — `spi_write()` never touches CS itself;
   only `CS_off`/`CS_on` open and close the transaction, exactly matching
   how the original AVR code and every calling function already assume it
   works.

4. **Caught during my own ESP32 work, not in the original code:** my first
   draft tied `SPI.beginTransaction()`/`endTransaction()` to the
   `CS_off`/`CS_on` macros for speed. That broke on `V2x2_init()`, which
   calls `CS_on` by itself (no paired `CS_off`) just to force the pin idle
   at startup — with transactions coupled to CS, that becomes an
   `endTransaction()` with no matching `beginTransaction()`, which is
   undefined behaviour. Fixed by not coupling transactions to CS at all:
   the SPI clock/mode/bit-order are set once in `setup()` instead (this bus
   is dedicated to the nRF24L01 only, so there's no need for
   begin/endTransaction locking), and `CS_off`/`CS_on` are back to being
   plain, harmless-to-repeat `digitalWrite()` calls, exactly like the
   AVR/ESP8266 branches.

## Changes in this copy (on top of the ESP32/ESP8266 port above)

- **Added protocol #17: "Syma Original (SYMAX X5C-1)"** — a new, separately-
  named dropdown entry for the Syma X5C-1 / X11 / X11C / X12 family. It's
  wired to reuse the project's existing, already-working SymaX 10-byte
  packet logic (same code path as protocol #6 `PROTO_SYMAX5C1`) rather than
  new unverified code, and is appended at the end of the protocol enum so
  none of the existing protocol IDs shift (anything already bound/stored in
  EEPROM for other protocols is unaffected).
- **Fixed: `SPI.begin()`/`setBitOrder`/`setDataMode`/`setFrequency` were
  never called anywhere in the project** on ESP8266/ESP32 builds, so the
  hardware SPI peripheral was never actually mapped onto the MOSI/MISO/SCK
  pins. This is the likely cause of the board hanging/rebooting (killing the
  webserver) as soon as the nRF24L01 code ran. Now initialized once in
  `setup()`.
- **Added a boot-time status report**: nRF24L01 presence check (using
  `NRF24L01_Reset()`'s existing pass/fail return, previously discarded),
  current protocol number, and the WiFi AP IP — all printed at the original
  115200 baud, before `frskyInit()` re-inits the same UART at 57600 for
  SmartPort telemetry (which was previously garbling/hiding this output).

## Build notes

- Arduino IDE: Boards Manager → install "esp32" (Espressif Systems), select
  your board, then open this folder as a sketch (keep the folder name
  matching `nRF24_multipro.ino`, i.e. `nRF24_multipro_ESP32/nRF24_multipro.ino`
  — Arduino requires the main .ino to share its folder's name, so rename the
  folder or the main file if needed).
- No extra libraries required — `EEPROM.h` and `SPI.h` ship with the ESP32
  board package.
- If you don't need FrSky telemetry output, note `frskyInit()` calls
  `Serial.begin()`, which on most ESP32 boards is also the USB/debug
  console — expect telemetry bytes on your Serial Monitor, or move it to a
  `HardwareSerial` on spare UART pins if you want them separate.
