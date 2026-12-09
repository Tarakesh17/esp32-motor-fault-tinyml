# Item 9 — Flash and RAM usage (v11.1 firmware)

Source compiled: `15_selftrain/15_selftrain.ino` — byte-identical copy of
`~/mpmc/sketches/15_selftrain/15_selftrain.ino` (v11.1, 738 lines).
Full compiler output is in `compile_output.txt`.

## Compiler verdict (arduino-cli)

```
Sketch uses 1001339 bytes (76%) of program storage space. Maximum is 1310720 bytes.
Global variables use 50828 bytes (15%) of dynamic memory, leaving 276852 bytes for local variables. Maximum is 327680 bytes.
```

| Resource | Used | Total | Free | % used |
|---|---|---|---|---|
| Flash (app) | 1,001,339 B (~978 KB) | 1,310,720 B (1.25 MB) | 309,381 B (~302 KB) | 76% |
| Static RAM | 50,828 B (~49.6 KB) | 327,680 B (320 KB) | 276,852 B (~270 KB) | 15% |

## ELF section breakdown (`xtensa-esp32-elf-size -B -d`)

```
   text     data      bss      dec      hex  filename
 870961   155308    26545  1052814   10108e  15_selftrain.ino.elf
```

- `text` (870,961 B) = code + `flash.text` + IRAM text (~84.6 KB IRAM) + flash-mapped code.
- `data` (155,308 B) = initialised globals (part in DRAM ~24 KB `.dram0.data`, rest flash `.rodata` ~131 KB: the web dashboard HTML/CSS/JS page).
- `bss` (26,545 B) = zero-initialised globals (matches `.dram0.bss` 26,504 B).

Biggest flash consumer is the AsyncWebServer + neon dashboard page + Wi-Fi/AP + DNS stacks, not the DSP (the detector state is a few dozen floats).

## Runtime heap

Not in the compile output. The firmware prints it live:

- `[eng] ... heap=%u` every 5 s from the engine task
- `[sys] heap=%u min=%u up=%lus` every 30 s from `loop()`

Capture 2–3 of those lines over serial and quote free/min-free heap in the report
(e.g. "`[sys] heap=... min=...`" after 10 min of monitoring).

## Build environment (exact)

- `arduino-cli 1.5.1`, core `esp32:esp32 3.3.11`, FQBN `esp32:esp32:esp32`
  (default 4 MB partition → 1,310,720 B app max)
- Libraries: Adafruit ADXL345 1.3.4, Adafruit SSD1306 2.5.17 (+ GFX, BusIO,
  Unified Sensor), Async TCP 3.5.0, ESP Async WebServer 3.12.0,
  ArduinoJson 7.4.3, arduinoFFT 2.0.4
- Board effectively: ESP32-WROOM-32 (ESP32-D0WD-V3, per SESSION_LOG Stage 1)

## How to reproduce

```
cd 09_flash_ram
arduino-cli compile --fqbn esp32:esp32:esp32 15_selftrain
```
