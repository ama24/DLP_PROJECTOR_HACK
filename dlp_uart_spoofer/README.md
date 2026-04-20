# DLP Projector UART Slave Spoofer

Firmware for an **ESP32-S3 Super Mini** that impersonates the UART slave device
normally connected to a DLP projector motherboard. The motherboard acts as bus
master; the ESP32 parses every query, verifies CRC, dispatches to the correct
handler, and responds within ≤1 ms.

All protocol traffic — including errors, unknowns, and noise — is mirrored to
the USB-CDC serial monitor for live debugging.

---

## Prerequisites

- **VS Code** with the **PlatformIO IDE** extension installed
  (`platformio.platformio-ide`).
- No separate USB driver is needed on modern Windows 10/11, macOS, or Linux —
  the board enumerates as a native USB-CDC device.

---

## Quick start

### From the VS Code PlatformIO toolbar

| Action | Button |
|--------|--------|
| Build | ✓ (check mark) |
| Upload | → (arrow) |
| Serial monitor | 🔌 (plug) |

### From the integrated terminal (inside the `dlp_uart_spoofer/` folder)

```sh
pio run                          # build only
pio run -t upload                # build + flash
pio device monitor               # open USB-CDC serial monitor
pio run -t upload -t monitor     # flash then immediately open monitor
```

---

## Identify the board's serial port

```sh
pio device list
```

The ESP32-S3 Super Mini appears as a USB-CDC device — something like
`/dev/ttyACM0` (Linux/macOS) or `COMx` (Windows). If you need to pin a
specific port, uncomment the `upload_port` / `monitor_port` lines in
`platformio.ini`.

---

## Manual bootloader entry (if auto-reset via DTR/RTS fails)

Some Super Mini units don't have the auto-reset circuit wired. If `pio run -t
upload` times out or cannot connect:

1. **Hold** the `BOOT` button (GPIO 0).
2. **Tap** the `RST` button while keeping `BOOT` held.
3. **Release** `BOOT`.
4. Run `pio run -t upload` — the board is now in download mode.
5. After the upload finishes, **tap `RST` once** to launch the firmware.

---

## Wiring

| ESP32-S3 GPIO | Signal | Connect to |
|---------------|--------|------------|
| GPIO 4 | `PROTO_RX` | Motherboard UART **TX** |
| GPIO 5 | `PROTO_TX` | Motherboard UART **RX** |
| GND | Ground | Motherboard GND |
| GPIO 6 | `AUX_ANNOUNCE_TX` | Secondary announce target (TX only, optional) |

> **⚠ Voltage warning (Open Question Q1):** The firmware assumes the
> motherboard's UART is **TTL 3.3 V**. Verify this with a multimeter or
> oscilloscope before connecting. If the motherboard runs at **5 V TTL**, a
> bidirectional level shifter is required on both TX and RX lines — connecting
> a 5 V signal directly to the ESP32-S3 will damage it.

The secondary `AUX_ANNOUNCE_TX` pin (GPIO 6) sends the 5-byte announce frame
once on boot, then stays silent for the entire runtime. No RX line is needed on
that channel.

Pin constants are declared at the top of `src/main.cpp` and can be changed
without touching any other code:

```cpp
constexpr int PROTO_RX_PIN        = 4;
constexpr int PROTO_TX_PIN        = 5;
constexpr int AUX_ANNOUNCE_TX_PIN = 6;
```

---

## No external libraries required

The firmware uses only the Arduino-ESP32 core (included with the PlatformIO
`espressif32` platform). There is no `lib_deps` entry in `platformio.ini` and
nothing to install separately.

---

## First-flash smoke test (no motherboard needed)

1. Flash the firmware and open the serial monitor in one step:
   ```sh
   pio run -t upload -t monitor
   ```
2. Power-cycle the board (or tap `RST`).
3. Within **400–1000 ms** of reset you should see output similar to:
   ```
   [   12 ms] INFO       DLP UART spoofer — ESP32-S3 Super Mini
   [   13 ms] INFO       Serial1 @ 19200 8N1 on GPIO4(RX)/GPIO5(TX)
   [   14 ms] INFO       Serial2 @ 19200 8N1 on GPIO6(AUX TX, one-shot)
   [   15 ms] INFO       Waiting for announce window (400–1000 ms post-reset)...
   [  665 ms] TX→MB      03 01 08 F8 F0  (announce)
   [  666 ms] TX→AUX     03 01 08 F8 F0  (one-shot announce)
   ```
4. Confirm the two announce lines appear inside the 400–1000 ms window.
   If they arrive outside that window, adjust `ANNOUNCE_DELAY_MS` in
   `src/main.cpp`.

Once connected to the motherboard you will see the full protocol exchange:
```
[ 1042 ms] RX→MB      03 01 9D 2D 13  (identity query from motherboard)
[ 1042 ms] TX→MB      03 09 5B E9 13 04 01 00 01 AC B0 AC B0  (identity reply)
[ 1522 ms] RX→MB      03 01 04 3E 30  (poll query)
[ 1523 ms] TX→MB      03 0C 6A 78 30 00 00 EB 0C E3 0C 4D 0D E7 0C FF  (poll reply)
```

Unknown / malformed frames are flagged explicitly:
```
[ 2001 ms] UNKNOWN     ADDR=0x03 LEN=1 payload=[0xEF] — no reply
[ 2450 ms] BAD_CRC     03 01 04 3E 31  (computed=0x3E04 got=0x3E31 — no reply)
[ 9997 ms] NOISE       2F  (single byte, no frame)
```

---

## Protocol summary

| Layer | Value |
|-------|-------|
| Baud | 19 200 bit/s |
| Format | 8N1, no flow control |
| Frame | `[ADDR=0x03][LEN][CRC_L][CRC_H][DATA×LEN]` |
| CRC | CRC-16/MCRF4XX over DATA bytes only |
| Boot announce | `03 01 08 F8 F0` at 400–1000 ms post-reset |
| Poll cadence | ~480 ms (≈2 Hz) |
| Response budget | ≤1 ms after last query byte |

Full protocol documentation is in `DLP_Projector_UART_Protocol_Spec_V1.md`
at the project root.

---

## Open questions (non-blocking)

| # | Question |
|---|----------|
| Q1 | Electrical layer: TTL 3.3 V, 5 V TTL, RS-232, or RS-485? |
| Q2 | Is `0x03` a slave unit address or a fixed protocol tag? |
| Q3 | Is `AC B0 AC B0` in the identity reply one duplicated ID or two distinct fields? |
| Q4 | Physical unit of the four sensor values (centi-°C, deci-°C, raw ADC)? |
| Q5 | What do the four sensors measure (DMD, lamp, colour-wheel, ambient)? |
| Q6 | Is the ~480 ms poll cadence fixed by the slave or chosen by the master? |
| Q7 | Register-map for the four handshake writes (opcodes `0x24` / `0x25`)? |
| Q8 | Is the `0x2F` shutdown byte a real opcode or UART line noise during power-down? |
