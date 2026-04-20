# Plan: DLP Projector UART Slave Spoofer (ESP32-S3 Super Mini)

## Context

The project is a blank repo. The task is to write complete PlatformIO firmware
for an ESP32-S3 Super Mini that impersonates the UART slave device of a DLP
projector motherboard. The motherboard is the bus master; the ESP32 must parse
every inbound query, verify its CRC, dispatch to the correct handler, and reply
within ≤1 ms. All traffic — including errors, unknowns, and noise — must be
mirrored to USB-CDC for debugging.

---

## Deliverable file tree

```
dlp_uart_spoofer/
├── platformio.ini       ← exact content from spec §Build item 1
├── src/
│   └── main.cpp         ← all firmware logic
├── include/             ← empty
├── lib/                 ← empty
└── README.md            ← per spec §Build item 4
```

---

## `platformio.ini`

Verbatim from the spec (§Build item 1). Key flags:
- `ARDUINO_USB_MODE=1` + `ARDUINO_USB_CDC_ON_BOOT=1` → `Serial` = USB-CDC
- `esp32-s3-devkitc-1` board, Arduino framework
- No `lib_deps` (Arduino-ESP32 core only)

---

## `src/main.cpp` — architecture

### 1. Constants (top of file)

```cpp
constexpr int  PROTO_RX_PIN        = 4;
constexpr int  PROTO_TX_PIN        = 5;
constexpr int  AUX_ANNOUNCE_TX_PIN = 6;
constexpr long PROTO_BAUD          = 19200;
constexpr int  ANNOUNCE_DELAY_MS   = 650;   // inside 400–1000 ms window
```

### 2. CRC-16/MCRF4XX

Inline C implementation: init=0xFFFF, poly=0x8408 (reflected 0x1021),
covers DATA bytes only. No external library.

```cpp
uint16_t crc16_mcrf4xx(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 1) ? (crc >> 1) ^ 0x8408 : (crc >> 1);
    }
    return crc;
}
```

`buildFrame()` prepends `[0x03, LEN, CRC_L, CRC_H]` before DATA.

### 3. Frame parser — ring buffer + state machine

Ring buffer size: 64 bytes. State machine states:

```
WAIT_ADDR → WAIT_LEN → WAIT_CRC_L → WAIT_CRC_H → IN_DATA → (dispatch)
```

- Any byte ≠ 0x03 in WAIT_ADDR is logged `NOISE` and discarded.
- A 1.8 ms inter-byte timeout (3.5 chars @ 19200) resets the machine and
  logs `BAD_FRAME` if a partial frame was in progress.
- After IN_DATA collects `LEN` bytes: verify CRC. On mismatch → `BAD_CRC`
  log, stay silent. On match → dispatch.

### 4. Dispatch table

Array of structs keyed on payload length + payload bytes:

| Payload (hex)   | Action                              | Response                            |
|-----------------|-------------------------------------|-------------------------------------|
| `13`            | identity query                      | fixed: `03 09 5B E9 13 04 01 00 01 AC B0 AC B0` |
| `12`            | setup ACK                           | echo frame verbatim                 |
| `27 00 ED`      | setup ACK                           | echo frame verbatim                 |
| `24 08`         | config write                        | echo frame verbatim                 |
| `25 B2`         | config write                        | echo frame verbatim                 |
| `24 18`         | config write                        | echo frame verbatim                 |
| `25 F0`         | config write                        | echo frame verbatim                 |
| `30`            | poll query                          | synthesize §4 response (16 bytes)   |
| *(anything else)* | unknown                           | log `UNKNOWN`, silent               |

Matching logic: compare `rxPayload[0..LEN-1]` against table entries. The
"echo verbatim" entries just write the already-validated inbound frame bytes
back out on Serial1.

### 5. Polling response synthesizer

Four `uint16_t` sensor values, initialized to observed means:

```
s1=3323, s2=3304, s3=3374, s4=3314
```

Each poll: apply random walk ±1–3 counts, clamped to `[3200, 3510]`.
Status flag = `0xFF` (fresh) always.

Build payload `[0x30, 0x00, 0x00, S1L, S1H, S2L, S2H, S3L, S3H, S4L, S4H, 0xFF]`
(12 bytes), run `buildFrame()` to prepend header + computed CRC → 16-byte TX.

### 6. USB-CDC log queue

A 512-byte circular string buffer holds formatted log lines. Log helpers:
`logInfo()`, `logRx()`, `logTx()`, `logUnknown()`, `logBadCrc()`,
`logBadFrame()`, `logNoise()`. Each stamps `millis()`.

**Critical rule:** helpers only append to the queue — they never call
`Serial.print` directly inside the RX/dispatch path. The `loop()` drains
the queue each iteration. If the queue is full, the line is dropped silently
(bus response is never delayed for logging).

### 7. `setup()` sequence

```
1. Serial.begin(115200)              // USB-CDC debug
2. Serial1.begin(19200, SERIAL_8N1, PROTO_RX_PIN, PROTO_TX_PIN)
3. Serial2.begin(19200, SERIAL_8N1, -1, AUX_ANNOUNCE_TX_PIN)
4. logInfo("UART1 up @ 19200 8N1 on GPIO4/GPIO5")
5. delay(ANNOUNCE_DELAY_MS)          // land inside 400–1000 ms window
6. sendAnnounce()                    // writes 03 01 08 F8 F0 on Serial1
7. sendAuxAnnounce()                 // same 5 bytes on Serial2, then Serial2.end()
8. logTxAux("03 01 08 F8 F0")
```

### 8. `loop()` sequence

```
1. Drain Serial1.available() bytes into ring buffer / state machine
2. On complete, valid frame → dispatch → transmit response (Serial1.write)
3. Check inter-byte timeout → reset parser if stale partial frame
4. Drain log queue → Serial.print
```

---

## `README.md`

Per spec §Build item 4:
- Prerequisites, quick-start PlatformIO commands
- `pio device list` for port identification
- Manual bootloader entry (hold BOOT, tap RST, release BOOT)
- Wiring table (GPIO4/5/6 → motherboard pins + shared GND)
- Q1 note: confirm TTL 3.3 V before wiring; 5 V needs level shifter
- First-flash smoke-test: `pio run -t upload -t monitor`, power-cycle, verify
  announce hex printed within 400–1000 ms

---

## Files to create

| File | Action |
|------|--------|
| `dlp_uart_spoofer/platformio.ini` | Create — verbatim from spec |
| `dlp_uart_spoofer/src/main.cpp`   | Create — full firmware per above |
| `dlp_uart_spoofer/README.md`      | Create — per spec §Build item 4 |
| `dlp_uart_spoofer/include/`       | Create empty dir (`.gitkeep`) |
| `dlp_uart_spoofer/lib/`           | Create empty dir (`.gitkeep`) |

---

## Verification

1. **Build only (no hardware):** `pio run` inside `dlp_uart_spoofer/` — must
   compile clean with zero warnings.
2. **First-flash smoke test:** `pio run -t upload -t monitor`, power-cycle board,
   confirm USB-CDC prints startup banner + `03 01 08 F8 F0` inside 400–1000 ms.
3. **CRC self-check (offline):** verify `crc16_mcrf4xx([0xF0]) == 0xF808`,
   `crc16_mcrf4xx([0x13]) == 0x2D9D`, `crc16_mcrf4xx([0x30]) == 0x3E04`
   against the §2.2 worked examples.
4. **Protocol test (with hardware):** connect to motherboard TX/RX/GND,
   open serial monitor, confirm `RX→MB` / `TX→MB` lines appear for every
   query/response pair in the §3 table sequence.
