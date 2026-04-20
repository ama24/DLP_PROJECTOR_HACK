/**
 * DLP Projector UART Slave Spoofer
 * Target  : ESP32-S3 Super Mini
 * Build   : PlatformIO / Arduino framework
 *
 * Impersonates the UART slave device connected to a DLP projector motherboard.
 * The motherboard is the bus master; this firmware parses every inbound frame,
 * verifies CRC-16/MCRF4XX, dispatches to the correct handler, and replies
 * within ≤1 ms of the last query byte.
 *
 * All traffic (RX, TX, errors, unknowns, noise) is mirrored to USB-CDC Serial.
 *
 * GPIO wiring:
 *   GPIO 4  (PROTO_RX_PIN)        ← motherboard UART TX
 *   GPIO 5  (PROTO_TX_PIN)        → motherboard UART RX
 *   GPIO 6  (AUX_ANNOUNCE_TX_PIN) → secondary one-shot announce TX only
 *
 * ASSUMPTION Q1: motherboard UART is TTL 3.3 V. Verify with a scope before
 * connecting. If 5 V TTL, insert a bidirectional level shifter on TX/RX lines.
 */

#include <Arduino.h>
#include <esp_random.h>   // esp_random() — hardware RNG for seed

// ---------------------------------------------------------------------------
// Pin / timing constants  (edit here if wires are already soldered)
// ---------------------------------------------------------------------------
constexpr int      PROTO_RX_PIN        = 4;
constexpr int      PROTO_TX_PIN        = 5;
constexpr int      AUX_ANNOUNCE_TX_PIN = 6;

// Boot-announce must land between 400 ms and 1000 ms after reset.
// 650 ms gives ~250 ms margin on each side after typical ESP32-S3 boot overhead.
constexpr uint32_t ANNOUNCE_DELAY_MS   = 650;

// Inter-byte timeout for end-of-frame detection.
// Modbus 3.5-char silence = 3.5 × 520.83 µs ≈ 1823 µs → use 2 ms threshold.
constexpr uint32_t FRAME_TIMEOUT_MS    = 2;

// ---------------------------------------------------------------------------
// CRC-16/MCRF4XX
// Polynomial 0x1021 (reflected: 0x8408), init 0xFFFF, XorOut 0x0000.
// Covers DATA bytes only — NOT ADDR or LEN.
//
// Verified against all 357 well-framed bytes in the protocol capture.
// Worked examples (§2.2 of spec):
//   crc([0xF0])  == 0xF808  stored as 08 F8
//   crc([0x13])  == 0x2D9D  stored as 9D 2D
//   crc([0x30])  == 0x3E04  stored as 04 3E
// ---------------------------------------------------------------------------
static uint16_t crc16_mcrf4xx(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 1) ? (crc >> 1) ^ 0x8408u : (crc >> 1);
    }
    return crc;
}

// Build a complete frame in outBuf: [0x03][LEN][CRC_L][CRC_H][payload...]
// Returns total byte count (payloadLen + 4). outBuf must be ≥ payloadLen + 4.
static size_t buildFrame(uint8_t *outBuf, const uint8_t *payload, size_t payloadLen) {
    uint16_t crc = crc16_mcrf4xx(payload, payloadLen);
    outBuf[0] = 0x03;
    outBuf[1] = static_cast<uint8_t>(payloadLen);
    outBuf[2] = static_cast<uint8_t>(crc & 0xFF);
    outBuf[3] = static_cast<uint8_t>(crc >> 8);
    memcpy(outBuf + 4, payload, payloadLen);
    return 4 + payloadLen;
}

// ---------------------------------------------------------------------------
// Non-blocking log queue
//
// Rule: log helpers only append to this queue — they never call Serial.print.
// logDrain() is called at the bottom of loop(), outside the response path.
// If the queue is full, the line is dropped silently. Bus deadline wins.
// ---------------------------------------------------------------------------
static constexpr int LOG_N = 16;    // max queued lines
static constexpr int LOG_W = 128;   // max chars per line (including \0)

static char logQ[LOG_N][LOG_W];
static int  logHead  = 0;
static int  logTail  = 0;
static int  logCount = 0;

static void logPush(const char *s) {
    if (logCount >= LOG_N) return;
    strncpy(logQ[logHead], s, LOG_W - 1);
    logQ[logHead][LOG_W - 1] = '\0';
    logHead = (logHead + 1) % LOG_N;
    logCount++;
}

static void logDrain() {
    while (logCount > 0) {
        Serial.println(logQ[logTail]);
        logTail = (logTail + 1) % LOG_N;
        logCount--;
    }
}

// Format bytes as space-separated uppercase hex into dst[dstSz].
static void hexStr(char *dst, size_t dstSz, const uint8_t *data, size_t len) {
    size_t p = 0;
    for (size_t i = 0; i < len && p + 3 < dstSz; i++) {
        if (i) dst[p++] = ' ';
        p += static_cast<size_t>(snprintf(dst + p, dstSz - p, "%02X", data[i]));
    }
    if (p < dstSz) dst[p] = '\0';
}

// Push a tagged, timestamped log line with a hex dump. note may be nullptr.
static void logTagged(const char *tag, const uint8_t *frame, size_t len,
                      const char *note) {
    char hex[80], line[LOG_W];
    hexStr(hex, sizeof(hex), frame, len);
    if (note)
        snprintf(line, sizeof(line), "[%6lu ms] %-10s %s  (%s)",
                 millis(), tag, hex, note);
    else
        snprintf(line, sizeof(line), "[%6lu ms] %-10s %s",
                 millis(), tag, hex);
    logPush(line);
}

static void logInfo(const char *msg) {
    char line[LOG_W];
    snprintf(line, sizeof(line), "[%6lu ms] INFO       %s", millis(), msg);
    logPush(line);
}

// ---------------------------------------------------------------------------
// Announce frame  (boot-time unsolicited, sent on both UARTs once)
// ---------------------------------------------------------------------------
static const uint8_t ANNOUNCE[] = {0x03, 0x01, 0x08, 0xF8, 0xF0};

static void sendAnnounce() {
    Serial1.write(ANNOUNCE, sizeof(ANNOUNCE));
    // No flush() here — UART FIFO sends it; we must not block the setup path.
    logTagged("TX\xE2\x86\x92MB",  ANNOUNCE, sizeof(ANNOUNCE), "announce");
}

static void sendAuxAnnounce() {
    Serial2.write(ANNOUNCE, sizeof(ANNOUNCE));
    Serial2.flush();  // must drain before end() releases the peripheral
    Serial2.end();    // pin idles high (UART idle level); peripheral released
    logTagged("TX\xE2\x86\x92AUX", ANNOUNCE, sizeof(ANNOUNCE), "one-shot announce");
}

// ---------------------------------------------------------------------------
// Sensor model — random walk bounded to observed range
//
// ASSUMPTION Q4: physical unit unknown (likely 0.1 °C or raw ADC counts).
// ASSUMPTION Q5: four sensors probably DMD / lamp / colour-wheel / ambient.
// Initialised to observed means from 171 polling captures.
// ---------------------------------------------------------------------------
static uint16_t sens[4] = {3323, 3304, 3374, 3314};
static constexpr uint16_t SENS_MIN = 3200, SENS_MAX = 3510;

static void stepSensors() {
    for (int i = 0; i < 4; i++) {
        int16_t delta = static_cast<int16_t>(random(1, 4));  // 1, 2, or 3
        if (random(2)) delta = static_cast<int16_t>(-delta);
        int32_t v = static_cast<int32_t>(sens[i]) + delta;
        if (v < SENS_MIN) v = SENS_MIN;
        if (v > SENS_MAX) v = SENS_MAX;
        sens[i] = static_cast<uint16_t>(v);
    }
}

// Build a 16-byte polling response frame into outBuf. Sets *outLen = 16.
static void buildPollReply(uint8_t *outBuf, size_t *outLen) {
    stepSensors();
    uint8_t payload[12] = {
        0x30, 0x00, 0x00,                                              // echo + reserved
        static_cast<uint8_t>(sens[0] & 0xFF), static_cast<uint8_t>(sens[0] >> 8),
        static_cast<uint8_t>(sens[1] & 0xFF), static_cast<uint8_t>(sens[1] >> 8),
        static_cast<uint8_t>(sens[2] & 0xFF), static_cast<uint8_t>(sens[2] >> 8),
        static_cast<uint8_t>(sens[3] & 0xFF), static_cast<uint8_t>(sens[3] >> 8),
        0xFF   // freshness flag: 0xFF = fresh reading (0xD7 = stale, not used)
    };
    *outLen = buildFrame(outBuf, payload, sizeof(payload));
}

// ---------------------------------------------------------------------------
// Fixed identity response
// Reply to query payload [0x13]:
//   03 09 5B E9 | 13 04 01 00 01 AC B0 AC B0
//   ADDR LEN CRC | payload (9 bytes, CRC verified against spec §2.2)
// ASSUMPTION Q3: 0xAC 0xB0 repeated — treated as two identical 16-bit IDs.
// ---------------------------------------------------------------------------
static const uint8_t IDENTITY_RESP[] = {
    0x03, 0x09, 0x5B, 0xE9,
    0x13, 0x04, 0x01, 0x00, 0x01, 0xAC, 0xB0, 0xAC, 0xB0
};

// ---------------------------------------------------------------------------
// Dispatch  (called only after CRC verification passes)
//
// rxFrame  : full raw bytes [ADDR LEN CRC_L CRC_H DATA...]
// payload  : pointer to DATA portion (= rxFrame + 4)
// payloadLen: frame LEN field
//
// Every branch either writes a response to Serial1 immediately, or (for
// UNKNOWN) stays silent. logTagged() only queues — never blocks.
// ---------------------------------------------------------------------------
static void dispatch(const uint8_t *rxFrame, size_t rxLen,
                     const uint8_t *payload, uint8_t payloadLen) {

    logTagged("RX\xE2\x86\x92MB", rxFrame, rxLen, nullptr);

// Concise payload-match helper (payloadLen must equal expected length)
#define PM(pat) (payloadLen == sizeof(pat) && memcmp(payload, (pat), payloadLen) == 0)

    // --- Identity query (payload = 0x13) → structured descriptor reply ---
    static const uint8_t P_ID[]  = {0x13};
    if (PM(P_ID)) {
        Serial1.write(IDENTITY_RESP, sizeof(IDENTITY_RESP));
        logTagged("TX\xE2\x86\x92MB", IDENTITY_RESP, sizeof(IDENTITY_RESP),
                  "identity reply");
        return;
    }

    // --- Echo-back queries (register writes acknowledged by verbatim echo) ---
    static const uint8_t P_S1[]  = {0x12};
    static const uint8_t P_S2[]  = {0x27, 0x00, 0xED};
    static const uint8_t P_C1[]  = {0x24, 0x08};
    static const uint8_t P_C2[]  = {0x25, 0xB2};
    static const uint8_t P_C3[]  = {0x24, 0x18};
    static const uint8_t P_C4[]  = {0x25, 0xF0};

    if (PM(P_S1) || PM(P_S2) ||
        PM(P_C1) || PM(P_C2) || PM(P_C3) || PM(P_C4)) {
        Serial1.write(rxFrame, rxLen);
        logTagged("TX\xE2\x86\x92MB", rxFrame, rxLen, "echo");
        return;
    }

    // --- Polling query (payload = 0x30) → synthesised sensor reply ---
    static const uint8_t P_POLL[] = {0x30};
    if (PM(P_POLL)) {
        uint8_t resp[20];
        size_t  respLen;
        buildPollReply(resp, &respLen);
        Serial1.write(resp, respLen);
        logTagged("TX\xE2\x86\x92MB", resp, respLen, "poll reply");
        return;
    }

#undef PM

    // --- Unknown: CRC-valid but not in the dispatch table → log, stay silent ---
    {
        char hex[48], line[LOG_W];
        hexStr(hex, sizeof(hex), payload, payloadLen);
        snprintf(line, sizeof(line),
                 "[%6lu ms] UNKNOWN    ADDR=0x03 LEN=%u payload=[%s] \xe2\x80\x94 no reply",
                 millis(), static_cast<unsigned>(payloadLen), hex);
        logPush(line);
    }
}

// ---------------------------------------------------------------------------
// Frame parser — state machine
//
// States: WAIT_ADDR → WAIT_LEN → WAIT_CRC_L → WAIT_CRC_H → IN_DATA
//
// Bytes outside a frame (non-0x03 in WAIT_ADDR) are logged as NOISE.
// Partial frames that time out are logged as BAD_FRAME.
// Frames with mismatched CRC are logged as BAD_CRC; no reply sent.
// ---------------------------------------------------------------------------
enum ParseState : uint8_t {
    WAIT_ADDR, WAIT_LEN, WAIT_CRC_L, WAIT_CRC_H, IN_DATA
};

static ParseState psState   = WAIT_ADDR;
static uint8_t    psLen     = 0;
static uint8_t    psCrcL    = 0;
static uint8_t    psCrcH    = 0;
static uint8_t    psData[32];       // payload accumulator
static uint8_t    psDataIdx = 0;
static uint8_t    psRaw[36];        // raw frame bytes (4 header + ≤32 data)
static uint8_t    psRawN    = 0;
static uint32_t   psLastMs  = 0;    // millis() of most recently received byte

static void parserReset(bool logBadFrame) {
    if (logBadFrame && psRawN > 0)
        logTagged("BAD_FRAME", psRaw, psRawN, "timeout/incomplete");
    psState   = WAIT_ADDR;
    psRawN    = 0;
    psDataIdx = 0;
}

static void parserFeed(uint8_t b) {
    psLastMs = millis();

    switch (psState) {

    case WAIT_ADDR:
        if (b == 0x03) {
            psRawN = 0;
            psRaw[psRawN++] = b;
            psState = WAIT_LEN;
        } else {
            // Stray byte outside any frame (shutdown residue, line noise, etc.)
            logTagged("NOISE", &b, 1, nullptr);
        }
        break;

    case WAIT_LEN:
        psRaw[psRawN++] = b;
        psLen = b;
        if (psLen == 0 || psLen > 32) {
            logTagged("BAD_FRAME", psRaw, psRawN, "impossible LEN");
            parserReset(false);
        } else {
            psState = WAIT_CRC_L;
        }
        break;

    case WAIT_CRC_L:
        psRaw[psRawN++] = b;
        psCrcL = b;
        psState = WAIT_CRC_H;
        break;

    case WAIT_CRC_H:
        psRaw[psRawN++] = b;
        psCrcH = b;
        psDataIdx = 0;
        psState = IN_DATA;
        break;

    case IN_DATA:
        psRaw[psRawN++] = b;
        psData[psDataIdx++] = b;
        if (psDataIdx >= psLen) {
            uint16_t computed = crc16_mcrf4xx(psData, psLen);
            uint16_t received = static_cast<uint16_t>(psCrcL) |
                                (static_cast<uint16_t>(psCrcH) << 8);
            if (computed != received) {
                char note[56];
                snprintf(note, sizeof(note),
                         "computed=0x%04X got=0x%04X \xe2\x80\x94 no reply",
                         computed, received);
                logTagged("BAD_CRC", psRaw, psRawN, note);
            } else {
                dispatch(psRaw, psRawN, psData, psLen);
            }
            parserReset(false);
        }
        break;
    }
}

// ---------------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);  // USB-CDC; baud arg conventional but ignored for CDC

    Serial1.begin(19200, SERIAL_8N1, PROTO_RX_PIN, PROTO_TX_PIN);
    Serial2.begin(19200, SERIAL_8N1, -1, AUX_ANNOUNCE_TX_PIN);  // TX-only

    randomSeed(esp_random());  // seed PRNG from hardware RNG for sensor walk

    logInfo("DLP UART spoofer \xe2\x80\x94 ESP32-S3 Super Mini");
    logInfo("Serial1 @ 19200 8N1 on GPIO4(RX)/GPIO5(TX)");
    logInfo("Serial2 @ 19200 8N1 on GPIO6(AUX TX, one-shot)");
    logInfo("Waiting for announce window (400\xe2\x80\x931000 ms post-reset)...");
    logDrain();  // flush startup messages before the blocking delay

    delay(ANNOUNCE_DELAY_MS);  // ← lands at ~650 ms; satisfies 400–1000 ms spec

    sendAnnounce();      // main protocol UART (Serial1)
    sendAuxAnnounce();   // aux TX pin (Serial2), then released
    logDrain();
}

void loop() {
    // Partial-frame timeout: reset parser if bus has been idle too long
    if (psState != WAIT_ADDR &&
        (millis() - psLastMs) >= FRAME_TIMEOUT_MS) {
        parserReset(true);
    }

    // Consume all bytes currently available on the protocol UART
    while (Serial1.available()) {
        parserFeed(static_cast<uint8_t>(Serial1.read()));
    }

    // Drain the deferred log queue (always last — never in the dispatch path)
    logDrain();
}
