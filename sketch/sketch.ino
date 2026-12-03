/*
 * RTK base station feeder  --  Arduino UNO Q + ArduSimple simpleRTK2B (u-blox ZED-F9P)
 *
 * Runs on the UNO Q's STM32U585 MCU. It:
 *   1. Configures the ZED-F9P as an RTCM3 base station (survey-in or fixed position).
 *   2. Parses the UART1 stream and forwards ONLY valid, CRC-checked RTCM3 frames.
 *   3. Ships those frames to the Linux side (python/main.py) over the Router Bridge
 *      as raw binary chunks, which arrive in Python as bytes.
 *
 * Wiring: stack the simpleRTK2B directly on the UNO Q headers.
 *   ZED-F9P UART1 TX  ->  D0 / PB7 (Serial1 RX)
 *   ZED-F9P UART1 RX  <-  D1 / PB6 (Serial1 TX)
 *   IOREF is driven at 3.3 V by the UNO Q, which is what the simpleRTK2B level
 *   shifters follow. No extra wiring needed.
 *
 * Note on Serial1: the UNO Q user manual's Bridge section claims Serial1 is reserved
 * by arduino-router. It is not -- the router uses LPUART1 (Serial2) <-> /dev/ttyHS1.
 * Serial1 is USART1 on the D0/D1 header pins and is yours to use. The only side effect
 * is that a Zephyr boot banner is emitted on Serial1 when the MCU resets; the ZED-F9P
 * discards it as an unparseable frame.
 */

#include "Arduino_RouterBridge.h"
#include <string.h>
#include <math.h>
#include <vector>

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

// ZED-F9P UART1 baud rate. Confirmed at 115200 on this receiver by the
// rtk_link_check app; the u-blox factory default is 38400, so a different unit
// may need changing back.
#define GNSS_BAUD              115200

// 0 = leave the receiver alone and simply forward what it already emits.
// 1 = push the base configuration below into RAM on every boot.
//
// This receiver already emits valid RTCM, so it is configured as a base
// already. Setting this to 1 would overwrite that with the survey-in settings
// below and stop RTCM output until survey-in converges again. Leave it at 0
// unless you actually want to reconfigure the base.
#define CONFIGURE_ZED          0

// Survey-in parameters (ignored when USE_FIXED_POSITION is 1).
// The receiver emits no RTCM at all until survey-in converges, so "no bytes yet"
// on the Linux side simply means survey-in is still running.
#define SURVEY_IN_MIN_DUR_S    300      // seconds, minimum observation time
#define SURVEY_IN_ACC_LIMIT_MM 5000     // millimetres, required 3D accuracy

// Set to 1 once you know your antenna's surveyed coordinates. A fixed base
// starts emitting RTCM immediately and gives repeatable results.
#define USE_FIXED_POSITION     0
#define FIXED_LAT_DEG          0.0000000      // WGS84 degrees
#define FIXED_LON_DEG          0.0000000
#define FIXED_HEIGHT_M         0.000          // ellipsoidal height, metres
#define FIXED_POS_ACC_MM       200            // declared accuracy, millimetres

// Emit RTCM MSM7 (high resolution, ~2x the bytes) instead of MSM4.
// MSM4 is the sane default for an NTRIP feed.
#define USE_MSM7               0

// Configuration layer bitfield for UBX-CFG-VALSET: 1=RAM, 2=BBR, 4=Flash.
// RAM-only keeps the receiver's stored config untouched.
#define CFG_LAYERS             0x01

// Bridge chunking. A std::vector<uint8_t> is packed as a msgpack "bin", so this
// goes on the wire as ~256 bytes rather than the 341 a base64 string would cost.
// Arduino_RPClite encodes RPC calls into a 1024-byte buffer, which leaves ample
// room once the method name, sequence number and array framing are added.
static const size_t CHUNK_RAW = 256;

// ---------------------------------------------------------------------------
// UBX-CFG-VALSET configuration keys (u-blox F9 HPG interface description)
// ---------------------------------------------------------------------------

#define CFG_UART1_BAUDRATE          0x40520001UL
#define CFG_UART1INPROT_UBX         0x10730001UL
#define CFG_UART1INPROT_NMEA        0x10730002UL
#define CFG_UART1INPROT_RTCM3X      0x10730004UL
#define CFG_UART1OUTPROT_UBX        0x10740001UL
#define CFG_UART1OUTPROT_NMEA       0x10740002UL
#define CFG_UART1OUTPROT_RTCM3X     0x10740004UL

#define CFG_RATE_MEAS               0x30210001UL
#define CFG_RATE_NAV                0x30210002UL

#define CFG_TMODE_MODE              0x20030001UL
#define CFG_TMODE_POS_TYPE          0x20030002UL
#define CFG_TMODE_LAT               0x40030009UL
#define CFG_TMODE_LON               0x4003000AUL
#define CFG_TMODE_HEIGHT            0x4003000BUL
#define CFG_TMODE_LAT_HP            0x2003000CUL
#define CFG_TMODE_LON_HP            0x2003000DUL
#define CFG_TMODE_HEIGHT_HP         0x2003000EUL
#define CFG_TMODE_FIXED_POS_ACC     0x4003000FUL
#define CFG_TMODE_SVIN_MIN_DUR      0x40030010UL
#define CFG_TMODE_SVIN_ACC_LIMIT    0x40030011UL

#define CFG_MSGOUT_RTCM_1005_UART1  0x209102BEUL   // station ARP
#define CFG_MSGOUT_RTCM_1074_UART1  0x20910360UL   // GPS MSM4
#define CFG_MSGOUT_RTCM_1077_UART1  0x209102CDUL   // GPS MSM7
#define CFG_MSGOUT_RTCM_1084_UART1  0x20910365UL   // GLONASS MSM4
#define CFG_MSGOUT_RTCM_1087_UART1  0x209102D2UL   // GLONASS MSM7
#define CFG_MSGOUT_RTCM_1094_UART1  0x2091036AUL   // Galileo MSM4
#define CFG_MSGOUT_RTCM_1097_UART1  0x20910319UL   // Galileo MSM7
#define CFG_MSGOUT_RTCM_1124_UART1  0x2091036FUL   // BeiDou MSM4
#define CFG_MSGOUT_RTCM_1127_UART1  0x209102D7UL   // BeiDou MSM7
#define CFG_MSGOUT_RTCM_1230_UART1  0x20910304UL   // GLONASS code-phase biases

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

static uint8_t  cfgBuf[320];
static size_t   cfgLen = 0;

static uint8_t  frameBuf[1032];       // 3 header + up to 1023 payload + 3 CRC
static uint16_t framePos = 0;
static uint16_t frameLen = 0;         // payload length from the header

// Reserved once in setup() and only ever cleared, never freed, so the steady
// state performs no heap allocation. A base station is expected to run for
// weeks; per-chunk allocation would fragment the Zephyr heap for no reason.
static std::vector<uint8_t> chunk;

// Elastic buffer between the UART and the Bridge.
//
// RTCM arrives as a burst once per second: ten-odd messages back to back at
// line rate. Bridge.notify() blocks for tens of milliseconds while it writes to
// the router UART, and at 115200 that is enough incoming data to overrun the
// driver's RX buffer mid-frame, which shows up as CRC failures. So validated
// frames go in here, and they are only handed to the Bridge while the receiver
// is quiet -- there is roughly half a second of idle between bursts.
static const size_t RING_SZ = 16384;             // must stay a power of two
static uint8_t  ring[RING_SZ];
static size_t   ringHead = 0;
static size_t   ringTail = 0;
static uint32_t ringOverflows = 0;

// A burst is "over" only after the line has been silent for this long. Testing
// Serial1.available() instead is useless: consecutive bytes at 115200 are 87 us
// apart, so the driver buffer drains to empty many times during a single burst,
// and every one of those gaps looks like idle.
static const uint32_t QUIET_MS = 25;
static uint32_t lastRxMs   = 0;
static uint32_t maxSendMs  = 0;      // longest single notify, for diagnosis
static uint32_t forcedSends = 0;     // sends made while the line was busy

static inline size_t ringCount(void) {
  return (ringHead - ringTail) & (RING_SZ - 1);
}

static uint32_t seqNo = 0;
static uint32_t framesOk = 0;
static uint32_t framesBadCrc = 0;
static uint32_t bytesForwarded = 0;
static uint32_t lastStatMs = 0;

static volatile bool reconfigureRequested = false;

enum RtcmState { WAIT_SYNC, WAIT_LEN1, WAIT_LEN2, WAIT_PAYLOAD, WAIT_CRC };
static RtcmState rtcmState = WAIT_SYNC;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static uint32_t crc24q(const uint8_t *buf, size_t len) {
  uint32_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint32_t)buf[i] << 16;
    for (int b = 0; b < 8; b++) {
      crc <<= 1;
      if (crc & 0x1000000UL) crc ^= 0x1864CFBUL;
    }
  }
  return crc & 0xFFFFFFUL;
}

// ---------------------------------------------------------------------------
// UBX transmission
// ---------------------------------------------------------------------------

static void ubxSend(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len) {
  uint8_t head[6] = { 0xB5, 0x62, cls, id, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8) };
  uint8_t ckA = 0, ckB = 0;
  for (int i = 2; i < 6; i++) { ckA += head[i]; ckB += ckA; }
  for (uint16_t i = 0; i < len; i++) { ckA += payload[i]; ckB += ckA; }

  Serial1.write(head, 6);
  if (len) Serial1.write(payload, len);
  uint8_t ck[2] = { ckA, ckB };
  Serial1.write(ck, 2);
  Serial1.flush();
}

// Scan the incoming stream for UBX-ACK-ACK / ACK-NAK matching cls/id.
// Any other traffic (NMEA, RTCM, other UBX) is ignored.
static bool ubxWaitAck(uint8_t cls, uint8_t id, uint32_t timeoutMs) {
  uint32_t deadline = millis() + timeoutMs;
  uint8_t  window[10];
  uint8_t  n = 0;

  while ((int32_t)(deadline - millis()) > 0) {
    if (!Serial1.available()) continue;
    uint8_t c = (uint8_t)Serial1.read();

    if (n < sizeof(window)) {
      window[n++] = c;
    } else {
      memmove(window, window + 1, sizeof(window) - 1);
      window[sizeof(window) - 1] = c;
    }
    if (n < 10) continue;

    // B5 62 05 <01|00> 02 00 <cls> <id> ckA ckB
    if (window[0] == 0xB5 && window[1] == 0x62 && window[2] == 0x05 &&
        (window[3] == 0x01 || window[3] == 0x00) &&
        window[4] == 0x02 && window[5] == 0x00 &&
        window[6] == cls && window[7] == id) {
      return window[3] == 0x01;
    }
  }
  return false;
}

// ---------------------------------------------------------------------------
// UBX-CFG-VALSET builder
// ---------------------------------------------------------------------------

static void cfgBegin() {
  cfgLen = 0;
  cfgBuf[cfgLen++] = 0x00;        // version
  cfgBuf[cfgLen++] = CFG_LAYERS;  // layers
  cfgBuf[cfgLen++] = 0x00;        // reserved
  cfgBuf[cfgLen++] = 0x00;
}

static void cfgKey(uint32_t key) {
  cfgBuf[cfgLen++] = (uint8_t)(key & 0xFF);
  cfgBuf[cfgLen++] = (uint8_t)((key >> 8) & 0xFF);
  cfgBuf[cfgLen++] = (uint8_t)((key >> 16) & 0xFF);
  cfgBuf[cfgLen++] = (uint8_t)((key >> 24) & 0xFF);
}

static void cfgAdd1(uint32_t key, uint8_t v) {
  cfgKey(key);
  cfgBuf[cfgLen++] = v;
}

static void cfgAdd2(uint32_t key, uint16_t v) {
  cfgKey(key);
  cfgBuf[cfgLen++] = (uint8_t)(v & 0xFF);
  cfgBuf[cfgLen++] = (uint8_t)(v >> 8);
}

static void cfgAdd4(uint32_t key, uint32_t v) {
  cfgKey(key);
  cfgBuf[cfgLen++] = (uint8_t)(v & 0xFF);
  cfgBuf[cfgLen++] = (uint8_t)((v >> 8) & 0xFF);
  cfgBuf[cfgLen++] = (uint8_t)((v >> 16) & 0xFF);
  cfgBuf[cfgLen++] = (uint8_t)((v >> 24) & 0xFF);
}

// Sends the accumulated VALSET and reports whether it was ACKed.
// Groups are kept small and sent separately so a single rejected key
// identifies itself instead of silently voiding the whole configuration.
static bool cfgSend(const char *label) {
  ubxSend(0x06, 0x8A, cfgBuf, (uint16_t)cfgLen);
  bool ok = ubxWaitAck(0x06, 0x8A, 1500);
  Serial.print(ok ? "[cfg] ok   " : "[cfg] FAIL ");
  Serial.println(label);
  return ok;
}

// ---------------------------------------------------------------------------
// Base station configuration
// ---------------------------------------------------------------------------

static bool configureBase() {
  bool ok = true;

  // Port protocols. UBX output stays enabled so VALSET acknowledgements come
  // back; the RTCM frame parser below discards them, so nothing but RTCM ever
  // reaches the caster.
  cfgBegin();
  cfgAdd1(CFG_UART1OUTPROT_NMEA,   0);
  cfgAdd1(CFG_UART1OUTPROT_UBX,    1);
  cfgAdd1(CFG_UART1OUTPROT_RTCM3X, 1);
  cfgAdd1(CFG_UART1INPROT_UBX,     1);
  cfgAdd1(CFG_UART1INPROT_NMEA,    0);
  cfgAdd1(CFG_UART1INPROT_RTCM3X,  0);
  ok &= cfgSend("uart1 protocols");

  // 1 Hz solution rate. A base has no reason to run faster.
  cfgBegin();
  cfgAdd2(CFG_RATE_MEAS, 1000);
  cfgAdd2(CFG_RATE_NAV,  1);
  ok &= cfgSend("nav rate 1 Hz");

  // RTCM message set.
  cfgBegin();
  cfgAdd1(CFG_MSGOUT_RTCM_1005_UART1, 1);
#if USE_MSM7
  cfgAdd1(CFG_MSGOUT_RTCM_1077_UART1, 1);
  cfgAdd1(CFG_MSGOUT_RTCM_1087_UART1, 1);
  cfgAdd1(CFG_MSGOUT_RTCM_1097_UART1, 1);
  cfgAdd1(CFG_MSGOUT_RTCM_1127_UART1, 1);
  cfgAdd1(CFG_MSGOUT_RTCM_1074_UART1, 0);
  cfgAdd1(CFG_MSGOUT_RTCM_1084_UART1, 0);
  cfgAdd1(CFG_MSGOUT_RTCM_1094_UART1, 0);
  cfgAdd1(CFG_MSGOUT_RTCM_1124_UART1, 0);
#else
  cfgAdd1(CFG_MSGOUT_RTCM_1074_UART1, 1);
  cfgAdd1(CFG_MSGOUT_RTCM_1084_UART1, 1);
  cfgAdd1(CFG_MSGOUT_RTCM_1094_UART1, 1);
  cfgAdd1(CFG_MSGOUT_RTCM_1124_UART1, 1);
  cfgAdd1(CFG_MSGOUT_RTCM_1077_UART1, 0);
  cfgAdd1(CFG_MSGOUT_RTCM_1087_UART1, 0);
  cfgAdd1(CFG_MSGOUT_RTCM_1097_UART1, 0);
  cfgAdd1(CFG_MSGOUT_RTCM_1127_UART1, 0);
#endif
  cfgAdd1(CFG_MSGOUT_RTCM_1230_UART1, 1);
  ok &= cfgSend("rtcm message set");

  // Time mode.
#if USE_FIXED_POSITION
  {
    // Split each coordinate into a coarse part and a high-precision remainder,
    // which is how the ZED-F9P expects fixed positions.
    double  latE7  = FIXED_LAT_DEG * 1e7;
    double  lonE7  = FIXED_LON_DEG * 1e7;
    int32_t lat    = (int32_t)latE7;
    int32_t lon    = (int32_t)lonE7;
    int8_t  latHp  = (int8_t)lround((latE7 - lat) * 100.0);   // 1e-9 deg units
    int8_t  lonHp  = (int8_t)lround((lonE7 - lon) * 100.0);

    double  hCm    = FIXED_HEIGHT_M * 100.0;
    int32_t height = (int32_t)hCm;
    int8_t  hHp    = (int8_t)lround((hCm - height) * 100.0);  // 0.1 mm units

    cfgBegin();
    cfgAdd1(CFG_TMODE_MODE,          2);          // 2 = fixed
    cfgAdd1(CFG_TMODE_POS_TYPE,      1);          // 1 = LLH
    cfgAdd4(CFG_TMODE_LAT,           (uint32_t)lat);
    cfgAdd4(CFG_TMODE_LON,           (uint32_t)lon);
    cfgAdd4(CFG_TMODE_HEIGHT,        (uint32_t)height);
    cfgAdd1(CFG_TMODE_LAT_HP,        (uint8_t)latHp);
    cfgAdd1(CFG_TMODE_LON_HP,        (uint8_t)lonHp);
    cfgAdd1(CFG_TMODE_HEIGHT_HP,     (uint8_t)hHp);
    cfgAdd4(CFG_TMODE_FIXED_POS_ACC, (uint32_t)(FIXED_POS_ACC_MM * 10UL));
    ok &= cfgSend("tmode fixed");
  }
#else
  cfgBegin();
  cfgAdd1(CFG_TMODE_MODE,           1);          // 1 = survey-in
  cfgAdd4(CFG_TMODE_SVIN_MIN_DUR,   SURVEY_IN_MIN_DUR_S);
  cfgAdd4(CFG_TMODE_SVIN_ACC_LIMIT, SURVEY_IN_ACC_LIMIT_MM * 10UL);  // 0.1 mm units
  ok &= cfgSend("tmode survey-in");
#endif

  return ok;
}

// ---------------------------------------------------------------------------
// RTCM forwarding
// ---------------------------------------------------------------------------

static void rtcmFeed(uint8_t c);     // defined below, called from drainUart

// Reads everything the UART currently holds. Bounded so a continuous stream
// cannot trap us here forever; at 115200 we consume far faster than bytes
// arrive, so this normally empties the buffer on the first pass.
static void drainUart(void) {
  int budget = 4096;
  bool got = false;
  while (Serial1.available() && budget-- > 0) {
    rtcmFeed((uint8_t)Serial1.read());
    got = true;
  }
  if (got) lastRxMs = millis();
}

// Validated frames go straight into the ring; nothing blocks here.
static void emit(const uint8_t *data, size_t len) {
  for (size_t i = 0; i < len; i++) {
    size_t next = (ringHead + 1) & (RING_SZ - 1);
    if (next == ringTail) {          // full: drop the remainder of this frame
      ringOverflows++;
      return;
    }
    ring[ringHead] = data[i];
    ringHead = next;
  }
}

// Moves one chunk out of the ring and over the Bridge. Returns false when the
// ring is empty.
static bool sendChunk(void) {
  size_t n = ringCount();
  if (n == 0) return false;
  if (n > CHUNK_RAW) n = CHUNK_RAW;

  chunk.clear();                     // keeps the reserved capacity
  for (size_t i = 0; i < n; i++) {
    chunk.push_back(ring[ringTail]);
    ringTail = (ringTail + 1) & (RING_SZ - 1);
  }
  Bridge.notify("rtcm_chunk", (uint32_t)seqNo++, chunk);
  bytesForwarded += n;
  return true;
}

// Feeds one byte through the RTCM3 framer. Complete frames with a valid CRC24Q
// are forwarded; everything else (UBX acks, NMEA, the Zephyr boot banner) is
// silently dropped, so the caster only ever sees clean RTCM.
static void rtcmFeed(uint8_t c) {
  switch (rtcmState) {
    case WAIT_SYNC:
      if (c == 0xD3) {
        frameBuf[0] = c;
        framePos = 1;
        rtcmState = WAIT_LEN1;
      }
      break;

    case WAIT_LEN1:
      frameBuf[1] = c;
      framePos = 2;
      rtcmState = WAIT_LEN2;
      break;

    case WAIT_LEN2:
      frameBuf[2] = c;
      framePos = 3;
      frameLen = (uint16_t)(((frameBuf[1] & 0x03) << 8) | frameBuf[2]);
      if (frameLen == 0) {
        rtcmState = WAIT_SYNC;                 // empty frame, resynchronise
      } else {
        rtcmState = WAIT_PAYLOAD;
      }
      break;

    case WAIT_PAYLOAD:
      frameBuf[framePos++] = c;
      if (framePos == (uint16_t)(3 + frameLen)) rtcmState = WAIT_CRC;
      break;

    case WAIT_CRC:
      frameBuf[framePos++] = c;
      if (framePos == (uint16_t)(6 + frameLen)) {
        uint32_t want = ((uint32_t)frameBuf[3 + frameLen] << 16) |
                        ((uint32_t)frameBuf[4 + frameLen] << 8) |
                        (uint32_t)frameBuf[5 + frameLen];
        if (crc24q(frameBuf, 3 + frameLen) == want) {
          emit(frameBuf, 6 + frameLen);
          framesOk++;
        } else {
          framesBadCrc++;
        }
        rtcmState = WAIT_SYNC;
      }
      break;
  }
}

// ---------------------------------------------------------------------------
// Bridge-exposed control
// ---------------------------------------------------------------------------

// Python can call this to restart survey-in without power-cycling the base.
// The actual work happens in loop() so it never races with Serial1 access on
// the bridge's own thread.
static bool requestReconfigure() {
  reconfigureRequested = true;
  return true;
}

// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);          // Arduino App Lab console
  Serial1.begin(GNSS_BAUD);      // ZED-F9P UART1 on D0/D1

  chunk.reserve(CHUNK_RAW);

  Bridge.begin();
  Bridge.provide("gnss_reconfigure", requestReconfigure);

  delay(1000);                   // let the receiver finish its own boot
  Serial.println("[base] UNO Q RTCM feeder starting");

#if CONFIGURE_ZED
  if (configureBase()) {
    Serial.println("[base] receiver configured");
  } else {
    Serial.println("[base] one or more configuration groups were rejected");
  }
#else
  Serial.println("[base] using the receiver's stored configuration");
#endif

  lastStatMs = millis();
  lastRxMs   = millis();
}

void loop() {
  if (reconfigureRequested) {
    reconfigureRequested = false;
#if CONFIGURE_ZED
    Serial.println("[base] reconfiguring on request");
    configureBase();
#endif
  }

  drainUart();

  // Hand data to the Bridge only once the receiver has genuinely stopped
  // talking. notify() blocks for roughly 24 ms at the router's 115200 baud,
  // which is enough incoming data to overrun the driver buffer mid-frame.
  // At 1 Hz there is around half a second of silence between bursts, far more
  // than the few tens of milliseconds of sending a burst's worth of data needs.
  bool pressure = ringCount() > (RING_SZ / 2);
  bool quiet    = (uint32_t)(millis() - lastRxMs) >= QUIET_MS;

  for (int sends = 0; (quiet || pressure) && sends < 64; sends++) {
    if (ringCount() == 0) break;
    if (!quiet) forcedSends++;

    uint32_t t0 = millis();
    sendChunk();
    uint32_t dt = millis() - t0;
    if (dt > maxSendMs) maxSendMs = dt;

    drainUart();                   // catch whatever arrived while blocked
    pressure = ringCount() > (RING_SZ / 2);
    quiet    = (uint32_t)(millis() - lastRxMs) >= QUIET_MS;
  }

  if (millis() - lastStatMs >= 10000) {
    lastStatMs = millis();
    Bridge.notify("rtcm_stat", (uint32_t)framesOk, (uint32_t)framesBadCrc,
                  (uint32_t)bytesForwarded, (uint32_t)ringOverflows,
                  (uint32_t)maxSendMs, (uint32_t)forcedSends);
    Serial.print("[base] frames=");
    Serial.print(framesOk);
    Serial.print(" badcrc=");
    Serial.print(framesBadCrc);
    Serial.print(" bytes=");
    Serial.print(bytesForwarded);
    Serial.print(" ovf=");
    Serial.print(ringOverflows);
    Serial.print(" maxsend=");
    Serial.print(maxSendMs);
    Serial.print("ms forced=");
    Serial.println(forcedSends);
  }
}
