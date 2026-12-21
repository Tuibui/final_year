/*
  GL-V IO-Link demo master  —  ESP8266  —  step 2: OPERATE + Process Data
  Same wiring as step 1: TX = GPIO15 (D8), RX = GPIO13 (D7). NON-SAFETY.

  Sequence each round:
    wake-up -> check Direct Parameter (TYPE_0) -> write MasterCycleTime
    -> write MasterCommand DeviceOperate (0x99) -> run TYPE_2_V cycles for ~1 s
    -> switch UART back to USB and print the last 32-byte ProcessDataIn.

  From step 1 (your GL-V):  COM3 230400, MinCycleTime 2.7 ms,
    OPERATE M-sequence code 6 = TYPE_2_V, PDin 32 bytes, PDout 2 bytes.
  The On-request Data (OD) size inside TYPE_2_V is detected automatically
  from the M-sequence capability. Replies are checked with the checksum.

  Block / unblock beams between prints: changed bytes are marked with '*'.
  Decode the 32 bytes with the GL-V IODD (VendorID 0x01FD, DeviceID 0x0007FB).
*/
#include <Arduino.h>

// Declare the frame before the Arduino preprocessor's function prototypes.
struct Frame { uint8_t pd[32]; uint8_t od[8]; int odLen; uint8_t cks; };


static const uint32_t WAKE_BAUD   = 125000;                  // 10 bits -> 80 us

// ---------------------------------------------------------------- UART switching
static void toUSB() {
  Serial.flush();
  Serial.end();
  pinMode(15, INPUT);          // release D8: R2 holds Q1 off -> C/Q LOW
  // Serial.begin attaches GPIO1 before it rewrites USC0. Clear TX inversion first,
  // or the USB line sits LOW for a moment and the PC shows garbage bytes.
  USC0(0) &= ~((1UL << UCTXI) | (1UL << UCRXI));
  Serial.begin(115200, SERIAL_8N1);
  delay(5);
}

static void toIOL(uint32_t baud) {
  Serial.flush();
  Serial.end();
  Serial.begin(baud, SERIAL_8E1);
  pinMode(1, INPUT);                     // detach USB TX first: inverted idle there prints garbage
  USC0(0) |=  (1UL << UCTXI);            // set idle before exposing UART to C/Q
  USC0(0) &= ~(1UL << UCRXI);
  Serial.swap();
  pinMode(1, OUTPUT);                    // hold USB TX idle HIGH while UART0 is on C/Q:
  digitalWrite(1, HIGH);                 // a floating pin prints garbage on the PC
  delay(2);
  while (Serial.available()) Serial.read();
}

static int readByte(uint32_t timeout_us) {
  uint32_t t0 = micros();
  while (!Serial.available()) {
    if (micros() - t0 > timeout_us) return -1;
  }
  return Serial.read();
}

// Details of the last echo failure, printed with [WEB] STOP.
struct EchoFail { int mc = -1, index = -1, got = -1, want = -1; };
static EchoFail echoFail;
static int echoWrong = 0;      // echo bytes that arrived with a different value

// Our own bytes come back on RX. A missing byte is an error (-3). A wrong value is
// only counted: our echo can read as 0x00 on slow C/Q edges while the GL-V still
// receives the frame. The device reply is checked by its checksum instead.
static int checkEcho(const uint8_t *msg, unsigned n, uint32_t timeout_us) {
  for (unsigned i = 0; i < n; ++i) {
    const int got = readByte(timeout_us);
    if (got < 0) {
      echoFail = {msg[0], int(i), got, msg[i]};
      return -3;
    }
    if (got != msg[i]) {
      if (!echoWrong) echoFail = {msg[0], int(i), got, msg[i]};
      echoWrong++;
    }
  }
  return 0;
}

// ---------------------------------------------------------------- IO-Link checksum
// 8-bit XOR with seed 0x52, then compressed to 6 bits (IO-Link spec, Annex A).
static uint8_t ck6(const uint8_t *d, size_t n) {
  uint8_t c = 0x52;
  for (size_t i = 0; i < n; i++) c ^= d[i];
  auto b = [&](int i) { return (c >> i) & 1; };
  return (uint8_t)(((b(7) ^ b(5) ^ b(3) ^ b(1)) << 5) |
                   ((b(6) ^ b(4) ^ b(2) ^ b(0)) << 4) |
                   ((b(7) ^ b(6)) << 3) |
                   ((b(5) ^ b(4)) << 2) |
                   ((b(3) ^ b(2)) << 1) |
                    (b(1) ^ b(0)));
}

// ---------------------------------------------------------------- wake-up
static void wakeUp(uint32_t comBaud) {
  Serial.updateBaudRate(WAKE_BAUD);
  Serial.write((uint8_t)0x00);           // 80 us HIGH on C/Q
  Serial.flush();
  Serial.updateBaudRate(comBaud);
  delayMicroseconds(625);                // Receive enable and COM3 message delay
  while (Serial.available()) Serial.read();   // drop wake-up echo / noise
}

// ---------------------------------------------------------------- TYPE_0 read
// Reads one Direct Parameter page byte. Returns 0..255, or <0 on error.
//  -1 no answer   -2 bad checksum   -3 echo missing
static int readDirectParam(uint8_t addr, uint32_t baud, uint8_t *cksOut = nullptr) {
  uint8_t msg[2];
  msg[0] = 0x80 | (0x01 << 5) | (addr & 0x1F);   // read | page channel | address
  msg[1] = 0x00;                                  // M-sequence TYPE_0, checksum bits 0
  msg[1] |= ck6(msg, 2);

  while (Serial.available()) Serial.read();
  Serial.write(msg, 2);
  Serial.flush();

  uint32_t bitUs = 1000000UL / baud;
  uint32_t to    = bitUs * 11 * 3 + 300;          // generous: 3 bytes + margin

  if (checkEcho(msg, sizeof(msg), to)) return -3;

  int od  = readByte(to);
  int cks = readByte(to);
  if (od < 0 || cks < 0) return -1;

  uint8_t r[2] = {(uint8_t)od, (uint8_t)(cks & 0xC0)};
  if ((cks & 0x3F) != ck6(r, 2)) return -2;
  if (cksOut) *cksOut = (uint8_t)cks;
  return od;
}


static const uint8_t  CYCLE_CODE  = 0x32;      // MasterCycleTime 0x32 = 50 x 0.1 ms = 5.0 ms
static const uint32_t CYCLE_US    = 5000;
static const int      CYCLES      = 200;       // ~1 s of OPERATE per print
static const uint32_t COM3        = 230400;

// ---------------------------------------------------------------- TYPE_0 write
// returns 0 ok, -1 no answer, -2 bad checksum, -3 echo missing
static int writeDirectParam(uint8_t addr, uint8_t val) {
  uint8_t msg[3] = {(uint8_t)(0x00 | (0x01 << 5) | (addr & 0x1F)), 0x00, val};
  msg[1] |= ck6(msg, 3);
  while (Serial.available()) Serial.read();
  Serial.write(msg, 3);
  Serial.flush();
  if (checkEcho(msg, sizeof(msg), 600)) return -3;
  int cks = readByte(600);
  if (cks < 0) return -1;
  uint8_t r = (uint8_t)(cks & 0xC0);
  if ((cks & 0x3F) != ck6(&r, 1)) return -2;
  return 0;
}

// ---------------------------------------------------------------- PREOPERATE (TYPE_1_2)
// M-sequence capability 0x1D: PREOPERATE code 1 = TYPE_1_2 (2 octets OD, no PD).
// Read:  master MC, CKT           device OD0, OD1, CKS
// Write: master MC, CKT, OD0, OD1 device CKS
static int preopReadMc(uint8_t mc, uint8_t od[2]) {
  uint8_t msg[2] = {mc, 0x40};
  msg[1] |= ck6(msg, 2);
  while (Serial.available()) Serial.read();
  Serial.write(msg, 2);
  Serial.flush();
  if (checkEcho(msg, sizeof(msg), 600)) return -3;
  int a = readByte(600), b = readByte(600), cks = readByte(600);
  if (a < 0 || b < 0 || cks < 0) return -1;
  uint8_t r[3] = {(uint8_t)a, (uint8_t)b, (uint8_t)(cks & 0xC0)};
  if ((cks & 0x3F) != ck6(r, 3)) return -2;
  od[0] = a; od[1] = b;
  return 0;
}

static int preopWriteMc(uint8_t mc, uint8_t v0, uint8_t v1) {
  uint8_t msg[4] = {mc, 0x40, v0, v1};
  msg[1] |= ck6(msg, 4);
  while (Serial.available()) Serial.read();
  Serial.write(msg, 4);
  Serial.flush();
  if (checkEcho(msg, sizeof(msg), 600)) return -3;
  int cks = readByte(600);
  if (cks < 0) return -1;
  uint8_t r = (uint8_t)(cks & 0xC0);
  if ((cks & 0x3F) != ck6(&r, 1)) return -2;
  return 0;
}

static int preopRead(uint8_t addr, uint8_t od[2]) { return preopReadMc(0x80 | 0x20 | (addr & 0x1F), od); }
static int preopWrite(uint8_t addr, uint8_t v0, uint8_t v1) { return preopWriteMc(0x20 | (addr & 0x1F), v0, v1); }

// ISDU in PREOPERATE, 2 OD octets per frame. Same result codes as isduOperate.
static int isduPreop(const uint8_t *req, int len, uint8_t *resp, int &rlen, int &polls) {
  int r = 0;
  for (int i = 0; i < len; i += 2) {
    const uint8_t mc = i ? uint8_t(0x60 | ((i / 2) & 15)) : 0x70;
    r = preopWriteMc(mc, req[i], i + 1 < len ? req[i + 1] : 0);
    if (r) return r;
    delay(5);
  }
  int have = 0, total = 0; uint8_t od[2];
  for (polls = 0; polls < 400; ++polls) {
    const uint8_t mc = have ? uint8_t(0xE0 | ((have / 2) & 15)) : 0xF0;
    r = preopReadMc(mc, od);
    if (r) return r;
    delay(5);
    if (!have) {
      if (od[0] <= 1) continue;
      total = od[0] & 15;
      if (total == 1) total = od[1];
      if (total < 2 || total > 64) { resp[0] = od[0]; resp[1] = od[1]; rlen = 2; return -8; }
    }
    for (int i = 0; i < 2 && have < total; ++i) resp[have++] = od[i];
    if (have < total) continue;
    preopReadMc(0xF1, od);
    delay(5);
    uint8_t x = 0;
    for (int i = 0; i < total; ++i) x ^= resp[i];
    rlen = total;
    return x ? -9 : 0;
  }
  return -8;
}

// ---------------------------------------------------------------- TYPE_2_V cycle
// Master: MC, CKT, PDout[2]   Device: OD[8], PDin[32], CKS (Figure A.14)

static int lastReplyLen = 0;   // bytes received after the echo in the last OPERATE cycle
static uint8_t lastReply[8];   // first reply bytes, for diagnostics

// Read MC:  master MC, CKT, PDout[2]          device OD[8], PDin[32], CKS
// Write MC: master MC, CKT, OD[8], PDout[2]   device PDin[32], CKS
static int operateXfer(uint8_t mc, const uint8_t *odOut, const uint8_t pdout[2], Frame &f) {
  uint8_t msg[12]; int m = 0;
  msg[m++] = mc;
  msg[m++] = 0x80;                      // M-sequence TYPE_2
  if (odOut) { memcpy(msg + m, odOut, 8); m += 8; }
  msg[m++] = pdout[0];
  msg[m++] = pdout[1];
  msg[1] |= ck6(msg, m);

  while (Serial.available()) Serial.read();
  Serial.write(msg, m);
  Serial.flush();
  if (checkEcho(msg, m, 600)) return -3;

  uint8_t buf[80]; int n = 0;
  lastReplyLen = 0;
  int b = readByte(1500);                          // first reply byte
  if (b < 0) return -1;
  buf[n++] = (uint8_t)b;
  while (n < (int)sizeof(buf)) {                   // collect until 300 us of silence
    b = readByte(300);
    if (b < 0) break;
    buf[n++] = (uint8_t)b;
  }
  lastReplyLen = n;
  memcpy(lastReply, buf, min(n, 8));
  const int odIn = odOut ? 0 : 8;
  if (n != odIn + 32 + 1) return -4;               // COM3 TYPE_2_V, code 6
  uint8_t cks = buf[n - 1];
  buf[n - 1] = cks & 0xC0;
  if ((cks & 0x3F) != ck6(buf, n)) return -2;
  f.odLen = odIn;
  if (odIn) memcpy(f.od, buf, 8);
  memcpy(f.pd, buf + odIn, sizeof(f.pd));
  f.cks = cks;
  return 0;
}

static int operateCycle(const uint8_t pdout[2], Frame &f) {
  return operateXfer(0x80 | (0x01 << 5) | 0x02, nullptr, pdout, f);   // idle: read page 0x02
}

// ISDU over the OPERATE on-request channel (8 OD octets per frame). Request must fit in
// one segment. Returns 0 and the response PDU, or <0 (-8 ISDU timeout, -9 ISDU checksum).
struct IsduDbg { int polls = 0, snaps = 0; uint8_t mc[6]; uint8_t od[6][8]; };
static IsduDbg isduDbg;

static int isduOperate(const uint8_t *req, int len, uint8_t *resp, int &rlen) {
  isduDbg = {};
  static const uint8_t pd0[2] = {0, 0};
  Frame f{};
  uint8_t od[8] = {};
  memcpy(od, req, len);
  int r = operateXfer(0x70, od, pd0, f);           // write, ISDU, FlowCtrl START
  if (r) return r;
  int have = 0, total = 0;
  for (int poll = 0; poll < 400; ++poll) {
    delay(CYCLE_US / 1000);
    const uint8_t mc = have ? uint8_t(0xE0 | ((have / 8) & 15)) : 0xF0;
    r = operateXfer(mc, nullptr, pd0, f);
    if (r) return r;
    isduDbg.polls++;
    if (isduDbg.snaps < 6 && (!isduDbg.snaps || memcmp(isduDbg.od[isduDbg.snaps - 1], f.od, 8))) {
      isduDbg.mc[isduDbg.snaps] = mc;
      memcpy(isduDbg.od[isduDbg.snaps++], f.od, 8);
    }
    if (!have) {
      if (f.od[0] <= 1) continue;                  // no service yet / busy
      total = f.od[0] & 15;
      if (total == 1) total = f.od[1];             // extended length
      if (total < 2 || total > 64) return -8;
    }
    for (int i = 0; i < 8 && have < total; ++i) resp[have++] = f.od[i];
    if (have < total) continue;
    delay(CYCLE_US / 1000);
    operateXfer(0xF1, nullptr, pd0, f);            // ISDU idle
    uint8_t x = 0;
    for (int i = 0; i < total; ++i) x ^= resp[i];
    rlen = total;
    return x ? -9 : 0;
  }
  return -8;
}

// Index 101 "Process Data Type": 0 = Type1 (summary), 1 = Type2 (one bit per beam).
static int readPdType() {
  const uint8_t req[3] = {0x93, 101, 0x93 ^ 101};
  uint8_t resp[64]; int n = 0;
  int r = isduOperate(req, 3, resp, n);
  if (r) return r;
  if (resp[0] == 0xC4) return -20;                 // negative response
  if (resp[0] != 0xD3 || n != 3) return -21;
  return resp[1];
}

static int writePdType(uint8_t value) {
  const uint8_t req[4] = {0x14, 101, value, uint8_t(0x14 ^ 101 ^ value)};
  uint8_t resp[64]; int n = 0;
  int r = isduOperate(req, 4, resp, n);
  if (r) return r;
  if (resp[0] == 0x44) return -20;
  if (resp[0] != 0x52) return -21;
  return 0;
}

// ---------------------------------------------------------------- one round
static uint8_t lastPd[32]; static bool havePrev = false;

static const char *why(int err) {
  switch (err) {
    case -1: return "no answer from GL-V";
    case -2: return "bad checksum";
    case -3: return "echo missing (C/Q driver or receiver)";
    case -4: return "wrong reply length";
    case -5: return "Direct Parameter value differs from this GL-V";
    case -6: return "PDin still invalid";
    case -7: return "GL-V raised an event";
    default: return "?";
  }
}

static int  pdType = -1;        // index 101 value, <0 unknown / error
static int  pdTypeWrite = 1;
static int  pdTypeShown = -100;    // result of our write, 1 = not attempted
static bool verbose = false;    // v: hex dump every second instead of the beam view
static bool flipView = false;   // f: show beam 40 on the left
static const int BEAM_CYCLES = 4;    // ~20 ms of OPERATE per beam-view update (low latency for the shelf mapper)

static void showBeams(const Frame &g, bool force);
static bool lastOk = false;     // beam view runs back-to-back only while OPERATE works

// Timing for the host latency mode: period between round starts and the age of the
// PDin sample when its beam line is printed (both microseconds).
static uint32_t roundStartUs = 0, roundPeriodUs = 0, goodAtUs = 0;

static void runRound() {
  { const uint32_t t = micros(); if (roundStartUs) roundPeriodUs = t - roundStartUs; roundStartUs = t; }
  int  stage = 0, err = 0;
  int  ok = 0, bad = 0, pdInvalid = 0, events = 0;
  int  failAddr = -1, failRead = -1;
  int  noReply = 0, firstBadLen = -1, stillStartup = -99;
  uint8_t firstBad[8] = {};
  Frame f{}, good{};
  echoFail = {};
  echoWrong = 0;

  toIOL(COM3);
  static const uint8_t expected[] = {0x1B, 0x1D, 0x11, 0xDF, 0x10, 0x01, 0xFD, 0x00, 0x07, 0xFB};
  // The GL-V can still be in OPERATE from the previous round: then it ignores the
  // wake-up and STARTUP. Try one OPERATE cycle first and continue if it answers.
  const uint8_t pdoutIdle[2] = {0x00, 0x00};
  bool resumed = operateCycle(pdoutIdle, f) == 0;
  if (resumed && pdType < 0) {                     // need PREOPERATE for ISDU: leave OPERATE
    uint8_t fb[8] = {0x5A};                        // MasterCommand Fallback
    operateXfer(0x20, fb, pdoutIdle, f);
    resumed = false;
  }
  echoWrong = 0;
  if (resumed) {
    stage = 4;
  } else {
    delay(CYCLE_US / 1000);
    for (int tries = 0; tries < 8; ++tries) {      // after Fallback the GL-V needs a while
      wakeUp(COM3);
      if (readDirectParam(0x02, COM3) == expected[0]) break;
      delay(300);
    }
    for (unsigned i = 0; i < sizeof(expected); ++i) {
      const int read = readDirectParam(0x02 + i, COM3);
      if (read != expected[i]) {
        err = read < 0 ? read : -5;
        failAddr = 0x02 + i; failRead = read;
        break;
      }
      delayMicroseconds(500);
    }
    if (!err) stage = 1;
  }
  // GL-V ignores DeviceOperate in STARTUP: go STARTUP -> PREOPERATE -> OPERATE.
  // MasterIdent tells the GL-V it talks to an IO-Link V1.1 Master. Without it the GL-V
  // accepts DeviceOperate but never answers TYPE_2_V frames.
  if (stage == 1) {
    err = writeDirectParam(0x00, 0x95);            // MasterIdent
    delay(1);
    if (!err) err = writeDirectParam(0x01, CYCLE_CODE);
    if (!err) stage = 2;
    delay(1);
  }
  if (stage == 2) { err = writeDirectParam(0x00, 0x9A);       if (!err) stage = 3; delay(CYCLE_US / 1000); }  // DevicePreOperate
  if (stage == 3) {
    uint8_t od[2];
    err = preopRead(0x02, od);                     // PREOPERATE check: MinCycleTime
    if (!err && od[0] != 0x1B) { err = -5; failAddr = 0x02; failRead = od[0]; }
    delay(CYCLE_US / 1000);
    if (!err && pdType < 0) {                      // index 101: 0 Type1 -> 1 Type2 (per-beam bits)
      const uint8_t rq[3] = {0x93, 101, 0x93 ^ 101};
      uint8_t resp[64]; int n = 0, polls = 0;
      int r = isduPreop(rq, 3, resp, n, polls);
      if (!r && resp[0] == 0xD3 && resp[1] == 0) {
        const uint8_t wq[4] = {0x14, 101, 1, uint8_t(0x14 ^ 101 ^ 1)};
        pdTypeWrite = isduPreop(wq, 4, resp, n, polls);
        if (!pdTypeWrite && resp[0] != 0x52) pdTypeWrite = -21;
        r = isduPreop(rq, 3, resp, n, polls);
      }
      pdType = r ? r : (resp[0] == 0xD3 ? resp[1] : -21);
    }
    // DeviceOperate; OD1 repeats MasterCycleTime in case the device writes address 0x01 too
    if (!err) err = preopWrite(0x00, 0x99, CYCLE_CODE);
    if (!err) stage = 4;
    delay(CYCLE_US / 1000);
  }
  if (stage == 4) {
    const uint8_t pdout[2] = {0x00, 0x00};
    const int cycles = verbose ? CYCLES : BEAM_CYCLES;
    uint32_t t = micros();
    for (int i = 0; i < cycles; i++) {
      while ((int32_t)(micros() - t) < 0) {}
      t += CYCLE_US;
      int r = operateCycle(pdout, f);
      if (r == 0) {
        ok++;
        if (f.cks & 0x80) events++;                  // event flag: reported, not serviced
        if (f.cks & 0x40) pdInvalid++;
        else { good = f; goodAtUs = micros(); }
      } else {
        bad++;
        if (!err) { err = r; firstBadLen = lastReplyLen; memcpy(firstBad, lastReply, 8); }
        if (r == -1) noReply++;
      }
      yield();
    }
    if (ok && good.odLen) err = 0;                 // some cycles worked: report data
    if (!ok) stillStartup = readDirectParam(0x02, COM3);   // does it still answer TYPE_0?
  }

  toUSB();
  if (!err && ok == pdInvalid) err = -6;
  const char *st[] = {"STARTUP (read Direct Parameters)", "write MasterIdent / MasterCycleTime",
                      "write DevicePreOperate", "PREOPERATE -> DeviceOperate", "OPERATE"};
  if (err) {
    Serial.printf("\n[OP] STOP at %s: %s (%d)\n", st[stage], why(err), err);
    if (err == -3) {
      Serial.printf("     M-sequence MC 0x%02X, byte %d: ", echoFail.mc, echoFail.index);
      if (echoFail.got < 0) Serial.printf("nothing came back, expected 0x%02X\n", echoFail.want);
      else Serial.printf("got 0x%02X, expected 0x%02X\n", echoFail.got, echoFail.want);
      Serial.println("     Check 24 V / J1, common GND, Q1 and Q3. Type r for the C/Q circuit test.");
    }
    if (err == -5)
      Serial.printf("     address 0x%02X read 0x%02X, expected 0x%02X\n",
                    failAddr, failRead, expected[failAddr - 0x02]);
    if (stage == 0 && failAddr > 0x02 && err != -5)
      Serial.printf("     first %d parameter(s) were fine, failed at address 0x%02X\n", failAddr - 0x02, failAddr);
    if (stage == 4) {
      Serial.printf("     cycles ok %d / bad %d (no reply %d)   PD-invalid %d   event %d\n",
                    ok, bad, noReply, pdInvalid, events);
      if (firstBadLen > 0) {
        Serial.printf("     first bad reply: %d byte(s), expected 41:", firstBadLen);
        for (int i = 0; i < min(firstBadLen, 8); i++) Serial.printf(" %02X", firstBad[i]);
        Serial.println();
      }
      if (stillStartup != -99)
        Serial.printf("     TYPE_0 read of 0x02 afterwards: %d %s\n", stillStartup,
                      stillStartup >= 0 ? "(GL-V still answers TYPE_0: it did not enter OPERATE)"
                                        : "(no TYPE_0 answer either)");
    }
    if (echoWrong && err != -3)
      Serial.printf("     note: %d echo byte(s) read wrong (first got 0x%02X, expected 0x%02X)\n",
                    echoWrong, echoFail.got, echoFail.want);
    Serial.printf("[WEB] STOP %d %d", stage, err);
    if (err == -3)    // MC byte, byte index, received (-1 = nothing), expected
      Serial.printf(" %02X %d %d %02X", echoFail.mc, echoFail.index, echoFail.got, echoFail.want);
    Serial.println();
    havePrev = false;
    lastOk = false;
    return;
  }
  lastOk = true;
  if (pdTypeShown != pdType || pdTypeWrite != 1) {
    pdTypeShown = pdType;
    Serial.printf("\n[ISDU] index 101 (Process Data Type) = %d%s\n", pdType,
                  pdType == 1 ? " (Type2, per-beam bits)" : pdType == 0 ? " (Type1, summary only)" : " (read failed)");
  }
  if (pdTypeWrite != 1) {
    Serial.printf("\n[OP] index 101 write -> Type2: %s (%d), index 101 now %d\n",
                  pdTypeWrite ? "FAILED" : "ok", pdTypeWrite, pdType);
    pdTypeWrite = 1;
  }
  if (!verbose) { showBeams(good, false); memcpy(lastPd, good.pd, 32); havePrev = true; return; }
  Serial.printf("\n[OP] OPERATE ok (%s)   cycles %d / bad %d   PD-invalid %d   OD[0]=0x%02X\n",
                resumed ? "continued" : "new STARTUP", ok, bad, pdInvalid, good.od[0]);
  if (echoWrong)
    Serial.printf("     note: %d echo byte(s) read wrong (first MC 0x%02X byte %d: 0x%02X), replies still passed checksum\n",
                  echoWrong, echoFail.mc, echoFail.index, echoFail.got);
  Serial.println("     PDin (32 bytes, * = changed since last round):");
  for (int i = 0; i < 32; i++) {
    bool ch = havePrev && good.pd[i] != lastPd[i];
    Serial.printf("%s%02X%c", (i % 8 == 0) ? "     " : "", good.pd[i], ch ? '*' : ' ');
    if (i % 8 == 7) Serial.println();
  }
  Serial.print("[WEB] PD ");
  for (uint8_t byte : good.pd) Serial.printf("%02X", unsigned(byte));
  Serial.println();
  memcpy(lastPd, good.pd, 32); havePrev = true;
}

// ---------------------------------------------------------------- beam view
// Type2 PDin (IODD PD_ProcessData2): byte 0..1 status, then 16-bit words, axis 0 = bit 0
// of the word at bytes 2..3. Groups of eight beams start at bytes 3, 2, 5, 4, 7.
// A set bit = light received, clear = blocked. Status bit 240 = OSSD monitor (byte 1 bit 0).
static const int BEAMS = 40;

static bool beamBlocked(const uint8_t *pd, int i) {
  const int at = 2 + 2 * (i / 16) + ((i % 16) < 8 ? 1 : 0);
  return !(pd[at] & (1u << (i % 8)));
}

static void showBeams(const Frame &g, bool force) {
  static uint32_t lastPrint = 0;
  static char lastLine[BEAMS + 1] = {};
  if (pdType != 1) {
    if (force || millis() - lastPrint > 2000) {
      lastPrint = millis();
      Serial.printf("[BEAM] index 101 = %d, not Type2: no per-beam bits. Type1 summary: "
                    "shaded now %u, last shaded beam %u, OSSD %s\n", pdType, g.pd[17], g.pd[2],
                    (g.pd[1] & 1) ? "ON" : "OFF");
    }
    return;
  }
  char line[BEAMS + 1];
  int count = 0, first = 0, last = 0;
  for (int k = 0; k < BEAMS; ++k) {
    const int i = flipView ? BEAMS - 1 - k : k;
    const bool b = beamBlocked(g.pd, i);
    line[k] = b ? '#' : '.';
    if (b) { if (!count) first = i + 1; last = i + 1; count++; }
  }
  line[BEAMS] = 0;
  if (!force && !strcmp(line, lastLine) && millis() - lastPrint < 1000) return;
  lastPrint = millis();
  strcpy(lastLine, line);
  const int lo = min(first, last), hi = max(first, last);
  Serial.printf("[BEAM] %02d |%s| %02d  blocked %2d", flipView ? 40 : 1, line, flipView ? 1 : 40, count);
  if (count) Serial.printf("  beams %d-%d", lo, hi);
  Serial.printf("  OSSD %s%s  rt_us=%u age_us=%u\n", (g.pd[1] & 1) ? "ON " : "OFF",
                (g.pd[1] & 8) ? "  ERROR" : "", unsigned(roundPeriodUs), unsigned(micros() - goodAtUs));
}

// ---------------------------------------------------------------- RAW diagnostic
// Prints RX idle level, then every byte seen after wake-up + one TYPE_0 read of 0x02.
// Drive pin briefly, release, read after 20 us and 500 us. Floating pins keep the level.
static void floatTest(int pin) {
  for (int level : {LOW, HIGH}) {
    pinMode(pin, OUTPUT); digitalWrite(pin, level); delayMicroseconds(5);
    pinMode(pin, INPUT);
    delayMicroseconds(20);  int a = digitalRead(pin);
    delayMicroseconds(480); int b = digitalRead(pin);
    Serial.printf("[FLOAT] GPIO%d driven %d -> released reads %d then %d\n", pin, level, a, b);
  }
  pinMode(pin, INPUT);
}

static void rawDiag() {
  floatTest(13);
  floatTest(15);
  int idleUsb = digitalRead(13);
  pinMode(13, INPUT);
  pinMode(15, OUTPUT); digitalWrite(15, LOW);  delayMicroseconds(100);
  int d7WhenLow = digitalRead(13);
  digitalWrite(15, HIGH); delayMicroseconds(100);
  int d7WhenHigh = digitalRead(13);
  digitalWrite(15, LOW); pinMode(15, INPUT);
  pinMode(15, OUTPUT); digitalWrite(15, HIGH);
  int slow[40]; for (int &v : slow) { delayMicroseconds(50); v = digitalRead(13); }
  digitalWrite(15, LOW);
  int fall[20]; for (int &v : fall) { delayMicroseconds(50); v = digitalRead(13); }
  pinMode(15, INPUT);
  toIOL(COM3);
  uint32_t usc0 = USC0(0);
  int d8uart = digitalRead(15);
  int idle[20]; for (int &v : idle) { v = digitalRead(13); delayMicroseconds(50); }
  uint8_t got[64]; int n = 0;
  Serial.updateBaudRate(WAKE_BAUD);
  Serial.write((uint8_t)0x00);
  Serial.flush();
  Serial.updateBaudRate(COM3);
  uint32_t t = micros();
  while (micros() - t < 625) if (Serial.available() && n < 64) got[n++] = Serial.read();
  int wakeBytes = n;
  uint8_t msg[2] = {0xA2, 0x00}; msg[1] |= ck6(msg, 2);
  Serial.write(msg, 2);
  Serial.flush();
  t = micros();
  while (micros() - t < 3000) if (Serial.available() && n < 64) got[n++] = Serial.read();
  int after[20]; for (int &v : after) { v = digitalRead(13); delayMicroseconds(50); }
  toUSB();
  Serial.printf("\n[RAW] D8 gpio LOW -> D7 %d, D8 gpio HIGH -> D7 %d, USC0 %08X (TXI %d)\n",
                d7WhenLow, d7WhenHigh, usc0, int((usc0 >> UCTXI) & 1));
  Serial.print("[RAW] D8 HIGH 2 ms, D7 every 50 us:");
  for (int v : slow) Serial.print(v);
  Serial.print("  then LOW:");
  for (int v : fall) Serial.print(v);
  Serial.printf("\n[RAW] D8 pad level in UART idle %d\n", d8uart);
  Serial.printf("[RAW] D7 idle before swap %d, idle on IOL:", idleUsb);
  for (int v : idle) Serial.print(v);
  Serial.print("  after:");
  for (int v : after) Serial.print(v);
  Serial.printf("\n[RAW] sent A2 %02X  wake-phase bytes %d, total %d:", msg[1], wakeBytes, n);
  for (int i = 0; i < n; i++) Serial.printf(" %02X", got[i]);
  Serial.println();
  int lows = 0; for (int v : slow) lows += !v;
  if (!lows)
    Serial.println("[RAW] RESULT: FAIL - D8 HIGH never pulls D7 LOW. Q1 -> C/Q -> Q3 path is broken "
                   "(24 V / J1, common GND, Q1, Q3, C/Q wire).");
  else if (n >= 2 && got[wakeBytes] == 0xA2)
    Serial.println("[RAW] RESULT: OK - C/Q echo works.");
  else
    Serial.println("[RAW] RESULT: D7 follows D8, but the UART echo is wrong or missing. Check C/Q edges with a scope.");
}

// ---------------------------------------------------------------- mode-switch diagnostic
// STARTUP -> PREOPERATE -> DeviceOperate, then raw capture of OPERATE frames.
static int rawFrame(const uint8_t *msg, int len, uint8_t *got, int max, uint32_t window_us) {
  while (Serial.available()) Serial.read();
  Serial.write(msg, len);
  Serial.flush();
  int n = 0; uint32_t t = micros();
  while (micros() - t < window_us) if (Serial.available() && n < max) got[n++] = Serial.read();
  return n;
}

static int toOperate(bool ident) {  // STARTUP -> PREOPERATE -> DeviceOperate, 0 when all acked
  uint8_t od[2];
  wakeUp(COM3);
  if (readDirectParam(0x02, COM3) != 0x1B) return -10;  delay(1);
  if (ident && writeDirectParam(0x00, 0x95)) return -15; delay(1);   // MasterIdent
  if (writeDirectParam(0x01, CYCLE_CODE)) return -11;   delay(1);
  if (writeDirectParam(0x00, 0x9A)) return -12;         delay(5);
  if (preopRead(0x02, od)) return -13;                  delay(5);
  if (preopWrite(0x00, 0x99, CYCLE_CODE)) return -14;   delay(5);
  return 0;
}

static void modeDiag() {
  static const uint8_t pd0[2] = {0, 0};
  Frame f{};
  toIOL(COM3);
  // leave OPERATE: MasterCommand Fallback 0x5A to page address 0
  uint8_t od[8] = {0x5A};
  int fb = operateXfer(0x20, od, pd0, f);
  delay(100);
  int a = -99, n = 0, polls = 0, r = -99, rw = -99, n2 = 0, p2 = 0;
  uint8_t resp[64] = {}, resp2[64] = {};
  int still = operateCycle(pd0, f);                  // 0 = still in OPERATE
  int tries = 0;
  for (; tries < 10 && a != 0x1B; ++tries) {
    delay(tries ? 300 : 1);
    wakeUp(COM3);
    a = readDirectParam(0x02, COM3);
  }
  delay(1);
  if (a == 0x1B) {
    writeDirectParam(0x00, 0x95);                    delay(1);
    writeDirectParam(0x01, CYCLE_CODE);              delay(1);
    writeDirectParam(0x00, 0x9A);                    delay(5);
    const uint8_t rq[3] = {0x93, 101, 0x93 ^ 101};
    r = isduPreop(rq, 3, resp, n, polls);
    if (!r && resp[0] == 0xD3 && resp[1] == 0) {
      const uint8_t wq[4] = {0x14, 101, 1, uint8_t(0x14 ^ 101 ^ 1)};
      rw = isduPreop(wq, 4, resp2, n2, p2);
      r = isduPreop(rq, 3, resp, n, polls);
    }
    preopWrite(0x00, 0x99, CYCLE_CODE);              delay(5);
  }
  toUSB();
  Serial.printf("\n[MODE] fallback frame %d, OPERATE cycle after fallback %d, TYPE_0 read %d after %d wake(s)\n", fb, still, a, tries);
  Serial.printf("[MODE] PREOP ISDU read 101: %d, polls %d, PDU:", r, polls);
  for (int i = 0; i < n; i++) Serial.printf(" %02X", resp[i]);
  Serial.printf("\n[MODE] PREOP ISDU write 101=1: %d, polls %d, PDU:", rw, p2);
  for (int i = 0; i < n2; i++) Serial.printf(" %02X", resp2[i]);
  Serial.println();
  if (!r && resp[0] == 0xD3) pdType = resp[1];
}

static bool autoRun = true;     // Serial Monitor mode: one round per second

static void help() {
  Serial.println("Serial Monitor 115200. Commands: p pause/resume, f flip left/right, v hex view, "
                 "t re-read index 101, r C/Q circuit test, x mode-switch test, h help");
  Serial.println("Beam view: beam 01 (cable end) on the left, # = blocked, . = light received");
}

void setup() {
  pinMode(15, INPUT);
  toUSB();
  Serial.println("\nGL-V IO-Link demo master (ESP8266) step 2: OPERATE  -  NON-SAFETY");
  help();
}

void loop() {
  static char command[8] = {};
  static unsigned length = 0;
  static bool overflow = false;
  static uint32_t lastRound = 0;

  if (autoRun && ((!verbose && lastOk) || millis() - lastRound >= 1000)) {
    lastRound = millis();
    runRound();
  }
  if (!Serial.available()) {
    delay(1);
    return;
  }
  const int byte = Serial.read();
  if (length == 0 && (byte == 'p' || byte == 'r' || byte == 'h' || byte == 'x' ||
                      byte == 'v' || byte == 'f' || byte == 't')) {   // single-key commands
    if (byte == 'p') {
      autoRun = !autoRun;
      Serial.println(autoRun ? "\n[CMD] resumed" : "\n[CMD] paused (p to resume)");
    }
    if (byte == 'r') rawDiag();
    if (byte == 'x') modeDiag();
    if (byte == 'h') help();
    if (byte == 'v') { verbose = !verbose; Serial.println(verbose ? "\n[CMD] hex view" : "\n[CMD] beam view"); }
    if (byte == 'f') { flipView = !flipView; Serial.println("\n[CMD] beam order flipped"); }
    if (byte == 't') { pdType = -1; pdTypeShown = -100; Serial.println("\n[CMD] re-read index 101"); }
    return;
  }
  if (byte == '\r') return;
  if (byte != '\n') {
    if (length < sizeof(command) - 1 && byte >= 32 && byte <= 126) {
      command[length++] = char(byte);
    } else {
      overflow = true;
    }
    return;
  }
  command[length] = 0;
  const bool hello = !overflow && !strcmp(command, "HELLO");
  const bool read = !overflow && !strcmp(command, "READ");
  const bool raw = !overflow && !strcmp(command, "RAW");
  length = 0;
  overflow = false;
  if (hello) { autoRun = false; Serial.println("[WEB] GLV OPERATE 1"); }   // web drives READ itself
  if (read) runRound();
  if (raw) rawDiag();
}
