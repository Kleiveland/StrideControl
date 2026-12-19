#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <atomic>
#include <cmath>
#include <cstring>
#include "soc/gpio_struct.h"
#include "Secrets.h"

namespace {

// Verified Sportsmaster T610 + ESP32-S3 pinout
constexpr int PIN_TXS_OE = 2;
constexpr int PIN_MUTE = 45;
constexpr int PIN_ESTOP = 18;
constexpr int PIN_BUZZER = 16;
constexpr int PIN_SPEED_IN = 46;
constexpr int PIN_INCLINE_IN = 14;
constexpr int PIN_SPEED_MINUS = 38;
constexpr int PIN_SPEED_PLUS = 39;
constexpr int PIN_INCLINE_PLUS = 1;
constexpr int PIN_INCLINE_MINUS = 21;
constexpr int PIN_O1[5] = {7, 6, 41, 15, 8};
constexpr int PIN_O2[8] = {5, 42, 10, 9, 12, 11, 3, 13};

// Verified O1/O2 phases and baselines
constexpr uint8_t PHASE_A = 0x0F;
constexpr uint8_t PHASE_B = 0x17;
constexpr uint8_t PHASE_C = 0x1B;
constexpr uint8_t PHASE_D = 0x1D;
constexpr uint8_t PHASE_IDLE = 0x1F;
constexpr uint8_t BASE_ABC = 0x80;
constexpr uint8_t BASE_D = 0xC0;

enum class Btn : uint8_t {
  InstantSpeed, InstantIncline, Enter, Clear,
  Num0, Num1, Num2, Num3, Num4, Num5, Num6, Num7, Num8, Num9,
  SpeedPlus, SpeedMinus, InclinePlus, InclineMinus, Unknown
};

const char* btnName(Btn b) {
  switch (b) {
    case Btn::InstantSpeed: return "instant_speed";
    case Btn::InstantIncline: return "instant_incline";
    case Btn::Enter: return "enter";
    case Btn::Clear: return "clear";
    case Btn::Num0: return "num0";
    case Btn::Num1: return "num1";
    case Btn::Num2: return "num2";
    case Btn::Num3: return "num3";
    case Btn::Num4: return "num4";
    case Btn::Num5: return "num5";
    case Btn::Num6: return "num6";
    case Btn::Num7: return "num7";
    case Btn::Num8: return "num8";
    case Btn::Num9: return "num9";
    case Btn::SpeedPlus: return "speed_plus";
    case Btn::SpeedMinus: return "speed_minus";
    case Btn::InclinePlus: return "incline_plus";
    case Btn::InclineMinus: return "incline_minus";
    default: return "unknown";
  }
}

Btn parseBtn(const String& s) {
  if (s == "InstantSpeed" || s == "instant_speed") return Btn::InstantSpeed;
  if (s == "InstantIncline" || s == "instant_incline") return Btn::InstantIncline;
  if (s == "Enter" || s == "enter") return Btn::Enter;
  if (s == "Clear" || s == "clear") return Btn::Clear;
  if (s == "Num0" || s == "num0") return Btn::Num0;
  if (s == "Num1" || s == "num1") return Btn::Num1;
  if (s == "Num2" || s == "num2") return Btn::Num2;
  if (s == "Num3" || s == "num3") return Btn::Num3;
  if (s == "Num4" || s == "num4") return Btn::Num4;
  if (s == "Num5" || s == "num5") return Btn::Num5;
  if (s == "Num6" || s == "num6") return Btn::Num6;
  if (s == "Num7" || s == "num7") return Btn::Num7;
  if (s == "Num8" || s == "num8") return Btn::Num8;
  if (s == "Num9" || s == "num9") return Btn::Num9;
  if (s == "SpeedPlus" || s == "speed_plus") return Btn::SpeedPlus;
  if (s == "SpeedMinus" || s == "speed_minus") return Btn::SpeedMinus;
  if (s == "InclinePlus" || s == "incline_plus") return Btn::InclinePlus;
  if (s == "InclineMinus" || s == "incline_minus") return Btn::InclineMinus;
  return Btn::Unknown;
}

bool isSwitchBtn(Btn b) {
  return b == Btn::SpeedPlus || b == Btn::SpeedMinus ||
         b == Btn::InclinePlus || b == Btn::InclineMinus;
}

bool isValidPhase(uint8_t v) {
  return v == PHASE_A || v == PHASE_B || v == PHASE_C || v == PHASE_D || v == PHASE_IDLE;
}

uint8_t targetPhase(Btn b) {
  switch (b) {
    case Btn::InstantIncline: case Btn::Clear:
    case Btn::Num1: case Btn::Num4: case Btn::Num5: case Btn::Num7: case Btn::Num8:
      return PHASE_A;
    case Btn::InstantSpeed: case Btn::Enter:
    case Btn::Num0: case Btn::Num2: case Btn::Num3: case Btn::Num6:
      return PHASE_B;
    case Btn::Num9:
      return PHASE_C;
    default: return 0xFF;
  }
}

uint8_t syncPhase(Btn b) { return (b == Btn::Num9) ? PHASE_B : targetPhase(b); }

struct BenchTiming {
  uint16_t instantHoldMs = 50;
  uint16_t firstDigitHoldMs = 120;
  uint16_t digitHoldMs = 82;
  uint16_t enterHoldMs = 82;
  uint16_t clearHoldMs = 82;
  uint16_t postInstantPauseMs = 100;
  uint16_t digitPauseMs = 50;
  uint16_t preEnterPauseMs = 50;
  uint16_t enterPauseMs = 50;
  uint16_t postClearPauseMs = 300;
  uint16_t relayHoldMs = 50;
  uint16_t relayPauseMs = 35;
  uint16_t busToRelayDelayMs = 150;
  uint16_t ackTimeoutMs = 450;
  uint16_t retryCooldownMs = 300;
  uint32_t normalEnvelopeMaxUs = 110000;
  uint32_t eventEndGapUs = 40000;
  uint32_t ackGuardMs = 80;
  uint8_t maxRetries = 1;
};

BenchTiming g_timing{};
portMUX_TYPE g_timingMux = portMUX_INITIALIZER_UNLOCKED;

BenchTiming getTiming() {
  portENTER_CRITICAL(&g_timingMux);
  BenchTiming t = g_timing;
  portEXIT_CRITICAL(&g_timingMux);
  return t;
}

// ---------- Buzzer ISR & Event Ring ----------
struct BuzzerEdge { uint32_t us; uint8_t active; };
struct BuzzerEvent {
  uint32_t seq = 0;
  uint32_t startUs = 0;
  uint32_t endUs = 0;
  uint32_t envUs = 0;
  uint16_t edges = 0;
  uint8_t segs = 0;
};

constexpr size_t EDGE_CAP = 192;
constexpr size_t EVENT_CAP = 32;
volatile BuzzerEdge g_edges[EDGE_CAP]{};
volatile uint16_t g_edgeHead = 0, g_edgeTail = 0;
volatile uint32_t g_droppedEdgesIsr = 0;
portMUX_TYPE g_edgeMux = portMUX_INITIALIZER_UNLOCKED;

BuzzerEvent g_events[EVENT_CAP]{};
uint16_t g_eventHead = 0;
std::atomic<uint32_t> g_eventSeq{0};
std::atomic<uint32_t> g_droppedEdges{0};
portMUX_TYPE g_eventMux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR buzzerIsr() {
  const uint32_t now = micros();
  const bool activeLow = (((GPIO.in >> PIN_BUZZER) & 1U) == 0);
  portENTER_CRITICAL_ISR(&g_edgeMux);
  const uint16_t next = (g_edgeHead + 1) % EDGE_CAP;
  if (next == g_edgeTail) {
    g_droppedEdgesIsr++;
  } else {
    g_edges[g_edgeHead].us = now;
    g_edges[g_edgeHead].active = activeLow ? 1 : 0;
    g_edgeHead = next;
  }
  portEXIT_CRITICAL_ISR(&g_edgeMux);
}

bool popEdge(BuzzerEdge& out) {
  bool ok = false;
  uint32_t lost = 0;
  portENTER_CRITICAL(&g_edgeMux);
  if (g_edgeTail != g_edgeHead) {
    out.us = g_edges[g_edgeTail].us;
    out.active = g_edges[g_edgeTail].active;
    g_edgeTail = (g_edgeTail + 1) % EDGE_CAP;
    ok = true;
  }
  lost = g_droppedEdgesIsr;
  g_droppedEdgesIsr = 0;
  portEXIT_CRITICAL(&g_edgeMux);
  if (lost) g_droppedEdges.fetch_add(lost);
  return ok;
}

bool getEventAfter(uint32_t seq, BuzzerEvent& out) {
  if (g_eventSeq.load() <= seq) return false;
  bool found = false;
  uint32_t best = UINT32_MAX;
  portENTER_CRITICAL(&g_eventMux);
  for (const auto& ev : g_events) {
    if (ev.seq > seq && ev.seq < best) { best = ev.seq; out = ev; found = true; }
  }
  portEXIT_CRITICAL(&g_eventMux);
  return found;
}

void buzzerTask(void*) {
  bool envOpen = false, segOpen = false;
  uint32_t envStart = 0, segStart = 0, lastEnd = 0, seq = 0;
  uint16_t rawEdges = 0;
  uint8_t segs = 0;
  for (;;) {
    BuzzerEdge e{};
    while (popEdge(e)) {
      rawEdges++;
      if (e.active) {
        if (!envOpen) { envOpen = true; envStart = e.us; lastEnd = 0; rawEdges = 1; segs = 0; }
        if (!segOpen) { segOpen = true; segStart = e.us; }
      } else if (envOpen && segOpen) {
        if ((e.us - segStart) >= 1000) { lastEnd = e.us; segs++; }
        segOpen = false;
      }
    }
    const uint32_t gapUs = getTiming().eventEndGapUs;
    const uint32_t now = micros();
    if (envOpen && !segOpen && lastEnd && (now - lastEnd) >= gapUs) {
      BuzzerEvent ev{};
      ev.seq = ++seq; ev.startUs = envStart; ev.endUs = lastEnd;
      ev.envUs = lastEnd - envStart; ev.edges = rawEdges; ev.segs = segs;
      portENTER_CRITICAL(&g_eventMux);
      g_events[g_eventHead] = ev;
      g_eventHead = (g_eventHead + 1) % EVENT_CAP;
      portEXIT_CRITICAL(&g_eventMux);
      g_eventSeq.store(ev.seq);
      envOpen = false; lastEnd = 0; rawEdges = 0; segs = 0;
    } else if (envOpen && !segOpen && !lastEnd && (now - envStart) >= gapUs) {
      envOpen = false; rawEdges = 0; segs = 0;
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

// ---------- Log Ring ----------
struct LogRow {
  uint32_t tsMs;
  char btn[20];
  char outcome[20];
  uint16_t holdMs;
  uint32_t envUs;
  uint32_t latUs;
  uint16_t edg;
  uint8_t seg;
  uint8_t att;
  char note[40];
};
constexpr size_t LOG_CAP = 32;
LogRow g_logs[LOG_CAP]{};
size_t g_logHead = 0, g_logCount = 0;
portMUX_TYPE g_logMux = portMUX_INITIALIZER_UNLOCKED;

void addLog(const char* btn, const char* outcome, uint16_t holdMs, uint32_t envUs,
            uint32_t latUs, uint16_t edg, uint8_t seg, uint8_t att, const char* note) {
  LogRow r{};
  r.tsMs = millis();
  strlcpy(r.btn, btn ? btn : "", sizeof(r.btn));
  strlcpy(r.outcome, outcome ? outcome : "", sizeof(r.outcome));
  r.holdMs = holdMs; r.envUs = envUs; r.latUs = latUs; r.edg = edg; r.seg = seg; r.att = att;
  strlcpy(r.note, note ? note : "", sizeof(r.note));
  portENTER_CRITICAL(&g_logMux);
  g_logs[g_logHead] = r;
  g_logHead = (g_logHead + 1) % LOG_CAP;
  if (g_logCount < LOG_CAP) g_logCount++;
  portEXIT_CRITICAL(&g_logMux);
}

// ---------- Low-level O1 / O2 Bus ----------
struct PhaseTracker {
  uint8_t lastRaw = 0xFF;
  uint8_t valid = 0xFF;
  uint32_t validStartUs = 0;
  uint32_t lastChangeMs = 0;
};

inline void readAtomic(uint8_t& o1, uint8_t& o2) {
  const uint32_t in0 = GPIO.in;
  const uint32_t in1 = GPIO.in1.val;
  o1 = 0; o2 = 0;
  for (uint8_t i = 0; i < 5; ++i) {
    const int p = PIN_O1[i];
    if (p < 32 ? ((in0 >> p) & 1U) : ((in1 >> (p - 32)) & 1U)) o1 |= (1U << i);
  }
  for (uint8_t i = 0; i < 8; ++i) {
    const int p = PIN_O2[i];
    if (p < 32 ? ((in0 >> p) & 1U) : ((in1 >> (p - 32)) & 1U)) o2 |= (1U << i);
  }
}

inline void setO2Output(bool out) {
  uint32_t m0 = 0, m1 = 0;
  for (int p : PIN_O2) { if (p < 32) m0 |= (1UL << p); else m1 |= (1UL << (p - 32)); }
  if (out) { if (m1) GPIO.enable1_w1ts.val = m1; if (m0) GPIO.enable_w1ts = m0; }
  else     { if (m1) GPIO.enable1_w1tc.val = m1; if (m0) GPIO.enable_w1tc = m0; }
}

inline void driveO2(uint8_t val, uint8_t& last) {
  if (val == last) return;
  uint32_t s0 = 0, c0 = 0, s1 = 0, c1 = 0;
  for (uint8_t b = 0; b < 8; ++b) {
    const int p = PIN_O2[b];
    const bool hi = (val >> b) & 1U;
    if (p < 32) (hi ? s0 : c0) |= (1UL << p);
    else        (hi ? s1 : c1) |= (1UL << (p - 32));
  }
  if (c1) GPIO.out1_w1tc.val = c1;
  if (c0) GPIO.out_w1tc = c0;
  if (s1) GPIO.out1_w1ts.val = s1;
  if (s0) GPIO.out_w1ts = s0;
  last = val;
}

inline uint8_t o2Resp(uint8_t phase, uint32_t ageUs, Btn active) {
  if (phase == PHASE_IDLE) {
    if (ageUs >= 750 && targetPhase(active) == PHASE_A) return o2Resp(PHASE_A, 0, active);
    return (ageUs < 1200) ? 0x00 : 0xFF;
  }
  uint8_t r = (phase == PHASE_D) ? BASE_D : BASE_ABC;
  if (active == Btn::InstantIncline && phase == PHASE_A) r = 0xC0;
  if (active == Btn::Clear          && phase == PHASE_A) r = 0x81;
  if (active == Btn::Num1           && phase == PHASE_A) r = 0x82;
  if (active == Btn::Num4           && phase == PHASE_A) r = 0x84;
  if (active == Btn::Num5           && phase == PHASE_A) r = 0x90;
  if (active == Btn::Num7           && phase == PHASE_A) r = 0x88;
  if (active == Btn::Num8           && phase == PHASE_A) r = 0xA0;
  if (active == Btn::InstantSpeed   && phase == PHASE_B) r = 0xC0;
  if (active == Btn::Enter          && phase == PHASE_B) r = 0x88;
  if (active == Btn::Num0           && phase == PHASE_B) r = 0xA0;
  if (active == Btn::Num2           && phase == PHASE_B) r = 0x90;
  if (active == Btn::Num3           && phase == PHASE_B) r = 0x84;
  if (active == Btn::Num6           && phase == PHASE_B) r = 0x82;
  if (active == Btn::Num9 && (phase == PHASE_B || phase == PHASE_C)) r = 0x81;
  return r;
}

inline bool updateTracker(PhaseTracker& tr) {
  uint8_t raw = 0, ign = 0;
  readAtomic(raw, ign);
  if (raw == tr.lastRaw) return false;
  tr.lastRaw = raw;
  if (!isValidPhase(raw)) return false;
  tr.valid = raw; tr.validStartUs = micros(); tr.lastChangeMs = millis();
  return true;
}

bool waitFreshPhase(PhaseTracker& tr, uint8_t target, uint32_t timeoutMs, uint8_t& last) {
  const uint32_t st = millis();
  bool left = (tr.valid != target);
  while (millis() - st < timeoutMs) {
    const bool ch = updateTracker(tr);
    if (isValidPhase(tr.lastRaw) && tr.lastRaw != target) left = true;
    if (ch && left && tr.valid == target) return true;
    if (isValidPhase(tr.valid)) driveO2(o2Resp(tr.valid, micros() - tr.validStartUs, Btn::Unknown), last);
  }
  return false;
}

void maintainBaseline(PhaseTracker& tr, uint8_t& last, uint16_t ms) {
  const uint32_t st = millis();
  while (millis() - st < ms) {
    updateTracker(tr);
    if (isValidPhase(tr.valid)) driveO2(o2Resp(tr.valid, micros() - tr.validStartUs, Btn::Unknown), last);
  }
}

bool acquireBus(PhaseTracker& tr, uint8_t& last) {
  uint8_t o1 = 0, o2 = 0;
  readAtomic(o1, o2);
  tr.lastRaw = o1;
  const uint32_t st = millis();
  bool sync = false;
  while (millis() - st < 30) { if (updateTracker(tr)) { sync = true; break; } }
  if (!sync) return false;
  last = o2;
  if (!waitFreshPhase(tr, PHASE_IDLE, 30, last)) return false;
  const uint8_t base = o2Resp(tr.valid, micros() - tr.validStartUs, Btn::Unknown);
  last = ~base; driveO2(base, last);
  digitalWrite(PIN_MUTE, LOW);
  delayMicroseconds(50);
  setO2Output(true);
  return true;
}

void releaseBus() {
  setO2Output(false);
  delayMicroseconds(50);
  digitalWrite(PIN_MUTE, HIGH);
}

enum class AckResult { Ok, NoResp, Long, Multi, Err };
const char* ackName(AckResult r) {
  switch (r) {
    case AckResult::Ok: return "OK";
    case AckResult::NoResp: return "NO_RESP";
    case AckResult::Long: return "LONG";
    case AckResult::Multi: return "MULTI";
    default: return "ERR";
  }
}

AckResult pressBusKey(PhaseTracker& tr, uint8_t& last, Btn b, uint16_t holdMs,
                      const BenchTiming& cfg, uint8_t att, const char* note) {
  const uint8_t tgt = targetPhase(b);
  if (tgt == 0xFF) return AckResult::Err;
  if (!waitFreshPhase(tr, syncPhase(b), 40, last)) {
    addLog(btnName(b), "PHASE_TO", holdMs, 0, 0, 0, 0, att, note);
    return AckResult::Err;
  }
  const uint32_t seqBefore = g_eventSeq.load();
  const uint32_t dropBefore = g_droppedEdges.load();
  const uint32_t startUs = micros();
  const uint32_t startMs = millis();
  bool relPend = false;

  while (true) {
    const uint8_t prev = tr.valid;
    const bool ch = updateTracker(tr);
    if (millis() - tr.lastChangeMs > 35) {
      addLog(btnName(b), "WDT", holdMs, 0, 0, 0, 0, att, note);
      return AckResult::Err;
    }
    if (millis() - startMs >= holdMs) relPend = true;
    if (relPend && ch && prev == tgt && tr.valid != tgt) break;
    if (isValidPhase(tr.valid)) driveO2(o2Resp(tr.valid, micros() - tr.validStartUs, b), last);
  }
  if (isValidPhase(tr.valid)) driveO2(o2Resp(tr.valid, micros() - tr.validStartUs, Btn::Unknown), last);

  // Wait for buzzer ACK
  uint32_t seenSeq = seqBefore;
  const uint32_t deadline = millis() + cfg.ackTimeoutMs + cfg.retryCooldownMs;
  uint32_t firstMs = 0;
  AckResult res = AckResult::NoResp;
  uint32_t envUs = 0, latUs = 0;
  uint16_t edg = 0; uint8_t seg = 0; uint8_t evCnt = 0;

  while (static_cast<int32_t>(deadline - millis()) > 0) {
    updateTracker(tr);
    if (isValidPhase(tr.valid)) driveO2(o2Resp(tr.valid, micros() - tr.validStartUs, Btn::Unknown), last);
    if (g_droppedEdges.load() != dropBefore) { res = AckResult::Err; break; }
    BuzzerEvent ev{};
    while (getEventAfter(seenSeq, ev)) {
      seenSeq = ev.seq;
      if (static_cast<int32_t>(ev.startUs - startUs) < 0) continue;
      if (evCnt == 0) {
        latUs = ev.startUs - startUs; envUs = ev.envUs; edg = ev.edges; seg = ev.segs;
        firstMs = millis();
      }
      evCnt++;
      if (evCnt > 1 || ev.segs >= 2) { res = AckResult::Multi; break; }
      res = (ev.envUs > cfg.normalEnvelopeMaxUs) ? AckResult::Long : AckResult::Ok;
    }
    if (res == AckResult::Multi) break;
    if ((res == AckResult::Ok || res == AckResult::Long) && firstMs && (millis() - firstMs) >= cfg.ackGuardMs) break;
  }
  addLog(btnName(b), ackName(res), holdMs, envUs, latUs, edg, seg, att, note);
  return res;
}

void pulseX4(Btn b, uint16_t holdMs, uint16_t pauseMs, const char* note) {
  int pin = PIN_SPEED_PLUS;
  if (b == Btn::SpeedMinus) pin = PIN_SPEED_MINUS;
  else if (b == Btn::InclinePlus) pin = PIN_INCLINE_PLUS;
  else if (b == Btn::InclineMinus) pin = PIN_INCLINE_MINUS;
  digitalWrite(pin, LOW);
  vTaskDelay(pdMS_TO_TICKS(holdMs));
  digitalWrite(pin, HIGH);
  vTaskDelay(pdMS_TO_TICKS(pauseMs));
  addLog(btnName(b), "X4_OK", holdMs, 0, 0, 0, 0, 1, note);
}

// ---------- Worker Queue (Core 1) ----------
struct BenchJob {
  bool isSpeed = false;
  float speedKmh = 0.0f;
  Btn singleBtn = Btn::Unknown;
};
QueueHandle_t g_jobQueue = nullptr;
std::atomic<bool> g_busy{false};

AckResult pressWithRetry(PhaseTracker& tr, uint8_t& last, Btn b, uint16_t holdMs,
                         const BenchTiming& cfg, const char* note) {
  AckResult r = AckResult::NoResp;
  for (uint8_t att = 1; att <= cfg.maxRetries + 1; ++att) {
    if (att > 1) maintainBaseline(tr, last, cfg.retryCooldownMs);
    r = pressBusKey(tr, last, b, holdMs, cfg, att, note);
    if (r != AckResult::NoResp) break;
  }
  return r;
}

void runSpeedJob(float speedKmh) {
  const BenchTiming cfg = getTiming();
  const float clamped = std::max(0.8f, std::min(25.0f, speedKmh));
  const int base = std::max(1, std::min(25, static_cast<int>(std::round(clamped))));
  const int tenths = static_cast<int>(std::round((clamped - base) * 10.0f));
  char note[40];
  snprintf(note, sizeof(note), "SetSpeed %.1f (base=%d d=%+d)", clamped, base, tenths);

  PhaseTracker tr{};
  uint8_t last = 0xFF;
  if (!acquireBus(tr, last)) {
    releaseBus();
    addLog("bus", "SYNC_FAIL", 0, 0, 0, 0, 0, 0, note);
    return;
  }

  // 1. InstantSpeed
  if (pressWithRetry(tr, last, Btn::InstantSpeed, cfg.instantHoldMs, cfg, note) != AckResult::Ok) {
    releaseBus();
    return;
  }
  maintainBaseline(tr, last, cfg.postInstantPauseMs);

  // 2. Digits (with CLR recovery if MULTI/LONG)
  char ds[4]{};
  snprintf(ds, sizeof(ds), "%d", base);
  const size_t dlen = strlen(ds);
  bool digitsOk = false;
  for (int restart = 0; restart <= 2 && !digitsOk; ++restart) {
    bool ok = true;
    for (size_t i = 0; i < dlen; ++i) {
      const Btn db = static_cast<Btn>(static_cast<uint8_t>(Btn::Num0) + (ds[i] - '0'));
      const uint16_t h = (i == 0) ? cfg.firstDigitHoldMs : cfg.digitHoldMs;
      const uint16_t p = (i + 1 == dlen) ? cfg.preEnterPauseMs : cfg.digitPauseMs;
      const AckResult r = pressWithRetry(tr, last, db, h, cfg, note);
      if (r != AckResult::Ok) {
        ok = false;
        if (r == AckResult::Multi || r == AckResult::Long) {
          pressBusKey(tr, last, Btn::Clear, cfg.clearHoldMs, cfg, 1, "CLR recovery");
          maintainBaseline(tr, last, cfg.postClearPauseMs);
        }
        break;
      }
      maintainBaseline(tr, last, p);
    }
    if (ok) digitsOk = true;
  }

  if (!digitsOk) { releaseBus(); return; }

  // 3. Enter
  const AckResult er = pressWithRetry(tr, last, Btn::Enter, cfg.enterHoldMs, cfg, note);
  if (er == AckResult::Ok) maintainBaseline(tr, last, cfg.enterPauseMs);
  waitFreshPhase(tr, PHASE_IDLE, 35, last);
  releaseBus();
  if (er != AckResult::Ok) return;

  // 4. Decimal pulses via X4
  if (tenths != 0) {
    vTaskDelay(pdMS_TO_TICKS(cfg.busToRelayDelayMs));
    const Btn rb = (tenths > 0) ? Btn::SpeedPlus : Btn::SpeedMinus;
    for (int i = 0; i < std::abs(tenths); ++i) {
      pulseX4(rb, cfg.relayHoldMs, cfg.relayPauseMs, note);
    }
  }
}

void runButtonJob(Btn b) {
  const BenchTiming cfg = getTiming();
  if (isSwitchBtn(b)) {
    pulseX4(b, cfg.relayHoldMs, cfg.relayPauseMs, "Single X4");
    return;
  }
  PhaseTracker tr{};
  uint8_t last = 0xFF;
  if (!acquireBus(tr, last)) {
    releaseBus();
    addLog(btnName(b), "SYNC_FAIL", 0, 0, 0, 0, 0, 0, "Single");
    return;
  }
  uint16_t h = cfg.digitHoldMs;
  if (b == Btn::InstantSpeed || b == Btn::InstantIncline) h = cfg.instantHoldMs;
  else if (b == Btn::Enter) h = cfg.enterHoldMs;
  else if (b == Btn::Clear) h = cfg.clearHoldMs;
  pressWithRetry(tr, last, b, h, cfg, "Single");
  waitFreshPhase(tr, PHASE_IDLE, 35, last);
  releaseBus();
}

void workerTask(void*) {
  BenchJob job{};
  for (;;) {
    if (xQueueReceive(g_jobQueue, &job, portMAX_DELAY) == pdTRUE) {
      g_busy.store(true);
      if (job.isSpeed) runSpeedJob(job.speedKmh);
      else runButtonJob(job.singleBtn);
      g_busy.store(false);
    }
  }
}

// ---------- Web Server (Core 0) ----------
WebServer g_server(80);

const char kHtml[] PROGMEM = R"HTML(<!doctype html>
<html lang="no"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>StrideControl – Enkel Speed & O1/O2 Test</title>
<style>
body{font-family:system-ui,sans-serif;margin:16px;background:#f7f8fa;color:#1b2430;max-width:1100px}
h1{font-size:19px;margin:0 0 12px} h2{font-size:14px;margin:0 0 8px}
.card{background:#fff;border:1px solid #d8dee6;border-radius:6px;padding:12px 14px;margin-bottom:12px}
.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin-bottom:8px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(230px,1fr));gap:10px}
input[type=number]{width:76px;padding:5px 7px;border:1px solid #c6cfd9;border-radius:4px;font-family:monospace}
button{padding:6px 11px;border:1px solid #c6cfd9;border-radius:4px;background:#fff;cursor:pointer;font-size:13px}
button.pri{background:#0b66c3;color:#fff;border-color:#0b66c3} button:hover{filter:brightness(.96)}
.mono{font-family:ui-monospace,Consolas,monospace;font-size:12px}
.ok{color:#0a7d32;font-weight:600} .bad{color:#c62828;font-weight:600}
table{width:100%;border-collapse:collapse;font-size:12px}
th,td{border-bottom:1px solid #e6ebf1;padding:5px 7px;text-align:left}
th{background:#f3f5f8}
pre{background:#f6f8fa;border:1px solid #d8dee6;padding:8px;max-height:220px;overflow:auto;font-size:11px;margin:6px 0 0}
</style></head><body>
<h1>StrideControl – Enkel Speed &amp; O1/O2 Testbenk</h1>

<div class="card">
  <h2>1. Skriv fart (heltall + desimaler)</h2>
  <div class="row">
    <input id="spd" type="number" step="0.1" min="0.8" max="25.0" value="12.4">
    <button class="pri" onclick="sendSpeed()">Send fart</button>
    <button onclick="sendSpeed(5.0)">5.0</button>
    <button onclick="sendSpeed(11.1)">11.1</button>
    <button onclick="sendSpeed(11.3)">11.3</button>
    <button onclick="sendSpeed(12.2)">12.2</button>
    <button onclick="sendSpeed(12.4)">12.4</button>
    <button onclick="sendSpeed(13.3)">13.3</button>
    <button onclick="sendSpeed(14.4)">14.4</button>
    <button onclick="sendSpeed(15.0)">15.0</button>
    <button onclick="sendSpeed(15.5)">15.5</button>
    <span id="msg" class="mono"></span>
  </div>
  <div class="row">
    <button onclick="sendBtn('InstantSpeed')">Inst. Speed</button>
    <button onclick="sendBtn('Num1')">1</button><button onclick="sendBtn('Num2')">2</button>
    <button onclick="sendBtn('Num3')">3</button><button onclick="sendBtn('Num4')">4</button>
    <button onclick="sendBtn('Num5')">5</button><button onclick="sendBtn('Num6')">6</button>
    <button onclick="sendBtn('Num7')">7</button><button onclick="sendBtn('Num8')">8</button>
    <button onclick="sendBtn('Num9')">9</button><button onclick="sendBtn('Num0')">0</button>
    <button onclick="sendBtn('Enter')">Enter</button><button onclick="sendBtn('Clear')">CLR</button>
    <button onclick="sendBtn('SpeedMinus')">Speed −</button><button onclick="sendBtn('SpeedPlus')">Speed +</button>
    <button onclick="sendBtn('InclineMinus')">Inc −</button><button onclick="sendBtn('InclinePlus')">Inc +</button>
  </div>
</div>

<div class="card">
  <h2>2. Live Timing (endres umiddelbart i RAM)</h2>
  <div class="grid mono">
    <div>
      <div>Første siffer <input id="t_firstDigitHoldMs" type="number"> ms</div>
      <div>Øvrige sifre  <input id="t_digitHoldMs" type="number"> ms</div>
      <div>Enter hold    <input id="t_enterHoldMs" type="number"> ms</div>
      <div>Instant hold  <input id="t_instantHoldMs" type="number"> ms</div>
    </div>
    <div>
      <div>Etter Instant <input id="t_postInstantPauseMs" type="number"> ms</div>
      <div>Mellom sifre  <input id="t_digitPauseMs" type="number"> ms</div>
      <div>Før Enter     <input id="t_preEnterPauseMs" type="number"> ms</div>
      <div>X4 hold/pause <input id="t_relayHoldMs" type="number"> / <input id="t_relayPauseMs" type="number"> ms</div>
    </div>
    <div>
      <div>Maks pip (µs) <input id="t_normalEnvelopeMaxUs" type="number" step="1000"></div>
      <div>ACK timeout   <input id="t_ackTimeoutMs" type="number"> ms</div>
      <div>Retries       <input id="t_maxRetries" type="number" min="0" max="5"></div>
      <div style="margin-top:6px"><button class="pri" onclick="saveTiming()">Lagre live</button> <button onclick="poll(true)">Les</button></div>
    </div>
  </div>
</div>

<div class="card">
  <h2>3. Buss-status (O1 / O2 / X1 / X2 / X4)</h2>
  <div class="row">
    <button onclick="poll(false)">Oppdater nå</button>
    <button onclick="capture()">Fang O1/O2 (40 ms)</button>
    <span id="busTop" class="mono"></span>
  </div>
  <div class="grid mono">
    <div id="o1Box"></div>
    <div id="o2Box"></div>
    <div id="ioBox"></div>
  </div>
  <pre id="capOut" style="display:none"></pre>
</div>

<div class="card">
  <div class="row" style="justify-content:space-between">
    <h2>4. Buzzer &amp; Tastelogg (siste 32)</h2>
    <button onclick="clearLog()">Tøm logg</button>
  </div>
  <table>
    <thead><tr><th>Tid</th><th>Tast</th><th>Hold</th><th>Utfall</th><th>Pip (ms)</th><th>Lat (ms)</th><th>Edg</th><th>Seg</th><th>Att</th><th>Notat</th></tr></thead>
    <tbody id="logBody"></tbody>
  </table>
</div>

<script>
const $=id=>document.getElementById(id);
const TKEYS=['firstDigitHoldMs','digitHoldMs','enterHoldMs','instantHoldMs','postInstantPauseMs','digitPauseMs','preEnterPauseMs','relayHoldMs','relayPauseMs','normalEnvelopeMaxUs','ackTimeoutMs','maxRetries'];
async function sendSpeed(v){
  const val=(v!==undefined)?v:parseFloat($('spd').value);
  $('msg').textContent='Sender '+val.toFixed(1)+' km/t…';
  await fetch('/api/speed?v='+encodeURIComponent(val.toFixed(1)),{method:'POST'});
  setTimeout(()=>poll(false),2600);
}
async function sendBtn(b){
  $('msg').textContent='Sender '+b+'…';
  await fetch('/api/btn?b='+encodeURIComponent(b),{method:'POST'});
  setTimeout(()=>poll(false),900);
}
async function saveTiming(){
  const qs=TKEYS.map(k=>k+'='+encodeURIComponent($('t_'+k).value)).join('&');
  await fetch('/api/timing?'+qs,{method:'POST'});
  $('msg').textContent='Timing oppdatert live!';
  poll(true);
}
async function clearLog(){ await fetch('/api/clearlog',{method:'POST'}); poll(false); }
async function capture(){
  $('capOut').style.display='block'; $('capOut').textContent='Fanger 40 ms…';
  const r=await fetch('/api/capture'); $('capOut').textContent=await r.text();
}
async function poll(fillT){
  try{
    const d=await (await fetch('/api/status')).json();
    $('busTop').textContent='TXS_OE(2)='+d.txsOe+' | MUTE(45)='+d.mute+' | Busy='+(d.busy?1:0)+' | E-Stop(18)='+(d.estop?'AKTIV':'OK');
    $('o1Box').innerHTML='<b>O1</b><br>'+d.o1.map(p=>'O1_'+p.i+' (G'+p.p+'): <b>'+p.v+'</b> tog='+p.t).join('<br>');
    $('o2Box').innerHTML='<b>O2</b><br>'+d.o2.map(p=>'O2_'+p.i+' (G'+p.p+'): <b>'+p.v+'</b> tog='+p.t).join('<br>');
    $('ioBox').innerHTML='<b>Sensorer &amp; X4</b><br>Speed(46): '+d.spd+' tog='+d.spdT+'<br>Incline(14): '+d.inc+' tog='+d.incT+'<br>Buzzer(16): '+d.buz+' tog='+d.buzT+'<br>X4 S-/S+/I+/I-: '+d.x4.join('/');
    if(fillT&&d.timing){ TKEYS.forEach(k=>{ if($('t_'+k)) $('t_'+k).value=d.timing[k]; }); }
    $('logBody').innerHTML=(d.logs||[]).slice().reverse().map(r=>
      '<tr><td class="mono">'+r.ts+'</td><td class="mono"><b>'+r.btn+'</b></td><td class="mono">'+r.h+'ms</td>'
      +'<td class="mono '+(r.out==='OK'||r.out==='X4_OK'?'ok':'bad')+'">'+r.out+'</td>'
      +'<td class="mono">'+(r.env/1000).toFixed(2)+'</td><td class="mono">'+(r.lat/1000).toFixed(1)+'</td>'
      +'<td class="mono">'+r.edg+'</td><td class="mono">'+r.seg+'</td><td class="mono">'+r.att+'</td>'
      +'<td class="mono">'+r.note+'</td></tr>'
    ).join('');
  }catch(e){}
}
poll(true); setInterval(()=>poll(false),1500);
</script></body></html>)HTML";

void handleStatus() {
  static constexpr int kWatch[16] = {7, 6, 41, 15, 8, 5, 42, 10, 9, 12, 11, 3, 13, 46, 14, 16};
  uint8_t prev[16]{}; uint16_t tog[16]{};
  for (int i = 0; i < 16; ++i) prev[i] = digitalRead(kWatch[i]) ? 1 : 0;
  const uint32_t st = micros();
  while ((micros() - st) < 5000UL) {
    for (int i = 0; i < 16; ++i) {
      const uint8_t cur = digitalRead(kWatch[i]) ? 1 : 0;
      if (cur != prev[i]) { tog[i]++; prev[i] = cur; }
    }
  }
  const BenchTiming t = getTiming();
  String out;
  out.reserve(4096);
  out += "{\"busy\":"; out += g_busy.load() ? "true" : "false";
  out += ",\"txsOe\":"; out += digitalRead(PIN_TXS_OE);
  out += ",\"mute\":"; out += digitalRead(PIN_MUTE);
  out += ",\"estop\":"; out += (digitalRead(PIN_ESTOP) == LOW) ? "true" : "false";
  out += ",\"spd\":"; out += prev[13]; out += ",\"spdT\":"; out += tog[13];
  out += ",\"inc\":"; out += prev[14]; out += ",\"incT\":"; out += tog[14];
  out += ",\"buz\":"; out += prev[15]; out += ",\"buzT\":"; out += tog[15];
  out += ",\"x4\":[";
  out += digitalRead(PIN_SPEED_MINUS); out += ","; out += digitalRead(PIN_SPEED_PLUS); out += ",";
  out += digitalRead(PIN_INCLINE_PLUS); out += ","; out += digitalRead(PIN_INCLINE_MINUS); out += "]";
  out += ",\"o1\":[";
  for (int i = 0; i < 5; ++i) {
    if (i) out += ",";
    out += "{\"i\":"; out += i; out += ",\"p\":"; out += PIN_O1[i];
    out += ",\"v\":"; out += prev[i]; out += ",\"t\":"; out += tog[i]; out += "}";
  }
  out += "],\"o2\":[";
  for (int i = 0; i < 8; ++i) {
    if (i) out += ",";
    out += "{\"i\":"; out += i; out += ",\"p\":"; out += PIN_O2[i];
    out += ",\"v\":"; out += prev[5 + i]; out += ",\"t\":"; out += tog[5 + i]; out += "}";
  }
  out += "],\"timing\":{";
  out += "\"firstDigitHoldMs\":"; out += t.firstDigitHoldMs;
  out += ",\"digitHoldMs\":"; out += t.digitHoldMs;
  out += ",\"enterHoldMs\":"; out += t.enterHoldMs;
  out += ",\"instantHoldMs\":"; out += t.instantHoldMs;
  out += ",\"postInstantPauseMs\":"; out += t.postInstantPauseMs;
  out += ",\"digitPauseMs\":"; out += t.digitPauseMs;
  out += ",\"preEnterPauseMs\":"; out += t.preEnterPauseMs;
  out += ",\"relayHoldMs\":"; out += t.relayHoldMs;
  out += ",\"relayPauseMs\":"; out += t.relayPauseMs;
  out += ",\"normalEnvelopeMaxUs\":"; out += t.normalEnvelopeMaxUs;
  out += ",\"ackTimeoutMs\":"; out += t.ackTimeoutMs;
  out += ",\"maxRetries\":"; out += t.maxRetries;
  out += "},\"logs\":[";

  LogRow snap[LOG_CAP]{};
  size_t n = 0;
  portENTER_CRITICAL(&g_logMux);
  n = g_logCount;
  const size_t start = (g_logHead + LOG_CAP - n) % LOG_CAP;
  for (size_t i = 0; i < n; ++i) snap[i] = g_logs[(start + i) % LOG_CAP];
  portEXIT_CRITICAL(&g_logMux);

  for (size_t i = 0; i < n; ++i) {
    if (i) out += ",";
    char buf[180];
    snprintf(buf, sizeof(buf),
             "{\"ts\":%lu,\"btn\":\"%s\",\"out\":\"%s\",\"h\":%u,\"env\":%lu,\"lat\":%lu,\"edg\":%u,\"seg\":%u,\"att\":%u,\"note\":\"%s\"}",
             static_cast<unsigned long>(snap[i].tsMs), snap[i].btn, snap[i].outcome,
             snap[i].holdMs, static_cast<unsigned long>(snap[i].envUs),
             static_cast<unsigned long>(snap[i].latUs), snap[i].edg, snap[i].seg,
             snap[i].att, snap[i].note);
    out += buf;
  }
  out += "]}";
  g_server.send(200, "application/json", out);
}

void handleCapture() {
  struct Cap { uint32_t dtUs; uint8_t o1; uint8_t o2; };
  Cap caps[48]{};
  size_t n = 0;
  uint8_t prevO1 = 0xFF, prevO2 = 0xFF;
  const uint32_t t0 = micros();
  while ((micros() - t0) < 40000UL && n < 48) {
    uint8_t o1 = 0, o2 = 0;
    readAtomic(o1, o2);
    if (o1 != prevO1 || o2 != prevO2) {
      caps[n++] = {micros() - t0, o1, o2};
      prevO1 = o1; prevO2 = o2;
    }
  }
  String out = "dt_us | O1   | O2\n";
  for (size_t i = 0; i < n; ++i) {
    char line[40];
    snprintf(line, sizeof(line), "%5lu | 0x%02X | 0x%02X\n",
             static_cast<unsigned long>(caps[i].dtUs), caps[i].o1, caps[i].o2);
    out += line;
  }
  g_server.send(200, "text/plain", out);
}

void webTask(void*) {
  g_server.on("/", HTTP_GET, []() { g_server.send_P(200, "text/html; charset=utf-8", kHtml); });
  g_server.on("/service.html", HTTP_GET, []() { g_server.send_P(200, "text/html; charset=utf-8", kHtml); });
  g_server.on("/api/status", HTTP_GET, handleStatus);
  g_server.on("/api/capture", HTTP_GET, handleCapture);
  g_server.on("/api/clearlog", HTTP_POST, []() {
    portENTER_CRITICAL(&g_logMux); g_logHead = 0; g_logCount = 0; portEXIT_CRITICAL(&g_logMux);
    g_server.send(200, "application/json", "{\"ok\":true}");
  });
  g_server.on("/api/speed", HTTP_POST, []() {
    if (!g_server.hasArg("v")) { g_server.send(400, "application/json", "{\"err\":\"missing v\"}"); return; }
    BenchJob j{}; j.isSpeed = true; j.speedKmh = g_server.arg("v").toFloat();
    xQueueSend(g_jobQueue, &j, 0);
    g_server.send(200, "application/json", "{\"ok\":true}");
  });
  g_server.on("/api/btn", HTTP_POST, []() {
    if (!g_server.hasArg("b")) { g_server.send(400, "application/json", "{\"err\":\"missing b\"}"); return; }
    const Btn b = parseBtn(g_server.arg("b"));
    if (b == Btn::Unknown) { g_server.send(400, "application/json", "{\"err\":\"bad btn\"}"); return; }
    BenchJob j{}; j.isSpeed = false; j.singleBtn = b;
    xQueueSend(g_jobQueue, &j, 0);
    g_server.send(200, "application/json", "{\"ok\":true}");
  });
  g_server.on("/api/timing", HTTP_POST, []() {
    portENTER_CRITICAL(&g_timingMux);
    auto u16 = [&](const char* k, uint16_t& dst, uint16_t lo, uint16_t hi) {
      if (g_server.hasArg(k)) dst = std::max(lo, std::min(hi, static_cast<uint16_t>(g_server.arg(k).toInt())));
    };
    u16("firstDigitHoldMs", g_timing.firstDigitHoldMs, 20, 250);
    u16("digitHoldMs", g_timing.digitHoldMs, 20, 250);
    u16("enterHoldMs", g_timing.enterHoldMs, 20, 250);
    u16("instantHoldMs", g_timing.instantHoldMs, 50, 400);
    u16("postInstantPauseMs", g_timing.postInstantPauseMs, 0, 2000);
    u16("digitPauseMs", g_timing.digitPauseMs, 0, 1500);
    u16("preEnterPauseMs", g_timing.preEnterPauseMs, 0, 1500);
    u16("relayHoldMs", g_timing.relayHoldMs, 10, 300);
    u16("relayPauseMs", g_timing.relayPauseMs, 0, 500);
    u16("ackTimeoutMs", g_timing.ackTimeoutMs, 150, 1500);
    if (g_server.hasArg("normalEnvelopeMaxUs")) {
      g_timing.normalEnvelopeMaxUs = std::max<uint32_t>(60000, std::min<uint32_t>(300000, static_cast<uint32_t>(g_server.arg("normalEnvelopeMaxUs").toInt())));
    }
    if (g_server.hasArg("maxRetries")) {
      g_timing.maxRetries = std::min<uint8_t>(5, static_cast<uint8_t>(std::max(0L, g_server.arg("maxRetries").toInt())));
    }
    portEXIT_CRITICAL(&g_timingMux);
    g_server.send(200, "application/json", "{\"ok\":true}");
  });
  g_server.begin();
  for (;;) {
    g_server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

} // namespace

void setup() {
  // Fail-safe GPIO init FIRST
  pinMode(PIN_TXS_OE, OUTPUT); digitalWrite(PIN_TXS_OE, LOW);
  pinMode(PIN_MUTE, OUTPUT); digitalWrite(PIN_MUTE, HIGH);
  pinMode(PIN_SPEED_MINUS, OUTPUT); digitalWrite(PIN_SPEED_MINUS, HIGH);
  pinMode(PIN_SPEED_PLUS, OUTPUT); digitalWrite(PIN_SPEED_PLUS, HIGH);
  pinMode(PIN_INCLINE_PLUS, OUTPUT); digitalWrite(PIN_INCLINE_PLUS, HIGH);
  pinMode(PIN_INCLINE_MINUS, OUTPUT); digitalWrite(PIN_INCLINE_MINUS, HIGH);
  pinMode(PIN_BUZZER, INPUT_PULLUP);
  pinMode(PIN_ESTOP, INPUT_PULLUP);
  pinMode(PIN_SPEED_IN, INPUT);
  pinMode(PIN_INCLINE_IN, INPUT);
  pinMode(4, INPUT);
  for (int p : PIN_O1) pinMode(p, INPUT);
  for (int p : PIN_O2) pinMode(p, INPUT);
  digitalWrite(PIN_TXS_OE, HIGH);

  Serial.begin(115200);
  g_jobQueue = xQueueCreate(16, sizeof(BenchJob));
  attachInterrupt(digitalPinToInterrupt(PIN_BUZZER), buzzerIsr, CHANGE);

  WiFi.mode(WIFI_STA);
  WiFi.setHostname("sportsmaster");
  WiFi.begin(Secrets::WIFI_SSID, Secrets::WIFI_PASS);
  const uint32_t wStart = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - wStart) < 15000) delay(100);
  MDNS.begin("sportsmaster");

  xTaskCreatePinnedToCore(buzzerTask, "BenchBuzzer", 4096, nullptr, 4, nullptr, 0);
  xTaskCreatePinnedToCore(webTask, "BenchWeb", 8192, nullptr, 2, nullptr, 0);
  xTaskCreatePinnedToCore(workerTask, "BenchWorker", 8192, nullptr, 4, nullptr, 1);
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}
