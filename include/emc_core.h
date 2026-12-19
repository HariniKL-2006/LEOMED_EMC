/*
 * =====================================================================
 *  emc_core.h  -  Leo Med NPWT controller, firmware 3.1 (logic unchanged since 3.0)
 *  (2.5: pushAt() handles the 71.6 min wrap of the 32-bit us clock)
 * ---------------------------------------------------------------------
 *  Pure C++ building blocks used by the firmware. Nothing in this file
 *  touches the hardware or Arduino, so the SAME code is
 *    1. compiled into the firmware, and
 *    2. compiled on a PC by host_tests/host_tests.cpp and tested there,
 *    3. tested again on the device by the "selftest" command.
 * 
 *  Contents
 *    1. fnv1a ...................... checksum for RTC-memory records
 *    2. trimmedMeanU16 ............. sort, drop extremes, average
 *    3. PressureRing ............... 4 kHz samples -> 1 ms blocks -> 100 ms window
 *                                    (cancels 1 kHz AM ripple and 50/60 Hz mains)
 *    4. JumpFilter ................. holds a sudden, implausible pressure step
 *    5. RiseDetector ............... vacuum rising while the pump is off = implausible
 *    6. rampUp ..................... pump soft start
 *    7. HbSeqChecker ............... display heartbeat sequence check
 *    8. NexParser .................. Nextion frame parser with sliding resync
 *    9. EventLog ................... small event log that lives in RTC memory
 *   10. runSelfTests ............... the checks used by host tests and "selftest"
 *   11. EndHold (2.2, 2.3) ......... END must be HELD 5 s to stop a therapy
 *                                    2.3: finger must stay ON the button (x and y),
 *                                    a release event cancels at once, enough real
 *                                    answers needed, no popup (progress value only)
 *   12. PageMemory (2.2) ........... page to show again after a display restart
 *   13. RecoveryBudget (2.2) ....... how many soft task restarts are allowed
 *   14. TouchGuard (2.3) ........... drops duplicated touch events and touch
 *                                    events that arrive inside a noise burst
 *   15. Debouncer (2.3) ............ input must be stable N samples to change
 *   16. battBurstsPlausible (2.3) .. battery reading rejected if the bursts
 *                                    are at the ADC rail or spread too far
 *   17. SampleTiming (2.4) ......... sampler overruns, missed samples, repeated overruns
 *       DeadlineMonitor (2.4) ...... task period / missed deadlines
 *   18. LinkRecoveryPlan (2.4) ..... display link recovery steps and their limits
 *   19. ringReadingStrict (3.0) .... full window + coverage check (each 20 ms part)
 *       ringFastMv (3.0) ........... median of the newest blocks: fast over-vacuum path
 *   3.0: a 1 ms block counts only with exactly 4 valid samples (pushAt)
 *   2.4 also: parameter validation (filter, jump, ramp), parser flush of
 *       incomplete frames, TouchGuard retry fix, per-entry event-log check
 * =====================================================================
 */
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

namespace emc {

// ---------------------------------------------------------------------
// 1. FNV-1a 32-bit checksum
// ---------------------------------------------------------------------
inline uint32_t fnv1a(const void* data, uint32_t len) {
  const uint8_t* b = (const uint8_t*)data;
  uint32_t h = 2166136261u;
  while (len--) { h ^= *b++; h *= 16777619u; }
  return h;
}

// ---------------------------------------------------------------------
// 2. Trimmed mean: sort a[0..n-1] (in place), drop `trim` values at each
//    end, average the rest. A short spike lands in the dropped values.
// ---------------------------------------------------------------------
inline void sortU16(uint16_t* a, int n) {          // insertion sort (n <= ~100)
  for (int i = 1; i < n; i++) {
    uint16_t k = a[i]; int j = i - 1;
    while (j >= 0 && a[j] > k) { a[j + 1] = a[j]; j--; }
    a[j + 1] = k;
  }
}

inline float trimmedMeanU16(uint16_t* a, int n, int trim) {
  if (n <= 0) return 0.0f;
  if (2 * trim >= n) trim = (n - 1) / 2;
  sortU16(a, n);
  uint32_t sum = 0;
  for (int i = trim; i < n - trim; i++) sum += a[i];
  return (float)sum / (float)(n - 2 * trim);
}

// ---------------------------------------------------------------------
// 3. PressureRing
//    The sampler adds one sample every 250 us (4 kHz). Every 4 samples
//    (exactly 1 ms = one period of the 1 kHz test modulation) form a
//    "block"; the block average cancels the 1 kHz ripple. The last 100
//    blocks (100 ms = 5 periods of 50 Hz and 6 periods of 60 Hz) form the
//    reading window, so mains ripple cancels too. The reading is a trimmed
//    mean of the blocks, so a burst/ESD spike is dropped.
//    A sample outside [lo, hi] is invalid; a block needs >= 3 valid samples.
// ---------------------------------------------------------------------
static const int PR_SAMPLES_PER_BLOCK = 4;
static const int PR_BLOCKS            = 100;

struct PressureRing {
  uint16_t blk[PR_BLOCKS];      // block averages (mV); 0 = invalid block
  uint16_t head;                // next block to write
  uint16_t filled;              // blocks written so far (max PR_BLOCKS)
  uint32_t acc;                 // running sum of the current block
  uint8_t  nIn, nValid;         // samples in the current block / valid ones
  uint32_t samples;             // total samples (sampler-alive check, rate check)
  uint32_t badSamples;          // total invalid samples
  uint32_t lowSamples;          // 2.3: of these, below lo  (ADC at 0 V: sensor output / wire shorted)
  uint32_t highSamples;         // 2.3: of these, above hi  (ADC saturated: open input, RF / ESD spike)

  uint32_t curBlk;              // 2.4: time slot (ms) of the block being filled (pushAt)
  bool     slotPrimed;
  uint32_t lostBlocks;          // 2.4: whole 1 ms blocks without any sample (timer stalled)

  void reset() { memset(this, 0, sizeof(*this)); }

  // 2.4: close the current block and store it (0 = invalid)
  // 3.0: valid ONLY with exactly 4 samples, all 4 valid. A block with a lost,
  // extra or invalid sample cannot cancel the 1 kHz modulation exactly, so it
  // is not used at all (2.4/2.5 accepted 3 of 4).
  uint32_t partialBlocks;       // 3.0: blocks dropped for not having exactly 4 valid samples
  void closeBlock() {
    uint16_t v = 0;
    if (nIn == PR_SAMPLES_PER_BLOCK && nValid == PR_SAMPLES_PER_BLOCK) {
      v = (uint16_t)((acc + nValid / 2) / nValid);
      if (v == 0) v = 1;
    }
    else if (nIn > 0) partialBlocks++;
    storeBlock(v);
    acc = 0; nIn = 0; nValid = 0;
  }
  void storeBlock(uint16_t v) {
    blk[head] = v;
    head = (uint16_t)((head + 1) % PR_BLOCKS);
    if (filled < PR_BLOCKS) filled++;
  }

  // 2.4: one sample WITH its time (us). The block is chosen by the time, not by
  // counting: every block is exactly one real millisecond (= one period of the
  // 1 kHz test modulation), whatever the timer jitter. A late sample still
  // lands in its own millisecond; a millisecond whose samples were lost
  // becomes an invalid block instead of shifting all later blocks.
  // NOT thread-safe: the firmware calls it inside a spinlock.
  void pushAt(uint16_t mv, uint32_t tUs, uint16_t lo, uint16_t hi) {
    uint32_t b = tUs / 1000u;
    if (!slotPrimed) { slotPrimed = true; curBlk = b; }
    if (b != curBlk) {
      closeBlock();
      uint32_t skipped = b - curBlk - 1;              // whole milliseconds without a sample
      // 2.5: the us clock is 32 bit and wraps every 71.6 min (b jumps back to ~0):
      // that is not a gap. Before, it filled the window with 100 invalid blocks
      // (~60 ms without a reading, pump paused) once every 71.6 minutes.
      if (b < curBlk || skipped > 1000000u) skipped = 0;
      if (skipped > PR_BLOCKS) skipped = PR_BLOCKS;
      for (uint32_t i = 0; i < skipped; i++) { storeBlock(0); lostBlocks++; }
      curBlk = b;
    }
    samples++;
    if (mv >= lo && mv <= hi) { acc += mv; nValid++; }
    else { badSamples++; if (mv < lo) lowSamples++; else highSamples++; }
    if (nIn < 255) nIn++;
  }

  // One sample, blocks by count (used by the PC simulations). NOT thread-safe.
  void push(uint16_t mv, uint16_t lo, uint16_t hi) {
    samples++;
    if (mv >= lo && mv <= hi) { acc += mv; nValid++; }
    else { badSamples++; if (mv < lo) lowSamples++; else highSamples++; }
    if (++nIn < PR_SAMPLES_PER_BLOCK) return;
    uint16_t v = 0;                                   // 0 marks an invalid block
    if (nValid >= PR_SAMPLES_PER_BLOCK - 1) {
      v = (uint16_t)((acc + nValid / 2) / nValid);
      if (v == 0) v = 1;
    }
    blk[head] = v;
    head = (uint16_t)((head + 1) % PR_BLOCKS);
    if (filled < PR_BLOCKS) filled++;
    acc = 0; nIn = 0; nValid = 0;
  }
};

// Reading from a COPY of the ring (copy it under the lock, compute outside).
//   minValid : valid blocks needed (of the filled ones) for a valid reading
//   trimPct  : percent of blocks dropped at EACH end
// Returns false if not enough valid blocks.
// 2.4: filter parameters must be sane; otherwise there is NO reading (the
// firmware then pauses the pump = the safe side), never a wrong reading.
inline bool filterParamsValid(int minValidPct, int trimPct) {
  return minValidPct >= 1 && minValidPct <= 100 && trimPct >= 0 && trimPct < 50;
}

inline bool ringReading(const PressureRing& r, int minValidPct, int trimPct, float* outMv, int* validOut) {
  if (validOut) *validOut = 0;
  if (!filterParamsValid(minValidPct, trimPct) || r.filled > PR_BLOCKS) return false;
  uint16_t tmp[PR_BLOCKS];
  int n = 0;
  int filled = r.filled;
  for (int i = 0; i < filled; i++) if (r.blk[i]) tmp[n++] = r.blk[i];
  if (validOut) *validOut = n;
  if (filled < 20) return false;                      // not enough data yet (first 20 ms after start)
  if (n * 100 < filled * minValidPct) return false;
  int trim = (n * trimPct) / 100;
  *outMv = trimmedMeanU16(tmp, n, trim);
  return true;
}

// 3.0: the reading used by the firmware.
//   - the window must be FULL (100 blocks = 100 ms) - after start-up or a
//     sampler restart there is no reading until 100 ms of data exist;
//   - >= minValidPct of all blocks valid (firmware: 75 %, was 60 %);
//   - AND >= minSegPct valid in EACH 20 ms part (one 50 Hz period): missing
//     blocks bunched in one part would spoil the 50/60 Hz cancellation even
//     if the total looks fine.
// false = no reading (the firmware pauses the pump: the safe side).
inline bool ringReadingStrict(const PressureRing& r, int minValidPct, int trimPct, int minSegPct,
                              float* outMv, int* validOut) {
  if (validOut) *validOut = 0;
  if (!filterParamsValid(minValidPct, trimPct) || minSegPct < 0 || minSegPct > 100) return false;
  if (r.filled != PR_BLOCKS) return false;
  int seg[5] = { 0, 0, 0, 0, 0 };
  for (int k = 0; k < PR_BLOCKS; k++) {                // k = 0 is the oldest block
    int i = (r.head + k) % PR_BLOCKS;
    if (r.blk[i]) seg[k / 20]++;
  }
  for (int g = 0; g < 5; g++) if (seg[g] * 100 < 20 * minSegPct) { if (validOut) *validOut = seg[0]+seg[1]+seg[2]+seg[3]+seg[4]; return false; }
  return ringReading(r, minValidPct, trimPct, outMv, validOut);
}

// 3.0: fast over-vacuum path. Median of the valid blocks among the newest
// nBlocks (1 ms each). A single spike block cannot move a median; a real
// pressure change shows within a few ms. false = fewer than minValid valid.
inline bool ringFastMv(const PressureRing& r, int nBlocks, int minValid, float* outMv) {
  if (nBlocks < 1 || nBlocks > 16 || minValid < 1 || r.filled < nBlocks) return false;
  uint16_t v[16];
  int n = 0;
  for (int k = 1; k <= nBlocks; k++) {
    uint16_t b = r.blk[(r.head + PR_BLOCKS - k) % PR_BLOCKS];
    if (b) v[n++] = b;
  }
  if (n < minValid) return false;
  sortU16(v, n);
  *outMv = (n & 1) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
  return true;
}

// ---------------------------------------------------------------------
// 4. JumpFilter: a reading that jumps more than maxStep from the last
//    accepted value is held (the last value is used) for up to maxHold
//    cycles. If the new level is still there after that, it is real and
//    is accepted. A one-off glitch never reaches the PID.
// ---------------------------------------------------------------------
struct JumpFilter {
  bool primed; float last; uint8_t held;
  void reset() { primed = false; last = 0; held = 0; }
  // 2.4: invalid parameters (maxStep <= 0 / not a number, maxHold > 20 = 1 s)
  // switch the filter off: the reading passes unchanged (never frozen).
  static bool paramsValid(float maxStep, uint8_t maxHold) { return maxStep > 0.0f && maxStep == maxStep && maxHold <= 20; }
  float update(float inst, float maxStep, uint8_t maxHold, bool* wasHeld) {
    if (wasHeld) *wasHeld = false;
    if (!paramsValid(maxStep, maxHold)) { primed = true; last = inst; held = 0; return inst; }
    if (!primed) { primed = true; last = inst; held = 0; return inst; }
    if (fabsf(inst - last) > maxStep && held < maxHold) {
      held++;
      if (wasHeld) *wasHeld = true;
      return last;
    }
    held = 0;
    last = inst;
    return inst;
  }
};

// ---------------------------------------------------------------------
// 5. RiseDetector: with the pump OFF the wound vacuum can only stay or
//    fall (leak). If the reading rises more than riseMmHg above the lowest
//    value since the pump stopped, for confirmMs, the sensor reading is
//    implausible (for example an RF-induced offset). settleMs after the
//    pump stops is ignored (filter delay).
// ---------------------------------------------------------------------
struct RiseDetector {
  float base; uint32_t offMs; uint32_t riseMs; bool alarm;
  void reset() { base = 0; offMs = 0; riseMs = 0; alarm = false; }
  bool update(float vac, bool pumpOff, bool active, uint32_t dtMs,
              float riseMmHg, uint32_t settleMs, uint32_t confirmMs) {
    if (!active || !pumpOff) { offMs = 0; riseMs = 0; alarm = false; base = vac; return false; }
    offMs += dtMs;
    if (offMs <= settleMs) { base = vac; riseMs = 0; return alarm; }
    if (vac < base) base = vac;
    if (vac > base + riseMmHg) riseMs += dtMs; else riseMs = 0;
    alarm = riseMs >= confirmMs;
    return alarm;
  }
};

// ---------------------------------------------------------------------
// 6. Soft start: the effort may rise by at most maxRisePerS per second.
//    Going down (or to OFF) is never limited (safety first).
// ---------------------------------------------------------------------
inline float rampUp(float current, float target, float maxRisePerS, float dtS) {
  if (target <= current) return target;
  // 2.4: invalid rate / time step: no rise at all (safe side: the pump does not speed up)
  if (!(maxRisePerS > 0.0f) || !(dtS > 0.0f) || dtS > 1.0f) return current;
  float lim = current + maxRisePerS * dtS;
  return target < lim ? target : lim;
}

// ---------------------------------------------------------------------
// 7. Heartbeat sequence: the HMI counts 0..99. A gap means heartbeats were
//    lost on the cable; a repeat means a duplicated/corrupted frame.
// ---------------------------------------------------------------------
struct HbSeqChecker {
  int last; uint32_t gaps, repeats;
  void reset() { last = -1; gaps = 0; repeats = 0; }
  void restart() { last = -1; }                      // after a display restart
  // returns 0 = in order, 1 = gap, 2 = repeat
  int check(uint8_t seq) {
    int r = 0;
    if (last >= 0) {
      int expect = (last + 1) % 100;
      if (seq == last) { repeats++; r = 2; }
      else if (seq != expect) { gaps++; r = 1; }
    }
    last = seq;
    return r;
  }
};

// ---------------------------------------------------------------------
// 8. NexParser: Nextion return frames.
//    Every frame type has a known length and ends in FF FF FF, so a frame
//    is accepted only if its FF FF FF is exactly where it must be.
//    If not, the FIRST byte is dropped and the remaining bytes are parsed
//    again (sliding resync). So a touch event that follows noise or a stray
//    "printh" from the HMI is still found, instead of being swallowed.
// ---------------------------------------------------------------------
static const uint8_t NEX_HB_HEAD = 0xA5;

class NexParser {
 public:
  typedef void (*FrameFn)(const uint8_t* f, uint8_t len, void* ctx);
  static const uint8_t MAXLEN = 24;
  uint32_t badBytes;

  void begin(FrameFn fn, void* ctx) { fn_ = fn; ctx_ = ctx; badBytes = 0; incomplete = 0; resyncs = 0; lastByteMs_ = 0; reset(); }
  uint32_t incomplete;       // 2.4: partial frames dropped after the line went quiet
  uint32_t resyncs;          // 2.4: frames that did not end in FF FF FF where expected

  void reset() { len_ = 0; need_ = 0; ff_ = 0; }

  // 2.4: one byte with its arrival time (ms), for the incomplete-frame check
  void feedAt(uint8_t b, uint32_t nowMs) { lastByteMs_ = nowMs; feed(b); }

  // 2.4: call regularly. If a frame has been incomplete for timeoutMs (no
  // more bytes came), it can never finish: the bytes are re-scanned for a
  // complete frame (e.g. a touch event hidden behind a noise byte) and the
  // rest is dropped. Without this, such a touch waited for the NEXT frame.
  void poll(uint32_t nowMs, uint32_t timeoutMs) {
    if (len_ == 0 || nowMs - lastByteMs_ < timeoutMs) return;
    while (len_ > 0) {
      uint8_t before = len_;
      resync();
      if (len_ >= before) break;
    }
    if (len_ > 0) { badBytes += len_; reset(); }
    incomplete++;
  }

  void feed(uint8_t b) {
    if (len_ == 0) {
      if (!knownHead(b)) { badBytes++; return; }     // noise between frames
      need_ = fixedLength(b);
      ff_ = 0;
    } else if (len_ == 1 && buf_[0] == 0x00) {       // 00 FF FF FF  or  00 00 00 FF FF FF
      need_ = (b == 0x00) ? 6 : 4;
    } else if (len_ == 1 && buf_[0] == NEX_HB_HEAD && b != 0x5A) {   // heartbeat is always A5 5A
      buf_[len_++] = b;
      resync();
      return;
    }
    buf_[len_++] = b;

    if (need_) {                                     // fixed-length frame
      if (len_ < need_) return;
      if (buf_[need_ - 1] == 0xFF && buf_[need_ - 2] == 0xFF && buf_[need_ - 3] == 0xFF) {
        uint8_t n = need_ - 3;
        uint8_t out[MAXLEN];
        memcpy(out, buf_, n);
        reset();
        if (fn_) fn_(out, n, ctx_);
      } else {
        resync();
      }
      return;
    }
    ff_ = (b == 0xFF) ? ff_ + 1 : 0;                 // variable-length frame (0x70 string data)
    if (ff_ >= 3) {
      uint8_t n = len_ - 3;
      uint8_t out[MAXLEN];
      memcpy(out, buf_, n);
      reset();
      if (fn_) fn_(out, n, ctx_);
      return;
    }
    if (len_ >= MAXLEN) resync();
  }

  static bool knownHead(uint8_t b) {
    // Only the frames this firmware uses. 0x67/0x68 (touch x/y, "sendxy") and
    // 0x70 (string data) are never requested, so they are treated as noise:
    // a noise byte that looked like 0x70 would otherwise open a variable-length
    // frame and swallow the next real touch event (found by the host noise test).
    return b <= 0x24 || b == 0x65 || b == 0x66 || b == 0x71 ||
           (b >= 0x86 && b <= 0x89) || b == 0xFD || b == 0xFE || b == NEX_HB_HEAD;
  }

  // Length of a frame including FF FF FF; 0 = variable length.
  static uint8_t fixedLength(uint8_t head) {
    switch (head) {
      case 0x65:        return 7;   // touch event   65 page comp event FF FF FF
      case 0x66:        return 5;   // current page  66 page FF FF FF
      case 0x71:        return 8;   // number        71 b0 b1 b2 b3 FF FF FF (data may contain FF)
      case NEX_HB_HEAD: return 7;   // heartbeat     A5 5A page seq FF FF FF
      case 0x00:        return 4;   // 00 FF FF FF (length fixed after the 2nd byte)
      default:          return 4;   // status / error codes 01..24, 86..89, FD, FE: one byte + FF FF FF
    }
  }

 private:
  void resync() {
    uint8_t rest[MAXLEN];
    uint8_t n = len_ - 1;
    memcpy(rest, buf_ + 1, n);
    badBytes++;                                      // the dropped first byte
    resyncs++;
    reset();
    for (uint8_t i = 0; i < n; i++) feed(rest[i]);   // depth is bounded by MAXLEN
  }
  FrameFn fn_ = 0;
  void*   ctx_ = 0;
  uint8_t buf_[MAXLEN];
  uint8_t len_ = 0, need_ = 0, ff_ = 0;
  uint32_t lastByteMs_ = 0;
};

// ---------------------------------------------------------------------
// 9. EventLog: 64 entries kept in RTC memory. Survives watchdog, panic,
//    brown-out and software resets (lost only at power-off). Used to see
//    what happened during each ESD discharge or RF frequency step.
// ---------------------------------------------------------------------
enum EventType : uint8_t {
  EV_NONE = 0, EV_BOOT, EV_WDT_RESTART, EV_ALARM_ON, EV_ALARM_OFF, EV_SENSOR_FAULT,
  EV_LINK_LOST, EV_LINK_UP, EV_DISPLAY_BOOT, EV_PLAUS_HOLD, EV_PLAUS_RISE, EV_THERAPY_START,
  EV_THERAPY_STOP, EV_EMC_MODE, EV_END_ASKED, EV_END_CANCELLED, EV_TECH_ALARM, EV_MUTE,
  EV_SAMPLER_STALL,
  EV_END_HELD, EV_PAGE_RESTORED, EV_TASK_RECOVERED,          // 2.2 (appended: old numbers unchanged)
  // 2.3 (appended)
  EV_BROWNOUT,          // arg: 1 = battery low at boot (real supply problem), 2 = battery OK (dip / ESD / inrush), 0 = unknown
  EV_SAMPLER_RESTART,   // pressure sampler restarted after a stall
  EV_PWM_REINIT,        // pump PWM found wrong (frequency / duty) and set up again
  EV_SETTINGS_BAD,      // arg: 1 = settings checksum wrong, 2 = atmosphere calibration check wrong
  EV_RESUME_BLOCKED,    // therapy NOT resumed after a reset; arg = reason (see RESUME_* in the .ino)
  EV_BATT_LOW,          // arg: battery %, 0xFF = critical
  EV_BATT_INVALID,      // battery reading implausible (ADC rail / too much spread)
  EV_RESOURCE_LOW,      // arg: 1 = heap low, 2 = a task stack low
  EV_TOUCH_REJECTED,    // arg: 1 = duplicate, 2 = inside a noise burst
  EV_SAFE_STATE_FAIL,   // output found not in its safe state at boot / resume (forced safe again)
  // 2.4 (appended)
  EV_SAMPLER_OVERRUN,   // repeated pressure-sampler overruns (arg = overruns in a row)
  EV_DEADLINE_MISS,     // a task started late (arg = watchdog client id)
  EV_PWM_DEVIATION,     // pump PWM frequency (1) or duty (2) read back wrong
  EV_EMC_FAULT,         // a fault while an EMC test mode runs (arg = EMC_FAULT_* code in the .ino)
  EV_FLASH_SLOW,        // a diagnostic flash write delayed the control loop (arg = ms, max 255)
  // 3.0 (appended)
  EV_OVERVAC_FAST,      // fast safety path switched the vacuum pump off (arg = mmHg, max 255)
  EV_BATT_LOW_STOP,     // battery low: therapy stopped, saved run state cleared (arg = battery %)
  EV_TEST_PROFILE,      // test load profile started / stopped (arg = profile 0..2)
  EV_COUNT
};

inline const char* eventName(uint8_t t) {
  static const char* const n[EV_COUNT] = {
    "-", "boot", "watchdog-restart", "alarm-on", "alarm-off", "sensor-fault",
    "display-link-lost", "display-link-up", "display-boot", "pressure-jump-held", "pressure-rise-implausible",
    "therapy-start", "therapy-stop", "emc-mode", "end-asked", "end-cancelled", "technical-alarm", "mute",
    "sampler-stall", "end-held-5s-stop", "page-restored", "task-restarted(soft)",
    "brownout", "sampler-restarted", "pump-pwm-reinit", "settings-check-failed", "resume-blocked",
    "battery-low", "battery-reading-invalid", "resource-low", "touch-rejected", "safe-state-forced",
    "sampler-overruns", "deadline-missed", "pwm-deviation", "EMC-TEST-FAULT", "flash-write-slow",
    "overvacuum-fast-stop", "battery-low-stop", "test-profile"
  };
  return t < EV_COUNT ? n[t] : "?";
}

// 2.4: every entry carries its own check byte (a corrupted entry is shown as such)
struct EventEntry { uint32_t ms; uint16_t boot; uint8_t type; uint8_t arg; uint8_t chk; uint8_t pad[3]; };

inline uint8_t entryCheck(const EventEntry& x) {
  uint32_t h = fnv1a(&x, (uint32_t)offsetof(EventEntry, chk));
  return (uint8_t)(h ^ (h >> 8) ^ (h >> 16) ^ (h >> 24) ^ 0xA5);
}

static const uint32_t EVLOG_MAGIC = 0x4C4D4532u;   // "LME2" (2.4: entry format changed)
static const int      EVLOG_N     = 64;

struct EventLog {
  uint32_t   magic;
  uint16_t   head, count;
  uint32_t   total;
  uint32_t   hdrCrc;
  EventEntry e[EVLOG_N];

  uint32_t hdrSum() const { return fnv1a(this, (uint32_t)offsetof(EventLog, hdrCrc)); }
  bool valid() const { return magic == EVLOG_MAGIC && head < EVLOG_N && count <= EVLOG_N && hdrCrc == hdrSum(); }
  void clear() { memset(this, 0, sizeof(*this)); magic = EVLOG_MAGIC; hdrCrc = hdrSum(); }
  void add(uint32_t ms, uint16_t boot, uint8_t type, uint8_t arg) {
    EventEntry& x = e[head];
    memset(&x, 0, sizeof(x));
    x.ms = ms; x.boot = boot; x.type = type; x.arg = arg;
    x.chk = entryCheck(x);
    head = (uint16_t)((head + 1) % EVLOG_N);
    if (count < EVLOG_N) count++;
    total++;
    hdrCrc = hdrSum();
  }
  // i = 0 is the oldest kept entry
  const EventEntry& at(int i) const { return e[(head + EVLOG_N - count + i) % EVLOG_N]; }
  // 2.4: per-entry integrity
  bool entryValid(int i) const { const EventEntry& x = at(i); return x.chk == entryCheck(x) && x.type < EV_COUNT; }
  int corruptEntries() const { int n = 0; for (int i = 0; i < count; i++) if (!entryValid(i)) n++; return n; }
};

// ---------------------------------------------------------------------
// 11. EndHold (2.2, rewritten in 2.3): END must be HELD for 5 s to stop a therapy.
//     There is NO confirmation popup. After the END press event the firmware
//     reads the display's touch position (system variables tch0 = x and
//     tch1 = y of the finger, 0 = no finger) about every 200 ms and shows the
//     hold progress as a thin bar INSIDE the END button. The therapy stops only
//     if the finger stays down ON the END button for the whole hold time.
//       - finger lifted (tch0 = 0) ............... cancel, therapy continues
//       - END release event received ............. cancel at once (2.3)
//       - finger outside the END button area ..... cancel (2.3: x AND y checked)
//       - finger moved more than maxMovePx ....... cancel (a slide, not a hold)
//       - the display shows another page ......... cancel (2.3)
//       - one or two reads without an answer ..... tolerated
//       - three reads in a row without an answer . cancel (fail-safe: the
//         therapy continues; a disturbed link can never cause a stop)
//       - the stop needs at least minGoodReads real answers during the hold
//         (2.3: proof that the finger was there the WHOLE time, not only
//         at the start and the end) and is only given on a read that answered
//     An ESD / RF phantom touch lasts micro- to milliseconds, so the first
//     read already shows tch0 = 0: it can never stop a therapy. A corrupted or
//     duplicated press frame cannot either: the press only STARTS the checks.
// ---------------------------------------------------------------------
struct EndRegion {               // area the finger must stay in (END button + margin), screen pixels
  int32_t x0, y0, x1, y1;
  bool contains(int32_t x, int32_t y) const { return x >= x0 && x <= x1 && y >= y0 && y <= y1; }
};

struct EndHold {
  enum Result : uint8_t { HOLDING = 0, CONFIRMED, CANCEL_RELEASED, CANCEL_MOVED, CANCEL_NO_ANSWER,
                          CANCEL_OUTSIDE, CANCEL_PAGE };
  static const uint8_t MAX_MISSES = 3;             // answers lost in a row -> cancel (2.2: 2)
  uint32_t  startMs;
  int32_t   x0, y0;
  uint8_t   misses;
  uint16_t  goodReads;
  bool      active;
  EndRegion area;

  void reset() { startMs = 0; x0 = 0; y0 = 0; misses = 0; goodReads = 0; active = false; }

  // first read, right after the press event
  Result begin(uint32_t now, bool readOk, int32_t x, int32_t y, const EndRegion& r) {
    reset();
    area = r;
    if (!readOk) return CANCEL_NO_ANSWER;
    if (x <= 0) return CANCEL_RELEASED;
    if (!area.contains(x, y)) return CANCEL_OUTSIDE;
    active = true; startMs = now; x0 = x; y0 = y; goodReads = 1;
    return HOLDING;
  }

  // every following read
  //   released : an END release event was received since the last read
  //   pageOk   : the display still shows the page the hold started on
  Result update(uint32_t now, bool readOk, int32_t x, int32_t y, bool released, bool pageOk,
                uint32_t holdMs, int32_t maxMovePx, uint16_t minGoodReads) {
    if (!active) return CANCEL_RELEASED;
    if (released) { active = false; return CANCEL_RELEASED; }
    if (!pageOk)  { active = false; return CANCEL_PAGE; }
    if (!readOk) {
      if (++misses >= MAX_MISSES) { active = false; return CANCEL_NO_ANSWER; }
      return HOLDING;                                  // decide on the next real answer
    }
    misses = 0;
    if (goodReads < 0xFFFF) goodReads++;
    if (x <= 0) { active = false; return CANCEL_RELEASED; }
    if (!area.contains(x, y)) { active = false; return CANCEL_OUTSIDE; }
    int32_t dx = x - x0, dy = y - y0;
    if (dx < 0) dx = -dx;
    if (dy < 0) dy = -dy;
    if (dx > maxMovePx || dy > maxMovePx) { active = false; return CANCEL_MOVED; }
    if (now - startMs >= holdMs) {
      active = false;
      return goodReads >= minGoodReads ? CONFIRMED : CANCEL_NO_ANSWER;   // not enough proof: no stop
    }
    return HOLDING;
  }

  // hold progress 0..1000 (for the bar inside the END button)
  uint32_t progressPermille(uint32_t now, uint32_t holdMs) const {
    uint32_t e = now - startMs;
    return e >= holdMs ? 1000 : (uint32_t)((uint64_t)e * 1000u / holdMs);
  }
  uint32_t secondsLeft(uint32_t now, uint32_t holdMs) const {
    uint32_t e = now - startMs;
    return e >= holdMs ? 0 : (holdMs - e + 999) / 1000;
  }
};

// ---------------------------------------------------------------------
// 12. PageMemory (2.2): the page the user was on, so it can be shown again
//     after the DISPLAY restarted (ESD, power dip, its own watchdog) or
//     the ESP32 restarted. Before 2.2 the display came back on its splash
//     page, whose timer then opened the main menu: "the info page jumps
//     back to the menu after some time".
//     The splash page and the keyboard page are never remembered. After a
//     restart, pages are ignored ("frozen") until the firmware has put the
//     remembered page back, so the splash page's own timer cannot overwrite it.
// ---------------------------------------------------------------------
struct PageMemory {
  uint8_t page;        // 0xFF = nothing remembered
  bool    frozen;

  void reset() { page = 0xFF; frozen = false; }
  static bool usable(uint8_t pg, uint8_t bootPage, uint8_t keyboardPage, uint8_t maxPage) {
    return pg != bootPage && pg != keyboardPage && pg <= maxPage;
  }
  // a page id reported by the display (heartbeat or sendme answer); true = changed
  bool seen(uint8_t pg, uint8_t bootPage, uint8_t keyboardPage, uint8_t maxPage) {
    if (frozen || !usable(pg, bootPage, keyboardPage, maxPage) || pg == page) return false;
    page = pg;
    return true;
  }
  void displayRestarted() { frozen = true; }
  // the page to show now (fallback if nothing is remembered); ends the freeze
  uint8_t restoreTarget(uint8_t fallback) {
    frozen = false;
    return page == 0xFF ? fallback : page;
  }
};

// ---------------------------------------------------------------------
// 13. RecoveryBudget (2.2): a display-side task that stops answering is
//     restarted on its own (the therapy keeps running). Only if that is
//     needed more than maxN times within windowMs is the whole controller
//     restarted (warm restart, as in 2.0/2.1).
// ---------------------------------------------------------------------
struct RecoveryBudget {
  uint32_t t[4];
  uint8_t  n;
  void reset() { n = 0; }
  // true = one more soft restart is allowed now (and it is counted)
  bool allow(uint32_t now, uint32_t windowMs, uint8_t maxN) {
    if (maxN > 4) maxN = 4;
    uint8_t k = 0;
    for (uint8_t i = 0; i < n; i++) if (now - t[i] < windowMs) t[k++] = t[i];
    n = k;
    if (n >= maxN) return false;
    t[n++] = now;
    return true;
  }
};

// ---------------------------------------------------------------------
// 14. TouchGuard (2.3): decides if a touch event from the display may be used.
//     - DUPLICATE: the same page/component/event again within dupMs. The
//       Nextion never repeats a press by itself; a repeat comes from a
//       duplicated or re-synchronised frame. Dropped.
//     - NOISY: a CRITICAL event (it would start a pump: therapy SET, PRIME)
//       that arrives while the display link is carrying noise (bad bytes
//       counted by the parser less than quietMs ago). The user simply
//       presses again; a noise burst cannot start a motor.
//     Non-critical events (menus, END) are only checked for duplicates. END
//     needs no more: the press only starts the 5 s hold checks (EndHold).
// ---------------------------------------------------------------------
struct TouchGuard {
  enum Verdict : uint8_t { ACCEPT = 0, DUPLICATE = 1, NOISY = 2 };
  uint8_t  page, comp, ev;
  bool     have, noiseSeen;
  uint32_t lastMs, lastNoiseMs;
  uint32_t duplicates, noisy;

  void reset() { have = false; noiseSeen = false; page = comp = ev = 0; lastMs = lastNoiseMs = 0; duplicates = noisy = 0; }
  // called by the receive task when the parser had to drop `badBytes` bytes
  void noise(uint32_t now, uint32_t badBytes, uint32_t minBurst) {
    if (badBytes >= minBurst) { noiseSeen = true; lastNoiseMs = now; }
  }
  Verdict check(uint32_t now, uint8_t pg, uint8_t cp, uint8_t evt, bool critical, uint32_t dupMs, uint32_t quietMs) {
    if (have && pg == page && cp == comp && evt == ev && now - lastMs < dupMs) { duplicates++; return DUPLICATE; }
    // 2.4 fix: a press refused for noise is NOT remembered as "the last
    // event", so the user's retry is judged on its own (2.3 dropped a retry
    // within 300 ms as a "duplicate" of the refused press).
    if (critical && noiseSeen && now - lastNoiseMs < quietMs) { noisy++; return NOISY; }
    have = true; page = pg; comp = cp; ev = evt; lastMs = now;
    return ACCEPT;
  }
};

// ---------------------------------------------------------------------
// 15. Debouncer (2.3): the stable state changes only after `need` samples
//     in a row disagree with it. A shorter disagreement is counted as a
//     glitch (interference) and ignored.
// ---------------------------------------------------------------------
struct Debouncer {
  bool     state;
  uint8_t  cnt;
  uint32_t glitches;
  void reset(bool s) { state = s; cnt = 0; glitches = 0; }
  // true = the stable state has just changed
  bool update(bool raw, uint8_t need) {
    if (raw == state) { if (cnt) glitches++; cnt = 0; return false; }
    if (++cnt >= need) { state = raw; cnt = 0; return true; }
    return false;
  }
};

// ---------------------------------------------------------------------
// 16. Battery reading plausibility (2.3). Called with the 20 burst averages
//     of one reading (ADC counts). The reading is refused if, after the
//     `trim` lowest and highest bursts are dropped,
//       - a kept burst sits at an ADC rail  -> 1 (wire open / shorted,
//         ADC saturated by RF or ESD)
//       - the kept bursts spread more than maxSpread counts -> 2 (heavy
//         interference: the mean would not be trustworthy)
//     0 = plausible. The array is not changed.
// ---------------------------------------------------------------------
inline int battBurstsPlausible(const uint16_t* b, int n, int trim, uint16_t railLo, uint16_t railHi, uint16_t maxSpread) {
  uint16_t t[32];
  if (n > 32) n = 32;
  if (n <= 2 * trim) return 2;
  memcpy(t, b, (size_t)n * sizeof(uint16_t));
  sortU16(t, n);
  uint16_t lo = t[trim], hi = t[n - 1 - trim];
  if (lo <= railLo || hi >= railHi) return 1;
  if ((uint16_t)(hi - lo) > maxSpread) return 2;
  return 0;
}

// ---------------------------------------------------------------------
// 17. SampleTiming (2.4): watches the 4 kHz sampler. Call sample() with the
//     time (us) of every sample. A gap >= 2 periods is an overrun (samples
//     were missed); burstN overruns in a row = "repeated overruns" (latched
//     until clearRepeated()).
//     DeadlineMonitor: the same for a task loop (ms): gap > deadline = miss.
// ---------------------------------------------------------------------
struct SampleTiming {
  uint32_t lastUs, intervals, late, missedEst, maxGapUs, consecLate, maxConsecLate, bursts;
  bool primed, repeated;
  void reset() { memset(this, 0, sizeof(*this)); }
  void clearRepeated() { repeated = false; }
  void sample(uint32_t nowUs, uint32_t periodUs, uint8_t burstN) {
    if (!primed) { primed = true; lastUs = nowUs; return; }
    uint32_t gap = nowUs - lastUs;
    lastUs = nowUs;
    intervals++;
    if (gap > maxGapUs) maxGapUs = gap;
    if (periodUs == 0) return;                         // invalid period: count nothing
    if (gap >= 2 * periodUs) {
      late++;
      missedEst += gap / periodUs - 1;
      consecLate++;
      if (consecLate > maxConsecLate) maxConsecLate = consecLate;
      if (burstN > 0 && consecLate == burstN) { bursts++; repeated = true; }
    } else {
      consecLate = 0;
    }
  }
};

struct DeadlineMonitor {
  uint32_t lastMs, runs, misses, maxGapMs, windowMaxGapMs, maxRunUs;
  bool primed;
  void reset() { memset(this, 0, sizeof(*this)); }
  // call at the start of each run; true = this run started late (deadline missed)
  bool tick(uint32_t nowMs, uint32_t deadlineMs) {
    runs++;
    if (!primed) { primed = true; lastMs = nowMs; return false; }
    uint32_t gap = nowMs - lastMs;
    lastMs = nowMs;
    if (gap > maxGapMs) maxGapMs = gap;
    if (gap > windowMaxGapMs) windowMaxGapMs = gap;
    if (deadlineMs && gap > deadlineMs) { misses++; return true; }
    return false;
  }
  void runTime(uint32_t us) { if (us > maxRunUs) maxRunUs = us; }
  uint32_t takeWindowMax() { uint32_t m = windowMaxGapMs; windowMaxGapMs = 0; return m; }
};

// ---------------------------------------------------------------------
// 18. LinkRecoveryPlan (2.4): what to do on the n-th recovery step of a lost
//     display link, and when the next step comes. Even steps: level shifter
//     + UART re-init; odd steps: restart the display. The first fastSteps
//     come every fastGap, then every slowGap, for ever (bounded rate: the
//     display is restarted at most once per 2 x slowGap when the link never
//     comes back). The step counter saturates at 250.
// ---------------------------------------------------------------------
struct LinkRecoveryPlan {
  static bool restartsDisplay(uint8_t step) { return (step & 1) != 0; }
  static uint32_t gapAfter(uint8_t step, uint32_t fastGap, uint8_t fastSteps, uint32_t slowGap) {
    return step < fastSteps ? fastGap : slowGap;
  }
  static uint8_t next(uint8_t step) { return step < 250 ? (uint8_t)(step + 1) : step; }
};

// ---------------------------------------------------------------------
// 10. Self tests. Same code on the PC (host_tests.cpp) and on the device
//     ("selftest" command). `out` prints one line.
// ---------------------------------------------------------------------
typedef void (*PrintFn)(const char* line);

struct TestStats { int pass, fail; };

inline void tReport(PrintFn out, TestStats& st, bool ok, const char* name, const char* detail) {
  char line[200];
  snprintf(line, sizeof(line), "%s  %-44s %s", ok ? "PASS" : "FAIL", name, detail);
  out(line);
  if (ok) st.pass++; else st.fail++;
}

// Simple deterministic pseudo-random numbers (same on PC and ESP32)
struct Lcg {
  uint32_t s;
  explicit Lcg(uint32_t seed) : s(seed) {}
  uint32_t next() { s = s * 1664525u + 1013904223u; return s; }
  float uni() { return (next() >> 8) * (1.0f / 16777216.0f); }   // 0..1
};

// Feed the ring with 4 kHz samples of: dc + a1k*sin(1 kHz) + amains*sin(fm) (+ spikes, + jitter)
inline float simRing(float dc, float a1k, float fm, float amains, int spikesPerWindow, float jitterUs, uint32_t seed) {
  PressureRing r; r.reset();
  Lcg rng(seed);
  const float PI2 = 6.28318530718f;
  float ph1 = rng.uni() * PI2, ph2 = rng.uni() * PI2;
  const int N = 4 * 100 * 3;                        // 300 ms of samples, last 100 ms used
  for (int k = 0; k < N; k++) {
    float t = k * 250e-6f + (rng.uni() - 0.5f) * 2.0f * jitterUs * 1e-6f;
    float v = dc + a1k * sinf(PI2 * 1000.0f * t + ph1) + amains * sinf(PI2 * fm * t + ph2);
    if (spikesPerWindow > 0 && (rng.next() % 400u) < (uint32_t)spikesPerWindow) v = 3300.0f;   // spike to the rail
    if (v < 0) v = 0;
    r.push((uint16_t)(v + 0.5f), 40, 3250);
  }
  float mv = 0; int nv = 0;
  ringReading(r, 60, 10, &mv, &nv);
  return mv;
}

// What the OLD firmware did: 16 back-to-back samples (about 0.8 ms), trimmed mean 4/4
inline float simOld(float dc, float a1k, float fm, float amains, uint32_t seed) {
  Lcg rng(seed);
  const float PI2 = 6.28318530718f;
  float ph1 = rng.uni() * PI2, ph2 = rng.uni() * PI2;
  uint16_t s[16];
  for (int k = 0; k < 16; k++) {
    float t = k * 50e-6f;                           // analogReadMilliVolts took ~50 us
    float v = dc + a1k * sinf(PI2 * 1000.0f * t + ph1) + amains * sinf(PI2 * fm * t + ph2);
    s[k] = (uint16_t)(v + 0.5f);
  }
  return trimmedMeanU16(s, 16, 4);
}

// 2.4: like simRing, with imperfect sampling.
//   missPct   : % of samples that never come (timer overrun)
//   latePct   : % of samples taken 120 us late
//   railPct   : % of samples at the 3300 mV rail (ESD / saturation, invalid)
//   garbagePct: % of samples with a random IN-RANGE value (corrupted, not detectable one by one)
inline float simRingEx(float dc, float a1k, float amains, int missPct, int latePct, int railPct, int garbagePct, uint32_t seed) {
  PressureRing r; r.reset();
  Lcg rng(seed * 31 + 7);
  const float PI2 = 6.28318530718f;
  float ph1 = rng.uni() * PI2, ph2 = rng.uni() * PI2;
  for (int k = 0; k < 1600; k++) {
    if ((int)(rng.next() % 100) < missPct) continue;
    float t = k * 250e-6f + (((int)(rng.next() % 100) < latePct) ? 120e-6f : 0.0f);
    float v = dc + a1k * sinf(PI2 * 1000.0f * t + ph1) + amains * sinf(PI2 * 50.0f * t + ph2);
    if ((int)(rng.next() % 100) < railPct) v = 3300.0f;
    else if ((int)(rng.next() % 100) < garbagePct) v = 40.0f + (float)(rng.next() % 3200);
    if (v < 0) v = 0;
    r.push((uint16_t)(v + 0.5f), 40, 3250);
  }
  float mv = 0; int nv = 0;
  ringReading(r, 60, 10, &mv, &nv);
  return mv;
}

// 2.4: step response of the whole pressure chain as the firmware runs it:
// 4 kHz ring -> 100 ms trimmed window read every 50 ms -> jump filter
// (rise with the pump running is never held) -> IIR 0.5. Returns ms until
// 90 % of a 100 mmHg step is reached (-1 = never within 2 s).
inline int filterStepMs(bool rise) {
  const float MV = 7.92f;                               // mV per mmHg
  float v0 = rise ? 100.0f : 200.0f, v1 = rise ? 200.0f : 100.0f;
  PressureRing r; r.reset();
  JumpFilter j; j.reset();
  float vac = v0;
  for (int k = 0; k < 800; k++) r.push((uint16_t)(3000 - v0 * MV), 40, 3250);   // settled at v0
  j.update(v0, 25, 3, 0);
  for (int ms = 0; ms <= 2000; ms++) {
    for (int s4 = 0; s4 < 4; s4++) r.push((uint16_t)(3000 - v1 * MV), 40, 3250);
    if ((ms + 1) % 50 == 0) {
      float mv = 0; int nv = 0;
      if (!ringReading(r, 60, 10, &mv, &nv)) continue;
      float inst = (3000 - mv) / MV;
      bool pumpRising = rise && inst >= j.last;
      float v = j.update(inst, pumpRising ? 1e9f : 25.0f, 3, 0);
      vac = 0.5f * vac + 0.5f * v;
      if (fabsf(vac - v1) <= 0.1f * fabsf(v1 - v0)) return ms + 1;
    }
  }
  return -1;
}

struct ParserCapture { int frames; uint8_t last[8]; uint8_t lastLen; int touches; };
inline void captureFrame(const uint8_t* f, uint8_t len, void* ctx) {
  ParserCapture* c = (ParserCapture*)ctx;
  c->frames++;
  c->lastLen = len;
  memcpy(c->last, f, len < 8 ? len : 8);
  if (f[0] == 0x65 && len == 4) c->touches++;
}

inline TestStats runSelfTests(PrintFn out) {
  TestStats st = { 0, 0 };
  char d[128];

  // --- A. ADC window: 1 kHz AM ripple (radiated immunity) ---
  {
    float worstNew = 0, worstOld = 0;
    for (uint32_t seed = 1; seed <= 20; seed++) {
      float e1 = fabsf(simRing(1500, 300, 50, 0, 0, 0, seed) - 1500);
      float e0 = fabsf(simOld(1500, 300, 50, 0, seed) - 1500);
      if (e1 > worstNew) worstNew = e1;
      if (e0 > worstOld) worstOld = e0;
    }
    snprintf(d, sizeof(d), "300 mV ripple -> error %.2f mV (old method %.0f mV)", worstNew, worstOld);
    tReport(out, st, worstNew < 2.0f, "1 kHz ripple cancelled", d);
  }
  // --- B. 50 Hz and 60 Hz mains ripple (magnetic field test) ---
  {
    float w50 = 0, w60 = 0, o50 = 0;
    for (uint32_t seed = 1; seed <= 20; seed++) {
      float e50 = fabsf(simRing(1500, 0, 50, 100, 0, 0, seed) - 1500);
      float e60 = fabsf(simRing(1500, 0, 60, 100, 0, 0, seed) - 1500);
      float eo  = fabsf(simOld(1500, 0, 50, 100, seed) - 1500);
      if (e50 > w50) w50 = e50;
      if (e60 > w60) w60 = e60;
      if (eo > o50) o50 = eo;
    }
    snprintf(d, sizeof(d), "100 mV: 50 Hz %.2f mV, 60 Hz %.2f mV (old %.0f mV)", w50, w60, o50);
    tReport(out, st, w50 < 2.0f && w60 < 2.0f, "50/60 Hz ripple cancelled", d);
  }
  // --- C. Spikes (ESD / burst) ---
  {
    float w = 0;
    for (uint32_t seed = 1; seed <= 20; seed++) {
      float e = fabsf(simRing(1500, 0, 50, 0, 8, 0, seed) - 1500);
      if (e > w) w = e;
    }
    snprintf(d, sizeof(d), "8 rail spikes per 100 ms -> error %.2f mV", w);
    tReport(out, st, w < 2.0f, "spikes rejected", d);
  }
  // --- D. Timing jitter of the sampler ---
  {
    float w = 0;
    for (uint32_t seed = 1; seed <= 20; seed++) {
      float e = fabsf(simRing(1500, 300, 50, 100, 2, 30, seed) - 1500);
      if (e > w) w = e;
    }
    snprintf(d, sizeof(d), "+/-30 us jitter, ripple + mains + spikes -> %.2f mV", w);
    tReport(out, st, w < 8.0f, "robust to sampler jitter", d);
  }
  // --- E. Too many invalid samples -> no reading ---
  {
    PressureRing r; r.reset();
    for (int k = 0; k < 400; k++) r.push((k % 2) ? 3300 : 1500, 40, 3250);   // half invalid
    float mv = 0; int nv = 0;
    bool ok = !ringReading(r, 60, 10, &mv, &nv);
    snprintf(d, sizeof(d), "valid blocks %d of 100 -> reading refused", nv);
    tReport(out, st, ok, "broken sensor gives no reading", d);
  }
  // --- F. Jump filter ---
  {
    JumpFilter j; j.reset();
    j.update(100, 25, 3, 0);
    bool h1 = false, h2 = false, h3 = false, h4 = false;
    float a = j.update(160, 25, 3, &h1);           // glitch: held
    float b = j.update(101, 25, 3, &h2);           // back to normal
    j.update(160, 25, 3, &h3); j.update(160, 25, 3, 0); j.update(160, 25, 3, 0);
    float c = j.update(160, 25, 3, &h4);           // persisted -> accepted
    bool ok = h1 && a == 100 && !h2 && b == 101 && h3 && !h4 && c == 160;
    snprintf(d, sizeof(d), "glitch held (%.0f), real step accepted after 3 cycles (%.0f)", a, c);
    tReport(out, st, ok, "pressure jump filter", d);
  }
  // --- G. Rise while pump off ---
  {
    RiseDetector r; r.reset();
    bool early = false, late = false;
    uint32_t t = 0;
    for (; t < 2000; t += 50) r.update(120, true, true, 50, 25, 2000, 10000);       // settle
    for (; t < 7000; t += 50) r.update(118, true, true, 50, 25, 2000, 10000);       // slow leak, fine
    for (; t < 12000; t += 50) early |= r.update(150, true, true, 50, 25, 2000, 10000);  // rise (5 s)
    for (; t < 18000; t += 50) late = r.update(150, true, true, 50, 25, 2000, 10000);    // 11 s in total
    bool reset = !r.update(150, false, true, 50, 25, 2000, 10000);                    // pump on clears it
    snprintf(d, sizeof(d), "no alarm at 5 s, alarm after 10 s, cleared by pump");
    tReport(out, st, !early && late && reset, "vacuum rise with pump off", d);
  }
  // --- H. Soft start ---
  {
    float e = 0; int steps = 0;
    while (e < 255 && steps < 100) { e = rampUp(e, 255, 850, 0.05f); steps++; }
    float down = rampUp(255, 0, 850, 0.05f);
    snprintf(d, sizeof(d), "0 -> 255 in %d x 50 ms, stop is immediate (%.0f)", steps, down);
    tReport(out, st, steps == 6 && down == 0, "pump soft start", d);
  }
  // --- I. Heartbeat sequence ---
  {
    HbSeqChecker h; h.reset();
    h.check(98); h.check(99); h.check(0); h.check(1);    // in order, wraps at 100
    h.check(3);                                           // gap
    h.check(3);                                           // repeat
    snprintf(d, sizeof(d), "gaps %lu, repeats %lu", (unsigned long)h.gaps, (unsigned long)h.repeats);
    tReport(out, st, h.gaps == 1 && h.repeats == 1, "heartbeat sequence check", d);
  }
  // --- J. Parser: stray HMI printh bytes, then a touch event ---
  {
    ParserCapture c; memset(&c, 0, sizeof(c));
    NexParser p; p.begin(captureFrame, &c);
    const uint8_t s[] = { 0x23, 0x02, 0x54, 0x00,                  // printh 23 02 54 00 (old HMI)
                          0x65, 0x04, 0x05, 0x01, 0xFF, 0xFF, 0xFF, // touch: page 4, comp 5, press
                          0x2A, 0x69, 0x2B, 0x23,                  // printh 2A 69 2B 23 ("*i+#")
                          0xA5, 0x5A, 0x04, 0x07, 0xFF, 0xFF, 0xFF, // heartbeat page 4 seq 7
                          0x71, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }; // number -1 (data = FF)
    for (unsigned i = 0; i < sizeof(s); i++) p.feed(s[i]);
    bool ok = c.touches == 1 && c.frames == 3 && c.last[0] == 0x71 && c.lastLen == 5;
    snprintf(d, sizeof(d), "%d frames found (touch %d), %lu noise bytes skipped", c.frames, c.touches,
             (unsigned long)p.badBytes);
    tReport(out, st, ok, "parser resyncs after stray bytes", d);
  }
  // --- K. Parser: start-up frames ---
  {
    ParserCapture c; memset(&c, 0, sizeof(c));
    NexParser p; p.begin(captureFrame, &c);
    const uint8_t s[] = { 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0x88, 0xFF, 0xFF, 0xFF, 0x1A, 0xFF, 0xFF, 0xFF };
    for (unsigned i = 0; i < sizeof(s); i++) p.feed(s[i]);
    snprintf(d, sizeof(d), "%d frames (start-up, ready, error 0x1A)", c.frames);
    tReport(out, st, c.frames == 3 && p.badBytes == 0, "parser start-up / error frames", d);
  }
  // --- L. Event log ---
  {
    static EventLog lg;                                 // static: 1 KB, keep it off the stack
    lg.clear();
    for (int i = 0; i < 70; i++) lg.add((uint32_t)i, 1, EV_ALARM_ON, (uint8_t)i);
    bool ok = lg.valid() && lg.count == EVLOG_N && lg.total == 70 && lg.at(0).arg == 6 && lg.at(EVLOG_N - 1).arg == 69;
    ok = ok && lg.corruptEntries() == 0;
    lg.e[5].arg ^= 0x40;                                // 2.4: one corrupted ENTRY must be detected
    int bad = lg.corruptEntries();
    ok = ok && bad == 1;
    lg.hdrCrc ^= 1;                                     // corrupted header must be detected
    ok = ok && !lg.valid();
    snprintf(d, sizeof(d), "ring keeps newest %d of 70, header + %d corrupted entry detected", EVLOG_N, bad);
    tReport(out, st, ok, "event log", d);
  }
  // --- M. END must be held 5 s (2.2, 2.3: no popup, finger on the button) ---
  {
    EndHold h; h.reset();
    const uint32_t HOLD = 5000; const int32_t MOVE = 80; const uint16_t MING = 15;
    const EndRegion R = { 361, 219, 493, 287 };        // END button 381,239 92x28 + 20 px margin
    // 1. real hold: finger at (420, 250) +/- 5 px for 5 s, read every 200 ms
    bool ok1 = h.begin(0, true, 420, 250, R) == EndHold::HOLDING;
    EndHold::Result r = EndHold::HOLDING;
    uint32_t tConf = 0;
    for (uint32_t t = 200; t <= 6000 && r == EndHold::HOLDING; t += 200) {
      int32_t j = (int32_t)((t / 200) % 3) * 5 - 5;
      r = h.update(t, true, 420 + j, 250 - j, false, true, HOLD, MOVE, MING);
      if (r == EndHold::CONFIRMED) tConf = t;
    }
    ok1 = ok1 && r == EndHold::CONFIRMED && tConf == 5000;
    // 2. phantom touch (ESD): finger already gone at the first read
    bool ok2 = h.begin(0, true, 0, 0, R) == EndHold::CANCEL_RELEASED;
    // 3. let go after 3 s (tch0 = 0), and: release EVENT cancels at once
    h.begin(0, true, 420, 250, R);
    r = EndHold::HOLDING;
    for (uint32_t t = 200; t <= 3000; t += 200) r = h.update(t, true, 420, 250, false, true, HOLD, MOVE, MING);
    bool ok3 = r == EndHold::HOLDING && h.update(3200, true, 0, 0, false, true, HOLD, MOVE, MING) == EndHold::CANCEL_RELEASED;
    h.begin(0, true, 420, 250, R);
    ok3 = ok3 && h.update(200, true, 420, 250, true, true, HOLD, MOVE, MING) == EndHold::CANCEL_RELEASED;
    // 4. two lost answers in a row tolerated, three in a row cancel
    h.begin(0, true, 420, 250, R);
    bool ok4 = h.update(200, false, 0, 0, false, true, HOLD, MOVE, MING) == EndHold::HOLDING &&
               h.update(400, false, 0, 0, false, true, HOLD, MOVE, MING) == EndHold::HOLDING &&
               h.update(600, true, 420, 250, false, true, HOLD, MOVE, MING) == EndHold::HOLDING &&
               h.update(800, false, 0, 0, false, true, HOLD, MOVE, MING) == EndHold::HOLDING &&
               h.update(1000, false, 0, 0, false, true, HOLD, MOVE, MING) == EndHold::HOLDING &&
               h.update(1200, false, 0, 0, false, true, HOLD, MOVE, MING) == EndHold::CANCEL_NO_ANSWER;
    // 5. finger slides 100 px, or is outside the button, or the page changes
    h.begin(0, true, 400, 250, R);
    bool ok5 = h.update(200, true, 480, 280, false, true, HOLD, 30, MING) == EndHold::CANCEL_MOVED;
    ok5 = ok5 && h.begin(0, true, 100, 100, R) == EndHold::CANCEL_OUTSIDE;     // a finger elsewhere on the screen
    h.begin(0, true, 420, 250, R);
    ok5 = ok5 && h.update(200, true, 420, 250, false, false, HOLD, MOVE, MING) == EndHold::CANCEL_PAGE;
    // 6. the stop is never given on a missing answer at 5 s, and never with too few real answers
    h.begin(0, true, 420, 250, R);
    for (uint32_t t = 200; t < 5000; t += 200) h.update(t, true, 420, 250, false, true, HOLD, MOVE, MING);
    bool ok6 = h.update(5000, false, 0, 0, false, true, HOLD, MOVE, MING) == EndHold::HOLDING &&
               h.update(5200, true, 420, 250, false, true, HOLD, MOVE, MING) == EndHold::CONFIRMED;
    h.begin(0, true, 420, 250, R);                       // every 2nd answer lost: only 14 real answers (< 15)
    r = EndHold::HOLDING;
    for (uint32_t t = 200; t <= 5400 && r == EndHold::HOLDING; t += 200)
      r = h.update(t, (t / 200) % 2 == 0, 420, 250, false, true, HOLD, MOVE, MING);
    ok6 = ok6 && r == EndHold::CANCEL_NO_ANSWER;
    snprintf(d, sizeof(d), "hold %s at %lu ms, tap %s, release %s, lost answers %s, slide/outside/page %s, proof %s",
             ok1 ? "stops" : "FAILS", (unsigned long)tConf, ok2 ? "ignored" : "STOPS", ok3 ? "ok" : "BAD",
             ok4 ? "ok" : "BAD", ok5 ? "ok" : "BAD", ok6 ? "ok" : "BAD");
    tReport(out, st, ok1 && ok2 && ok3 && ok4 && ok5 && ok6, "END hold 5 s (phantom touch cannot stop)", d);
  }
  // --- N. Page memory after a display restart (2.2) ---
  {
    PageMemory m; m.reset();
    const uint8_t BOOT = 0, KEYB = 12, MAXP = 14;
    bool ok = m.restoreTarget(1) == 1;                 // nothing remembered: main menu
    m.seen(1, BOOT, KEYB, MAXP); m.seen(14, BOOT, KEYB, MAXP);   // user opens the info page
    m.seen(12, BOOT, KEYB, MAXP);                       // keyboard page is never remembered
    ok = ok && m.page == 14;
    m.displayRestarted();                               // display restarts ...
    m.seen(0, BOOT, KEYB, MAXP);                        // ... splash page ...
    m.seen(1, BOOT, KEYB, MAXP);                        // ... its timer opens the menu
    uint8_t back = m.restoreTarget(1);
    ok = ok && back == 14 && !m.frozen;
    m.seen(2, BOOT, KEYB, MAXP);
    ok = ok && m.page == 2;
    snprintf(d, sizeof(d), "info page 14 -> display restart -> back on page %u", (unsigned)back);
    tReport(out, st, ok, "page restored after a display restart", d);
  }
  // --- O. Soft task restart budget (2.2) ---
  {
    RecoveryBudget b; b.reset();
    const uint32_t W = 600000;                          // 10 minutes
    bool ok = b.allow(0, W, 3) && b.allow(1000, W, 3) && b.allow(2000, W, 3) && !b.allow(3000, W, 3);
    ok = ok && b.allow(601000, W, 3);                   // the first one has expired
    snprintf(d, sizeof(d), "3 soft restarts per 10 min, 4th -> full restart");
    tReport(out, st, ok, "task restart budget", d);
  }
  // --- P. Touch guard (2.3) ---
  {
    TouchGuard g; g.reset();
    bool ok = g.check(0, 3, 2, 1, true, 300, 150) == TouchGuard::ACCEPT;          // SET press, link clean
    ok = ok && g.check(40, 3, 2, 1, true, 300, 150) == TouchGuard::DUPLICATE;      // same frame again
    ok = ok && g.check(500, 3, 2, 1, true, 300, 150) == TouchGuard::ACCEPT;        // a real second press
    g.noise(1000, 5, 2);                                                           // noise burst on the cable
    ok = ok && g.check(1050, 8, 12, 1, true, 300, 150) == TouchGuard::NOISY;       // PRIME inside the burst
    ok = ok && g.check(1060, 4, 5, 1, false, 300, 150) == TouchGuard::ACCEPT;      // END: only duplicate check
    ok = ok && g.check(1400, 8, 12, 1, true, 300, 150) == TouchGuard::ACCEPT;      // later: accepted
    g.noise(2000, 1, 2);                                                           // a single stray byte
    ok = ok && g.check(2010, 3, 2, 1, true, 300, 150) == TouchGuard::ACCEPT;
    snprintf(d, sizeof(d), "duplicates %lu, refused in noise %lu", (unsigned long)g.duplicates, (unsigned long)g.noisy);
    tReport(out, st, ok && g.duplicates == 1 && g.noisy == 1, "touch guard (duplicate / noise burst)", d);
  }
  // --- Q. Debouncer (2.3) ---
  {
    Debouncer db; db.reset(true);                                                  // button released (HIGH)
    bool ch = false;
    ch |= db.update(false, 2);                                                     // 1 sample LOW (spike)
    ch |= db.update(true, 2);                                                      // back HIGH -> glitch
    bool ok = !ch && db.state && db.glitches == 1;
    bool a = db.update(false, 2), b = db.update(false, 2);                         // real press: 2 samples
    ok = ok && !a && b && !db.state;
    snprintf(d, sizeof(d), "1-sample spike ignored (glitches %lu), 2-sample press accepted", (unsigned long)db.glitches);
    tReport(out, st, ok, "input debounce", d);
  }
  // --- R. ADC saturation counters (2.3) ---
  {
    PressureRing r; r.reset();
    for (int k = 0; k < 40; k++) r.push(k < 10 ? 10 : (k < 15 ? 3300 : 1500), 40, 3250);
    snprintf(d, sizeof(d), "low %lu, high %lu, bad %lu", (unsigned long)r.lowSamples, (unsigned long)r.highSamples,
             (unsigned long)r.badSamples);
    tReport(out, st, r.lowSamples == 10 && r.highSamples == 5 && r.badSamples == 15, "ADC saturation counted (low / high)", d);
  }
  // --- S. Battery reading plausibility (2.3) ---
  {
    uint16_t b[20];
    for (int i = 0; i < 20; i++) b[i] = (uint16_t)(2900 + (i % 5));
    int okv = battBurstsPlausible(b, 20, 2, 5, 4090, 120);
    b[3] = 4095; b[7] = 0;                                         // two spikes: dropped by the trim
    int spikes = battBurstsPlausible(b, 20, 2, 5, 4090, 120);
    for (int i = 0; i < 20; i++) b[i] = 4095;                       // saturated
    int rail = battBurstsPlausible(b, 20, 2, 5, 4090, 120);
    for (int i = 0; i < 20; i++) b[i] = (uint16_t)(2600 + 40 * i);  // ramps over 760 counts
    int spread = battBurstsPlausible(b, 20, 2, 5, 4090, 120);
    snprintf(d, sizeof(d), "normal %d, 2 spikes %d, rail %d, spread %d (0 = ok)", okv, spikes, rail, spread);
    tReport(out, st, okv == 0 && spikes == 0 && rail == 1 && spread == 2, "battery reading plausibility", d);
  }
  // --- T. Pressure filter with missing, delayed and corrupted samples (2.4) ---
  {
    float wMiss = 0, wDelay = 0, wCorrupt = 0;
    for (uint32_t seed = 1; seed <= 20; seed++) {
      float e1 = fabsf(simRingEx(1500, 300, 100, 10, 0, 0, 0, seed) - 1500);    // 10 % samples missing
      float e2 = fabsf(simRingEx(1500, 300, 100, 0, 3, 0, 0, seed) - 1500);     // 3 % samples late (+120 us)
      float e3 = fabsf(simRingEx(1500, 300, 100, 0, 0, 10, 1, seed) - 1500);    // 10 % at the rail + 1 % garbage
      if (e1 > wMiss) wMiss = e1;
      if (e2 > wDelay) wDelay = e2;
      if (e3 > wCorrupt) wCorrupt = e3;
    }
    // limit 2.5 mmHg (19.8 mV) with a 300 mV (= 38 mmHg) ripple: a block that misses a sample
    // cannot cancel the ripple, so missing samples DO cost accuracy - this shows how much.
    snprintf(d, sizeof(d), "300 mV ripple: 10 %% missing %.1f mV, 3 %% late %.1f mV, 10 %% rail + 1 %% garbage %.1f mV (7.9 mV = 1 mmHg)", wMiss, wDelay, wCorrupt);
    tReport(out, st, wMiss < 19.8f && wDelay < 19.8f && wCorrupt < 19.8f, "filter: missing / delayed / corrupted samples", d);
  }
  // --- T2. Time-slotted blocks (pushAt): timer jitter and missing samples (2.4) ---
  {
    float wJit = 0, wMiss = 0;
    for (uint32_t seed = 1; seed <= 20; seed++) {
      for (int mode = 0; mode < 2; mode++) {
        PressureRing r; r.reset();
        Lcg rng(seed * 13 + (uint32_t)mode);
        const float PI2 = 6.28318530718f;
        float ph = rng.uni() * PI2;
        for (int k = 0; k < 1600; k++) {
          if (mode == 1 && (rng.next() % 100) < 3) continue;             // 3 % of the samples never come
          int jit = mode == 0 ? (int)(rng.next() % 121) - 60 : 0;         // +/- 60 us jitter
          uint32_t tUs = (uint32_t)(100000 + k * 250 + 125 + jit);
          float v = 1500.0f + 300.0f * sinf(PI2 * 1000.0f * tUs * 1e-6f + ph);
          r.pushAt((uint16_t)(v + 0.5f), tUs, 40, 3250);
        }
        float mv = 0; int nv = 0;
        ringReadingStrict(r, 75, 10, 60, &mv, &nv);
        float e = fabsf(mv - 1500.0f);
        if (mode == 0 && e > wJit) wJit = e;
        if (mode == 1 && e > wMiss) wMiss = e;
      }
    }
    snprintf(d, sizeof(d), "300 mV 1 kHz ripple: +/-60 us jitter %.1f mV, 3 %% missing %.1f mV (4/4 blocks only)", wJit, wMiss);
    tReport(out, st, wJit < 8.0f && wMiss < 4.0f, "time-slotted 1 ms blocks (jitter / missing)", d);
  }
  // --- T3. 32-bit microsecond clock wrap (2.5) ---
  {
    PressureRing r; r.reset();
    uint32_t t = 4294967295u - 150000u;                 // 150 ms before the wrap
    int noReading = 0;
    for (int k = 0; k < 2400; k++) {                    // 600 ms across the wrap
      r.pushAt(1500, t, 40, 3250);
      t += 250;                                         // wraps through 0
      if (k % 200 == 199) { float mv = 0; int nv = 0; if (!ringReading(r, 60, 10, &mv, &nv)) noReading++; }
    }
    snprintf(d, sizeof(d), "readings refused around the wrap: %d (lost blocks %lu)", noReading, (unsigned long)r.lostBlocks);
    tReport(out, st, noReading == 0 && r.lostBlocks == 0, "pressure window across the 71.6 min clock wrap", d);
  }
  // --- U. Repeated sampler overruns (2.4) ---
  {
    SampleTiming t; t.reset();
    uint32_t us = 0;
    for (int i = 0; i < 400; i++) { us += 250; t.sample(us, 250, 5); }        // normal
    us += 600; t.sample(us, 250, 5);                                           // one overrun
    for (int i = 0; i < 10; i++) { us += 250; t.sample(us, 250, 5); }
    bool single = !t.repeated && t.late == 1;
    for (int i = 0; i < 6; i++) { us += 1000; t.sample(us, 250, 5); }          // 6 overruns in a row
    bool rep = t.repeated && t.bursts == 1 && t.maxConsecLate == 6;
    SampleTiming z; z.reset(); z.sample(0, 0, 5); z.sample(5000, 0, 5);        // invalid period: no crash, no count
    snprintf(d, sizeof(d), "single overrun ignored, %lu in a row flagged, ~%lu samples missed",
             (unsigned long)t.maxConsecLate, (unsigned long)t.missedEst);
    tReport(out, st, single && rep && z.late == 0, "repeated sampler overruns detected", d);
  }
  // --- V. Parser: incomplete, truncated and unexpected frames (2.4) ---
  {
    ParserCapture c; memset(&c, 0, sizeof(c));
    NexParser p; p.begin(captureFrame, &c);
    uint32_t t = 0;
    // A: a truncated touch "65 04 05" stays in the buffer; 200 ms later the display sends
    // "01 FF FF FF" (instruction OK). Without the flush the two would join into a FALSE
    // touch (65 04 05 01 FF FF FF = END press on page 4). With poll() the stale bytes are dropped.
    const uint8_t a1[] = { 0x65, 0x04, 0x05 };
    const uint8_t a2[] = { 0x01, 0xFF, 0xFF, 0xFF };
    for (unsigned i = 0; i < sizeof(a1); i++) p.feedAt(a1[i], t++);
    p.poll(t + 200, 50);
    int before = c.touches, fb = c.frames;
    for (unsigned i = 0; i < sizeof(a2); i++) p.feedAt(a2[i], t + 200);
    bool okA = c.touches == before && c.frames == fb + 1 && c.last[0] == 0x01;
    const uint8_t b[] = { 0x65, 0x04, 0x05 };                               // truncated touch, then silence
    for (unsigned i = 0; i < sizeof(b); i++) p.feedAt(b[i], 1000);
    p.poll(1200, 50);
    bool okB = p.incomplete >= 1;
    const uint8_t q[] = { 0x66, 0x02, 0xFF, 0xFF, 0xFF, 0x70, 0x41, 0xFF, 0xFF, 0xFF,  // page frame + unexpected string frame
                          0x65, 0x09, 0x06, 0x01, 0xFF, 0xFF, 0xFF };
    int t0 = c.touches;
    for (unsigned i = 0; i < sizeof(q); i++) p.feedAt(q[i], 2000);
    bool okC = c.touches == t0 + 1;
    Lcg rng(77);                                                            // 20 000 bytes of random frames
    for (int i = 0; i < 20000; i++) p.feedAt((uint8_t)(rng.next() >> 24), 3000 + (uint32_t)i / 10);
    p.poll(10000, 50);
    const uint8_t g[] = { 0x65, 0x04, 0x05, 0x01, 0xFF, 0xFF, 0xFF };
    int t1 = c.touches;
    for (unsigned i = 0; i < sizeof(g); i++) p.feedAt(g[i], 10001);
    bool okD = c.touches == t1 + 1;
    snprintf(d, sizeof(d), "stale partial + new bytes: %s, truncated %s, unexpected %s, after 20k random bytes %s",
             okA ? "no false touch" : "FALSE TOUCH", okB ? "dropped" : "STUCK", okC ? "skipped" : "BAD", okD ? "ok" : "BAD");
    tReport(out, st, okA && okB && okC && okD, "parser: incomplete / unexpected frames", d);
  }
  // --- W. TouchGuard: a refused noisy press can be retried (2.4 fix) ---
  {
    TouchGuard g; g.reset();
    g.noise(1000, 4, 2);
    bool r1 = g.check(1020, 3, 2, 1, true, 300, 150) == TouchGuard::NOISY;   // refused in the burst
    bool r2 = g.check(1200, 3, 2, 1, true, 300, 150) == TouchGuard::ACCEPT;  // retry 180 ms later: accepted
    bool r3 = g.check(1250, 3, 2, 1, true, 300, 150) == TouchGuard::DUPLICATE;
    snprintf(d, sizeof(d), "noisy press refused, retry accepted, its duplicate dropped");
    tReport(out, st, r1 && r2 && r3, "touch guard retry after a noisy press", d);
  }
  // --- X. Invalid filter / timing parameters (2.4) ---
  {
    PressureRing r; r.reset();
    for (int k = 0; k < 400; k++) r.push(1500, 40, 3250);
    float mv = 0; int nv = 0;
    bool a = !ringReading(r, 0, 10, &mv, &nv) && !ringReading(r, 101, 10, &mv, &nv) &&
             !ringReading(r, 60, 50, &mv, &nv) && !ringReading(r, 60, -1, &mv, &nv) && ringReading(r, 60, 10, &mv, &nv);
    JumpFilter j; j.reset();
    j.update(100, 25, 3, 0);
    bool held = false;
    float v = j.update(200, -5, 3, &held);                       // invalid step: passes, never frozen
    bool b = v == 200 && !held;
    bool c2 = rampUp(10, 255, -1, 0.05f) == 10 && rampUp(10, 255, 850, 0) == 10 && rampUp(10, 0, -1, 0.05f) == 0;
    snprintf(d, sizeof(d), "bad window/trim -> no reading, bad jump step -> pass-through, bad ramp -> no rise (stop still works)");
    tReport(out, st, a && b && c2, "invalid filter / timing parameters", d);
  }
  // --- Y. Repeated UART failures and recovery limits (2.4) ---
  {
    // link never comes back for 2 hours: count recovery actions
    uint32_t t = 0; uint8_t step = 0; int restarts = 0, reinits = 0, inFirstMin = 0;
    while (t < 7200000u) {
      if (LinkRecoveryPlan::restartsDisplay(step)) restarts++; else reinits++;
      if (t < 60000u) inFirstMin++;
      t += LinkRecoveryPlan::gapAfter(step, 3000, 6, 30000);
      step = LinkRecoveryPlan::next(step);
    }
    bool okPlan = inFirstMin <= 12 && restarts <= 125 && step <= 250;
    // parser fed with 500 corrupted frames, then works again at once
    ParserCapture c; memset(&c, 0, sizeof(c));
    NexParser p; p.begin(captureFrame, &c);
    Lcg rng(5);
    for (int i = 0; i < 500; i++) {
      uint8_t f[7] = { 0x65, 0x04, 0x05, 0x01, 0xFF, 0xFF, 0xFF };
      f[1 + rng.next() % 6] ^= (uint8_t)(1 + rng.next() % 255);         // one byte damaged
      for (int k = 0; k < 7; k++) p.feedAt(f[k], (uint32_t)i);
    }
    p.poll(100000, 50);
    int t0 = c.touches;
    const uint8_t g[] = { 0x65, 0x04, 0x05, 0x01, 0xFF, 0xFF, 0xFF };
    for (unsigned i = 0; i < sizeof(g); i++) p.feedAt(g[i], 100001);
    bool okParser = c.touches == t0 + 1;
    RecoveryBudget bud; bud.reset();
    int allowed = 0;
    for (uint32_t k = 0; k < 100; k++) if (bud.allow(k * 1000, 600000, 3)) allowed++;   // 100 task hangs in 100 s
    snprintf(d, sizeof(d), "2 h lost: %d rest, %d re-init (%d in 1st min); parser after 500 bad frames %s; soft restarts %d/100",
             restarts % 1000, reinits % 1000, inFirstMin % 100, okParser ? "ok" : "BAD", allowed % 1000);
    tReport(out, st, okPlan && okParser && allowed == 3, "repeated UART failures, recovery limits", d);
  }
  // --- Z. Filter delay (window + jump filter + IIR) stays small (2.4) ---
  {
    int riseMs = filterStepMs(true), fallMs = filterStepMs(false);
    snprintf(d, sizeof(d), "100 mmHg step -> 90 %% after %d ms (rise, pump on) / %d ms (fall, incl. jump hold)", riseMs, fallMs);
    tReport(out, st, riseMs > 0 && riseMs <= 250 && fallMs > 0 && fallMs <= 400, "filter delay acceptable for the PID", d);
  }
  // --- AA. Simultaneous disturbances: pressure + display + input (2.4) ---
  {
    float e = 0;
    for (uint32_t seed = 1; seed <= 10; seed++) {
      float x = fabsf(simRingEx(1500, 300, 100, 5, 2, 5, 1, seed) - 1500);    // ripple+mains+missing+late+rail+garbage
      if (x > e) e = x;
    }
    ParserCapture c; memset(&c, 0, sizeof(c));
    NexParser p; p.begin(captureFrame, &c);
    Lcg rng(99);
    int sent = 0;
    for (int i = 0; i < 20000; i++) {
      if (i % 400 == 0) {
        const uint8_t t[] = { 0x65, 0x04, 0x05, 0x01, 0xFF, 0xFF, 0xFF };
        for (unsigned k = 0; k < sizeof(t); k++) p.feedAt(t[k], (uint32_t)i);
        sent++;
      } else {
        uint8_t b = (uint8_t)(rng.next() >> 24);
        if (b == 0x65) b = 0x64;
        p.feedAt(b, (uint32_t)i);
      }
      if (i % 50 == 0) p.poll((uint32_t)i + 100, 50);
    }
    Debouncer db; db.reset(true);
    int falsePress = 0;
    for (int i = 0; i < 2000; i++) {                            // 1-sample spikes on the button, 10 % of samples
      bool raw = (rng.next() % 10) != 0;
      if (db.update(raw, 2) && !db.state) falsePress++;
      if (!db.state) { db.update(true, 2); db.update(true, 2); }
    }
    snprintf(d, sizeof(d), "pressure error %.2f mV, touches %d/%d, false button presses %d", e, c.touches, sent, falsePress);
    tReport(out, st, e < 19.8f && c.touches >= sent * 95 / 100 && falsePress < 25, "simultaneous disturbances", d);
  }
  // --- AB. Strict window: full window, coverage per 20 ms part (3.0) ---
  {
    PressureRing r; r.reset();
    uint32_t t = 1000000;
    float mv = 0; int nv = 0;
    for (int k = 0; k < 200; k++) { r.pushAt(1500, t + 125, 40, 3250); t += 250; }   // only 50 ms
    bool notFull = !ringReadingStrict(r, 75, 10, 60, &mv, &nv);
    for (int k = 0; k < 400; k++) { r.pushAt(1500, t + 125, 40, 3250); t += 250; }
    bool full = ringReadingStrict(r, 75, 10, 60, &mv, &nv) && fabsf(mv - 1500) < 1;
    // 15 ms without samples in one 20 ms part (total still 85 % valid): refused
    PressureRing q; q.reset(); t = 2000000;
    for (int k = 0; k < 400; k++) {
      uint32_t ms = (t / 1000) % 100;
      if (!(ms >= 30 && ms < 45)) q.pushAt(1500, t + 125, 40, 3250);
      t += 250;
    }
    bool bunched = !ringReadingStrict(q, 75, 10, 60, &mv, &nv) && ringReading(q, 60, 10, &mv, &nv);
    // 15 % missing samples spread at random: too little coverage -> refused (safe side)
    PressureRing w; w.reset(); t = 3000000;
    Lcg rng(4);
    for (int k = 0; k < 800; k++) { if (rng.next() % 100 >= 15) w.pushAt(1500, t + 125, 40, 3250); t += 250; }
    bool sparse = !ringReadingStrict(w, 75, 10, 60, &mv, &nv);
    snprintf(d, sizeof(d), "50 ms after start %s, full %s, 15 ms gap in one part %s, 15 %% lost %s",
             notFull ? "no reading" : "READING", full ? "ok" : "BAD", bunched ? "refused" : "USED", sparse ? "refused" : "USED");
    tReport(out, st, notFull && full && bunched && sparse, "strict window (full, 75 %, each 20 ms part)", d);
  }
  // --- AC. Fast over-vacuum path (3.0) ---
  {
    const float MV = 7.92f, ATM = 3000.0f;
    PressureRing r; r.reset();
    uint32_t t = 5000000;
    for (int k = 0; k < 400; k++) { r.pushAt((uint16_t)(ATM - 200 * MV), t + 125, 40, 3250); t += 250; }   // 200 mmHg
    // one wrong block (in range!) of 350 mmHg: the median must not trip
    float mv = 0;
    for (int s4 = 0; s4 < 4; s4++) { r.pushAt((uint16_t)(ATM - 350 * MV), t + 125, 40, 3250); t += 250; }
    ringFastMv(r, 8, 4, &mv);
    bool spikeOk = (ATM - mv) / MV < 300.0f;
    for (int k = 0; k < 40; k++) { r.pushAt((uint16_t)(ATM - 200 * MV), t + 125, 40, 3250); t += 250; }
    // real step to 320 mmHg: time until the median shows > 300 mmHg
    int ms = -1;
    for (int k = 0; k < 400 && ms < 0; k++) {
      r.pushAt((uint16_t)(ATM - 320 * MV), t + 125, 40, 3250); t += 250;
      if (k % 4 == 3 && ringFastMv(r, 8, 4, &mv) && (ATM - mv) / MV > 300.0f) ms = k / 4 + 1;
    }
    PressureRing z; z.reset(); t = 6000000;
    for (int k = 0; k < 100; k++) { z.pushAt(3300, t + 125, 40, 3250); t += 250; }      // sensor at the rail
    bool lostOk = !ringFastMv(z, 8, 4, &mv);
    snprintf(d, sizeof(d), "1 wrong block ignored %s, real over-vacuum seen after %d ms, rail -> no reading %s",
             spikeOk ? "yes" : "NO", ms, lostOk ? "yes" : "NO");
    tReport(out, st, spikeOk && ms > 0 && ms <= 6 && lostOk, "fast over-vacuum path (median of 8 ms)", d);
  }
  return st;
}

}  // namespace emc
