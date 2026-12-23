// Receiver.ino  —  Car wash vehicle board (Waveshare ESP32-S3-Relay-6CH)
//
// Role: receive joystick/button commands from the transmitter over ESP-NOW,
// drive the water valves and the winch/drive motor relays, read the four
// End-of-Travel microswitches, and send EoT + output state back.
//
// CHANNEL PLAN (see BoardPins.h): CH1 K1 forward, CH2 K2 reverse, CH3 main
// water (+ selected side bank), CH4 side select, CH5 soap (own injector and
// output to the nozzles), CH6 plain-water sprayer. CH5 and CH6 are never on together.
// bank.
//
// SAFETY MODEL
//   - 4 EoT switches are NORMALLY CLOSED. Closed(LOW) = OK, Open(HIGH) = STOP.
//     An open reads the same whether the limit was reached or a wire/switch
//     failed, so any fault fails safe (motor stops).
//   - Motor direction is two external relays K1/K2 (CH1/CH2). They are MUTUALLY
//     EXCLUSIVE: serviceMotor() guarantees both are never energized at once
//     and enforces a dead-time between opposite directions. This is software
//     only; see docs/review/waveshare_wiring_review.md for the hardware view.
//   - All outputs boot OFF and stay OFF until a valid, fresh command arrives.
//   - If the link goes stale (no valid packets within kLinkTimeoutMs), every
//     output is forced to its safe state.
//   - A tripped EoT switch stops the motor if it is moving toward that limit and
//     blocks that direction only; the other direction still works, and the
//     remote stays armed.
//   - The side selector (CH4) only moves while the water path is closed.
//
// WHAT IS VERIFIED vs ASSUMED
//   VERIFIED (Waveshare docs): pin numbers, active-high relay outputs.
//   VERIFIED (as designed): four NC EoT switches to GND via internal pull-ups.
//   ASSUMED (clearly marked below): which relay is which physical direction,
//   which EoT limits which direction, dead-time and side-change timing, and
//   the button->valve mapping. Isolated in applyCommand()/serviceMotor().
//
// Board target: ESP32S3 Dev Module, USB CDC On Boot enabled, 16 MB flash,
// PSRAM disabled. Relays are active HIGH. Motor current goes through the
// external relays K1/K2, never the on-board relay contacts.

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_task_wdt.h>

#include <CapstoneProtocol.h>
#include <BoardPins.h>

// ---------------------------------------------------------------------------
// ESP-NOW receive callback signature changed between arduino-esp32 2.x and
// 3.x. This firmware targets 3.x (const esp_now_recv_info_t*). Fail loudly at
// compile time on an older core rather than producing a wrong-signature build.
// ---------------------------------------------------------------------------
#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "Receiver targets the ESP32-S3 (Waveshare ESP32-S3-Relay-6CH). Select ESP32S3 Dev Module."
#endif

#if !defined(ESP_ARDUINO_VERSION) || \
    ESP_ARDUINO_VERSION < ESP_ARDUINO_VERSION_VAL(3, 0, 0)
#error "This firmware requires arduino-esp32 core 3.0.0 or newer."
#endif

using namespace capstone;

// ---------------------------------------------------------------------------
// Link configuration
// ---------------------------------------------------------------------------

// Transmitter (ELEGOO ESP-32 kit) STA MAC: 20:50:0d:59:d6:28. Commands from any
// other sender are ignored (see onCommandReceived), and feedback goes only to
// this address. If the remote is ever replaced, update this: the transmitter
// prints its MAC on boot ("[tx] STA MAC: ..."). To accept the first valid
// sender instead (bring-up only), set it to zeros and g_txMacKnown to false.
static uint8_t g_txMac[6] = {0x20, 0x50, 0x0D, 0x59, 0xD6, 0x28};
static bool    g_txMacKnown = true;

// ESP-NOW must use the same Wi-Fi channel on both ends.
static const uint8_t kEspNowChannel = 1;

// Link is "stale" if no valid command arrives within this window. Used as the
// general "is the remote there" timeout for entering the safe state.
static const uint32_t kLinkTimeoutMs = 300;

// MOTION HEARTBEAT: the motor is only allowed to run if a fresh, valid command
// arrived within this (much tighter) window. The TX sends at kSendIntervalMs
// (~50 ms / 20 Hz); this allows a couple of dropped packets, then stops the
// motor. For a large, heavy machine this bounds how far it can coast on a lost
// link. Keep it a small multiple of the TX send interval. CONFIG POINT.
static const uint32_t kMotorHeartbeatMs = 150;

// MAX CONTINUOUS RUN: the motor may not run in one direction longer than this
// without the command returning to stop first. Bounds a stuck input or a
// failed EoT from driving indefinitely. Set 0 to disable. CONFIG POINT.
static const uint32_t kMotorMaxRunMs = 20000;  // 20 s

// How often to push feedback back to the transmitter.
static const uint32_t kFeedbackIntervalMs = 100;

// EoT debounce (clear): the switch must read stably CLOSED this long before
// motion is re-enabled, so a flapping/noisy contact does not re-arm the motor.
static const uint32_t kEotClearMs = 25;

// EoT trip confirm (open): an OPEN must persist this long before we trip. A
// short window rejects EMI glitches from the nearby 12 V contactor/motor
// without meaningfully delaying a real end-of-travel stop. Keep this SMALL so
// the fail-safe response stays fast. CONFIG POINT.
static const uint32_t kEotTripConfirmMs = 5;

// ---------------------------------------------------------------------------
// Shared state between the ESP-NOW callback and loop().
// The callback runs in a different task context, so the handoff is guarded by
// a critical section (portMUX). Keep callback work tiny.
// ---------------------------------------------------------------------------

static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

struct LinkState {
  volatile bool     hasCommand = false;
  volatile uint32_t lastRxMs   = 0;
  CommandPacket     lastCmd{};
  uint16_t          lastSeq = 0;
  bool              seqInit = false;
};
static LinkState g_link;

// ---------------------------------------------------------------------------
// EoT debounced state — four independent NC microswitches.
// Each switch ties its GPIO to GND; read with INPUT_PULLUP.
//   closed (LOW)  = OK, open (HIGH) = tripped (EoT or fault) -> fails safe.
// ---------------------------------------------------------------------------
struct EotChannel {
  uint8_t  pin;
  bool     tripped      = true;   // assume tripped until proven closed (safe)
  bool     lastRaw      = true;   // last raw sample: true == open
  uint32_t stableSince  = 0;      // when the raw level last changed
};
static EotChannel g_eot[4] = {
  {rx_pins::kEot1},
  {rx_pins::kEot2},
  {rx_pins::kEot3},
  {rx_pins::kEot4},
};

// ---------------------------------------------------------------------------
// Output state cache (for feedback reporting)
// ---------------------------------------------------------------------------
static uint8_t g_outputState = 0;
static bool    g_motorInhibited = false;

// ---------------------------------------------------------------------------
// Motor direction state machine.
//
// Relays CH1/CH2 drive the coils of the external reversing pair K1/K2 for the
// winch/drive motor. They are mutually exclusive: both energized puts +12 V on
// both motor leads, and dropping either one then drives the other way. To
// change direction we must open the active relay, wait a dead-time for its
// contacts to physically separate, then close the other. This is done without
// blocking so the safety loop keeps running.
// ---------------------------------------------------------------------------
enum MotorDir : int8_t { kDirStop = 0, kDirC = 1, kDirD = -1 };

// Contactor reversal dead-time: both outputs guaranteed OFF for at least this
// long between OPPOSITE directions, so the contacts physically separate before
// the other closes. Size to the contactor's break time (tens of ms typical);
// err large. CONFIG POINT.
static const uint32_t kMotorDeadTimeMs = 100;

// Motor START dwell: the operator must command the SAME direction continuously
// for at least this long before the contactor actually energizes. This is the
// assistive-tech anti-jitter guard — brief taps, tremor, or a stick flicked
// through a direction will not start the motor. CONFIG POINT; tune to the user.
static const uint32_t kMotorStartDwellMs = 250;

// Waive the start dwell for the FIRST motion right after a fresh arm. Lets the
// operator drive off a limit (or start moving) immediately on re-arming,
// without the dwell delay — useful for a client who should not have to hold
// the stick before it responds. Normal moves still use the full dwell.
// Comment this out to always require the dwell.
#define WAIVE_START_DWELL_ON_FRESH_ARM

struct MotorState {
  int8_t   current      = kDirStop; // what is actually energized right now
  int8_t   desired      = kDirStop; // what the operator is currently asking for
  uint32_t offSince     = 0;        // when both contactors last went OFF
  uint32_t desiredSince = 0;        // when `desired` last changed (for dwell)
  uint32_t runStartMs   = 0;        // when the current energized run began
  bool     maxRunLockout = false;   // true once max-run tripped; clears at stop
  bool     waiting      = false;    // in reversal dead-time before closing
  bool     dwellWaived  = false;    // skip start dwell for the next energize
};
static MotorState g_motor;

// Tracks the transmitter's armed bit across packets so we can detect a fresh
// arm (0 -> 1 transition) on the receiver side.
static bool g_prevArmed = false;

// ---------------------------------------------------------------------------
// Task watchdog. loop() must feed it each pass; if loop() hangs (a blocking
// call, a bug) the chip resets. On reset every output pin floats/releases and
// the relay drivers de-energize everything, so a hang fails to
// the safe state. Critical for an assistive-tech device where a person may be
// in contact with the mechanism. CONFIG POINT (timeout).
// ---------------------------------------------------------------------------
static const uint32_t kWdtTimeoutMs = 1000;

// ===========================================================================
// ESP-NOW receive callback — keep minimal, no serial, no heavy work.
// Signature matches arduino-esp32 3.x (esp_now_recv_info).
// ===========================================================================
void onCommandReceived(const esp_now_recv_info_t* info,
                       const uint8_t* data, int len) {
  if (info == nullptr || data == nullptr || len <= 0) {
    return;
  }

  CommandPacket cmd;
  if (!unpackCommand(data, static_cast<size_t>(len), cmd)) {
    return;  // bad magic/version/type/length/CRC — ignore silently
  }

  // Peer filtering: once we know the transmitter MAC, reject everyone else.
  if (g_txMacKnown) {
    for (int i = 0; i < 6; ++i) {
      if (info->src_addr[i] != g_txMac[i]) {
        return;
      }
    }
  }

  portENTER_CRITICAL_SAFE(&g_mux);
  // Drop duplicates / out-of-order using sequence numbers. Exception: after the
  // link has been silent longer than kLinkTimeoutMs, accept any valid frame, so a
  // transmitter that rebooted (and restarted its counter) is not ignored.
  const uint32_t nowCb = millis();
  bool accept = !g_link.seqInit || seqIsNewer(cmd.seq, g_link.lastSeq) ||
                (nowCb - g_link.lastRxMs) > kLinkTimeoutMs;
  if (accept) {
    g_link.lastSeq   = cmd.seq;
    g_link.seqInit   = true;
    g_link.lastCmd   = cmd;
    g_link.hasCommand = true;
    g_link.lastRxMs  = nowCb;
    if (!g_txMacKnown) {
      // Latch onto the first valid sender until a MAC is hard-configured.
      for (int i = 0; i < 6; ++i) g_txMac[i] = info->src_addr[i];
      g_txMacKnown = true;
    }
  }
  portEXIT_CRITICAL_SAFE(&g_mux);
}

// ===========================================================================
// Output helpers — all failsafe-aware.
// ===========================================================================

// Immediately de-energize BOTH direction contactors. LOW = safe. This is the
// only state in which both outputs may share a level. Updates the state
// machine so serviceMotor() observes the dead-time before any re-close.
void motorStop() {
  digitalWrite(rx_pins::kMotorC, LOW);
  digitalWrite(rx_pins::kMotorD, LOW);
  if (g_motor.current != kDirStop) {
    g_motor.offSince = millis();
  }
  g_motor.current = kDirStop;
  g_motor.waiting = false;
  // Returning to stop clears the max-run lockout: the operator must release to
  // stop and then re-command to run again after a max-run trip.
  g_motor.maxRunLockout = false;
}

// Note: g_motor.dwellWaived is intentionally NOT cleared here. It is set on a
// fresh arm and must survive the stop state so the first commanded move after
// arming can skip the dwell. It is cleared only when that move energizes.

// Record the desired direction. Does not touch the outputs directly; the
// interlocked transition happens in serviceMotor(). Call every control cycle.
// Resets the dwell timer whenever the requested direction changes, so the
// start dwell measures continuous demand for one direction.
void requestMotorDir(int8_t dir) {
  if (dir != g_motor.desired) {
    g_motor.desired = dir;
    g_motor.desiredSince = millis();
  }
}

// Nonblocking motor interlock. Guarantees the two contactors are never
// energized at the same time and that a dead-time elapses between opposite
// directions. Call frequently from loop().
void serviceMotor(uint32_t now) {
  // If commanded to stop, or asked to reverse while a contactor is live,
  // open everything first and start the dead-time.
  if (g_motor.desired == kDirStop) {
    if (g_motor.current != kDirStop) motorStop();
    // Releasing to stop always clears the max-run lockout, even when the motor
    // was already off because the lockout itself stopped it.
    g_motor.maxRunLockout = false;
    return;
  }

  // MAX CONTINUOUS RUN: if a direction has been energized too long, drop it
  // and latch a lockout. The lockout persists (motor stays OFF) until the
  // command returns to stop, so the operator must release before re-running.
  if (g_motor.current != kDirStop && kMotorMaxRunMs != 0 &&
      (now - g_motor.runStartMs) >= kMotorMaxRunMs) {
    motorStop();                    // this clears maxRunLockout...
    g_motor.maxRunLockout = true;   // ...so set it right after
    return;
  }
  if (g_motor.maxRunLockout) {
    return;  // still demanding a direction; stay OFF until released to stop
  }

  if (g_motor.current == g_motor.desired) {
    return;  // already in the right state
  }

  // Need to change to a (different) energized direction.
  if (g_motor.current != kDirStop) {
    // A contactor is live and it's the wrong one: drop both, begin dead-time.
    motorStop();           // sets offSince, current=stop
    g_motor.waiting = true;
    return;
  }

  // current == stop, desired != stop.
  // (a) START DWELL: require continuous demand for this direction before we
  //     energize. Kills jitter / taps / tremor from starting the motor. The
  //     dwell is waived for the first move right after a fresh arm (if the
  //     build enables it).
  if (!g_motor.dwellWaived &&
      (now - g_motor.desiredSince) < kMotorStartDwellMs) {
    return;  // not demanded long enough yet; stay OFF
  }

  // (b) REVERSAL DEAD-TIME: ensure both have been OFF long enough since the
  //     last energized direction before closing a contactor.
  if ((now - g_motor.offSince) < kMotorDeadTimeMs) {
    return;  // still in dead-time; both stay OFF
  }

  g_motor.runStartMs = now;       // start the max-run clock for this run
  g_motor.dwellWaived = false;    // one-shot: next move uses the full dwell
  if (g_motor.desired == kDirC) {
    digitalWrite(rx_pins::kMotorD, LOW);   // belt-and-suspenders
    digitalWrite(rx_pins::kMotorC, HIGH);
    g_motor.current = kDirC;
  } else {  // kDirD
    digitalWrite(rx_pins::kMotorC, LOW);
    digitalWrite(rx_pins::kMotorD, HIGH);
    g_motor.current = kDirD;
  }
  g_motor.waiting = false;
}

// ---------------------------------------------------------------------------
// Water valve rules. CONFIG POINTS.
// ---------------------------------------------------------------------------
// Every valve (Soap, Main Water, Sprayer) only opens while the remote is
// armed. Disarmed = no pressure anywhere, whatever buttons are pressed.
static const bool kWaterNeedsArm = true;
// Plain-water spray turns on automatically while the motor is actually driving
// (a contactor is energized), in either direction.
static const bool kSprayerOnMovement = true;
// Plumbing: soap has its OWN injector and its own output to the nozzles
// (CH5), separate from the plain-water Sprayer path (CH6). What comes out is a
// mix of water and soap, and the injector only works with water flowing
// through it. So while Soap is on (trigger held), Main Water (CH3) is forced
// open. Soap never opens without water flowing. Keep true for this plumbing.
static const bool kSoapNeedsWaterFlow = true;
// The soap path and the plain-water Sprayer path must NEVER be on together.
// Soap wins: while the trigger is held the Sprayer closes, then returns when
// the trigger is released (if driving or the Sprayer button is held). When
// the nozzles switch from one path to the other, both stay closed for this
// long first (break before make), so the two relays can never overlap.
static const uint32_t kPathGapMs = 50;
// The sprayer is downstream of Main Water, so whenever it is on, Main Water
// opens too. Set false if the plumbing does not need it.
static const bool kSprayerOpensMainWater = true;

// SIDE SELECTOR AND OSCILLATION (CH4). CH3 feeds the main bank plus whichever
// side bank CH4 selects (CH4 off = left/front, on = right/back). The receiver
// alone decides the side: while water is flowing it alternates every
// kOscillateDwellMs (5 minutes of spraying time), left/front then right/back
// and so on. The count only advances while water is flowing and carries over
// short pauses, so stop-and-go use still swaps. A long dwell keeps the
// CH3 break (once per swap) rare. Only half the side
// valves are open at a time, which raises pressure at the nozzles and lowers
// the current draw. When no water is wanted the side holds where it is, and
// the next spray starts on that side. No remote or touchscreen input chooses
// the side. Set kSideOscillate false to stay on the left/front bank.
//
// CH4 is NEVER switched while it carries current: the whole water path (CH3,
// CH5, CH6) opens first, CH4 moves after kSideSettleMs, and the water stays
// off for kSideRelayMs more. CH4's contacts therefore move dead and do not
// arc; the break happens at CH3. Each swap is a short break in the water (and
// the main bank pauses too). CONFIG POINTS: set the times from measured valve
// and relay timing.
static const bool     kSideOscillate    = true;
static const uint32_t kOscillateDwellMs = 300000UL;  // 5 minutes of SPRAYING per side
static const uint32_t kSideSettleMs     = 100;   // CH3 off this long before CH4 moves
static const uint32_t kSideRelayMs      = 50;    // water stays off this long after

// Requested valve states from the last applied command (applyCommand writes,
// driveSolenoids reads; both run in loop()).
static bool g_wantSoap      = false;
static bool g_wantMainWater = false;
static bool g_wantSprayer   = false;

// What the outputs are actually doing.
static bool     g_sideRight     = false;  // CH4 state (false at boot = left/front)
static bool     g_ch3On         = false;  // CH3 (main water) state
static uint32_t g_ch3OffSince   = 0;      // when CH3 last went off
static uint32_t g_sideChangedAt = 0;      // when CH4 last changed
static bool     g_soapOn        = false;  // CH5 (soap path) state
static bool     g_sprayerOn     = false;  // CH6 (plain-water sprayer path) state
static uint32_t g_soapOffSince  = 0;      // when CH5 last went off
static uint32_t g_sprayerOffSince = 0;    // when CH6 last went off

// Oscillation state.
static bool     g_oscActive    = false;   // water is flowing and the side is alternating
static bool     g_oscWantRight = false;   // side the oscillator is asking for
static uint32_t g_oscOnMs      = 0;       // water-on time on the current side
static uint32_t g_oscLastMs    = 0;       // last pass, to measure elapsed time

// Close every water valve. CH4 (side selector) is deliberately left where it
// is: moving it here could happen while CH3 is still conducting. Closing CH3
// is what makes the next side change safe.
void allSolenoidsOff() {
  g_wantSoap = g_wantMainWater = g_wantSprayer = false;
  digitalWrite(rx_pins::kSolMainWater, LOW);
  digitalWrite(rx_pins::kSolSoap,      LOW);
  digitalWrite(rx_pins::kSolSprayer,   LOW);
  const uint32_t t = millis();
  if (g_ch3On)     { g_ch3On = false;     g_ch3OffSince = t; }
  if (g_soapOn)    { g_soapOn = false;    g_soapOffSince = t; }
  if (g_sprayerOn) { g_sprayerOn = false; g_sprayerOffSince = t; }
}

// Apply valve requests plus the automatic rules. Call every loop pass AFTER
// serviceMotor(), so "moving" means a contactor is really energized right now.
void driveSolenoids(uint32_t now) {
  // Every input here is already false while disarmed (applyCommand gates the
  // requests, and the motor cannot run disarmed), so disarmed = all closed.
  const bool moving = (g_motor.current != kDirStop);
  bool soap = g_wantSoap;
  // Plain water sprays on movement and on the Sprayer button, but never while
  // Soap is on: soap and plain water are separate paths to the nozzles and
  // must not be open together. Soap wins.
  bool sprayer = (g_wantSprayer || (kSprayerOnMovement && moving)) && !soap;
  // Main Water feeds both paths: it opens for the sprayer, and for soap (the
  // injector needs water flowing), or from its own button.
  bool mainWater = g_wantMainWater ||
                   (kSprayerOpensMainWater && sprayer) ||
                   (kSoapNeedsWaterFlow && soap);

  // --- Which side do we want? ---
  // Remember whether any water is wanted BEFORE the changeover below closes it.
  const bool waterWanted = mainWater;
  bool wantSideRight = g_sideRight;  // default: hold the current side
  if (kSideOscillate) {
    // Count only the time water is wanted. A pause (stick released, trigger
    // let go) does not restart the count, so a 5-minute dwell still swaps
    // during stop-and-go use.
    const uint32_t dt = now - g_oscLastMs;
    g_oscLastMs = now;
    if (!waterWanted) {
      g_oscActive = false;               // no water: hold the side where it is
      wantSideRight = g_sideRight;
    } else {
      if (!g_oscActive) {
        // Water just started: continue on whatever side CH4 is already on.
        g_oscActive = true;
        g_oscWantRight = g_sideRight;
      } else {
        g_oscOnMs += dt;
      }
      if (g_sideRight == g_oscWantRight && g_oscOnMs >= kOscillateDwellMs) {
        g_oscWantRight = !g_oscWantRight;  // time to swap sides
      }
      wantSideRight = g_oscWantRight;
    }
  }

  // --- Side selector (CH4) sequencing. ---
  if (g_sideRight != wantSideRight) {
    // A side change is pending: close the whole water path first (soap and
    // sprayer need flow, so they close with CH3). Move CH4 only after CH3 has
    // been off long enough for its current to stop, so CH4 never breaks load.
    soap = sprayer = mainWater = false;
    if (!g_ch3On && (now - g_ch3OffSince) >= kSideSettleMs) {
      g_sideRight = wantSideRight;
      digitalWrite(rx_pins::kSolSide, g_sideRight ? HIGH : LOW);
      g_sideChangedAt = now;
      g_oscOnMs = 0;  // the next swap is timed from here
    }
  } else if ((now - g_sideChangedAt) < kSideRelayMs) {
    // CH4 just moved: keep water off until its contacts have settled.
    soap = sprayer = mainWater = false;
  }

  // --- Soap / Sprayer break-before-make. ---
  // A path may only open once the other path is closed and has stayed closed
  // for kPathGapMs, so CH5 and CH6 are never energized at the same time.
  if (sprayer && !g_sprayerOn &&
      (g_soapOn || (now - g_soapOffSince) < kPathGapMs)) {
    sprayer = false;
  }
  if (soap && !g_soapOn &&
      (g_sprayerOn || (now - g_sprayerOffSince) < kPathGapMs)) {
    soap = false;
  }
  if (soap && sprayer) sprayer = false;  // invariant: never both (cannot happen)

  // Track CH3 so the next side change knows how long it has been off.
  if (mainWater) {
    g_ch3On = true;
  } else if (g_ch3On) {
    g_ch3On = false;
    g_ch3OffSince = now;
  }
  // Track the two spray paths for the gap above.
  if (soap) {
    g_soapOn = true;
  } else if (g_soapOn) {
    g_soapOn = false;
    g_soapOffSince = now;
  }
  if (sprayer) {
    g_sprayerOn = true;
  } else if (g_sprayerOn) {
    g_sprayerOn = false;
    g_sprayerOffSince = now;
  }

  // Close first, open last, so CH5 and CH6 are never both HIGH.
  if (!soap)    digitalWrite(rx_pins::kSolSoap,    LOW);
  if (!sprayer) digitalWrite(rx_pins::kSolSprayer, LOW);
  digitalWrite(rx_pins::kSolMainWater, mainWater ? HIGH : LOW);
  if (soap)     digitalWrite(rx_pins::kSolSoap,    HIGH);
  if (sprayer)  digitalWrite(rx_pins::kSolSprayer, HIGH);

  bitWrite(g_outputState, kOutSoap,      soap       ? 1 : 0);
  bitWrite(g_outputState, kOutMainWater, mainWater  ? 1 : 0);
  bitWrite(g_outputState, kOutSprayer,   sprayer    ? 1 : 0);
  bitWrite(g_outputState, kOutSideRight, g_sideRight ? 1 : 0);
}

void enterSafeState() {
  // After a reset or a stale link, the next armed=1 is not a fresh arm: only an
  // observed 0 -> 1 transition may waive the start dwell.
  g_prevArmed = true;
  g_motor.dwellWaived = false;
  requestMotorDir(kDirStop);
  motorStop();
  allSolenoidsOff();
  g_motorInhibited = false;  // no command applied; nothing is being inhibited
  g_outputState = 0;
}

// Reads one EoT switch and updates its debounced tripped flag.
// Returns the current (debounced) tripped state.
//
// NC switch to GND with internal pull-up: closed -> LOW, open -> HIGH.
// Open == tripped (end of travel, broken wire, failed switch, unplugged).
// Both transitions are debounced, but asymmetrically:
//   - trip  (open):   confirmed after kEotTripConfirmMs (short, EMI reject)
//   - clear (closed): confirmed after kEotClearMs       (longer, anti-flap)
// Starts tripped, so power-up and any uncertainty fail safe.
bool updateEot(EotChannel& ch, uint32_t now) {
  bool rawOpen = (digitalRead(ch.pin) == HIGH);

  // Restart the stability timer whenever the raw level changes.
  if (rawOpen != ch.lastRaw) {
    ch.lastRaw = rawOpen;
    ch.stableSince = now;
  }

  const uint32_t held = now - ch.stableSince;

  if (rawOpen) {
    // Trip once the open has been stable long enough.
    if (!ch.tripped && held >= kEotTripConfirmMs) {
      ch.tripped = true;
    }
  } else {
    // Clear once the closed contact has been stable long enough.
    if (ch.tripped && held >= kEotClearMs) {
      ch.tripped = false;
    }
  }
  return ch.tripped;
}

// ---------------------------------------------------------------------------
// Command application — THE conservative placeholder mapping lives here.
// Isolated so the motor/solenoid behavior can be tuned without touching the
// link, safety, or feedback logic.
// ---------------------------------------------------------------------------
void applyCommand(const CommandPacket& cmd, bool blockForward,
                  bool blockReverse, bool motorHeartbeatOk) {
  // --- Solenoids ---
  // Solenoid REQUESTS are recorded here and applied by driveSolenoids() after
  // serviceMotor(), so the sprayer can follow the real contactor state.
  //   ALL water needs Arm (kWaterNeedsArm): disarmed = no valve open, no
  //   pressure, whatever buttons are pressed. (CH3 main, CH5 soap, CH6 sprayer;
  //   CH4 picks the side and is sequenced separately.)
  //   Soap        : only while the trigger (or touchscreen Soap) is held. Its
  //                 injector needs flow, so it also opens Main Water. It
  //                 replaces the plain-water sprayer while held (never both).
  //   Main Water  : touchscreen button, and automatically under the rules in
  //                 driveSolenoids().
  //   Sprayer     : plain-water spray. Touchscreen button, and automatically
  //                 while driving (kSprayerOnMovement).
  // The transmitter only sets a bit while the input is held and fresh, and this
  // function only runs while the link is fresh, so a lost link or a stale
  // display closes the valves.
  const bool armed = bitRead(cmd.status, kTxArmed);
  const bool waterOk = armed || !kWaterNeedsArm;
  g_wantSoap      = waterOk && bitRead(cmd.buttons, kBtnSoap);
  g_wantMainWater = waterOk && bitRead(cmd.buttons, kBtnMainWater);
  g_wantSprayer   = waterOk && bitRead(cmd.buttons, kBtnSprayer);

  // --- Motor: digital stick directions select a direction contactor. ---
  // Motion rule: any UP => forward (contactor C), any DOWN => reverse
  // (contactor D). Both pressed (fault / EMI, impossible on a real stick) =>
  // STOP, not an arbitrary pick. LEFT and RIGHT are ignored for motion.
  //
  // Motion requires the remote to be ARMED (kTxArmed) and a fresh heartbeat.
  // EoT limits are DIRECTIONAL: a tripped FORWARD limit blocks only forward,
  // a tripped REVERSE limit blocks only reverse, so the operator can always
  // drive off a limit (see blockForward/blockReverse from the loop).
  const bool up    = bitRead(cmd.dirs, kDirUp);
  const bool down  = bitRead(cmd.dirs, kDirDown);

#ifdef WAIVE_START_DWELL_ON_FRESH_ARM
  // Fresh arm (disarmed -> armed): waive the start dwell for the next motion so
  // the operator can drive off immediately. Consumed on the next energize.
  if (armed && !g_prevArmed) {
    g_motor.dwellWaived = true;
  }
#endif
  g_prevArmed = armed;

  // Base gate: disarmed or stale heartbeat stops ALL motion.
  const bool baseInhibit = !armed || !motorHeartbeatOk;

  int8_t desired = kDirStop;
  if (!baseInhibit) {
    if (up && !down && !blockForward) {
      desired = kDirC;   // FORWARD (CONFIG POINT: C = physical forward)
    } else if (down && !up && !blockReverse) {
      desired = kDirD;   // REVERSE (CONFIG POINT: D = physical reverse)
    }
    // up&&down, or a direction blocked by its EoT limit -> kDirStop (fail safe)
  }
  requestMotorDir(desired);

  // "Inhibited" for feedback = commanded a direction but it was blocked (by
  // base gate OR by the limit for that direction).
  const bool wantedMotion = (up != down);  // exactly one direction requested
  g_motorInhibited = wantedMotion && (desired == kDirStop);

  // kOutMotorActive is set in loop() after serviceMotor(), from the real state.
  bitWrite(g_outputState, kOutMotorInhibited, g_motorInhibited ? 1 : 0);
}

// ===========================================================================
// Feedback
// ===========================================================================
// Copy the latched transmitter MAC under the lock (the callback writes it).
static bool snapshotTxMac(uint8_t out[6]) {
  bool known;
  portENTER_CRITICAL(&g_mux);
  known = g_txMacKnown;
  if (known) memcpy(out, g_txMac, 6);
  portEXIT_CRITICAL(&g_mux);
  return known;
}

void sendFeedback(uint16_t ackSeq, uint8_t eotMask) {
  uint8_t mac[6];
  if (!snapshotTxMac(mac)) {
    return;  // nobody to talk to yet
  }

  FeedbackPacket fb{};
  fb.seq = ackSeq;
  fb.eot_state = eotMask;  // bits kEot1..kEot4
  fb.output_state = g_outputState;

  uint8_t frame[kFeedbackFrameSize];
  size_t n = packFeedback(fb, frame, sizeof(frame));
  if (n == 0) {
    return;
  }
  esp_now_send(mac, frame, n);
}

// Ensure the transmitter is registered as an ESP-NOW peer before sending.
void ensurePeer() {
  uint8_t mac[6];
  if (!snapshotTxMac(mac)) return;
  if (esp_now_is_peer_exist(mac)) return;

  esp_now_peer_info_t peer{};
  for (int i = 0; i < 6; ++i) peer.peer_addr[i] = mac[i];
  peer.channel = kEspNowChannel;
  peer.encrypt = false;
  esp_now_add_peer(&peer);
}

// ===========================================================================
// Setup / loop
// ===========================================================================
void setup() {
  Serial.begin(115200);
  delay(50);
  Serial.println(F("[rx] boot"));

  // --- Outputs OFF first, before enabling as outputs. ---
  pinMode(rx_pins::kSolMainWater, OUTPUT); digitalWrite(rx_pins::kSolMainWater, LOW);
  pinMode(rx_pins::kSolSoap,      OUTPUT); digitalWrite(rx_pins::kSolSoap,      LOW);
  pinMode(rx_pins::kSolSprayer,   OUTPUT); digitalWrite(rx_pins::kSolSprayer,   LOW);
  pinMode(rx_pins::kSolSide,      OUTPUT); digitalWrite(rx_pins::kSolSide,      LOW);

  pinMode(rx_pins::kMotorC, OUTPUT); digitalWrite(rx_pins::kMotorC, LOW);
  pinMode(rx_pins::kMotorD, OUTPUT); digitalWrite(rx_pins::kMotorD, LOW);

  // --- EoT switches: four NC contacts to GND, internal pull-ups. ---
  for (int i = 0; i < 4; ++i) {
    pinMode(g_eot[i].pin, INPUT_PULLUP);
  }

  enterSafeState();

  // --- Wi-Fi / ESP-NOW ---
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(kEspNowChannel, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println(F("[rx] esp_now_init FAILED"));
    // Without the link we must stay safe. Halt in safe state.
    while (true) { enterSafeState(); delay(100); }
  }
  esp_now_register_recv_cb(onCommandReceived);

  // --- Task watchdog: reset the chip if loop() stops feeding it. ---
  // On reset all outputs release and the relays de-energize, opening the contactor
  // coils and solenoid valves -> safe. arduino-esp32 3.x API.
  esp_task_wdt_config_t wdt_cfg = {
    .timeout_ms = kWdtTimeoutMs,
    .idle_core_mask = 0,   // don't watch idle tasks
    .trigger_panic = true, // panic -> reset on timeout
  };
  // The Arduino core may or may not have already initialized the TWDT
  // (depends on build config). reconfigure() works if it's running; if not,
  // it returns ESP_ERR_INVALID_STATE and we init() instead. Then subscribe
  // the current (loop/Arduino) task.
  if (esp_task_wdt_reconfigure(&wdt_cfg) == ESP_ERR_INVALID_STATE) {
    esp_task_wdt_init(&wdt_cfg);
  }
  esp_task_wdt_add(NULL);

  Serial.print(F("[rx] STA MAC: "));
  Serial.println(WiFi.macAddress());
  Serial.println(F("[rx] ready"));
}

void loop() {
  const uint32_t now = millis();

  // --- Snapshot the latest command from the callback safely. ---
  CommandPacket cmd{};
  bool     haveCmd = false;
  uint32_t lastRx  = 0;
  portENTER_CRITICAL(&g_mux);
  haveCmd = g_link.hasCommand;
  cmd     = g_link.lastCmd;
  lastRx  = g_link.lastRxMs;
  portEXIT_CRITICAL(&g_mux);

  // --- EoT first: safety input drives everything. ---
  // Each switch blocks only the direction it limits, so the operator can
  // always drive AWAY from a tripped limit. A broken/unplugged switch reads
  // tripped (NC fail-safe) and blocks its tagged direction.
  uint8_t eotMask = 0;
  bool blockForward = false;
  bool blockReverse = false;
  for (int i = 0; i < 4; ++i) {
    bool tripped = updateEot(g_eot[i], now);
    bitWrite(eotMask, i, tripped ? 1 : 0);  // bit i == kEot1..kEot4
    if (tripped) {
      if (rx_pins::kEotLimits[i] == rx_pins::kLimitsForward) blockForward = true;
      else                                                   blockReverse = true;
    }
  }

  // --- Link freshness (two levels). ---
  // General link timeout -> full safe state (motor + solenoids off).
  // Read the clock AFTER the snapshot of lastRx. The callback can stamp lastRx
  // after the loop-top `now` was taken; subtracting from that older `now` would
  // wrap to ~4e9 and look stale. A fresh read is never older than the stamp, so
  // the modular subtraction is correct (also across the 49.7-day millis wrap).
  const uint32_t age = millis() - lastRx;
  const bool linkStale = !haveCmd || age > kLinkTimeoutMs;
  // Tighter MOTION HEARTBEAT -> motor only runs on a very recent command.
  // Bounds how far a heavy machine can coast if the receiver loses the remote
  // mid-travel, independent of the looser link timeout above.
  const bool motorHeartbeatOk =
      haveCmd && age <= kMotorHeartbeatMs;

  if (linkStale) {
    // No fresh command at all: everything off.
    enterSafeState();
  } else {
    // Link is alive enough for solenoids/feedback; motor additionally gated by
    // the heartbeat and per-direction EoT limits.
    applyCommand(cmd, blockForward, blockReverse, motorHeartbeatOk);
  }

  // --- Service the interlocked motor contactors every cycle. ---
  // Runs regardless of link state so dead-time and mutual exclusion are always
  // enforced, even while transitioning into the safe state.
  serviceMotor(now);
  // Report what the contactors are really doing, not just what was requested.
  bitWrite(g_outputState, kOutMotorActive, g_motor.current != kDirStop ? 1 : 0);

  // --- Valves: requests + automatic rules (sprayer on movement). ---
  // Runs every pass, after serviceMotor(). In the safe state the requests are
  // cleared and the motor is stopped, so this keeps everything off. The motor
  // stops on a stale heartbeat (150 ms), so movement-spray follows it.
  driveSolenoids(now);

  // --- Periodic feedback to the transmitter. ---
  static uint32_t lastFb = 0;
  if (now - lastFb >= kFeedbackIntervalMs) {
    lastFb = now;
    ensurePeer();
    uint16_t ackSeq = haveCmd ? cmd.seq : 0;
    sendFeedback(ackSeq, eotMask);
  }

  // --- Feed the watchdog last: a hang anywhere above fails to a reset. ---
  esp_task_wdt_reset();

  // Nonblocking: no delay(). Loop spins fast; work is time-gated above.
}
