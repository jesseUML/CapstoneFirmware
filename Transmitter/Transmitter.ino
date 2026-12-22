// Transmitter.ino  —  Car wash handheld remote (ELEGOO ESP-32 kit, ESP32-WROOM-32)
//
// Role: read the 8-way DIGITAL joystick (4 direction switches) + 2 top buttons
// (Soap trigger, Arm button), send commands to the receiver over ESP-NOW at a
// fixed cadence, and reflect the receiver's End-of-Travel state on the LEDs.
//
// INPUT MODEL (digital)
//   Stick: 4 switches U/D/L/R; diagonals are two adjacent switches.
//     Motion rule (applied on the receiver): any UP = forward, any DOWN =
//     reverse, both/neither = stop. LEFT/RIGHT are read but unused. The spray
//     side is not chosen from the remote: the receiver alternates it itself.
//   Top trigger -> Soap solenoid.
//   Top button  -> Arm (latching toggle, see ARM MODEL).
//
// ARM MODEL (assistive-tech: no sustained hold required)
//   - A quick PRESS of the arm button toggles armed on; pressing again
//     disarms. The client does not hold anything to operate.
//   - Motion (stick directions) is only sent to the receiver while ARMED; the
//     receiver also independently requires the kTxArmed status bit.
//   - Auto-disarms (and requires a fresh press to re-arm) on ANY safety
//     condition: a NEW EoT trip (from receiver), link loss, boot, or an inactivity
//     timeout (armed but no stick input for kArmInactivityMs).
//   - Water (Soap, Main Water, Sprayer) is also gated by Arm, on the RECEIVER
//     (kWaterNeedsArm): disarmed = no valve opens. Button bits are still sent
//     while disarmed; the receiver ignores them.
//
// TOUCHSCREEN (UART2, see DISPLAY LINK)
//   A touchscreen board can drive the same inputs as the joystick (forward /
//   reverse, Soap, Arm) plus Main Water and Sprayer. It sends its CURRENT held
//   state about every 50 ms. The transmitter merges it with the joystick:
//     - directions and buttons are OR-ed; UP+DOWN from any mix => receiver
//       stops (opposing inputs never move the vehicle),
//     - if the display stays silent or its frames stop changing for
//       kDisplayHeartbeatMs, ALL display inputs read as released, so a held
//       button or a frozen display cannot keep anything running,
//     - Arm from the display toggles like the physical button (edge only).
//   The joystick keeps working with no display attached.
//
// LED BEHAVIOR (priority order; link loss and EoT trips show even when
// disarmed, because they cause the disarm)
//   Link lost      : all four blink together (EoT state unknown).
//   Any EoT tripped: each LED shows its switch (switch i -> LED i). Steady while
//                    disarmed, flashing (2 Hz) while armed.
//   Disarmed       : LED1 slow-blinks (invite a press to arm), others off.
//   Armed, all OK  : all LEDs off.
//
// Board target: generic ESP32 (ESP32 Dev Module), PSRAM disabled.

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_random.h>

#include <CapstoneProtocol.h>
#include <BoardPins.h>

// ESP-NOW receive callback signature requires arduino-esp32 core 3.x.
#if !defined(ESP_ARDUINO_VERSION) || \
    ESP_ARDUINO_VERSION < ESP_ARDUINO_VERSION_VAL(3, 0, 0)
#error "This firmware requires arduino-esp32 core 3.0.0 or newer."
#endif

using namespace capstone;

// ---------------------------------------------------------------------------
// Link configuration
// ---------------------------------------------------------------------------

// Receiver (Waveshare ESP32-S3-Relay-6CH) STA MAC: ac:27:6e:bb:d7:e4.
// Commands go to this address only. If the receiver board is ever replaced,
// update this (the receiver prints its MAC on boot: "[rx] STA MAC: ...").
// For bring-up with an unknown board, use {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF}
// (broadcast) instead; broadcast frames get no delivery acknowledgement.
static uint8_t g_rxMac[6] = {0xAC, 0x27, 0x6E, 0xBB, 0xD7, 0xE4};

static const uint8_t  kEspNowChannel   = 1;   // must match receiver
static const uint32_t kSendIntervalMs  = 50;  // 20 Hz command cadence
static const uint32_t kLinkTimeoutMs   = 300; // no feedback -> link lost
static const uint32_t kBlinkIntervalMs = 200; // link-lost LED blink rate
static const uint32_t kArmedTripBlinkMs = 250; // armed + EoT tripped LED flash

// The receiver echoes the seq of the last command it ACCEPTED in each feedback.
// If that falls this far behind what we are sending (10 x 50 ms = 500 ms), the
// receiver is not accepting our commands, so the link counts as lost even if
// feedback keeps arriving.
static const uint16_t kMaxAckLag = 10;

// DISPLAY LINK (touchscreen). 3.3 V logic UART, 8N1, shared GND.
static const uint32_t kDisplayBaud            = 115200;
// Display inputs count only while a NEW display frame arrived within this
// window. The display sends about every 50 ms; this tolerates a couple of
// lost frames. CONFIG POINT; keep a small multiple of the display send rate.
static const uint32_t kDisplayHeartbeatMs     = 150;
static const uint32_t kDisplayStatusIntervalMs = 100;  // status back to display

// Input conditioning
static const uint32_t kDebounceMs = 20;

// ---------------------------------------------------------------------------
// Arm model
// ---------------------------------------------------------------------------

// Inactivity timeout: if armed but no stick input arrives for this long, auto
// disarm. Set to 0 to disable. CONFIG POINT (default 30 s).
static const uint32_t kArmInactivityMs = 30000;

// ---------------------------------------------------------------------------
// Feedback state from receiver (updated in ESP-NOW callback).
// ---------------------------------------------------------------------------
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t g_lastFeedbackMs = 0;
static volatile uint8_t  g_eotState = 0;       // last known EoT bits
static volatile bool     g_haveFeedback = false;
static volatile uint8_t  g_outputStateFb = 0;  // last known receiver outputs
static volatile uint16_t g_fbSeq = 0;          // last command seq the receiver accepted

// ---------------------------------------------------------------------------
// Arm state (latching toggle).
// ---------------------------------------------------------------------------
static bool     g_armed = false;
static uint8_t  g_prevEot = 0;         // EoT bits seen on the previous pass
// Set when Arm is pressed while a direction is already held. Motion is not sent
// until every direction input has been released once, so arming never starts
// the winch by itself.
static bool     g_needRelease = false;

// Only UP and DOWN move the vehicle; LEFT/RIGHT held at arm time are harmless.
static const uint8_t kMotionDirMask = (1U << kDirUp) | (1U << kDirDown);
static uint32_t g_lastActivityMs = 0;  // last time a stick direction was active

// ---------------------------------------------------------------------------
// Debounced digital input. Pressed = LOW (internal pull-ups, active-low).
// ---------------------------------------------------------------------------
struct DigitalIn {
  uint8_t  pin;
  bool     stable    = false;  // debounced pressed state
  bool     lastRaw   = false;
  uint32_t changedAt = 0;
};

// Stick direction switches, in DirBit order (Up, Down, Left, Right).
static DigitalIn g_dirs[4] = {
  {tx_pins::kStickUp},
  {tx_pins::kStickDown},
  {tx_pins::kStickLeft},
  {tx_pins::kStickRight},
};

// Top buttons.
static DigitalIn g_soap{tx_pins::kTopSoap};
static DigitalIn g_arm{tx_pins::kTopArm};

static uint16_t g_seq = 0;

// ---------------------------------------------------------------------------
// Touchscreen input state (UART). Only touched from loop().
// ---------------------------------------------------------------------------
static FrameStream g_dispStream;
static bool        g_dispHave      = false;
static uint16_t    g_dispLastSeq   = 0;
static uint32_t    g_dispLastNewMs = 0;  // last time the display seq CHANGED
static uint8_t     g_dispDirs      = 0;
static uint8_t     g_dispButtons   = 0;
// Previous display Arm level for edge detection. Held TRUE while the display
// is stale so a display that (re)appears already holding Arm does not toggle.
static bool        g_dispArmPrev   = true;

// ===========================================================================
// ESP-NOW receive callback (feedback from receiver). Keep minimal.
// ===========================================================================
void onFeedbackReceived(const esp_now_recv_info_t* info,
                        const uint8_t* data, int len) {
  if (data == nullptr || len <= 0) return;

  FeedbackPacket fb;
  if (!unpackFeedback(data, static_cast<size_t>(len), fb)) {
    return;  // invalid frame
  }

  portENTER_CRITICAL_SAFE(&g_mux);
  g_eotState       = fb.eot_state;
  g_outputStateFb  = fb.output_state;
  g_fbSeq          = fb.seq;
  g_lastFeedbackMs = millis();
  g_haveFeedback   = true;
  portEXIT_CRITICAL_SAFE(&g_mux);
}

// ===========================================================================
// Input helpers
// ===========================================================================

// Debounce one input. Returns debounced pressed state. Pressed = LOW.
bool updateInput(DigitalIn& d, uint32_t now) {
  bool rawPressed = (digitalRead(d.pin) == LOW);
  if (rawPressed != d.lastRaw) {
    d.lastRaw = rawPressed;
    d.changedAt = now;
  }
  if ((now - d.changedAt) >= kDebounceMs) {
    d.stable = rawPressed;
  }
  return d.stable;
}

// Rising-edge detector for the arm button (toggle on press, not on release).
bool armPressedEdge(uint32_t now) {
  static bool prev = false;
  bool pressed = updateInput(g_arm, now);
  bool edge = pressed && !prev;
  prev = pressed;
  return edge;
}

// ===========================================================================
// Touchscreen link
// ===========================================================================

// Drain pending UART bytes (bounded per call so loop() stays responsive) and
// record the newest valid display input. A frame whose seq equals the previous
// one does NOT refresh the heartbeat, so a frozen sender replaying the same
// frame is treated as silent.
void pollDisplay(uint32_t now) {
  for (int i = 0; i < 64 && Serial2.available() > 0; ++i) {
    if (!g_dispStream.push(static_cast<uint8_t>(Serial2.read()))) continue;
    DisplayInputPacket in;
    if (peekType(g_dispStream.frame(), g_dispStream.length()) != kMsgDisplayInput ||
        !unpackDisplayInput(g_dispStream.frame(), g_dispStream.length(), in)) {
      continue;
    }
    g_dispDirs    = in.dirs & 0x0F;
    g_dispButtons = in.buttons;
    if (!g_dispHave || in.seq != g_dispLastSeq) {
      g_dispLastSeq   = in.seq;
      g_dispLastNewMs = now;
    }
    g_dispHave = true;
  }
}

bool displayFresh(uint32_t now) {
  return g_dispHave && (now - g_dispLastNewMs) <= kDisplayHeartbeatMs;
}

// Tell the display what to show. Skipped if the UART TX buffer lacks room, so
// this can never block the control loop.
void sendDisplayStatus(bool linkLost) {
  uint8_t eot, outs;
  portENTER_CRITICAL(&g_mux);
  eot  = g_eotState;
  outs = g_outputStateFb;
  portEXIT_CRITICAL(&g_mux);

  DisplayStatusPacket st{};
  st.eot_state    = linkLost ? 0 : eot;
  st.output_state = linkLost ? 0 : outs;
  bitWrite(st.status, kDispArmed,  g_armed ? 1 : 0);
  bitWrite(st.status, kDispLinkOk, linkLost ? 0 : 1);

  uint8_t frame[kDisplayStatusFrameSize];
  size_t n = packDisplayStatus(st, frame, sizeof(frame));
  if (n == 0 || Serial2.availableForWrite() < static_cast<int>(n)) return;
  Serial2.write(frame, n);
}

// ===========================================================================
// LED update from arm state + receiver feedback + link state.
// ===========================================================================
void updateLeds(uint32_t now, bool linkLost) {
  uint8_t eot;
  portENTER_CRITICAL(&g_mux);
  eot = g_eotState;
  portEXIT_CRITICAL(&g_mux);

  static const uint8_t kEotLeds[4] = {
    tx_pins::kLed1, tx_pins::kLed2, tx_pins::kLed3, tx_pins::kLed4,
  };

  // Priority: link lost, then EoT trips, then the arm state. Link loss and EoT
  // trips also disarm the remote, so they must show whether or not it is armed.
  if (linkLost) {
    // EoT state unknown: blink all four together.
    bool on = ((now / kBlinkIntervalMs) & 1U) != 0;
    for (int i = 0; i < 4; ++i) digitalWrite(kEotLeds[i], on ? HIGH : LOW);
    return;
  }

  if ((eot & 0x0F) != 0) {
    // Link OK, at least one switch tripped: each LED tracks its switch.
    // Disarmed: tripped LEDs steady. Armed: tripped LEDs flash, so the operator
    // can see the re-arm press worked.
    const bool flashOn = !g_armed || (((now / kArmedTripBlinkMs) & 1U) != 0);
    for (int i = 0; i < 4; ++i) {
      digitalWrite(kEotLeds[i], (bitRead(eot, i) && flashOn) ? HIGH : LOW);
    }
    return;
  }

  if (!g_armed) {
    // Disarmed, nothing tripped: slow-blink LED1 to invite a press.
    bool on = ((now / 500) & 1U) != 0;
    digitalWrite(tx_pins::kLed1, on ? HIGH : LOW);
    digitalWrite(tx_pins::kLed2, LOW);
    digitalWrite(tx_pins::kLed3, LOW);
    digitalWrite(tx_pins::kLed4, LOW);
    return;
  }

  // Armed, link OK, nothing tripped: all LEDs off.
  for (int i = 0; i < 4; ++i) digitalWrite(kEotLeds[i], LOW);
}

// ===========================================================================
// Send a command frame.
// ===========================================================================
void sendCommand(uint8_t dirs, uint8_t buttons, bool armed) {
  CommandPacket cmd{};
  cmd.seq     = g_seq++;
  cmd.dirs    = dirs;
  cmd.buttons = buttons;
  cmd.status  = 0;
  bitWrite(cmd.status, kTxArmed, armed ? 1 : 0);

  uint8_t frame[kCommandFrameSize];
  size_t n = packCommand(cmd, frame, sizeof(frame));
  if (n == 0) return;
  esp_now_send(g_rxMac, frame, n);
}

// ===========================================================================
// Setup / loop
// ===========================================================================
void setup() {
  Serial.begin(115200);
  delay(50);
  Serial.println(F("[tx] boot"));

  // Indicator LEDs OFF first.
  pinMode(tx_pins::kLed1, OUTPUT); digitalWrite(tx_pins::kLed1, LOW);
  pinMode(tx_pins::kLed2, OUTPUT); digitalWrite(tx_pins::kLed2, LOW);
  pinMode(tx_pins::kLed3, OUTPUT); digitalWrite(tx_pins::kLed3, LOW);
  pinMode(tx_pins::kLed4, OUTPUT); digitalWrite(tx_pins::kLed4, LOW);

  // All six inputs: internal pull-ups, switch to GND, idle HIGH / pressed LOW.
  pinMode(tx_pins::kStickUp,    INPUT_PULLUP);
  pinMode(tx_pins::kStickDown,  INPUT_PULLUP);
  pinMode(tx_pins::kStickLeft,  INPUT_PULLUP);
  pinMode(tx_pins::kStickRight, INPUT_PULLUP);
  pinMode(tx_pins::kTopSoap,    INPUT_PULLUP);
  pinMode(tx_pins::kTopArm,     INPUT_PULLUP);

  // Always start disarmed.
  g_armed = false;
  Serial.println(F("[tx] disarmed — press the arm button to enable motion"));

  // Wi-Fi / ESP-NOW
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(kEspNowChannel, WIFI_SECOND_CHAN_NONE);

  // Random start (radio is on, so entropy is good) so a rebooted remote does not
  // repeat sequence numbers the receiver has already seen.
  g_seq = static_cast<uint16_t>(esp_random());

  if (esp_now_init() != ESP_OK) {
    Serial.println(F("[tx] esp_now_init FAILED"));
    while (true) {
      // Blink LED4 to signal the fault; send nothing.
      digitalWrite(tx_pins::kLed4, ((millis() / 200) & 1U) ? HIGH : LOW);
      delay(10);
    }
  }
  esp_now_register_recv_cb(onFeedbackReceived);

  // Touchscreen UART (UART2). Serial stays on USB for logging.
  Serial2.begin(kDisplayBaud, SERIAL_8N1, tx_pins::kDisplayRx, tx_pins::kDisplayTx);

  // Register the receiver peer (unicast to g_rxMac).
  esp_now_peer_info_t peer{};
  for (int i = 0; i < 6; ++i) peer.peer_addr[i] = g_rxMac[i];
  peer.channel = kEspNowChannel;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  Serial.print(F("[tx] STA MAC: "));
  Serial.println(WiFi.macAddress());
  Serial.println(F("[tx] ready"));
}

void loop() {
  const uint32_t now = millis();

  // --- Touchscreen: drain UART, then take its state only if fresh. ---
  pollDisplay(now);
  const bool dispFresh = displayFresh(now);
  const uint8_t dispDirs    = dispFresh ? g_dispDirs    : 0;
  const uint8_t dispButtons = dispFresh ? g_dispButtons : 0;
  const bool dispArm = bitRead(dispButtons, kBtnArm);
  const bool dispArmEdge = dispArm && !g_dispArmPrev;
  g_dispArmPrev = dispFresh ? dispArm : true;

  // --- Read joystick inputs and merge with the touchscreen ---
  uint8_t dirs = 0;
  for (int i = 0; i < 4; ++i) {
    bool pressed = updateInput(g_dirs[i], now);
    bitWrite(dirs, i, pressed ? 1 : 0);  // i == kDirUp..kDirRight
  }
  dirs |= dispDirs;  // UP+DOWN from any combination => receiver stops
  const bool anyDir = (dirs != 0);

  const bool soap = updateInput(g_soap, now) || bitRead(dispButtons, kBtnSoap);
  const bool mainWater = bitRead(dispButtons, kBtnMainWater);
  const bool sprayer   = bitRead(dispButtons, kBtnSprayer);

  // --- Link freshness (also a disarm condition) ---
  bool     haveFb;
  uint32_t lastFb;
  uint16_t fbSeq;
  portENTER_CRITICAL(&g_mux);
  haveFb = g_haveFeedback;
  lastFb = g_lastFeedbackMs;
  fbSeq  = g_fbSeq;
  uint8_t eot = g_eotState;
  portEXIT_CRITICAL(&g_mux);
  // Read the clock AFTER the snapshot of lastFb (the callback can stamp it
  // after the loop-top `now`; that would wrap to ~4e9 and look like link loss).
  const uint32_t fbAge = millis() - lastFb;
  const bool ackStale =
      static_cast<uint16_t>(g_seq - fbSeq) > kMaxAckLag;  // receiver ignoring us
  const bool linkLost = !haveFb || fbAge > kLinkTimeoutMs || ackStale;
  // A NEW trip (a bit that was clear on the previous pass) disarms. A switch
  // that is already tripped does not: the operator can re-arm and drive AWAY
  // from the limit, because the receiver blocks only the tripped direction.
  const bool newEotTrip = ((eot & 0x0F) & static_cast<uint8_t>(~g_prevEot)) != 0;

  // --- Arm button (joystick or touchscreen): latching toggle on press ---
  const bool joyArmEdge = armPressedEdge(now);  // call every pass (tracks edge)
  if (joyArmEdge || dispArmEdge) {
    g_armed = !g_armed;
    if (g_armed) g_lastActivityMs = now;  // start the inactivity window fresh
    g_needRelease = g_armed && ((dirs & kMotionDirMask) != 0);
    Serial.println(g_armed ? F("[tx] ARMED") : F("[tx] disarmed (button)"));
  }

  // --- Auto-disarm on any safety condition ---
  if (g_armed) {
    if (linkLost) {
      g_armed = false;
      Serial.println(F("[tx] disarmed (link lost)"));
    } else if (newEotTrip) {
      g_armed = false;
      Serial.println(F("[tx] disarmed (EoT)"));
    } else {
      // Inactivity: any stick direction keeps it alive. (Soap intentionally
      // does NOT count — CONFIG POINT: add `|| soap` to include it.)
      if (anyDir) {
        g_lastActivityMs = now;
      } else if (kArmInactivityMs != 0 &&
                 (now - g_lastActivityMs) >= kArmInactivityMs) {
        g_armed = false;
        Serial.println(F("[tx] disarmed (inactivity)"));
      }
    }
  }

  if (!g_armed || (dirs & kMotionDirMask) == 0) g_needRelease = false;

  // Remember EoT bits only while the link is alive, so stale bits after a link
  // loss are never mistaken for a trip state.
  if (!linkLost) g_prevEot = eot & 0x0F;

  // --- LEDs ---
  updateLeds(now, linkLost);

  // --- Send at a fixed cadence ---
  static uint32_t lastSend = 0;
  if (now - lastSend >= kSendIntervalMs) {
    lastSend = now;

    // Motion (stick dirs) only when armed. When disarmed, send zero dirs so
    // the receiver holds the motor stopped. Soap is sent regardless of arm.
    uint8_t txDirs = (g_armed && !g_needRelease) ? dirs : 0;
    uint8_t buttons = 0;
    bitWrite(buttons, kBtnSoap, soap ? 1 : 0);
    bitWrite(buttons, kBtnMainWater, mainWater ? 1 : 0);
    bitWrite(buttons, kBtnSprayer,   sprayer ? 1 : 0);
    // The arm button's own state rides in the status flag, not as a command.

    sendCommand(txDirs, buttons, g_armed);
  }

  // --- Status back to the touchscreen ---
  static uint32_t lastDispStatus = 0;
  if (now - lastDispStatus >= kDisplayStatusIntervalMs) {
    lastDispStatus = now;
    sendDisplayStatus(linkLost);
  }

  // Nonblocking: no delay() in the main loop.
}
