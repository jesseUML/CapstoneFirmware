# CapstoneFirmware

Firmware for the car wash remote-control system. Two ESP32-family boards communicate
over **ESP-NOW**:

- **Transmitter** (handheld remote): reads an 8-way digital joystick (4
  direction switches) plus a Soap trigger and an Arm button, and sends
  commands. Reflects the receiver's End-of-Travel state on indicator LEDs.
- **Receiver** (wash vehicle): drives the water valves (main, soap, sprayer,
  and an alternating left/right side bank) and two external winch-motor relays
  (K1/K2) through its six relays, reads four End-of-Travel (EoT) microswitches,
  and reports state back to the remote.

- Transmitter: **ELEGOO ESP-32 38-pin kit** (ESP32-WROOM-32, CP2102 USB-C, PCB antenna).
- Receiver: **Waveshare ESP32-S3-Relay-6CH** (ESP32-S3-WROOM-1U-N16, 16 MB flash,
  six 10 A relays, 40-pin Pico header, USB-C).

## Layout

```
CapstoneFirmware/
├── Transmitter/Transmitter.ino     # remote sketch
├── Receiver/Receiver.ino           # vehicle sketch
├── docs/                           # manuals, Pi module, independent reviews
└── libraries/CapstoneProtocol/     # shared ESP-NOW wire protocol + pin map
    ├── library.properties
    └── src/
        ├── BoardPins.h             # GPIO assignments for both boards
        ├── CapstoneProtocol.h      # packet definitions + API
        └── CapstoneProtocol.cpp    # explicit (un)packing + CRC
```

The shared library holds only the wire contract and pin map. Hardware behavior
lives in each sketch.

## Build (Arduino IDE)

> Requires the **arduino-esp32 core 3.0.0 or newer**. Both sketches `#error`
> at compile time on older cores because the ESP-NOW receive callback
> signature differs on 2.x.

1. Install the **esp32** board package (Boards Manager → "esp32" by Espressif,
   3.x).
2. Set the IDE **Sketchbook location** to this `CapstoneFirmware` folder so the
   `libraries/CapstoneProtocol` library is discovered.
3. Open `Transmitter/Transmitter.ino` or `Receiver/Receiver.ino`.
4. Transmitter: select board **ESP32 Dev Module**, PSRAM **Disabled**.
   Receiver: select **ESP32S3 Dev Module**, **USB CDC On Boot: Enabled**,
   Flash 16 MB, PSRAM **Disabled**. The receiver flashes over its USB-C port; if
   it won't connect, hold BOOT, tap RESET, release BOOT.
5. Transmitter flashing: the kit flashes over its USB-C port with auto-reset. If
   upload fails, hold BOOT while it connects.

## Build (Arduino CLI)

```
arduino-cli compile --fqbn esp32:esp32:esp32 --libraries libraries Transmitter
arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc,FlashSize=16M,PSRAM=disabled --libraries libraries Receiver
```

## End-of-Travel safety model

Four independent EoT microswitches wired to the receiver's 40-pin header
(GPIO4, 5, 6, 7). Each switch connects its GPIO to a header GND pin and uses
the ESP32 internal pull-up (`INPUT_PULLUP`) — no external resistor or 3.3 V
reference needed. Switches are **normally closed** for fail-safe operation:

| Switch state | GPIO reads | Meaning |
|---|---|---|
| Normal travel (closed) | LOW | OK to move |
| At end of travel (open) | HIGH | STOP |
| Broken wire / failed switch / unplugged (open) | HIGH | STOP (fails safe) |

EoT limits are **directional** (`kEotLimits[]` in `BoardPins.h`): each switch
blocks only the travel direction it limits, so the operator can always drive
*away* from a tripped limit. Default allocation: EoT1/EoT2 limit **forward**,
EoT3/EoT4 limit **reverse** — confirm on the bench by holding each switch open
and checking which direction is inhibited, then correct the table. A tripped
forward limit blocks forward but still allows reverse (and vice versa); a
broken/unplugged switch reads tripped (NC fail-safe) and blocks its direction.

Each switch maps to one transmitter LED (switch 1→LED1 … switch 4→LED4), lit
when that switch is tripped (steady while disarmed, flashing at 2 Hz while armed). If the remote loses the link it blinks all four
LEDs together rather than showing a stale EoT state.

EoT reads are debounced asymmetrically: a trip (open) confirms in
`kEotTripConfirmMs` (short, to reject contactor/motor EMI glitches) while a
clear (closed) confirms in `kEotClearMs` (longer, anti-flap). The state starts
tripped at power-up so any uncertainty fails safe.

## Receiver channel plan and water control

The receiver's six relays (all active HIGH; de-energized = valves closed and
both motor relays released):

| Relay | GPIO | Function |
|---|---|---|
| CH1 | 1 | K1 coil: winch forward |
| CH2 | 2 | K2 coil: winch reverse |
| CH3 | 41 | Main water: feeds the main bank plus the selected side bank |
| CH4 | 42 | Side select: off = left/front bank, on = right/back bank |
| CH5 | 45 | Soap: its own injector and output to the nozzles (water + soap) |
| CH6 | 46 | Sprayer: plain-water path to the nozzles. Never on with CH5 |

(`rx_pins` in `BoardPins.h`. The full wiring review is
`docs/review/waveshare_wiring_review.md`.)

Water rules (receiver `driveSolenoids()`, all CONFIG POINTS at the top of that
section of `Receiver.ino`):

- **All water needs Arm** (`kWaterNeedsArm`). Disarmed = every valve closed,
  whatever buttons are pressed.
- **Driving sprays plain water** (`kSprayerOnMovement`): while a motor relay is
  really energized, the Sprayer path (CH6) and Main Water (CH3) open. It stops
  with the motor.
- **Soap** only while the trigger (or touchscreen Soap) is held. Soap has its
  own injector and its own output to the nozzles (CH5), and what sprays is a
  mix of water and soap. The injector needs water flowing, so Soap also opens
  Main Water (`kSoapNeedsWaterFlow`). Soap never opens without water.
- **Soap and the Sprayer are never on together.** Soap wins: while the trigger
  is held the plain-water Sprayer closes, and it returns when the trigger is
  released (if still driving or its button is held). When the nozzles switch
  from one path to the other, both stay closed for 50 ms first
  (`kPathGapMs`), so CH5 and CH6 can never overlap.
- **Main Water** also opens from its touchscreen button, and whenever the
  Sprayer is on (`kSprayerOpensMainWater`).
- **Sides alternate automatically** (`kSideOscillate`). While water is flowing,
  the side bank swaps after every 5 minutes of spraying (`kOscillateDwellMs`; it counts only the time water is flowing, and carries over short pauses): left/front, then
  right/back, and so on. Only half the side valves are open at a time, which
  raises pressure and lowers the current draw. No remote or touchscreen input
  chooses the side. With no water the side holds, and the next spray starts on
  it. The touchscreen status reports the current side (output bit 3).
- **CH4 never switches under load.** At each swap the whole water path (CH3,
  CH5, CH6) opens first, CH4 moves 100 ms later (`kSideSettleMs`), and the
  water stays off 50 ms more (`kSideRelayMs`). CH4's contacts move with no
  current on them, so they do not arc; the break happens at CH3 instead, once
  per swap. Each swap is a short break in the water (the main bank pauses too).
  Set the two times from measured valve and relay timing.

## Motor safety (assistive-tech)

The winch/drive motor runs through two mutually-exclusive external relays,
K1 (forward) and K2 (reverse), whose coils are switched by relays CH1/CH2
(GPIO1/GPIO2). The receiver enforces several guards:

- **Mutual exclusion + reversal dead-time** (`kMotorDeadTimeMs`): both
  motor relays are never energized at once; a direction change opens both and
  waits before closing the other. This interlock is software only.
- **Start dwell** (`kMotorStartDwellMs`, default 250 ms): the stick must call
  for the same direction continuously before the relay energizes. Brief
  taps, tremor, or flicking through a direction will not start motion. Tune
  this to the individual user.
  - **First-move dwell waiver** (`#define WAIVE_START_DWELL_ON_FRESH_ARM`,
    enabled by default): the dwell is skipped for the first move right after a
    fresh arm, so the operator can drive off a limit immediately on re-arming
    without holding the stick. Later moves still use the full dwell. Comment
    the define out to always require the dwell.
- **Task watchdog** (`kWdtTimeoutMs`, default 1 s): `loop()` must feed the
  watchdog each pass. If it ever hangs, the chip resets; on reset the hardware
  relay drivers de-energize everything, so a hang fails to the safe state.
  (Verify on the bench that CH1-CH6 stay off through reset, brownout and reflash.)
- **Motion heartbeat** (`kMotorHeartbeatMs`, default 150 ms): the motor only
  runs if a valid command arrived this recently. This is tighter than the
  general link timeout (`kLinkTimeoutMs`, 300 ms, which drops everything to
  safe) and bounds how far a heavy machine can coast if the receiver loses the
  remote mid-travel.
- **Max continuous run** (`kMotorMaxRunMs`, default 20 s, 0 to disable): a
  single direction cannot run longer than this without the command returning
  to stop first. Bounds a stuck input or a failed EoT. After a trip the
  operator must release to stop and re-command to resume.
- After a NEW EoT trip the remote disarms. The operator re-arms and drives away
  from the limit (the receiver blocks only the tripped direction); the first
  move after re-arming waives the start dwell. Held directions at arm time must
  be released first.
- The max-run timer restarts after any stop request, including a heartbeat gap
  or an EoT block, so a stuck input on a flaky link can run again for up to
  20 s after each gap.

Hardware safety layers (outside firmware):

- **External E-stop** at the motor control box physically breaks the motor
  power supply. It works even if the MCU is wedged, so it is independent of all the
  firmware guards above. Firmware does not need to sense it to stay safe.
- **Motor current limiting** (bounding force / preventing crushing) is handled
  in hardware. Firmware does not model motor current.

> Note: the digital stick has no analog center, so there is no joystick
> calibration step. The old calibration flow was replaced by the arm model
> above.

## Open items / config points

These are intentionally marked `TODO`/`ASSUMPTION` in the code:

- **Peer MACs** — both ends are pinned. `g_rxMac` in `Transmitter.ino` is the
  receiver's STA MAC (`ac:27:6e:bb:d7:e4`), and `g_txMac` in `Receiver.ino` is
  the transmitter's (`20:50:0d:59:d6:28`). The receiver ignores commands from any
  other address and sends feedback only to the transmitter. If either board is
  replaced, read its MAC from the serial output at boot (`[rx] STA MAC: ...` or
  `[tx] STA MAC: ...`) and update the matching constant. Pinning by MAC stops
  stray senders but is not authentication (MACs can be spoofed); ESP-NOW
  encryption is still a future item.
- **Motor direction relays** — relays CH1/CH2 (GPIO1/GPIO2) switch the coils of
  K1 and K2 for the winch/drive motor. They are mutually exclusive; the
  receiver interlocks them in software and enforces a dead-time
  (`kMotorDeadTimeMs`, default 100 ms; size it to the K relays' release time).
  Which relay is which physical direction is a config point in
  `applyCommand()`.
- **EoT direction binding** — each limit blocks only its direction
  (`kEotLimits[]`). Default EoT1/EoT2 = forward, EoT3/EoT4 = reverse; verify the
  physical assignment on the bench and correct the table.
- **Water and side timing** — the valve rules and side alternation are in the
  "Receiver channel plan and water control" section. Still to measure on the
  vehicle: valve release time and relay operate time (to set `kSideSettleMs` and
  `kSideRelayMs`), and the actual pressure gain from alternating sides.
- **End-of-travel feedback** — the firmware reads EoT switches on the receiver
  header. Any hardware limit switches wired only into the K1/K2 coil circuit are
  not visible to it (see the wiring review).
- **EoT → LED labeling** — switch i → LED i placeholder, easy to reassign once
  enclosure labeling is final.

### Design decisions (handled outside firmware)

- **Emergency stop** — an external hardware E-stop at the motor control box
  breaks the motor supply directly. Chosen over a firmware E-stop because
  it is independent of MCU state. See the motor safety section.
- **Battery monitoring** — the remote has no firmware-readable battery sense,
  so low battery is covered by an operator check documented in the user manual
  (first thing to check on a remote). A battery-voltage divider into one of the
  remote's ADC pins could drive a low-battery LED later.

### Not yet addressed (future)

- **ESP-NOW encryption** — the link is currently unencrypted. ESP-NOW supports
  PMK/LMK encryption; if added, keep the key out of source (NVS or build-time
  injection), not hardcoded. (No WiFi SSID/password exists in this design —
  ESP-NOW joins no network — so there are no network credentials to protect.)
- **Link-quality indicator** — the remote shows link lost/OK but not degrading
  signal (RSSI / packet loss).

## Input model (digital stick)

The remote uses an 8-way **digital** joystick (4 switches: U/D/L/R; diagonals
are two adjacent switches) plus two top buttons, wired to the kit board with internal pull-ups
(switch to GND).


| Input | GPIO | Function |
|---|---|---|
| Stick UP | 32 | forward (with NW/NE) |
| Stick DOWN | 33 | reverse (with SW/SE) |
| Stick LEFT | 25 | unused (read only) |
| Stick RIGHT | 26 | unused (read only) |
| Top trigger | 27 | Soap (with water; armed only) |
| Top button | 13 | Arm (latching toggle) |

Motion rule (applied on the receiver): **any UP = forward, any DOWN = reverse**,
both or neither = stop. This gives a forgiving forward/back zone — NW/N/NE all
go forward, SW/S/SE all reverse — chosen for the client's accessibility needs.

## Arm model (assistive-tech)

Motion is gated by a latching **arm** toggle so the client never has to hold a
button:

- Quick press of the arm button toggles armed on; press again to disarm. No
  sustained hold.
- While armed, stick directions drive the motor. While disarmed, the remote
  sends zero directions and the receiver holds the motor stopped.
- **Auto-disarms** (requires a fresh press to re-arm) on any safety condition:
  a NEW EoT trip, link loss, boot, or an inactivity timeout (`kArmInactivityMs`,
  default 30 s with no stick input; set 0 to disable).
- An EoT switch that is already tripped does not block re-arming. The operator can
  re-arm and drive away from the limit; the receiver blocks only the direction
  that switch limits.
- The receiver independently requires the `kTxArmed` status bit before moving
  the motor, so a misbehaving transmitter cannot drive motion.
- Arming never starts the winch by itself: if a direction is already held when
  Arm is pressed, motion is held off until every direction input has been
  released once.
- The remote treats the link as lost if the receiver stops ACCEPTING commands
  (the echoed command `seq` falls more than `kMaxAckLag` behind), not only when
  feedback stops. After a transmitter reboot the receiver accepts the new
  sequence numbers once its link has been silent for `kLinkTimeoutMs`.
- All water (Soap, Main Water, Sprayer) needs Arm; disarming closes every
  valve. Driving sprays plain water; holding the trigger sprays water and soap instead
  (never both at once).

## Touchscreen display link

A touchscreen board (a Raspberry Pi, or another ESP32) connects to the transmitter over UART and
can drive the same inputs as the joystick, plus Main Water and Sprayer (all water
only while armed). The
transmitter stays the only ESP-NOW link to the receiver.

**Wiring** (3.3 V logic only, shared GND, TX crosses to RX): transmitter
GPIO16 = RX2 ← display TX, GPIO17 = TX2 → display RX. 115200 baud, 8N1. Add
about 330 ohm in series on each line, and a 10 k pull-up from the remote's
GPIO16 to 3.3 V so the line does not float when the display is off.

**Behavior**

- The display sends its CURRENT held state about every 50 ms
  (`DisplayInputPacket`: seq, dirs, buttons). Buttons: Soap, Arm, Main Water,
  Sprayer. Directions: Up/Down (Left/Right unused).
- **Heartbeat** (`kDisplayHeartbeatMs`, 150 ms): inputs count only while a
  frame with a NEW `seq` arrived within this window. If the display goes
  silent, or keeps resending one frozen frame, all display inputs read as
  released. Solenoids close and the motor stops.
- The display must increment `seq` on every frame it sends.
- **Merging**: joystick and display inputs are OR-ed. UP from one source and
  DOWN from the other stops the vehicle, as with both stick switches pressed.
- **Arm** from the display toggles like the physical button, on the press edge
  only. A display that reappears already holding Arm does not toggle.
- A display that wants latching buttons (for example tap Soap on, tap off)
  should latch in its own firmware and keep sending the on-state every frame.
  If the display hangs, the heartbeat turns it off.
- Soap, Main Water and Sprayer all need Arm: the receiver ignores them while
  disarmed. Motion also requires the receiver's start dwell and all EoT and
  heartbeat gates. Nothing on the display chooses the spray side; the vehicle
  alternates it automatically.
- The transmitter sends `DisplayStatusPacket` (EoT bits, receiver output bits,
  armed, link OK) every 100 ms for the display to show.
- Receiver output bits: Main Water 0 (relay CH3), Soap 1 (CH5), Sprayer 2
  (CH6), Side 3 (CH4 on = right/back bank, off = left/front), Motor active 4,
  Motor inhibited 5. The side bit changes about every 5 minutes of spraying. EoT
  bits 0-3 = EoT1-4 (set = tripped). Driving turns the Sprayer and Main Water
  on by itself, and holding Soap turns on Soap and Main Water and turns the
  Sprayer off, so show the real state from these bits, not your own buttons.

## Wire protocol summary

Little-endian, CRC-16/CCITT-FALSE validated. No raw structs on the wire.
Protocol **v3**.

Frame: magic `0x4357` (bytes 57 43), version (3), type, body length, body, CRC16
over everything before it. Header 5 B + body + CRC 2 B.

- **Command** (TX→RX ESP-NOW, type 0x01, 12 B): seq, dirs (U/D/L/R bits),
  buttons (Soap bit 0, Main Water bit 2, Sprayer bit 3), status (armed).
- **Feedback** (RX→TX ESP-NOW, type 0x02, 11 B): seq, eot_state, output_state.
- **Display input** (display→TX UART, type 0x10, 11 B): seq (u16), dirs,
  buttons (Soap 0, Arm 1, Main Water 2, Sprayer 3).
- **Display status** (TX→display UART, type 0x11, 10 B): eot_state,
  output_state, status (armed bit 0, link OK bit 1).

The UART is a byte stream. The shared `FrameStream` class in
`CapstoneProtocol` resynchronizes on the magic bytes and validates the CRC. The
display firmware can reuse the same library (`packDisplayInput`,
`unpackDisplayStatus`, `FrameStream`).

## Documentation

Manuals (HTML sources in `docs/`; print to PDF from a browser):

- `docs/Operation_Manual`: operator manual for the remote and vehicle.
- `docs/Display_Integration_Guide`: how to connect a touchscreen board.
- `docs/review/`: independent code reviews, their resolution notes, and the
  Waveshare wiring review (`waveshare_wiring_review.md`).
- `docs/pi/capstone_display.py`: Python implementation of the touchscreen protocol for a
  Raspberry Pi (run with `--selftest` first; not yet run on hardware).

## AI assistance and sources

Parts of this firmware and its documentation were written with Kiro, an AI
coding assistant, under the project author's direction (2026-12-08). This
covers the pin remap to the Waveshare ESP32-S3-Relay-6CH receiver and the
ELEGOO ESP-32 transmitter, the touchscreen UART protocol, the merged-input
logic, and the PDFs. The AI did not compile or hardware-test the code. The
author must review and verify it, and check the course policy on AI use.

Suggested citation: Kiro (AI assistant). (2026). *Firmware changes and
documentation for the Capstone car wash controller* [AI-generated code and
text]. Used through the Kiro IDE, 8 December 2026.

Sources consulted:

- Waveshare, ESP32-S3-Relay-6CH product page:
  https://www.waveshare.com/product/esp32-related/industrial-controller/esp32-s3-relay-6ch.htm
- Waveshare, ESP32-S3-Relay-6CH wiki: https://www.waveshare.com/wiki/ESP32-S3-Relay-6CH
- Waveshare header/GPIO diagram supplied by the author.
- ShillehTek ESP32 dev board manual and TeachMeMicro ESP32 pinout (search
  summaries only), for the 38-pin ESP32-WROOM-32 layout.
- ESP32 strapping/flash pin rules and motor-current estimates came from general
  knowledge, not a cited document. Verify against the Espressif datasheets.
