# Review: proposed Waveshare 6-channel wiring (12 V DC, assistive car wash)

**Status: HOLD POWER-UP.** Read-only review. No code was changed and no hardware was touched. Nothing here was measured; every number is either quoted from a cited source, calculated from the figures in the review request, or marked as an assumption.

Reviewer: Kiro (AI assistant). This review reads documents and code only. It cannot replace a supervisor's inspection of the physical wiring.

## 1. Headline findings

1. **The current firmware must not be connected to this wiring.** Its channel roles differ from the proposal (section 4). Used as is, the *Soap* trigger would energize K2 (winch reverse), *Main Water* would energize K1 (winch forward), and every *forward or reverse* command would also open a valve bank. Because sprayer-on-movement also asks for Main Water, every drive command, forward or reverse, would also energize K1 (winch forward). Holding the Soap trigger while driving would energize K1 and K2 together.
2. **No firmware support exists for the CH4 side selector** (left/front vs right/back bank), its sequencing, or a user input to choose the side.
3. **At the illustrative valve counts, total demand is about 37 A against a reported 30 A supply.** CH3 alone carries 9 A on a 10 A-rated relay contact.
4. **WAGO 2 cannot supply the positive branches.** At least five fused branches are needed and one port is free.
5. **Limit switches wired only into the K coil circuit are invisible to the firmware.** The motor stops in hardware, but the firmware still believes it is driving, so sprayer-on-movement keeps spraying and the remote shows no end-of-travel state.
6. **The E-stop only removes motor power.** The K coils stay energized, so the motor can restart on E-stop release if a drive command is still held.
7. **The stall figure is questionable.** Fifteen amps is low for a winch motor. Measure it.

## 2. Evidence used

| ID | Source | Used for |
|---|---|---|
| W1 | Waveshare docs, ESP32-S3-Relay-6CH (SKU 26756), https://docs.waveshare.com/ESP32-S3-Relay-6CH | Relay rating, contacts, supply range, GPIOs, precautions |
| W2 | Waveshare product page, https://www.waveshare.com/product/esp32-related/industrial-controller/esp32-s3-relay-6ch.htm | Rating, 1NO+1NC, case, dimensions (no ingress rating stated) |
| W3 | ESPHome device page, https://devices.esphome.io/devices/waveshare-6ch-relay/ | COM+NO+NC exposed per relay; community config drives GPIO1, 2, 41, 42, 45, 46 as plain outputs with no inversion (evidence for active-high only, not a manufacturer statement); lists the module as N8 |
| W4 | Waveshare schematic PDF (RobotShop mirror). **Not readable by my tools.** | Relay part number, driver stage and reset-state pull resistors are therefore **unknown** |
| F | This repository, files and lines cited inline | Firmware behavior |
| G | WAGO 221-415 datasheet (Arrow/Farnell mirrors): 450 V, 32 A | Only if the installed splices really are 221-415 |

Facts quoted from W1/W2: relay contacts ≤10 A at 250 V AC or ≤10 A at 30 V DC; one NO and one NC contact per relay; supply 7 to 36 V (or 5 V by USB-C); the page warns that inductive-load inrush "may be much higher than the rated current", recommends a fuse or breaker in the relay circuit and RC snubbers or varistors for inductive loads, and says not to use the product in humid environments.

## 3. Verdicts by subsystem

"Logical" = the circuit and firmware do what the design intends. "Physical" = ratings, protection and installation are adequate.

| # | Subsystem | Logical | Physical | Notes |
|---|---|---|---|---|
| 1 | Firmware channel map vs proposal | **FAIL** | n/a | Section 4. Critical. |
| 2 | CH3/CH4/J1 main + side selection | PASS (table verified) | see 3 and 4 | Firmware support FAIL (no CH4 logic) |
| 3 | CH3 contact rating | n/a | **FAIL** at illustrative counts, otherwise UNKNOWN | 9 A of 10 A (W1), inductive, no margin |
| 4 | CH4, CH5, CH6 contact rating | n/a | UNKNOWN | Illustrative 3 A, 6 A, 6 A. Relay datasheet and inductive derating needed (W4) |
| 5 | K1/K2 motor reversal logic | PASS | UNKNOWN | Truth table in section 6 verified |
| 6 | Prohibition of K1+K2 both on | Firmware PASS (F: Receiver.ino 281-340) | **FAIL** (no independent hardware guard) | Single failure can cause motion |
| 7 | Hardware end limits in K coil path | PASS (stops that direction only) | UNKNOWN | Firmware integration FAIL (finding 5) |
| 8 | E-stop and restart prevention | UNKNOWN | **FAIL** as described | Finding 6 |
| 9 | V− return distribution (WAGO 1 chain) | PASS in principle | UNKNOWN | Connector model, wire gauge and chain current unverified |
| 10 | V+ distribution (WAGO 2) | n/a | **FAIL** | Port count: section 7 |
| 11 | PSU capacity | n/a | **FAIL** at illustrative counts, UNKNOWN on real counts | Section 5 |
| 12 | Controller supply and grounding | PASS (isolated supply, W1) | UNKNOWN | Brown-out under stall: measure |
| 13 | Boot, reset, radio-loss behavior | Firmware PASS | UNKNOWN | W4 not readable; reset pull states unconfirmed |
| 14 | Coil and motor suppression | n/a | UNKNOWN (not specified) | W1 recommends snubbers |
| 15 | Enclosure and wet environment | n/a | **FAIL / UNKNOWN** | W1 says avoid humid; W2 gives no IP rating |
| 16 | Protective earth and bonding | n/a | UNKNOWN | From PSU manual |

## 4. Firmware versus the proposed channel plan

Current firmware roles (BoardPins.h lines 69-72, 83-84):

| CH | GPIO | Firmware role now | Proposed role |
|---|---|---|---|
| CH1 | 1 | Main Water valve | **K1 forward coil** |
| CH2 | 2 | Soap valve | **K2 reverse coil** |
| CH3 | 41 | Sprayer valve | Main + selected-side valves |
| CH4 | 42 | Aux (always off) | Side selector |
| CH5 | 45 | Motor contactor C | Soap bank |
| CH6 | 46 | Motor contactor D | Sprayer bank |

Consequences if wired as proposed and run with the current firmware:

- Soap request: `driveSolenoids()` writes `kSolSoap` (CH2, Receiver.ino 388), energizing K2, **reverse**.
- Any drive request: sprayer-on-movement (Receiver.ino 351, 384) sets Sprayer, which sets Main Water (386, 389), energizing K1, **forward**. So a *reverse* command also drives K1 (forward), and with the Soap trigger held as well, K1 and K2 are energized together.
- Forward motor command energizes CH5 (soap bank). Reverse energizes CH6 (sprayer bank).
- CH4 stays off, so only the left/front bank could ever be selected.

Required firmware work (not done, per instructions): new pin map with CH1/CH2 as motor outputs, CH3 main water, CH4 side select, CH5 soap, CH6 sprayer; a side-select input source (the protocol has none; Left/Right stick bits are currently unused); and the CH4 sequencing in section 6. Recommended GPIOs: CH1 to CH6 are 1, 2, 41, 42, 45, 46 (W1).

Behavior that is already correct for this plant (cited): all outputs written LOW at start-up (Receiver.ino 570-576); link timeout 300 ms (70); motion heartbeat 150 ms (77); max continuous run 20 s (82); start dwell 250 ms (159); reversal dead-time 100 ms (153); each direction forces the other LOW before closing (332-340); all water requires Arm (348, 467-470).

## 5. Worst-case currents

Assumptions, all unconfirmed: 1.5 A per coil, and the illustrative split from the request (main 4, left 2, right 2, soap 4, sprayer 4 = 16 valves).

| Item | Formula | Illustrative | Rating (W1) | Margin |
|---|---|---|---|---|
| CH3 contact | (main + selected side) × 1.5 A | (4 + 2) × 1.5 = **9 A** | 10 A DC | 10%, inductive load: **inadequate** |
| CH4 contact | selected side only × 1.5 A | 2 × 1.5 = 3 A | 10 A | 70%, pending derating |
| CH5 contact | soap valves × 1.5 A | 4 × 1.5 = 6 A | 10 A | 40%, pending derating |
| CH6 contact | sprayer valves × 1.5 A | 4 × 1.5 = 6 A | 10 A | 40%, pending derating |
| CH1, CH2 contacts | K coil current | not given; typical 12 V automotive relay coils are a fraction of an amp (assumption, verify datasheet) | 10 A | large |
| Valves, all on | 9 + 6 + 6 | **21 A** | | |
| Motor | reported stall | **15 A** (verify) | | |
| Controller board | not published on the pages I read | unknown | | measure |
| **Worst-case total** | 21 + 15 + controller | **about 36 A plus controller** | PSU 30 A reported | **over by about 6 A** |

Notes:

- Starting the winch while the valves are on is exactly the worst case. Sprayer-on-movement and the 250 ms start dwell make that sequence routine (F: Receiver.ino 351, 159).
- All 16 valves cannot be on at once in this topology (one side only). If real counts differ, use the formulas above.
- Dynamic braking current at the moment both K relays drop out is roughly the same order as the stall current (back-EMF near supply voltage divided by winding resistance). This is an engineering estimate, not a measurement. The 87a contacts and the V− brake return must be rated for it.
- Running current under real load is not in the request. Measure it separately from stall.
- A 32 A WAGO 221-415 (G) would carry the 21 A valve return with some margin only if it really is that model, the wire is adequately sized, and the jumper is one conductor. This is a rating check, not a design approval.

## 6. Logic checks

**Valve table (CH3, CH4, J1).** I re-derived all four rows and they match the request: with CH3 off, nothing receives power at J1; CH3 on selects left/front (CH4 NC) or right/back (CH4 NO). The main bank is wired to J1 and so is independent of CH4.

Items to design for:
- Move CH4 only while CH3 is off, wait for the valves and relays to settle, then close CH3. Moving CH4 under load arcs the contacts and briefly shuts both sides.
- A CH4 failure while CH3 is on flips the spray side and can cause pressure shock. Firmware must never write CH4 while CH3 is on.
- Release and operate times are unknown (relay datasheet and valves). Measure them and set delays from the measurements.
- Soap and sprayer are electrically independent of main water in this plan. The firmware enforces flow for soap and sprayer (Receiver.ino 384-386), but a software fault or a channel mix-up could open soap with no water, which the injector does not support. **Option A:** put an external relay on CH3 (≥ 30 A, fused), and feed J1 from its switched output. Then also feed CH5 and CH6 COM from J1, which inhibits soap and sprayer in hardware when main water is off and offloads CH3. The external relay must carry about 21 A (illustrative), and J1 splice, wire and fuse must be sized for that.

**Winch reversal (K1/K2).** Verified for 85/86/30/87/87a as listed:

| CH1 (K1) | CH2 (K2) | Motor lead A | Motor lead B | Result |
|---|---|---|---|---|
| off | off | V− | V− | Dynamic brake (shorted motor) |
| on | off | +12 V | V− | Forward |
| off | on | V− | +12 V | Reverse |
| on | on | +12 V | +12 V | Stopped, but dropping either relay then drives the other way |

The both-on state must be prohibited (as stated in the request). A symmetric hardware cross-interlock cannot be built from the unused NC contacts, because each channel has only one SPDT contact set serving both its own coil feed and the other's lockout. Realistic options: (a) a purpose-made DC reversing contactor pair with a mechanical interlock, or (b) accept the firmware interlock and add a second layer such as a separate hardware E-stop that also opens the K coil feed. Firmware currently enforces mutual exclusion (Receiver.ino 281-340), but this is software only.

**Limits.** A normally closed limit in series with each K coil stops motion in hardware and blocks only its own direction, so the operator can drive away from a limit. Two gaps:
- The firmware reads end-of-travel switches on header GPIO4 to GPIO7 (BoardPins.h 94-97), which are 3.3 V inputs. **Never connect those pins to the 12 V coil circuit.** Sense the limits with a second contact set or an optocoupler.
- If the firmware does not sense the limits, `g_motor.current` still says the motor is running, so sprayer-on-movement stays on (Receiver.ino 380, 384) and the remote's end-of-travel indication never fires.

**E-stop.** The request says E-stop controls the motor +12 V feed only. K coils stay powered, so releasing the E-stop with the stick held restarts the winch, subject only to the firmware's 150 ms heartbeat. Recommend the E-stop (or a second contact of it) also opens the K coil feed, so it takes a deliberate re-arm and drive command to move again.

**Boot, reset and radio loss.** All relays de-energized means all valves closed and the motor braked, which is a fail-safe default for this circuit. The firmware outputs are LOW at start-up and on timeout. Unknown: the board's reset-state behavior of the driver stage (W4 not readable). GPIO45 and GPIO46 are ESP32-S3 strapping pins; the new plan puts soap and sprayer on them, which is lower risk than the old plan that put the motor there. The controller brown-out behavior under a stalled 15 A motor on the same rail is untested.

## 7. Corrected terminal map

Changes from the proposal are marked **(changed)** or **(added)**.

**Relay terminals**

| CH | GPIO | COM | NO | NC | Notes |
|---|---|---|---|---|---|
| CH1 | 1 | Fused +12 V control feed | Forward limit circuit, then K1 coil + | unused | **(added)** diode across K1 coil; E-stop also removes this feed |
| CH2 | 2 | Fused +12 V control feed | Reverse limit circuit, then K2 coil + | unused | **(added)** same for K2 |
| CH3 | 41 | Fused +12 V water feed | J1 | unused | **(changed)** preferably via external relay: CH3 drives that relay's coil, and J1 is fed from its switched output |
| CH4 | 42 | J1 | Right/back bank + | Left/front bank + | Unchanged. Firmware sequencing required |
| CH5 | 45 | Fused +12 V soap feed (or J1, Option A) | Soap bank + | unused | |
| CH6 | 46 | Fused +12 V sprayer feed (or J1, Option A) | Sprayer bank + | unused | |

**K1/K2 (automotive pin names)**

| Pin | K1 | K2 |
|---|---|---|
| 85 | V− | V− |
| 86 | CH1 NO via forward limit | CH2 NO via reverse limit |
| 30 | Motor A | Motor B |
| 87 | Fused, E-stop-controlled +12 V motor feed | same |
| 87a | Motor-rated V− return | Motor-rated V− return |

Both 87 and 87a must be rated for motor current. The motor wiring must not share the valve return splices.

**Distribution count (why WAGO 2 fails)**

Positive branches needed, each fused: control feed (K1 and K2 coils), water feed (or J1 relay), soap feed, sprayer feed, motor feed through the E-stop. That is at least five, plus controller positive already on WAGO 2. WAGO 2 has three PSU V+ leads, the controller and one free port. **Replace it with a fused distribution block or bus bar and fuse each branch.**

Return taps: 8 pair-returns + K1 + K2 coil negatives = 10, plus the motor return on its own path. The chained 3 + 3 + 4 layout works only if every jumper is sized for everything downstream. A bus bar is simpler and removes the series chain.

## 8. Files that describe the delayed custom PCBs or an older channel plan

**Describe the custom PCBs (obsolete):**
- **Everything on GitHub `origin/main` (commit 7626c33).** It has not been updated yet. It references KiCad paths (`CapstonePCBs/...`), J9 to J11 and JP1 connectors, MOSFET gate drivers, and an ESP32-WROOM-32UE for both boards. The local commit `97afc44` supersedes it but has not been pushed.
- `BoardPins.h` lines 58-59: a historical comment mentioning the custom PCB's MOSFET stage. Harmless but stale.
- `docs/review/independent_review.md`: items 16 to 19 describe the old state (historical record).

**Describe the Waveshare board but with the previous channel plan (4 valves + 2 contactor coils):**
- `libraries/CapstoneProtocol/src/BoardPins.h` (relay roles, lines 69-84)
- `Receiver/Receiver.ino` (`driveSolenoids()`, motor pins, comments)
- `libraries/CapstoneProtocol/src/CapstoneProtocol.h` (OutputBit comments: CH1 main water through CH4)
- `README.md` (open items and solenoid sources)
- `docs/Operation_Manual.html` (section 1 system table, section 5 water, settings)
- `docs/Display_Integration_Guide.html` (output bits, water behavior)
- The two PDFs in `docs/` (older still).

**Not found:** no KiCad or schematic files for the custom boards exist in this workspace, so I could not compare against them.

## 9. Measurements and part numbers needed before commissioning

1. Waveshare board label: model, board revision, and flash size (W3 says N8; W1 lists the default module as N16; our build settings assume 16 MB).
2. Waveshare relay **part number**, coil current, operate and release time, and DC contact rating at 12 V and 30 V inductive (from the schematic W4 or the board).
3. Reset and boot state of each relay with the board powered, on reset, on brown-out, and during reflash. Confirm GPIO45 and GPIO46 stay de-energized.
4. Winch motor nameplate; **measured** stall current, running current under load, and start-up transient (clamp meter with logging).
5. PSU nameplate: output rating (continuous), current-limit behavior, terminal diagram, PE bonding, input protection, and sag at 30 A.
6. Solenoid nameplates: coil current at 12 V (measured), release time, inrush, and which valves belong to which function and side.
7. K1/K2 part numbers: contact ratings for both throws (87 and 87a), coil current, internal diode or resistor if any.
8. WAGO model markings, wire gauge for every run, and fuse ratings and types for each branch.
9. Voltage at the controller terminals while the motor stalls with all valves open (must stay above 7 V per W1, with margin).
10. Valve release time and relay settle time for the CH4 side change.
11. Enclosure and connector ingress ratings for the wet environment.

## 10. Staged verification plan (all steps by or under your supervisor)

1. **De-energized checks.** Continuity and polarity at every terminal against the corrected map. Check V+ to V− for shorts. Check no motor lead is tied to ground. Confirm fuse ratings.
2. **Controller only.** Power the controller with no loads connected. Observe all six relays through reset, brown-out and reflash with a meter on COM/NO/NC.
3. **Firmware under test** (after the pin map and side-select logic are written and reviewed): exercise each channel with indicator lamps instead of valves and with K1/K2 coils only, motor disconnected. Check that no sequence energizes K1 and K2 together.
4. **Dummy loads.** Resistive loads sized to the valve current on CH3 to CH6. Measure contact temperature and drop.
5. **Valves connected, motor disconnected.** Water at low pressure. Test side change sequencing and release times. Check every fail-safe: radio loss, disarm, E-stop.
6. **Motor connected, no load.** Verify direction, limits, braking, E-stop, restart behavior.
7. **Full load.** Only after the supervisor signs off the physical wiring and each safety function.

## 11. What cannot be established from the available files

- The schematic details of the Waveshare relay stage (W4 unreadable).
- Real valve counts, coil currents, plumbing (which valves feed the soap injector) and the winch's true electrical characteristics.
- PSU, connector, fuse and wire details.
- Physical behavior of any relay, valve or contactor. Nothing here was measured.
