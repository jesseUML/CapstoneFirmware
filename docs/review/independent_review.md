# Touchscreen link, Main Water/Sprayer bits and protocol v3 for the car-wash remote

This change adds a Raspberry Pi touchscreen UART link to the transmitter, merges its inputs with the joystick, adds Main Water and Sprayer valve bits (protocol v3), moves the receiver to the Waveshare ESP32-S3-Relay-6CH and the transmitter to the ELEGOO kit pin map, and adds directional EoT limits, an arm-toggle model, docs and a Python display module. Nothing was compiled or run. I read every changed file as the compiler and test runner, recomputed all CRC test vectors, and traced `FrameStream` by hand.

Watch for: (1) both sketches take `now = millis()` before snapshotting data the ESP-NOW callback writes, so a callback that lands in between makes `now - lastRx` wrap to about 4.29e9. The receiver then drops to its safe state and the transmitter spuriously disarms (confirmed by reading, blocker). (2) The max-run lockout in `serviceMotor()` is never cleared when the stick is released, so the motor stays dead after the first 20 s run until the link goes stale (confirmed, blocker). (3) After a transmitter reboot the receiver silently rejects every command until the new `seq` passes the old one, up to about 27 min, while the transmitter still shows "link OK" (confirmed, blocker). (4) Arming with the stick or touchscreen already held starts the winch immediately because the dwell is waived on a fresh arm (confirmed, should-fix). Test vectors and CRC are correct.

**Verdict**: NEEDS_CHANGES

## High-level view

The protocol layer is in good shape. The CRC routine matches CRC-16/CCITT-FALSE (check value 0x29B1 reproduced), all three documented test frames match the bytes the code produces, and `FrameStream` resynchronizes correctly through noise, truncated frames and back-to-back frames in both the C++ and Python versions. I found no compile errors for arduino-esp32 3.x, only cosmetic problems in `BoardPins.h`.

The control logic has three timing and state bugs that each defeat the safe-state design in a different way. The unsynchronised `now` snapshot makes both boards randomly treat a healthy link as dead. The max-run lockout never clears. The sequence-number check cannot recover from a transmitter restart. All three fail in the safe direction (outputs off), but together they would make the device unusable or erratic for the assistive-technology user, and the transmitter hides the last one behind a healthy-looking link.

The arm model has a gap around motion at arm time. A held stick plus the one-shot dwell waiver starts the winch the moment the remote is armed, and the receiver treats any `armed=1` it sees after boot or a stale period as a fresh arm. The LED priority also hides the armed state whenever any EoT switch is tripped, which is exactly the state in which the operator is told to re-arm and drive away.

The Python module zeroes outputs when `ui_alive()` stops, but the documented call order (`ui_alive()` then `set_inputs()`) lets one stale frame out after a UI stall. The docs match the code on pins, bit positions and timings, with a few small exceptions listed below.

<details>
<summary>Issues (20)</summary>

1. **Unsynchronised `now` snapshot, Receiver.ino 552-587 and callback 225 (blocker, confirmed)** — Capture `now = millis()` after the critical-section snapshot, or clamp the age: `age = (int32_t)(now - lastRx); if (age < 0) age = 0;`.
2. **Same race on the transmitter, Transmitter.ino 362 and 388-393 (blocker, confirmed)** — A feedback packet timestamped after `now` wraps `now - lastFb`, sets `linkLost`, and auto-disarms the user. Apply the same fix, and use the clamped age in `updateLeds()`.
3. **Max-run lockout never cleared, Receiver.ino 276-279, 286-292 (blocker, confirmed)** — Releasing the stick takes the early return at 276-279 without calling `motorStop()`, so `maxRunLockout` stays true. Clear it directly in that branch: `g_motor.maxRunLockout = false;`.
4. **Sequence lockout after transmitter restart, Receiver.ino 219, Transmitter.ino 132 (blocker, confirmed)** — `g_seq` restarts at 0 and `seqIsNewer(0, last)` is false for any `last` in 1..32768. Accept any valid frame when the link was stale (`now - lastRxMs > kLinkTimeoutMs`) and seed `g_seq` from `esp_random()`.
5. **Transmitter shows healthy link while receiver ignores it, Transmitter.ino 393 (should-fix, confirmed)** — "Link OK" is derived from receiver-to-transmitter feedback only. Have the transmitter check that feedback `seq` tracks recent `g_seq`, or add a "receiver stale" flag to `output_state`.
6. **Arming with input held starts the winch, Receiver.ino 427-434 plus Transmitter.ino 401-405 (should-fix, confirmed)** — Require all direction inputs released before `armed=1` is sent after an arm edge, or require stop for one command before the waiver applies.
7. **Receiver treats first `armed=1` after boot or stale as a fresh arm, Receiver.ino 182, 430-434, 589-591 (should-fix, likely)** — After a reset or one-way link loss, `g_prevArmed` does not reflect reality, so the dwell is waived and motion can resume without a re-arm. Set `g_prevArmed = true` and clear `dwellWaived` when entering the stale state, so only an observed 0 to 1 transition counts.
8. **Armed state invisible while any EoT is tripped, Transmitter.ino 266-272 (should-fix, confirmed)** — The EoT branch returns before the arm indicator. Overlay the armed state, for example blink the non-tripped LEDs or pulse the tripped ones. Update the manual (section 3) when changed.
9. **No unauthenticated-peer protection, Receiver.ino 208-231 (should-fix, confirmed)** — The receiver latches the first valid CRC sender, and CRC is not authentication. Hard-code `g_txMac` before deployment and enable ESP-NOW PMK/LMK. A neighbour's board that powers on first can drive the winch.
10. **No maximum on-time for valves, Receiver.ino 400-407 (should-fix, likely)** — A stuck touchscreen button, or a UI that keeps calling `ui_alive()` while a touch is stuck, holds Main Water or Sprayer open indefinitely. Add a per-valve max-on timer (for example 60 s) requiring release and re-press, or gate valves behind Arm.
11. **Python stale-input window, capstone_display.py 158-167, 193-196 (should-fix, confirmed)** — After a UI stall, the sender resumes with the old `_dirs/_buttons` as soon as `ui_alive()` is called, before `set_inputs()`. Clear `_dirs/_buttons` when the timeout is detected, and offer one atomic `update(dirs, buttons)` that sets both and the heartbeat.
12. **Python does not enforce UP+DOWN exclusion, capstone_display.py 163-167 (nit, confirmed)** — The docs say never send both. Drop both bits in `set_inputs()` when both are set.
13. **Python sender thread death is silent, capstone_display.py 178-198 (nit, likely)** — Any serial exception ends `_run` without notice (fail-safe, since frames stop). Catch and record the error so `status()` or a flag reports it.
14. **GPIO45/46 strapping relays unverified, BoardPins.h 70-74 (should-fix, possible)** — GPIO45 selects VDD_SPI voltage at reset. The Waveshare board is designed around these pins, so this is probably fine, but bench-verify that both contactor relays stay off through power-up, reset, WDT reset and USB reflash, as the manual already lists.
15. **`kOutMotorActive` reports intent, Receiver.ino 456 (nit, confirmed)** — It is set while the dwell or dead-time still holds the contactor open. The guide calls it "Motor running". Set it from `g_motor.current` in `loop()` after `serviceMotor()`.
16. **`kOutMotorInhibited` description, CapstoneProtocol.h kOutMotorInhibited and Receiver.ino 450-453 (nit, confirmed)** — The header says "forced off by an EoT trip", but heartbeat staleness also sets it. Fix the comment or the logic.
17. **`portENTER_CRITICAL_ISR` used from a Wi-Fi task callback, Receiver.ino 217-232 and Transmitter.ino 159-164 (nit, possible)** — The ESP-NOW callback runs in the Wi-Fi task, not an ISR. Use `portENTER_CRITICAL`, or `portENTER_CRITICAL_SAFE`, to avoid a debug assertion on some IDF versions. `g_txMac` and `g_txMacKnown` are also read unlocked in the loop.
18. **BoardPins.h header comment and encoding (nit, confirmed)** — Line 10 holds literal `\n` text, and the file contains an invalid UTF-8 byte (U+FFFD) in the contactor comment. Rewrite as real comment lines and re-save as UTF-8. Line 10 also says WROOM-32UE while README and guide say WROOM-32 with PCB antenna. Pick one.
19. **Doc inaccuracies (nit, confirmed)** — The Display guide troubleshooting claims ESP32 boot text appears on the display UART (it goes to UART0, not Serial2). README line 105-107 still describes custom-PCB "gate/contactor pull-downs" for reset behaviour, which the Waveshare relay stage does not guarantee. README layout omits `docs/`. Fix the text.
20. **Floating display RX line, Transmitter.ino 347 (nit, possible)** — With no display attached GPIO16 floats and may produce noise bytes. The CRC rejects them, but add a pull-up (`pinMode(16, INPUT_PULLUP)` before `Serial2.begin`, or a hardware pull-up).

</details>

<details>
<summary>Details</summary>

### Stale-age wraparound between `millis()` and the callback snapshot

In `Receiver.ino`, `loop()` reads `now = millis()` at line 552 and only afterwards copies `lastRxMs` from the shared state (558-562). The callback runs on the Wi-Fi task on the other core and stores `millis()` at line 225. If the callback stores a value one tick newer than `now` before the loop takes the lock, `now - lastRx` is `0xFFFFFFFF`, which is greater than `kLinkTimeoutMs` and greater than `kMotorHeartbeatMs`. The loop calls `enterSafeState()` for that pass: valves drop, `motorStop()` runs, and `requestMotorDir(kDirStop)` resets `desiredSince`. A motor that was running then waits the 100 ms dead-time plus the full 250 ms start dwell again (the waiver is consumed). The window is a few microseconds per 1 ms tick, so at 20 commands per second the glitch recurs at a low but steady rate (on the order of one every tens of seconds).

`Transmitter.ino` has the same shape with a much larger window. `now` is taken at line 362, then `pollDisplay` (up to 64 UART reads), six `updateInput` calls and the display merge run before the snapshot at 388-393. A feedback packet arriving in that stretch can carry a newer timestamp than `now`, so `linkLost` becomes true, the remote disarms (409-411) and the LEDs blink "link lost" for a pass. Feedback arrives at 10 Hz, so I estimate a spurious disarm every several seconds to minutes depending on loop time. For an operator who must re-press Arm each time, this alone makes the remote unusable. Both sketches should compute age as a signed difference clamped at zero, or take `now` after the snapshot. Unsigned comparisons elsewhere (EoT debounce, send cadence, dwell) only use values written by the loop itself and are wraparound-safe at 49.7 days.

### Max-run lockout that cannot clear

`serviceMotor()` returns early when `desired == kDirStop`, and calls `motorStop()` only `if (g_motor.current != kDirStop)`. After a max-run trip the motor is already stopped (`current == kDirStop`) and `maxRunLockout` is true (287). When the operator releases the stick, line 277 is skipped, so the lockout is not cleared even though the comment says it is. The next press hits `if (g_motor.maxRunLockout) return;` at 290 and the motor never starts again. The only paths that clear it are `enterSafeState()` (link stale) and a direction change from a running state. The 20 s limit is easily reached on a long winch run, so this is a field-visible lockup that looks like a stuck motor. The README promise "release to stop and re-command to resume" is not met.

### Sequence number freshness after a transmitter restart

`seqIsNewer(candidate, last)` is true when `(candidate - last)` is between 1 and 0x7FFF. A transmitter that reboots (battery handheld, brownout, reflash) restarts `g_seq` at 0, so for any previous `last` in 1..32768 the new packets are all "older" and are dropped silently until the counter passes `last`, up to 32768 packets or about 27 minutes at 20 Hz. The receiver stays in the safe state because `lastRxMs` is never refreshed. Meanwhile the receiver keeps sending feedback to the latched MAC (the feedback path does not depend on command acceptance), so the transmitter sees fresh feedback, `linkLost` is false, and the user can arm and see an apparently healthy remote that does nothing. Fix both ends: let the receiver accept any valid frame after a stale period, and have the transmitter confirm that `fb.seq` follows its own `g_seq`.

### Arm edge, held inputs and the dwell waiver

The receiver sets `dwellWaived` when it observes `armed` go from 0 to 1 (430-432), and the transmitter forwards `dirs` the moment `g_armed` becomes true (442). If the stick or the touchscreen is already holding UP or DOWN while the user presses Arm (a tremor, a resting hand, or a touchscreen press that overlaps the Arm button), the winch starts on the first armed packet with no dwell. The waiver is meant for driving off a limit, but it should not apply to inputs held across the arm event. Require the direction inputs to have been released since the arm edge before forwarding them.

The receiver's `g_prevArmed` also starts false at boot and is left unchanged during a stale period. A receiver reset, or a one-way loss (transmitter to receiver only, receiver to transmitter still delivering feedback, so the transmitter never disarms), makes the first `armed=1` after the gap look like a fresh arm. Motion then resumes without a deliberate re-arm. On a full reset the transmitter's 300 ms link timeout normally disarms first, so this is likely but narrow; setting `g_prevArmed = true` in `enterSafeState()` closes it.

### Touchscreen merge, edge handling and display freshness

`pollDisplay` copies `dirs/buttons` from every valid frame, including repeats of the same `seq`, so a repeated-`seq` frame with different content is honoured for the current window without refreshing the heartbeat (possible, low impact). The arm-edge handling (`g_dispArmPrev` held true while stale) and the new-EoT bit logic (397, 430) trace correctly. The transmitter learns of a trip from feedback sent every 100 ms, so disarm lags by up to 100 ms plus latency, and a trip shorter than the feedback interval is never seen by the transmitter. The receiver blocks the tripped direction immediately in both cases.

### LED priority hides arm state at a limit

`updateLeds()` returns from the EoT branch before looking at `g_armed`. The manual states the consequence ("Shows whether the remote is armed or not"), but after a limit trip the user is told to re-arm and drive away, with no visual confirmation that the press worked. Combine this with the touchscreen status bit, which does carry Armed, and the joystick-only user is the one left without feedback. Add a distinguishing pattern for armed-with-trip.

### Security and trust boundary of the ESP-NOW link

The receiver accepts and latches the first CRC-valid sender (226-230), the transmitter broadcasts commands (`g_rxMac` is `FF:FF:FF:FF:FF:FF`), and encryption is off. The CRC provides no authentication, so any device in range that sends a valid-looking frame before the real transmitter will take over valves and the winch, and a replayed frame with a higher `seq` is also accepted. The README lists encryption as future work, which is acceptable for a bench build but should be a hard gate before any real deployment: pin both MACs and enable PMK plus LMK from NVS. The UART link has no authentication either, but it is a wired point-to-point link with CRC and heartbeat.

### Valves are not bounded in time

`applyCommand()` mirrors the three valve bits straight to the outputs. The heartbeat chain (display 150 ms, link 300 ms) closes them on silence, but a held input is held indefinitely. The Python module keeps sending changing frames as long as `ui_alive()` is called, so a UI that is alive but has a stuck touch target, or a design where `ui_alive()` is called from a timer separate from input handling, can leave Main Water open without limit. Add a max-on timer or gate the valves behind Arm. The README already lists the Arm question as open.

### Python display module

`ui_alive()` and `set_inputs()` are separate locked calls and the sender thread runs independently (178-198). The guide's example calls `ui_alive()` first, so after a UI stall longer than 100 ms the sender can emit one or two frames carrying the previous `_dirs/_buttons` before `set_inputs()` runs. Each such frame is 50 ms, but it can carry a held Soap or direction from before the stall. The watchdog does zero outputs when `ui_alive()` stops (zero dirs and buttons, `seq` still increments, so the transmitter sees a live display with all inputs released), and a stopped process stops frames entirely, which the transmitter treats as released within 150 ms. `stop()` writes a final zero frame without holding the lock and touches `_seq` after a possible join timeout; low risk. The module also assumes `ui_alive()` proves input sampling works, which only holds if it is called from the same loop that reads touches.

The self-test passes by inspection: the CRC check value, both input vectors, the status vector, bad-CRC rejection, and the noise-plus-truncated-header-plus-two-frames case (the truncated `57 43 03` is discarded when the next byte `0x43` as a length fails `buf[4] > MAX_BODY`, then resync finds both frames).

### Protocol framing and FrameStream behavior

Test vectors recomputed with CRC-16/CCITT-FALSE: `"123456789"` gives 0x29B1. Input seq=1 Up gives CRC bytes DE 95, input seq=2 Soap+Main Water gives 96 6D, status vector gives 2A A2. All match the guide and the Python self-test. Traced `FrameStream::push` for noise, truncated frames and back-to-back frames: a bad CRC drops one byte and rescans within the same call, so a real frame inside the buffer is found once complete, and `frameLen_` consumes a returned frame on the next push without losing following bytes. Two frames of the sizes used here cannot both fit in the 12-byte buffer, so back-to-back delivery is one frame per completed push.

### Compile and build review (arduino-esp32 3.x)

I found no compile errors in the six source files. The checked risk areas were `bitRead/bitWrite` on struct members and const values, the `esp_task_wdt_config_t` initializer field order, header `static const` constants, enumerator clashes with `using namespace capstone`, and the `F()` ternary. Remaining items are the ISR-variant critical sections and the unlocked `g_txMac` read (issue 17) and the BoardPins.h comment (issue 18).

### Test coverage

Not tested: any compile, any bench run, ESP-NOW behavior, boot state of GPIO45/46, contactor dead-time and the Python module on hardware (all documents state this). There are no host-side unit tests for the protocol library, `seqIsNewer`, or `FrameStream`; the only automated check is the Python self-test, which covers the Python parser and CRC but not the C++ one. Not tested: the three timing and state bugs above would be found by a short host-side simulation of `serviceMotor()` and by a transmitter-reboot test on the bench.

</details>

<details>
<summary>File map</summary>

- `Receiver/Receiver.ino`: relay-board pins, Main Water and Sprayer bits, directional EoT, dwell waiver, max-run lockout.
- `Transmitter/Transmitter.ino`: ELEGOO pins, display UART merge, arm edge logic, new-EoT disarm, LED priority.
- `libraries/CapstoneProtocol/src/BoardPins.h`: both boards' pin maps, EoT direction table.
- `libraries/CapstoneProtocol/src/CapstoneProtocol.h/.cpp`: protocol v3, display messages, `FrameStream`, `peekType`.
- `README.md`: updated for new hardware, arm model, display link.
- `docs/Operation_Manual.html/.pdf`, `docs/Display_Integration_Guide.html/.pdf`: new operator and integration docs.
- `docs/pi/capstone_display.py`: Pi-side sender, parser and self-test.

Full diff: `git diff` in the repository root, plus untracked `docs/`.

</details>
