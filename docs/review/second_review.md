# Second-pass verification of the independent-review fixes

This pass checks each fix claimed in `resolution.md` against the working tree, acting as the compiler for arduino-esp32 3.x (ESP32 transmitter, ESP32-S3 receiver). Nothing was compiled or run (the Python on this machine is a non-working Store stub). The CRC test vectors in the Python self-test were recomputed by hand with a PowerShell CRC-16/CCITT-FALSE. Almost every claimed fix works as described. One fix introduced a new fail-open: the receiver's age clamp makes a dead link look fresh once `millis()` wraps at 49.7 days. The remaining findings are documentation drift and small robustness gaps.

Watch for: (1) the receiver age clamp at `Receiver.ino:606` treats a stale link as age 0 after the 32-bit `millis()` wrap, so the last command is re-applied, including motion (blocker, confirmed). (2) The PDFs are older than the HTML and README they are generated from (should-fix, confirmed).

**Verdict**: NEEDS_CHANGES

## High-level view

The receiver changes hold up. The lockout clears on release, a fresh press still goes through the start dwell and the dead-time, the dwell waiver survives a normal 0 to 1 arm and is withheld after a stale link or boot, and the stale-link sequence rule lets a rebooted transmitter back in within 300 ms. The one defect is in the new age clamp, which is not wrap-safe. A signed difference, or reading `now` after the snapshot, fixes it.

On the transmitter, the ack-lag check does not trip in steady state, at startup, or with one or two dropped packets. The release-before-motion rule cannot wedge motion off permanently. Variable order is correct. The remaining gaps are small: the release rule also counts LEFT and RIGHT, which do not move the vehicle, and the random seed is taken before Wi-Fi is up.

The Python module's self-test passes by hand. `stop()` has two unhandled-exception paths. Source files have no U+FFFD, no literal backslash-n, and no invalid UTF-8.

The docs mostly match the code. Four things do not: a README bullet that contradicts the dwell waiver, the missing 10 k pull-up note in the README, "stays lit" for LEDs that flash while armed, and PDFs that predate the last edits.

<details>
<summary>Issues (10)</summary>

1. **Age clamp fails open after `millis()` wrap (blocker, confirmed)** — `Receiver.ino:606` clamps `lastRx > now` to age 0. With the link dead at the 49.7-day wrap, `lastRx` stays larger than `now` for days, so the old command is treated as fresh. Use `int32_t d = (int32_t)(now - lastRx); age = d < 0 ? 0 : (uint32_t)d;`, or read `now` after the snapshot. Apply the same change at `Transmitter.ino:419`.
2. **README contradicts the dwell waiver (should-fix, confirmed)** — `README.md:119` says the start dwell applies again after an EoT stop. A new trip disarms the remote, and the next arm waives the dwell for the first move. Reword to say the first move after re-arming starts immediately.
3. **PDFs are stale (should-fix, confirmed)** — both PDFs are dated 8:04 PM. The HTML sources are 8:22 PM and the README is 8:23 PM. `README.md` and the Python docstring send readers to the PDFs. Regenerate both PDFs from the HTML.
4. **README omits the 10 k pull-up (should-fix, confirmed)** — `README.md:229` gives only the 330 ohm series resistors. Add the pull-up from GPIO16 to 3.3 V, as in the Display guide.
5. **LED docs say "lit" and "stays lit" (nit, confirmed)** — `README.md:80` and `Operation_Manual.html:101` omit that tripped LEDs flash while armed. Say "steady when disarmed, flashing when armed".
6. **Release rule counts LEFT and RIGHT (nit, confirmed)** — `Transmitter.ino:433` and the clear at the `dirs == 0` line use all four direction bits. A stick resting at RIGHT when Arm is pressed holds motion off until it is centered. Use `dirs & ((1<<kDirUp)|(1<<kDirDown))` for the release test.
7. **`stop()` can raise (nit, confirmed)** — `capstone_display.py:149`: `join()` before `start()` raises RuntimeError and leaves the port open. After the thread died of a serial error, the final write raises out of `stop()`. Guard with `if self._thread.ident is not None`, catch `Exception` around the write, and call `flush()`.
8. **Python and guide wording (nit, confirmed)** — the docstring at `capstone_display.py:44` says `ui_alive()` where `update()` is meant. The guide says the module "checks link.error" but only records it, and the example loop never reads it. The guide's troubleshooting row (`Display_Integration_Guide.html:193`) says 150 ms, but the module cuts inputs at 100 ms. Add `if link.error:` to the example and fix the wording.
9. **Seed taken before Wi-Fi starts (nit, likely)** — `Transmitter.ino:347` calls `esp_random()` before `WiFi.mode()` at line 354, so entropy is weaker. The stale-link accept rule already covers a reboot, so move the call after `WiFi.mode(WIFI_STA)`.
10. **Max-run limit resets on any stop request (nit, confirmed)** — `Receiver.ino:284` clears the lockout whenever `desired` is stop, including a heartbeat gap or an EoT block. A stuck input on a flaky link gets a fresh 20 s after each gap. Either accept it and say so in the README, or clear the lockout only when the received command itself has no direction.

</details>

<details>
<summary>Details</summary>

## Age clamp wraps at 49.7 days

The first review asked for the age to be clamped when the callback stamps `lastRxMs` after `now` was read. The clamp is `(lastRx > now) ? 0 : (now - lastRx)`. It is correct for a few milliseconds of skew. It is wrong across the 32-bit `millis()` wrap. If the last accepted command was at 4294960000 and the link has been dead since, then once `millis()` wraps to a small value, `lastRx > now` stays true until `now` catches up, about 49 days later. Over that whole time `age` is 0, `linkStale` is false and `motorHeartbeatOk` is true. `applyCommand()` re-applies the stale command: valves from its button bits, and motion if it was armed with a direction held. The 20 s max-run lockout limits one run, but release is never commanded, so after the lockout the motor stays off while the valves stay on.

The condition needs the receiver powered continuously for 49.7 days and a dead link at the wrap. A transmitter that died mid-action matches that. The failure mode is fail-open on a heavy machine, and the fix is one line, so it is a blocker. The callback's own test, `(nowCb - lastRxMs) > kLinkTimeoutMs`, is wrap-safe.

On the transmitter the same clamp at `Transmitter.ino:419` has the same flaw, but `ackStale` catches it: the transmitter keeps sending, `fbSeq` stops advancing, and the lag passes 10 within about 0.5 s. It is still worth fixing the same way.

## Receiver motor and arm logic, traced

Max-run lockout. After 20 s `serviceMotor()` calls `motorStop()` (which clears the lockout) and sets it again. While the stick is held, `desired` stays C and the lockout branch returns. On release, `desired` becomes stop, the first branch clears the lockout and returns. On the next press `requestMotorDir()` sees a change and resets `desiredSince`. The path then goes through the 250 ms dwell (`dwellWaived` is false) and the dead-time (`offSince` is long past). The motor restarts only after the dwell. This works.

One side effect: any stop request clears the lockout, including a heartbeat gap (age over 150 ms) or an EoT block of the same direction. A stuck-held input on a flaky link therefore gets a new 20 s each time the heartbeat drops, after a 250 ms dwell. The limit still holds on a healthy link, which is the stuck-input case it was written for. See issue 10.

Waiver. In a normal session the disarmed transmitter sends `armed=0` every 50 ms, so `applyCommand()` sets `g_prevArmed = false`. The arm press gives `armed && !g_prevArmed`, which sets `dwellWaived`. The first energize skips the dwell and clears the flag. After boot or a stale link, `enterSafeState()` sets `g_prevArmed = true`. A recovery frame with `armed=1` gives no waiver, and the full dwell applies. A recovery frame with `armed=0` resets `g_prevArmed`, so the next real arm is waived. If the transmitter stays armed through a one-way outage, the motor resumes after the dwell and dead-time if the stick is still held. That follows from the design.

Stale-link accept. `lastRxMs` is stamped only on accept, so a rebooted transmitter whose random seq is not "newer" is rejected for at most 300 ms, and then accepted. That bounds the lockout the first review found.

Other receiver items. `kOutMotorActive` is written after `serviceMotor()` from `g_motor.current`, and `enterSafeState()` zeroes the byte first, so the order is right. `snapshotTxMac()` is declared before both users and `<string.h>` arrives through `Arduino.h`. `portENTER_CRITICAL_SAFE` exists in IDF 5.x and compiles. Nothing is used before declaration.

## Transmitter ack-lag, release and LED logic, traced

Ack lag. `g_seq` is the next seq to send, and feedback echoes the last accepted seq every 100 ms. In steady state the lag at the transmitter's read is about 1 to 4 (the feedback age plus two sends between feedbacks). One or two dropped commands add 2, giving at most about 6. The check trips at lag above 10, which takes roughly 4 to 6 consecutive lost commands, close to the 300 ms receiver timeout. The 16-bit subtraction is modular, so wraparound is correct. At startup `haveFb` is false until the first feedback, so `linkLost` is true and the LEDs blink, which is correct. One stale feedback from before a transmitter reboot can echo an old seq. The lag is then huge, and the link shows lost for at most one 100 ms feedback interval until a feedback with the new seq arrives. I found no false "link lost" case in steady state.

Release rule. Arm with a direction held sets `g_needRelease`. The trailing `if (!g_armed || dirs == 0)` clears it on the first pass with no inputs, or on disarm. It cannot wedge permanently while the sources can be released. A display source that goes stale drops out of `dirs`, so it also releases. The only permanent block is a stuck switch, which is the intent. The nit is that LEFT and RIGHT count (issue 6). The receiver then sees `armed=1` with zero dirs, which is the 0 to 1 transition that sets the waiver, and the first real press after release starts without the dwell.

EoT interplay. `g_prevEot` updates only while the link is up. After a link loss, bits that tripped during the outage count as new on recovery, but the remote is already disarmed and cannot arm while `linkLost` is true, because the arm toggle and the auto-disarm run in the same pass. Re-arming on a limit that is already tripped is not a new trip, so the operator can drive away. The armed flash uses `(now / 250) & 1`, a 2 Hz flash. The disarmed slow blink uses `now / 500`, a 1 Hz cycle. These match the Operation Manual.

Declaration order. `dirs`, `anyDir`, `soap`, `eot`, `fbSeq` and `linkLost` are all declared before the arm toggle. `esp_random.h` exists in core 3.x.

## Python module

By hand, `crc16("123456789")` is 0x29B1. Vector A (seq 1, UP) gives CRC 0x95DE, which is bytes DE 95 as in the self-test. Vector B (seq 2, Soap and Main Water) gives 0x6D96, bytes 96 6D. Vector C (the status frame) gives 0xA22A, bytes 2A A2. The bad-CRC case flips body byte 6, so `unpack_display_status` returns None. The parser trace on `00 ff 57 43 03` followed by two status frames: the first two bytes are dropped, `57 43 03` waits for more, and the next `57 43` gives a body length of 0x43, over MAX_BODY, so the head byte is deleted. The loop realigns on the status frame's own magic, and both frames come out. The self-test passes by hand.

`update()` takes the lock once, drops UP and DOWN together, masks to 4 bits, and stamps `_last_ui`. The sender zeroes `_dirs` and `_buttons` when the UI is silent for over 100 ms, so inputs do not return when the UI resumes. `_last_ui` starts at 0.0, so the first frames are zeros. `error` captures a thread exception. Nothing in the module or the example reads it, and `update()` keeps accepting input after the thread has died, so the UI cannot tell (issue 8). The sender checks the UI age every 50 ms, so the effective cut-off is 100 to 150 ms, and the guide's "keep this loop under 100 ms" is the right bound. `stop()` has the two exception paths in issue 7.

## Encoding and text repair

All `.ino`, `.h`, `.cpp`, `.py`, `.md`, `.html` and `.properties` files decode as strict UTF-8. U+FFFD count is 0 in every one. The two-character sequence backslash plus `n` appears 0 times in every source and doc file. It appears once each in `independent_review.md` and `resolution.md`, where it quotes the old defect. There are no control characters, no BOMs and no mojibake. Line endings are CRLF throughout. `BoardPins.h` has a clean header, and its pin comments match the code.

## Docs versus code

LED patterns match `updateLeds()` in the Operation Manual: link lost blinks all four, a tripped switch is steady when disarmed and flashes at 2 Hz when armed, LED1 blinks slowly when disarmed, all off when armed and clear, and LED4 blinks fast if ESP-NOW fails to start. Timings match: dwell 250 ms, heartbeat 150 ms, link timeout 300 ms, dead-time 100 ms, max run 20 s, inactivity 30 s, ack lag 10 x 50 ms = 0.5 s, display heartbeat 150 ms. The `update()` API in the guide, the module and the README agree. The test vectors in the guide match the self-test and my recomputation. The 10 k pull-up is in the guide (sections 2 and 8). The valve close time of "about a quarter of a second" holds: display silent gives 150 ms plus up to 50 ms until the next command plus radio and relay, about 0.2 s. A hung UI gives up to 150 ms in the module plus up to 50 ms, about the same. The drifts are in issues 2 to 5 and 8.

## Fixes verified against the claimed list

Items 1 and 2 (the age clamps) fix the race but add the wrap defect above. Items 3 to 8, 11 to 13, 15 to 18 and 20 work as described. Item 19 is fixed in the HTML but not in the PDFs. Items 9, 10 and 14 are open as stated in `resolution.md`, and I did not re-raise them.

</details>

<details>
<summary>File map</summary>

Reviewed from the working tree (`git diff` against HEAD plus direct reads). No source file was modified.

- `Receiver/Receiver.ino`: lockout clear, age clamp, stale-link accept, waiver reset, feedback MAC snapshot
- `Transmitter/Transmitter.ino`: ack-lag link check, random seed, release rule, armed-trip flash
- `libraries/CapstoneProtocol/src/BoardPins.h`: header and comment repair
- `libraries/CapstoneProtocol/src/CapstoneProtocol.h`, `.cpp`: protocol v3 and `FrameStream`, read for context
- `docs/pi/capstone_display.py`: `update()`, stale-input clearing, error capture, `stop()`
- `README.md`, `docs/Operation_Manual.html`, `docs/Display_Integration_Guide.html`: checked against the code
- `docs/review/second_review.md`: this file

</details>
