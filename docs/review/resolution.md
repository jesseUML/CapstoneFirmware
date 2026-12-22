# Resolution of the independent review

Review: `independent_review.md` (same folder). Status of each finding after the
fix pass. Nothing has been compiled or run on hardware, so every "fixed" below
means "changed in source and checked by reading".

| # | Finding | Status |
|---|---|---|
| 1 | Receiver: `now` read before the callback's timestamp, age can wrap | Fixed. The clock is read after the snapshot (`Receiver.ino`, `age`). A first attempt (clamp to 0) was found by the second review to fail open at the 49.7-day `millis()` wrap, and was replaced. |
| 2 | Transmitter: same race | Fixed the same way (`fbAge`). |
| 3 | Max-run lockout never cleared | Fixed. `serviceMotor()` clears it whenever the command is stop. |
| 4 | Sequence lockout after a transmitter reboot | Fixed. Receiver accepts any valid frame after a stale link. Transmitter starts `g_seq` at a random value. |
| 5 | Transmitter shows "link OK" while the receiver ignores it | Fixed. Link counts as lost if the echoed `seq` lags by more than `kMaxAckLag` (10). |
| 6 | Arming with a direction held starts the winch | Fixed. `g_needRelease` holds motion off until all directions are released once. |
| 7 | Receiver treats first `armed=1` after boot or stale as a fresh arm | Fixed. `enterSafeState()` sets `g_prevArmed = true` and clears the dwell waiver. |
| 8 | Armed state hidden while an EoT is tripped | Fixed. Tripped LEDs flash (2 Hz) when armed, steady when disarmed. |
| 9 | Unauthenticated first-sender latching, no encryption | Partly fixed. Both MACs are now pinned (transmitter 20:50:0d:59:d6:28, receiver ac:27:6e:bb:d7:e4), so the receiver ignores other senders. MACs can be spoofed, so this is not authentication. ESP-NOW encryption is still open. |
| 10 | No maximum on-time for valves | Not fixed. Needs a decision (default time, or gate behind Arm). |
| 11 | Python: stale inputs after a UI stall | Fixed. Inputs are cleared on timeout; new atomic `update()`. |
| 12 | Python: UP and DOWN both set | Fixed. Both bits are dropped. |
| 13 | Python: silent thread death | Fixed. Exception text is stored in `link.error`. |
| 14 | GPIO45/46 strapping relays unverified | Open. Bench test required. |
| 15 | `kOutMotorActive` reported intent | Fixed. Set from the real contactor state after `serviceMotor()`. |
| 16 | `kOutMotorInhibited` description | Fixed in the comment (see `CapstoneProtocol.h`). |
| 17 | `portENTER_CRITICAL_ISR` in a task callback; unlocked MAC read | Fixed. Uses `_SAFE` variants; MAC is copied under the lock. |
| 18 | `BoardPins.h` literal `\n` text and invalid byte | Fixed. |
| 19 | Doc inaccuracies | Fixed (boot-text claim, reset behavior, layout). |
| 20 | Floating display RX line | Documented: 10 k pull-up to 3.3 V on the remote's GPIO16. |
## Second review (second_review.md)

Found one blocker (the clamp above, fixed) plus documentation and wording items, all addressed: README dwell and pull-up text, LED wording, the held-direction release rule now ignores LEFT/RIGHT, stop() guards in the Python module, and the esp_random() seed moved after the radio starts. Still open from the first review: #9 (encryption and MAC pinning), #10 (valve max on-time) and #14 (GPIO45/46 bench check).

Note: the PDFs in docs/ could not be regenerated in the final pass. Print the HTML files to PDF to refresh them.
