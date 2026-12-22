#!/usr/bin/env python3
"""Capstone touchscreen link (Raspberry Pi side), protocol v3.

Talks to the remote (transmitter) over a 3.3 V serial port. See
docs/Display_Integration_Guide.pdf for wiring and rules.

STATUS: written with an AI assistant (Kiro) and NOT run on hardware. Run the
self-test first:   python3 capstone_display.py --selftest

Requires: pyserial   (sudo apt install python3-serial   or   pip install pyserial)

Safety rules this module enforces for you:
  * Frames are sent every 50 ms with a changing seq, always.
  * Inputs are sent only while your UI keeps calling update() (or ui_alive()).
    If the UI stops calling it for UI_TIMEOUT_S, this module sends all-zero
    inputs and forgets the old ones. So a hung UI loop turns everything off
    even though the sender thread still runs.
  * If this whole process dies or the Pi hangs, frames stop and the remote
    drops all display inputs within 150 ms.
"""

import sys
import threading
import time

MAGIC = bytes([0x57, 0x43])   # 0x4357 little-endian
VERSION = 3
TYPE_DISPLAY_INPUT = 0x10
TYPE_DISPLAY_STATUS = 0x11
MAX_BODY = 5                  # largest body in the whole protocol

# dirs bits
DIR_UP, DIR_DOWN, DIR_LEFT, DIR_RIGHT = 1 << 0, 1 << 1, 1 << 2, 1 << 3
# buttons bits
BTN_SOAP, BTN_ARM, BTN_MAIN_WATER, BTN_SPRAYER = 1 << 0, 1 << 1, 1 << 2, 1 << 3
# status bits
ST_ARMED, ST_LINK_OK = 1 << 0, 1 << 1
# EoT bits: 1 << 0 .. 1 << 3 = switch 1..4 (set = tripped)
# output bits
OUT_MAIN_WATER, OUT_SOAP, OUT_SPRAYER, OUT_SIDE_RIGHT = 1 << 0, 1 << 1, 1 << 2, 1 << 3
# OUT_SIDE_RIGHT set = right/back bank selected, clear = left/front bank. This is
# status only: the vehicle alternates the sides itself while water flows, and
# nothing on the display chooses the side.
OUT_MOTOR_ACTIVE, OUT_MOTOR_INHIBITED = 1 << 4, 1 << 5

SEND_INTERVAL_S = 0.050   # 20 Hz. The remote needs a NEW frame within 150 ms.
UI_TIMEOUT_S = 0.100      # UI must call update() at least this often.


def crc16(data):
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def _frame(msg_type, body):
    head = MAGIC + bytes([VERSION, msg_type, len(body)]) + bytes(body)
    c = crc16(head)
    return head + bytes([c & 0xFF, c >> 8])


def pack_display_input(seq, dirs, buttons):
    """Build one 11-byte display-input frame."""
    return _frame(TYPE_DISPLAY_INPUT,
                  [seq & 0xFF, (seq >> 8) & 0xFF, dirs & 0xFF, buttons & 0xFF])


def unpack_display_status(frame):
    """Return dict(eot, outputs, status) for a valid status frame, else None."""
    if (len(frame) != 10 or frame[:2] != MAGIC or frame[2] != VERSION
            or frame[3] != TYPE_DISPLAY_STATUS or frame[4] != 3):
        return None
    if crc16(frame[:8]) != (frame[8] | (frame[9] << 8)):
        return None
    return {"eot": frame[5], "outputs": frame[6], "status": frame[7]}


class FrameStream:
    """Byte-stream frame extractor. Resynchronizes after noise.

    push(byte) returns a complete CRC-valid frame (bytes) or None.
    """

    def __init__(self):
        self._buf = bytearray()

    def push(self, byte):
        self._buf.append(byte)
        buf = self._buf
        while buf:
            if buf[0] != MAGIC[0]:
                del buf[0]
                continue
            if len(buf) >= 2 and buf[1] != MAGIC[1]:
                del buf[0]
                continue
            if len(buf) < 5:
                break
            if buf[2] != VERSION or buf[4] > MAX_BODY:
                del buf[0]
                continue
            total = 5 + buf[4] + 2
            if len(buf) < total:
                break
            if crc16(bytes(buf[:total - 2])) == (buf[total - 2] | (buf[total - 1] << 8)):
                frame = bytes(buf[:total])
                del buf[:total]
                return frame
            del buf[0]  # bad CRC: rescan from the next byte
        return None


class DisplayLink:
    """Background sender/receiver for the touchscreen UART.

    Typical use:
        link = DisplayLink("/dev/serial0")
        link.start()
        # in your UI loop, every pass:
        link.update(dirs=DIR_UP if up_held else 0,
                    buttons=(BTN_SOAP if soap_on else 0))
        st = link.status()   # dict or None; includes "age_s"
        ...
        link.stop()
    """

    def __init__(self, port="/dev/serial0", baud=115200):
        import serial  # imported here so --selftest works without pyserial
        self._ser = serial.Serial(port, baud, timeout=0.005)
        self._lock = threading.Lock()
        self._dirs = 0
        self._buttons = 0
        self._last_ui = 0.0
        self._status = None
        self._status_t = 0.0
        self._seq = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._stream = FrameStream()
        self.error = None   # set to the exception text if the thread dies

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        try:
            # Final all-zero frame so the remote sees "released" immediately.
            # Skipped if the thread is somehow still running (no double writes)
            # or the port already failed.
            if not self._thread.is_alive() and self.error is None:
                self._seq = (self._seq + 1) & 0xFFFF
                self._ser.write(pack_display_input(self._seq, 0, 0))
                self._ser.flush()
        except Exception as exc:
            self.error = repr(exc)
        finally:
            try:
                self._ser.close()
            except Exception:
                pass

    def update(self, dirs, buttons):
        """Preferred call: set the current held state AND mark the UI alive, in
        one step. Call it every pass of your UI loop, even when nothing is held.
        If it stops being called, outputs go to zero within UI_TIMEOUT_S.
        """
        dirs &= 0x0F
        if (dirs & DIR_UP) and (dirs & DIR_DOWN):
            dirs &= ~(DIR_UP | DIR_DOWN)   # opposing directions => neither
        with self._lock:
            self._dirs = dirs
            self._buttons = buttons & 0x0F
            self._last_ui = time.monotonic()

    def ui_alive(self):
        """Mark the UI alive without changing inputs (use update() instead)."""
        with self._lock:
            self._last_ui = time.monotonic()

    def set_inputs(self, dirs, buttons):
        """Set the held state without marking the UI alive. Prefer update()."""
        dirs &= 0x0F
        if (dirs & DIR_UP) and (dirs & DIR_DOWN):
            dirs &= ~(DIR_UP | DIR_DOWN)
        with self._lock:
            self._dirs = dirs
            self._buttons = buttons & 0x0F

    def status(self):
        """Latest status dict (eot, outputs, status, age_s) or None."""
        with self._lock:
            if self._status is None:
                return None
            d = dict(self._status)
            d["age_s"] = time.monotonic() - self._status_t
            return d

    def _run(self):
        try:
            self._loop()
        except Exception as exc:   # serial unplugged etc. Frames stop => remote
            self.error = repr(exc)  # drops all display inputs within 150 ms.

    def _loop(self):
        next_send = time.monotonic()
        while not self._stop.is_set():
            data = self._ser.read(64)
            for byte in data:
                frame = self._stream.push(byte)
                if frame is not None:
                    st = unpack_display_status(frame)
                    if st is not None:
                        with self._lock:
                            self._status = st
                            self._status_t = time.monotonic()
            now = time.monotonic()
            if now >= next_send:
                next_send = now + SEND_INTERVAL_S
                with self._lock:
                    ui_ok = (now - self._last_ui) <= UI_TIMEOUT_S
                    if not ui_ok:
                        # Forget stale inputs so they cannot come back when the
                        # UI resumes, until it sets them again.
                        self._dirs = 0
                        self._buttons = 0
                    dirs = self._dirs
                    buttons = self._buttons
                self._seq = (self._seq + 1) & 0xFFFF   # must change every frame
                self._ser.write(pack_display_input(self._seq, dirs, buttons))


def _selftest():
    ok = True

    def check(name, cond):
        nonlocal ok
        print(("PASS " if cond else "FAIL ") + name)
        ok = ok and cond

    check("crc16 check value 0x29B1", crc16(b"123456789") == 0x29B1)
    check("input vector A",
          pack_display_input(1, DIR_UP, 0) ==
          bytes.fromhex("574303100401000100DE95"))
    check("input vector B",
          pack_display_input(2, 0, BTN_SOAP | BTN_MAIN_WATER) ==
          bytes.fromhex("574303100402000005966D"))
    status = bytes.fromhex("57430311030102032AA2")
    check("status vector C",
          unpack_display_status(status) ==
          {"eot": 1, "outputs": 2, "status": 3})
    bad = bytearray(status)
    bad[6] ^= 0xFF
    check("bad CRC rejected", unpack_display_status(bytes(bad)) is None)

    # Parser: noise, a truncated frame, then a good frame.
    fs = FrameStream()
    got = []
    stream = b"\x00\xff\x57\x43\x03" + status + status
    for b in stream:
        f = fs.push(b)
        if f is not None:
            got.append(f)
    check("parser resyncs and finds frames", got == [status, status])
    return ok


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        sys.exit(0 if _selftest() else 1)
    print(__doc__)
