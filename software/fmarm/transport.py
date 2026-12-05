"""Getting frames to the controller and replies back.

SerialTransport  - the real hardware. Normally the laptop talks to the control-box Nano
                   (USB serial, 115200 baud); the Nano forwards address-A frames over RS-485
                   to the Mega in the arm base. With direct=True the laptop is plugged straight
                   into the Mega's USB port (bench commissioning, no box): address A only.
SimTransport     - the simulated controller in fmarm.sim (no hardware).

Opening a USB serial port normally pulses DTR, which resets an Arduino. For the box Nano that
drops motor power (the safe direction) and for the Mega it disables the motors. We open the
port with DTR/RTS held low to avoid that where the OS allows it; on Linux the first open after
plugging in may still pulse DTR, so the package always expects the arm to start DISABLED.
"""
import time
from typing import Callable, List, Optional

from .protocol import Frame, ProtocolError, build_frame, parse_frame

# commands that must not be blindly re-sent when a reply is lost (they are relative moves)
NO_RETRY = {"JOG"}
NO_RETRY_DIAG = {"JOGRAW"}


class DeviceError(RuntimeError):
    """The controller answered ERR,..."""

    def __init__(self, addr: str, cmd: str, err: str):
        self.addr, self.cmd, self.err = addr, cmd, err
        who = "arm (Mega)" if addr == "A" else "control box (Nano)"
        super().__init__(f"{who} refused {cmd}: {err}")


class LinkTimeout(RuntimeError):
    """No valid reply in time (cable, power, baud, or the box bridge reported LINK_TIMEOUT)."""


class _Base:
    def __init__(self, direct: bool = False):
        self.direct = direct
        self.seq = 0
        self.events: List[Frame] = []          # unsolicited EVT lines from the box (E-stop etc.)
        self.on_event: Optional[Callable[[Frame], None]] = None
        self.stats = {"sent": 0, "retries": 0, "bad_frames": 0, "timeouts": 0}

    def _next_seq(self) -> int:
        self.seq = self.seq % 9999 + 1
        return self.seq

    def _write(self, data: bytes):
        raise NotImplementedError

    def _readline(self, deadline: float) -> Optional[bytes]:
        raise NotImplementedError

    def request(self, addr: str, cmd: str, *args, timeout: float = 0.6, retries: int = 2,
                check: bool = True) -> Frame:
        if self.direct and addr == "B":
            raise DeviceError("B", cmd, "NO_BOX (direct USB connection to the Mega)")
        if cmd in NO_RETRY or (cmd == "DIAG" and args and args[0] in NO_RETRY_DIAG):
            retries = 0
        last = "no reply"
        for attempt in range(retries + 1):
            seq = self._next_seq()
            self._write(build_frame("@", addr, seq, cmd, *args))
            self.stats["sent"] += 1
            if attempt:
                self.stats["retries"] += 1
            deadline = time.monotonic() + timeout
            while True:
                line = self._readline(deadline)
                if line is None:
                    self.stats["timeouts"] += 1
                    break
                try:
                    fr = parse_frame(line)
                except ProtocolError:
                    self.stats["bad_frames"] += 1
                    continue
                if fr.is_event:
                    self.events.append(fr)
                    if self.on_event:
                        self.on_event(fr)
                    continue
                if fr.start == "#" and fr.addr == addr and fr.seq == seq:
                    if fr.error.startswith("LINK_TIMEOUT") or fr.error.startswith("LINK_BUSY"):
                        last = fr.error
                        break               # retry
                    if check and fr.fields and fr.fields[0] == "ERR":
                        raise DeviceError(addr, cmd, fr.error)
                    return fr
                # stale reply to an earlier attempt: ignore
        raise LinkTimeout(f"{cmd} to {'arm' if addr == 'A' else 'box'}: {last} after {retries + 1} tries")

    def poll_events(self) -> List[Frame]:
        """Read any queued EVT lines without sending anything."""
        while True:
            line = self._readline(time.monotonic())
            if line is None:
                break
            try:
                fr = parse_frame(line)
            except ProtocolError:
                continue
            if fr.is_event:
                self.events.append(fr)
                if self.on_event:
                    self.on_event(fr)
        ev, self.events = self.events, []
        return ev

    def close(self):
        pass


class SerialTransport(_Base):
    def __init__(self, port: str, baud: int = 115200, direct: bool = False, boot_wait: float = 2.0):
        super().__init__(direct)
        import serial  # pyserial
        s = serial.Serial()
        s.port, s.baudrate, s.timeout = port, baud, 0.05
        s.dtr = False          # do not auto-reset the Arduino (see module docstring)
        s.rts = False
        s.open()
        self.ser = s
        self._buf = b""
        # if the board did reset anyway, its bootloader eats the first ~1-2 s of bytes
        t_end = time.monotonic() + boot_wait
        while time.monotonic() < t_end:
            try:
                self.request("A" if direct else "B", "PING", timeout=0.3, retries=0)
                break
            except (LinkTimeout, DeviceError):
                pass
        self.ser.reset_input_buffer()

    def _write(self, data: bytes):
        self.ser.write(data)
        self.ser.flush()

    def _readline(self, deadline: float) -> Optional[bytes]:
        while True:
            if b"\n" in self._buf:
                line, self._buf = self._buf.split(b"\n", 1)
                return line
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                n = self.ser.in_waiting
                if n:
                    self._buf += self.ser.read(n)
                    continue
                return None
            self.ser.timeout = min(remaining, 0.05)
            chunk = self.ser.read(max(1, self.ser.in_waiting))
            if chunk:
                self._buf += chunk
                if len(self._buf) > 4096:
                    self._buf = self._buf[-1024:]

    def close(self):
        self.ser.close()


class SimTransport(_Base):
    """In-process simulated controller. realtime=True advances the simulation with the wall clock;
    realtime=False only advances when you call sim.advance() (deterministic tests)."""

    def __init__(self, sim=None, direct: bool = False, realtime: bool = True, calibrated: bool = True):
        super().__init__(direct)
        from .sim import SimController
        self.sim = sim or SimController(calibrated=calibrated, direct=direct)
        self.realtime = realtime
        self._t = time.monotonic()
        self._rx: List[bytes] = []
        self.drop_next = 0          # test hook: lose the next N replies

    def _tick(self):
        if self.realtime:
            now = time.monotonic()
            self.sim.advance(now - self._t)
            self._t = now

    def _write(self, data: bytes):
        self._tick()
        replies = self.sim.feed(data)
        if self.drop_next and replies:
            self.drop_next -= 1
            return
        self._rx.extend(r.rstrip(b"\n") for r in replies)

    def _readline(self, deadline: float) -> Optional[bytes]:
        self._tick()
        if self._rx:
            return self._rx.pop(0)
        if self.sim.box.events:
            ev = self.sim.box.events.pop(0)
            return ev.rstrip(b"\n")
        return None

    def sleep(self, seconds: float):
        if self.realtime:
            time.sleep(seconds)
        else:
            self.sim.advance(seconds)


def open_transport(port: str, direct: bool = False, **kw):
    """port = '/dev/ttyUSB0', 'COM5', ... or 'sim' for the simulator."""
    if port == "sim":
        return SimTransport(direct=direct, **kw)
    return SerialTransport(port, direct=direct, **kw)
