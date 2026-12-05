"""Simulated controller: the box Nano (address B) and the arm Mega (address A) in one object.

It speaks the same frames as the real firmware (release/firmware/fm_box_bridge, fm_mega) so the
package, the CLI and the tests can run without hardware. Time is virtual: call advance(seconds),
or let SimTransport advance it with the wall clock. Behaviour copied from the firmware:
  * box: relay latched off at start-up and after any E-stop/fault; RESET + POWER,ON to turn on;
    E-stop press -> relay off, EVT line to the host, ESTOP frame to the Mega.
  * Mega: BOOT->DISABLED; ENABLE needs motor power, calibration, valid encoders; syncs the step
    count from the absolute encoders (no homing move); MOVE/MOVEJ/JOG with limit checks; limit
    loop / encoder faults; DIAG mode for raw jogs; CAL commands; servo J6 and gripper.
Fault injection: press_estop(), release_estop(), unplug_encoder(j), open_limit(j), weld_relay().
"""
import math
from typing import List, Optional

from .config import load_config
from .protocol import Frame, ProtocolError, build_frame, parse_frame

# Mega fault bits (fm_mega.ino)
F_ESTOP, F_VMOT_LOW, F_ENC_COMM, F_ENC_MAGNET, F_ENC_JUMP = 0x1, 0x2, 0x4, 0x8, 0x10
F_FOLLOW, F_LIMIT, F_HOST_TIMEOUT, F_NOT_CAL, F_EEPROM = 0x20, 0x40, 0x80, 0x100, 0x200
FAULT_LATCHING = F_ESTOP | F_ENC_COMM | F_ENC_MAGNET | F_ENC_JUMP | F_FOLLOW | F_LIMIT
# box fault bits (fm_box_bridge.ino)
BF_ESTOP, BF_CONTACT, BF_VMOT_NOT_UP, BF_WELDED, BF_VMOT_LOST, BF_NO_ACK = 0x1, 0x2, 0x4, 0x8, 0x10, 0x20

MEGA_FW = "fm-mega-1.0.0"
BOX_FW = "fm-box-1.0.0"


def _f(x, d=2):
    return f"{x:.{d}f}"


class SimMega:
    def __init__(self, cfg=None, calibrated=True):
        self.cfg = cfg or load_config()
        self.st = self.cfg.steppers
        n = len(self.st)
        self.state = "DISABLED"
        self.faults = 0 if calibrated else F_NOT_CAL
        self.fault_joints = 0
        self.vmot = 0.0
        self.pos = [0.0] * n            # step-count position, deg (what the firmware believes)
        self.true = [0.0] * n           # physical joint angle, deg (what the encoder sees)
        self.tgt = [0.0] * n
        self.speed = [1.0] * n          # deg/s for the current move
        self.zero = [2048] * n
        self.msign = [1] * n
        self.esign = [1] * n
        self.calibrated = 1 if calibrated else 0
        self.enc_ok = [True] * n
        self.lim_open = [False] * 3      # J1..J3 limit loops
        self.lim_override = 0
        self.j6 = None
        self.grip = None
        self.j6_cal = [1500, 833]
        self.grip_cal = [1000, 2000]
        self.drivers_on = False
        self.last_host = 0.0
        self.now = 0.0

    # -- physics -----------------------------------------------------------------------
    def advance(self, dt: float):
        self.now += dt
        moving = self.state in ("ENABLED", "DIAG") and self.drivers_on and self.vmot > 16
        if self.state in ("ENABLED", "DIAG", "FAULT") and self.vmot < 16.0:
            self._estop()
        if self.state == "ENABLED" and self.moving_mask() and self.now - self.last_host > 2.0:
            self.faults |= F_HOST_TIMEOUT
            self.tgt = list(self.pos)
        for i in range(len(self.st)):
            if moving and self.pos[i] != self.tgt[i]:
                step = self.speed[i] * dt
                d = self.tgt[i] - self.pos[i]
                mv = max(-step, min(step, d))
                self.pos[i] += mv
                self.true[i] += mv
        lim = self.lim_state()
        self.lim_override &= lim
        if (lim & ~self.lim_override) and self.state in ("ENABLED", "DIAG"):
            self._fault(F_LIMIT, lim & ~self.lim_override)
        if self.state == "ENABLED":
            for i in range(len(self.st)):
                if not self.enc_ok[i]:
                    self._fault(F_ENC_COMM, 1 << i)

    def moving_mask(self) -> int:
        return sum(1 << i for i in range(len(self.st)) if abs(self.pos[i] - self.tgt[i]) > 1e-9)

    def lim_state(self) -> int:
        return sum(1 << k for k in range(3) if self.lim_open[k])

    def enc_raw(self, i) -> int:
        return int(round(self.zero[i] + self.esign[i] * self.true[i] * 4096 / 360.0)) % 4096

    def enc_deg(self, i) -> float:
        d = (self.enc_raw(i) - self.zero[i]) & 0x0FFF
        if d >= 2048:
            d -= 4096
        return self.esign[i] * d * 360.0 / 4096

    def _fault(self, bit, joints=0):
        self.faults |= bit
        self.fault_joints |= joints
        if bit & FAULT_LATCHING:
            self.tgt = list(self.pos)
            if self.state in ("ENABLED", "DIAG"):
                self.state = "FAULT"

    def _estop(self):
        self.drivers_on = False
        self.tgt = list(self.pos)
        self.j6 = self.grip = None
        self.faults |= F_ESTOP
        self.state = "ESTOP"

    # -- commands ----------------------------------------------------------------------
    def handle(self, seq: int, f: List[str]) -> List[str]:
        self.last_host = self.now
        cmd, a = f[0], f[1:]
        try:
            return getattr(self, "c_" + cmd)(a) if hasattr(self, "c_" + cmd) else ["ERR", "UNKNOWN"]
        except (ValueError, IndexError):
            return ["ERR", "ARGS"]

    def _ji(self, s, n=5):
        if len(s) != 2 or s[0] != "J" or not s[1].isdigit() or not 1 <= int(s[1]) <= n:
            raise ValueError
        return int(s[1]) - 1

    def c_PING(self, a):
        return ["OK", f"fw={MEGA_FW}", "proto=1"]

    def c_STATUS(self, a):
        enc = ";".join(_f(self.enc_deg(i)) if self.enc_ok[i] else "nan" for i in range(len(self.st)))
        return ["OK", f"st={self.state}", f"f={self.faults:x}", f"fj={self.fault_joints:x}", f"vm={_f(self.vmot, 1)}",
                f"lim={self.lim_state()}", f"mv={self.moving_mask():x}",
                "pos=" + ";".join(_f(p) for p in self.pos), "enc=" + enc,
                "j6=" + (_f(self.j6, 1) if self.j6 is not None else "off"),
                "grip=" + (_f(self.grip, 1) if self.grip is not None else "off"), f"cal={self.calibrated}"]

    def c_ESTOP(self, a):
        self._estop()
        return ["OK"]

    def c_STOP(self, a):
        self.tgt = list(self.pos)
        return ["OK"]

    def c_DISABLE(self, a):
        self.drivers_on = False
        self.tgt = list(self.pos)
        self.j6 = self.grip = None
        if self.state in ("ENABLED", "DIAG"):
            self.state = "DISABLED"
        return ["OK"]

    def c_RESET(self, a):
        if self.vmot < 20:
            return ["ERR", "VMOT_LOW"]
        self.faults &= ~(FAULT_LATCHING | F_HOST_TIMEOUT | F_VMOT_LOW)
        self.fault_joints = 0
        self.drivers_on = False
        self.state = "DISABLED"
        return ["OK"]

    def c_ENABLE(self, a):
        if self.state == "ENABLED":
            return ["OK"]
        if self.state != "DISABLED":
            return ["ERR", "NOT_DISABLED"]
        if self.vmot < 20:
            self.faults |= F_VMOT_LOW
            return ["ERR", "VMOT_LOW"]
        if not self.calibrated:
            return ["ERR", "NOT_CALIBRATED"]
        if not all(self.enc_ok):
            return ["ERR", "ENCODER"]
        self.pos = [self.enc_deg(i) for i in range(len(self.st))]
        self.tgt = list(self.pos)
        self.lim_override = self.lim_state()
        rec = self.lim_state()
        for i, j in enumerate(self.st):
            if not (j.lower_deg - 1e-3 <= self.pos[i] <= j.upper_deg + 1e-3):
                rec |= 1 << i
        self.drivers_on = True
        self.state = "ENABLED"
        return ["OK"] + ([f"recover={rec:x}"] if rec else [])

    def _recover_ok(self, i, deg):
        if i >= 3 or not (self.lim_override >> i) & 1:
            return True
        p = self.pos[i]
        return deg < p if p > 0 else deg > p

    def _in_lim(self, i, deg):
        j = self.st[i]
        return j.lower_deg - 1e-3 <= deg <= j.upper_deg + 1e-3

    def _set_move(self, i, deg, frac, T=0.0):
        j = self.st[i]
        v = j.vmax_deg_s * frac
        if T > 0:
            d = abs(deg - self.pos[i])
            v = max(min(v, d / T if d else v), 1e-6)
        self.tgt[i] = deg
        self.speed[i] = v

    def _move_time(self, i, deg, frac):
        j = self.st[i]
        d = abs(deg - self.pos[i])
        v, acc = j.vmax_deg_s * frac, j.accel_deg_s2 * frac * frac
        return d / v + v / acc if d > v * v / acc else 2 * math.sqrt(d / acc)

    def _speed(self, a, k):
        sp = float(a[k]) if len(a) > k else 100.0
        if not 0 < sp <= 100:
            raise OverflowError
        return sp / 100.0

    def c_MOVE(self, a, jog=False):
        if self.state != "ENABLED":
            return ["ERR", "NOT_ENABLED"]
        i = self._ji(a[0])
        v = float(a[1])
        try:
            sp = self._speed(a, 2)
        except OverflowError:
            return ["ERR", "SPEED"]
        deg = self.tgt[i] + v if jog else v
        if not self._in_lim(i, deg) or not self._recover_ok(i, deg):
            return ["ERR", "LIMIT"]
        self._set_move(i, deg, sp)
        return ["OK"]

    def c_JOG(self, a):
        return self.c_MOVE(a, jog=True)

    def c_MOVEJ(self, a):
        if self.state != "ENABLED":
            return ["ERR", "NOT_ENABLED"]
        if len(a) < 5:
            return ["ERR", "ARGS"]
        d = [None if x == "-" else float(x) for x in a[:5]]
        for i, x in enumerate(d):
            if x is not None and (not self._in_lim(i, x) or not self._recover_ok(i, x)):
                return ["ERR", "LIMIT", f"J{i + 1}"]
        try:
            sp = self._speed(a, 5)
        except OverflowError:
            return ["ERR", "SPEED"]
        T = max([self._move_time(i, x, sp) for i, x in enumerate(d) if x is not None] or [0.0])
        for i, x in enumerate(d):
            if x is not None:
                self._set_move(i, x, sp, T)
        return ["OK", f"t={_f(T)}"]

    def c_SERVO(self, a):
        if self.state != "ENABLED":
            return ["ERR", "NOT_ENABLED"]
        v = float(a[0])
        j6 = self.cfg.joint("J6")
        if not j6.lower_deg <= v <= j6.upper_deg:
            return ["ERR", "LIMIT"]
        self.j6 = v
        return ["OK"]

    def c_GRIP(self, a):
        if self.state != "ENABLED":
            return ["ERR", "NOT_ENABLED"]
        v = float(a[0])
        if not self.cfg.grip_min_mm <= v <= self.cfg.grip_max_mm:
            return ["ERR", "LIMIT"]
        self.grip = v
        return ["OK"]

    def c_SERVOOFF(self, a):
        self.j6 = self.grip = None
        return ["OK"]

    def c_LIMITS(self, a):
        return ["OK", f"lim={self.lim_state()}"]

    def c_ENC(self, a):
        i = self._ji(a[0])
        if not self.enc_ok[i]:
            return ["ERR", "I2C"]
        return ["OK", f"raw={self.enc_raw(i)}", "st=20", "md=1", "ml=0", "mh=0", "agc=128", "mag=2000"]

    def c_CAL(self, a):
        if self.state == "ENABLED":
            return ["ERR", "DISABLE_FIRST"]
        sub = a[0]
        if sub == "GET":
            return ["OK", f"cal={self.calibrated}", "zero=" + ";".join(map(str, self.zero)),
                    "msign=" + ";".join(map(str, self.msign)), "esign=" + ";".join(map(str, self.esign)),
                    f"j6={self.j6_cal[0]};{self.j6_cal[1]}", f"grip={self.grip_cal[0]};{self.grip_cal[1]}"]
        if sub == "ZERO":
            i = self._ji(a[1])
            if len(a) > 2:
                v = float(a[2])
                if not 0 <= v <= 4095:
                    return ["ERR", "ARGS"]
                newzero = int(v)
            else:
                if not self.enc_ok[i]:
                    return ["ERR", "ENCODER"]
                newzero = self.enc_raw(i)
            # the physical angle does not change; what "0" means does
            raw = self.enc_raw(i)
            self.zero[i] = newzero
            d = (raw - newzero) & 0xFFF
            d = d - 4096 if d >= 2048 else d
            self.true[i] = self.esign[i] * d * 360 / 4096
            return ["OK", f"zero={self.zero[i]}"]
        if sub in ("MSIGN", "ESIGN"):
            i = self._ji(a[1])
            v = int(float(a[2]))
            if v not in (1, -1):
                return ["ERR", "ARGS"]
            (self.msign if sub == "MSIGN" else self.esign)[i] = v
            return ["OK"]
        if sub == "SERVO":
            x, y = int(float(a[2])), int(float(a[3]))
            if a[1] == "J6":
                self.j6_cal = [x, y]
            elif a[1] == "GRIP":
                self.grip_cal = [x, y]
            else:
                return ["ERR", "ARGS"]
            return ["OK"]
        if sub == "DONE":
            self.calibrated = 1
            self.faults &= ~F_NOT_CAL
            return ["OK"]
        if sub == "SAVE":
            return ["OK"]
        if sub == "CLEAR":
            self.__init__(self.cfg, calibrated=False)
            return ["OK"]
        return ["ERR", "ARGS"]

    def c_DIAG(self, a):
        sub = a[0]
        if sub == "ISR":
            return ["OK", "isr_max_cycles=203", "budget=533"]
        if sub == "ON":
            if self.state != "DISABLED":
                return ["ERR", "NOT_DISABLED"]
            if self.vmot < 20:
                return ["ERR", "VMOT_LOW"]
            self.lim_override = self.lim_state()
            self.drivers_on = True
            self.state = "DIAG"
            return ["OK"]
        if sub == "OFF":
            self.drivers_on = False
            if self.state == "DIAG":
                self.state = "DISABLED"
            return ["OK"]
        if sub == "JOGRAW":
            if self.state != "DIAG":
                return ["ERR", "NOT_DIAG"]
            i = self._ji(a[1])
            s = float(a[2])
            hz = float(a[3]) if len(a) > 3 else 400
            if abs(s) > 4000 or not 10 <= hz <= 1000:
                return ["ERR", "ARGS"]
            spd = self.st[i].steps_per_deg
            self.tgt[i] = self.pos[i] + s / spd
            self.speed[i] = hz / spd
            return ["OK"]
        return ["ERR", "ARGS"]


class SimBox:
    def __init__(self, mega: SimMega):
        self.mega = mega
        self.relay = False
        self.pressed = False
        self.faults = 0
        self.welded = False
        self.events: List[bytes] = []

    @property
    def vmot(self):
        return 24.0 if (self.relay or self.welded) else 0.0

    def _sync(self):
        self.mega.vmot = self.vmot

    def press_estop(self):
        self.pressed = True
        if self.relay:
            self.relay = False
        if not self.faults & BF_ESTOP:
            self.faults |= BF_ESTOP
            self.events.append(build_frame("#", "B", 0, "EVT", "ESTOP"))
        self.mega.handle(0, ["ESTOP"])      # box sends @A,0,ESTOP
        self._sync()

    def release_estop(self):
        self.pressed = False

    def weld_relay(self):
        self.welded = True
        self._sync()

    def handle(self, seq: int, f: List[str]) -> List[str]:
        cmd, a = f[0], f[1:]
        if cmd == "PING":
            return ["OK", f"fw={BOX_FW}", "proto=1"]
        if cmd == "STATUS":
            return ["OK", f"relay={int(self.relay)}", f"estop={int(self.pressed)}",
                    "nc=" + (("0" if self.pressed else "1") if self.relay else "-"),
                    f"vm={self.vmot:.1f}", f"f={self.faults:02X}"]
        if cmd == "POWER" and a and a[0] == "ON":
            if self.relay:
                return ["OK"]
            if self.pressed:
                return ["ERR", "ESTOP_PRESSED"]
            if self.faults:
                return ["ERR", "FAULT", f"{self.faults:02X}"]
            self.relay = True
            self._sync()
            return ["OK"]
        if cmd == "POWER" and a and a[0] == "OFF":
            self.relay = False
            self._sync()
            return ["OK"]
        if cmd == "RESET":
            keep = (BF_ESTOP if self.pressed else 0) | (BF_WELDED if (self.welded and not self.relay) else 0)
            self.faults &= keep
            return ["OK", f"f={self.faults:02X}"]
        return ["ERR", "UNKNOWN"]

    def check(self):
        if self.welded and not self.relay and not self.faults & BF_WELDED:
            self.faults |= BF_WELDED
            self.events.append(build_frame("#", "B", 0, "EVT", "RELAY_WELDED"))


class SimController:
    """Box + Mega. feed(line) returns the reply lines the host would read."""

    def __init__(self, calibrated=True, direct=False):
        self.mega = SimMega(calibrated=calibrated)
        self.box = SimBox(self.mega)
        self.direct = direct          # True = host on the Mega's own USB port (no box): VMOT from a bench supply
        if direct:
            self.mega.vmot = 24.0
        self.link_up = True           # False = RS-485 cable unplugged

    def advance(self, dt: float):
        while dt > 1e-12:                 # 10 ms sub-steps so watchdogs/limits trip at the right moment
            h = min(dt, 0.01)
            self.mega.advance(h)
            dt -= h
        self.box.check()

    def feed(self, line: bytes) -> List[bytes]:
        try:
            fr: Frame = parse_frame(line)
        except ProtocolError:
            return []                  # firmware drops bad frames silently
        if fr.start != "@" or not fr.fields:
            return []
        out = list(self.box.events)
        self.box.events.clear()
        if fr.addr == "B" and not self.direct:
            out.append(build_frame("#", "B", fr.seq, *self.box.handle(fr.seq, fr.fields)))
        elif fr.addr == "A":
            if not self.direct and not self.link_up:
                out.append(build_frame("#", "A", fr.seq, "ERR", "LINK_TIMEOUT"))
            else:
                out.append(build_frame("#", "A", fr.seq, *self.mega.handle(fr.seq, fr.fields)))
        return out

    # fault injection shortcuts
    def press_estop(self):
        self.box.press_estop()

    def release_estop(self):
        self.box.release_estop()

    def unplug_encoder(self, joint: str):
        self.mega.enc_ok[int(joint[1]) - 1] = False

    def open_limit(self, joint: str, is_open=True):
        self.mega.lim_open[int(joint[1]) - 1] = is_open

    def weld_relay(self):
        self.box.weld_relay()

    def set_joint_angle(self, joint: str, deg: float):
        """Move a joint by hand (motors off) - the encoder sees it."""
        self.mega.true[int(joint[1]) - 1] = deg
