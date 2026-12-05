"""High-level arm API on top of a transport (SerialTransport or SimTransport)."""
import math
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Union

from . import keepout as _keepout
from .config import ArmConfig, load_config
from .transport import DeviceError, LinkTimeout


class KeepoutError(ValueError):
    """The move would bring the arm into itself, the base, the turret or the plank (fmarm/keepout.py)."""

MEGA_FAULTS = {
    0x0001: "ESTOP (E-stop pressed or motor power lost while on)",
    0x0002: "VMOT_LOW (no motor power when asked to enable)",
    0x0004: "ENC_COMM (an encoder stopped answering on I2C - cable / mux channel)",
    0x0008: "ENC_MAGNET (magnet missing, too far or too close to an AS5600)",
    0x0010: "ENC_JUMP (encoder reading jumped - noise or loose magnet)",
    0x0020: "FOLLOW (joint did not follow the motor: missed steps, slipping belt or stall)",
    0x0040: "LIMIT (an over-travel switch opened, or its wire is broken)",
    0x0080: "HOST_TIMEOUT (warning: laptop stopped talking, motion was stopped)",
    0x0100: "NOT_CAL (encoder zeros / directions not calibrated yet)",
    0x0200: "EEPROM (stored calibration was corrupt and was reset)",
}
BOX_FAULTS = {
    0x01: "ESTOP (E-stop was pressed; release it, then reset)",
    0x02: "CONTACT (E-stop NC/NO contacts disagree or an E-stop wire is broken)",
    0x04: "VMOT_NOT_UP (relay closed but no motor power: fuse F2, PSU, relay)",
    0x08: "RELAY_WELDED (relay opened but motor power is still present - replace the relay)",
    0x10: "VMOT_LOST (motor power dropped while on: PSU, fuse, GX16 cable)",
    0x20: "NO_ACK (warning: the arm did not acknowledge the box's ESTOP message)",
}


def decode_faults(bits: int, table: Dict[int, str]) -> List[str]:
    return [txt for bit, txt in table.items() if bits & bit]


def _floats(s: str) -> List[float]:
    return [float("nan") if x == "nan" else float(x) for x in s.split(";")]


@dataclass
class Status:
    state: str
    faults: int
    fault_joints: int
    vmot: float
    limits: int
    moving: int
    pos: List[float]
    enc: List[float]
    j6: Optional[float]
    grip: Optional[float]
    calibrated: bool
    raw: Dict[str, str] = field(default_factory=dict)

    @property
    def fault_text(self) -> List[str]:
        return decode_faults(self.faults, MEGA_FAULTS)

    @property
    def limit_joints(self) -> List[str]:
        return [f"J{k + 1}" for k in range(3) if self.limits & (1 << k)]


@dataclass
class BoxStatus:
    relay: bool
    estop_pressed: bool
    nc: Optional[bool]
    vmot: float
    faults: int

    @property
    def fault_text(self) -> List[str]:
        return decode_faults(self.faults, BOX_FAULTS)


class Arm:
    def __init__(self, transport, config: Optional[ArmConfig] = None, keepout: bool = True):
        self.t = transport
        self.cfg = config or load_config()
        self.names = [j.name for j in self.cfg.steppers]
        # Self-collision guard (host side only; the firmware checks joint limits, not combinations). Set False to
        # move without it, e.g. to back the arm out of a pose the guard refuses.
        self.keepout = keepout

    # -- keep-out ----------------------------------------------------------------------
    def _now(self):
        """Current joint angles (deg, J1..J6) and jaw offset (mm per jaw) for the keep-out check, or None if unknown."""
        st = self.status()
        if any(math.isnan(p) for p in st.pos):
            return None
        q = {n: p for n, p in zip(self.names, st.pos)}
        q["J6"] = st.j6 if st.j6 is not None else 0.0
        jaw = (st.grip if st.grip is not None else self.cfg.grip_min_mm) / 2.0
        return q, jaw

    def _guard(self, target: Dict[str, float], jaw: Optional[float] = None) -> None:
        """Refuse a target whose straight joint-space path from the current pose enters the keep-out."""
        if not self.keepout:
            return
        now = self._now()
        if now is None:
            return                                  # position unknown (not calibrated): the firmware refuses the move anyway
        q0, jaw0 = now
        q1 = dict(q0); q1.update(target)
        j = jaw0 if jaw is None else jaw
        if not _keepout.check_pose(q0, max(jaw0, j)):
            hit = _keepout.check_path(q0, q1, max(jaw0, j))
        else:
            # already inside the keep-out: allow only moves that do not make it worse (lets the arm back out)
            before = min(_keepout.clearances(q0, jaw0).values())
            after = min(_keepout.clearances(q1, j).values())
            hit = None if after >= before - 1e-6 else (q1, _keepout.check_pose(q1, j))
        if hit:
            q, pairs = hit
            where = ", ".join(f"{k} {v:.0f}" for k, v in sorted(q.items()))
            raise KeepoutError(f"move refused: the arm would come too close ({', '.join(pairs)}) at {where} deg. "
                               "Move another joint first, or set arm.keepout = False if you are sure.")

    # -- low level ---------------------------------------------------------------------
    def a(self, cmd, *args, **kw):
        return self.t.request("A", cmd, *args, **kw)

    def b(self, cmd, *args, **kw):
        return self.t.request("B", cmd, *args, **kw)

    def _sleep(self, s):
        if hasattr(self.t, "sleep"):
            self.t.sleep(s)
        else:
            time.sleep(s)

    @property
    def has_box(self) -> bool:
        return not self.t.direct

    # -- status ------------------------------------------------------------------------
    def ping(self) -> Dict[str, str]:
        out = {"arm": self.a("PING").kv().get("fw", "?")}
        if self.has_box:
            out["box"] = self.b("PING").kv().get("fw", "?")
        return out

    def status(self) -> Status:
        kv = self.a("STATUS").kv()
        return Status(
            state=kv["st"], faults=int(kv["f"], 16), fault_joints=int(kv["fj"], 16), vmot=float(kv["vm"]),
            limits=int(kv["lim"]), moving=int(kv["mv"], 16), pos=_floats(kv["pos"]), enc=_floats(kv["enc"]),
            j6=None if kv["j6"] == "off" else float(kv["j6"]), grip=None if kv["grip"] == "off" else float(kv["grip"]),
            calibrated=kv["cal"] == "1", raw=kv)

    def box_status(self) -> BoxStatus:
        kv = self.b("STATUS").kv()
        return BoxStatus(relay=kv["relay"] == "1", estop_pressed=kv["estop"] == "1",
                         nc=None if kv["nc"] == "-" else kv["nc"] == "1", vmot=float(kv["vm"]), faults=int(kv["f"], 16))

    def limits(self) -> List[str]:
        lim = int(self.a("LIMITS").kv()["lim"])
        return [f"J{k + 1}" for k in range(3) if lim & (1 << k)]

    def encoder(self, joint: str) -> Dict[str, int]:
        return {k: int(v, 16) if k == "st" else int(v) for k, v in self.a("ENC", joint.upper()).kv().items()}

    # -- power / safety -----------------------------------------------------------------
    def power_on(self, wait: float = 1.0) -> None:
        """The 'software reset' after an E-stop: clear box faults, close the motor relay, clear arm faults.
        Refused while the E-stop button is still pressed."""
        if self.has_box:
            r = self.b("RESET")
            left = int(r.kv().get("f", "0"), 16)
            if left:
                raise DeviceError("B", "RESET", "faults still present: " + "; ".join(decode_faults(left, BOX_FAULTS)))
            self.b("POWER", "ON")
            t_end = time.monotonic() + wait
            while True:
                if self.status().vmot >= 20.0:
                    break
                if time.monotonic() > t_end:
                    raise DeviceError("A", "POWER", "arm does not see motor power (>20 V) - check the GX16 cable and fuse F2")
                self._sleep(0.05)
        self.a("RESET")

    def power_off(self) -> None:
        if self.has_box:
            self.b("POWER", "OFF")
        self.a("DISABLE")

    def estop(self) -> None:
        """Software E-stop: open the relay and stop the arm. (The red button does this in hardware.)"""
        err = None
        if self.has_box:
            try:
                self.b("POWER", "OFF", retries=3)
            except (LinkTimeout, DeviceError) as e:
                err = e
        self.a("ESTOP", retries=3)
        if err:
            raise err

    def enable(self) -> List[str]:
        """Motors on. Position is read from the absolute encoders - no homing move.
        Returns the joints in recovery (outside a limit / on a limit switch): they only move toward 0."""
        r = self.a("ENABLE")
        rec = int(r.kv().get("recover", "0"), 16)
        return [f"J{i + 1}" for i in range(5) if rec & (1 << i)]

    def disable(self) -> None:
        self.a("DISABLE")

    def stop(self) -> None:
        self.a("STOP")

    # -- motion ------------------------------------------------------------------------
    def move(self, joint: str, deg: float, speed: float = 100.0) -> None:
        joint = joint.upper()
        j = self.cfg.joint(joint)
        j.check(deg)
        self._guard({joint: float(deg)})
        if j.kind == "servo":
            self.a("SERVO", float(deg))
        else:
            self.a("MOVE", joint, float(deg), float(speed))

    def jog(self, joint: str, delta: float, speed: float = 50.0) -> None:
        joint = joint.upper()
        if self.keepout:
            now = self._now()
            if now is not None and joint in now[0]:
                j = self.cfg.joint(joint)               # the firmware stops a jog at the joint limit
                self._guard({joint: min(max(now[0][joint] + float(delta), j.lower_deg), j.upper_deg)})
        self.a("JOG", joint, float(delta), float(speed))

    def move_joints(self, degs: Sequence[Optional[float]], speed: float = 100.0) -> float:
        """Coordinated move of J1..J5 (None = leave alone); all axes arrive together. Returns planned seconds."""
        if len(degs) != 5:
            raise ValueError("give 5 values (J1..J5), None to leave a joint where it is")
        for name, d in zip(self.names, degs):
            if d is not None:
                self.cfg.joint(name).check(d)
        self._guard({n: float(d) for n, d in zip(self.names, degs) if d is not None})
        r = self.a("MOVEJ", *["-" if d is None else float(d) for d in degs], float(speed))
        return float(r.kv().get("t", "0"))

    def servo(self, deg: float) -> None:
        self.move("J6", deg)

    def grip(self, mm: float) -> None:
        if not self.cfg.grip_min_mm <= mm <= self.cfg.grip_max_mm:
            raise ValueError(f"gripper opening {mm} mm outside [{self.cfg.grip_min_mm}, {self.cfg.grip_max_mm}]")
        self._guard({}, jaw=mm / 2.0)
        self.a("GRIP", float(mm))

    def servos_off(self) -> None:
        self.a("SERVOOFF")

    def wait_idle(self, timeout: float = 30.0, poll: float = 0.05) -> Status:
        t_end = time.monotonic() + timeout
        while True:
            st = self.status()
            if st.state not in ("ENABLED", "DIAG"):
                raise DeviceError("A", "wait", f"arm left ENABLED: state {st.state}; " + "; ".join(st.fault_text))
            if not st.moving:
                return st
            if time.monotonic() > t_end:
                raise TimeoutError("joints still moving")
            self._sleep(poll)

    # -- calibration / diagnostics -----------------------------------------------------
    def cal_get(self) -> Dict[str, str]:
        return self.a("CAL", "GET").kv()

    def cal_zero(self, joint: str, raw: Optional[int] = None) -> int:
        args = ["ZERO", joint.upper()] + ([int(raw)] if raw is not None else [])
        return int(self.a("CAL", *args).kv()["zero"])

    def cal_motor_sign(self, joint: str, sign: int) -> None:
        """+1: DIR HIGH moves the joint in its + (right-hand rule) direction; -1 flips it."""
        self.a("CAL", "MSIGN", joint.upper(), int(sign))

    def cal_encoder_sign(self, joint: str, sign: int) -> None:
        """+1: the AS5600 count increases when the joint moves +; -1 flips it."""
        self.a("CAL", "ESIGN", joint.upper(), int(sign))

    def cal_servo(self, which: str, a: int, b: int) -> None:
        self.a("CAL", "SERVO", which.upper(), int(a), int(b))

    def cal_done(self) -> None:
        self.a("CAL", "DONE")

    def diag_on(self) -> None:
        self.a("DIAG", "ON")

    def diag_off(self) -> None:
        self.a("DIAG", "OFF")

    def diag_jog_raw(self, joint: str, steps: int, hz: float = 400) -> None:
        self.a("DIAG", "JOGRAW", joint.upper(), int(steps), float(hz))

    def diag_isr(self) -> Dict[str, str]:
        return self.a("DIAG", "ISR").kv()
