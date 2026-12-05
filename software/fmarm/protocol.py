"""Framing for the FM arm serial protocol (see release/docs/protocol.md).

Frame:  <start><addr>,<seq>,<field>[,<field>...]*<CRC>\\n
  start  '@' request (host -> device), '#' reply / event (device -> host)
  addr   'A' = arm Mega in the base, 'B' = control-box Nano
  seq    1..9999 chosen by the host, echoed in the reply; 0 = unsolicited (events, box->Mega ESTOP)
  CRC    CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over every byte after the start
         character up to (not including) '*', written as 4 upper-case hex digits.
"""
from dataclasses import dataclass, field
from typing import Dict, List


# firmware buffers: Mega rx 128 B, Mega tx 240 B, bridge USB rx 160 B, bridge link rx 250 B
MAX_REQUEST_BODY = 120     # bytes between '@' and '*'
MAX_REPLY_BODY = 230       # bytes between '#' and '*'


class ProtocolError(ValueError):
    """A line that is not a valid frame (bad shape or bad CRC)."""


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def _fmt(v) -> str:
    if isinstance(v, float):
        s = f"{v:.3f}".rstrip("0").rstrip(".")
        return s if s not in ("", "-0") else "0"
    return str(v)


def build_frame(start: str, addr: str, seq: int, *fields) -> bytes:
    if start not in "@#" or len(addr) != 1:
        raise ValueError("bad start/addr")
    body = ",".join([addr, str(seq)] + [_fmt(f) for f in fields])
    limit = MAX_REQUEST_BODY if start == "@" else MAX_REPLY_BODY
    if "*" in body or "\n" in body or len(body) > limit:
        raise ValueError("field contains '*' or newline, or frame too long")
    raw = body.encode("ascii")
    return start.encode() + raw + b"*" + f"{crc16(raw):04X}".encode() + b"\n"


@dataclass
class Frame:
    start: str
    addr: str
    seq: int
    fields: List[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return bool(self.fields) and self.fields[0] == "OK"

    @property
    def is_event(self) -> bool:
        return self.seq == 0 and bool(self.fields) and self.fields[0] == "EVT"

    def kv(self) -> Dict[str, str]:
        """key=value fields as a dict (other fields ignored)."""
        out = {}
        for f in self.fields:
            if "=" in f:
                k, v = f.split("=", 1)
                out[k] = v
        return out

    @property
    def error(self) -> str:
        return ",".join(self.fields[1:]) if self.fields and self.fields[0] == "ERR" else ""


def parse_frame(line) -> Frame:
    if isinstance(line, (bytes, bytearray)):
        try:
            line = line.decode("ascii")
        except UnicodeDecodeError as e:
            raise ProtocolError("non-ASCII bytes") from e
    line = line.strip("\r\n")
    if len(line) < 7 or line[0] not in "@#" or line[-5] != "*":
        raise ProtocolError(f"not a frame: {line!r}")
    body, crc_txt = line[1:-5], line[-4:]
    try:
        want = int(crc_txt, 16)
    except ValueError as e:
        raise ProtocolError("bad CRC digits") from e
    if crc16(body.encode("ascii")) != want:
        raise ProtocolError(f"CRC mismatch: {line!r}")
    parts = body.split(",")
    if len(parts) < 2 or len(parts[0]) != 1 or not parts[1].isdigit():
        raise ProtocolError(f"bad header: {line!r}")
    return Frame(line[0], parts[0], int(parts[1]), parts[2:])
