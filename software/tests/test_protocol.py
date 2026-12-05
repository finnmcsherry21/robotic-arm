import shutil
import subprocess

import pytest

from fmarm.protocol import ProtocolError, build_frame, crc16, parse_frame


def test_crc_check_value():
    # CRC-16/CCITT-FALSE standard check value
    assert crc16(b"123456789") == 0x29B1


def test_round_trip():
    f = build_frame("@", "A", 12, "MOVE", "J2", 30.5, 50.0)
    assert f.startswith(b"@A,12,MOVE,J2,30.5,50*") and f.endswith(b"\n")
    fr = parse_frame(f)
    assert (fr.start, fr.addr, fr.seq, fr.fields) == ("@", "A", 12, ["MOVE", "J2", "30.5", "50"])


def test_known_frame():
    # computed by hand-independent tool: body "A,1,PING"
    body = b"A,1,PING"
    assert build_frame("@", "A", 1, "PING") == b"@" + body + b"*" + f"{crc16(body):04X}".encode() + b"\n"


@pytest.mark.parametrize("bad", [b"", b"@A,1,PING", b"@A,1,PING*0000", b"#A,x,OK*1234", b"@A,1,PING*ZZZZ"])
def test_rejects(bad):
    with pytest.raises(ProtocolError):
        parse_frame(bad)


def test_single_bit_flip_detected():
    f = bytearray(build_frame("#", "A", 7, "OK", "st=ENABLED"))
    for i in range(1, len(f) - 6):
        g = bytearray(f)
        g[i] ^= 0x04
        with pytest.raises(ProtocolError):
            parse_frame(bytes(g))


def test_kv_and_error():
    fr = parse_frame(build_frame("#", "A", 3, "ERR", "LIMIT", "J2"))
    assert not fr.ok and fr.error == "LIMIT,J2"
    fr = parse_frame(build_frame("#", "B", 4, "OK", "relay=1", "vm=24.0"))
    assert fr.ok and fr.kv() == {"relay": "1", "vm": "24.0"}


def test_firmware_crc_matches_python(tmp_path, rel):
    """Compile the firmware's FmProto.h with the host C compiler and compare CRCs/frames with Python."""
    cc = shutil.which("cc") or shutil.which("gcc")
    if not cc:
        pytest.skip("no C compiler")
    src = tmp_path / "t.c"
    src.write_text(r'''
#include <stdio.h>
#include "FmProto.h"
int main(void){
  const char *s[] = {"123456789", "A,1,PING", "A,42,MOVEJ,10,-20.5,-,3,0,80", "B,0,EVT,ESTOP"};
  for (int i = 0; i < 4; i++) printf("%04X\n", fm_crc16(s[i], (uint16_t)strlen(s[i])));
  char b[64] = "#A,9,OK,t=1.25"; uint16_t n = fm_finish_frame(b, (uint16_t)strlen(b), sizeof b);
  printf("%s", b);
  char line[64]; strcpy(line, "@A,1,PING"); n = (uint16_t)strlen(line);
  n = fm_finish_frame(line, n, sizeof line); line[n-1] = 0;   /* strip \n */
  char *p; uint16_t pl; printf("%d\n", fm_check_frame(line, n-1, '@', &p, &pl));
  line[3] = '2'; printf("%d\n", fm_check_frame(line, n-1, '@', &p, &pl));
  return 0;}
''')
    exe = tmp_path / "t"
    subprocess.check_call([cc, "-std=c99", "-I", str(rel / "firmware/libraries/FmProto/src"), str(src), "-o", str(exe)])
    out = subprocess.check_output([str(exe)]).decode().splitlines()
    for txt, c in zip(["123456789", "A,1,PING", "A,42,MOVEJ,10,-20.5,-,3,0,80", "B,0,EVT,ESTOP"], out[:4]):
        assert int(c, 16) == crc16(txt.encode())
    assert out[4] + "\n" == build_frame("#", "A", 9, "OK", "t=1.25").decode()
    assert out[5] == "1" and out[6] == "0"
