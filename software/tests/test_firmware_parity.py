"""The simulator and docs must offer the same commands as the real firmware."""
import re

from fmarm.sim import SimMega, BOX_FW, MEGA_FW


def test_mega_commands_match_sim(rel):
    src = (rel / "firmware/fm_mega/fm_mega.ino").read_text()
    fw = set(re.findall(r'strcmp\(cmd, "([A-Z]+)"\)', src))
    sim = {m[2:] for m in dir(SimMega) if m.startswith("c_")}
    assert fw == sim
    assert f'#define FW_VERSION "{MEGA_FW}"' in src


def test_box_commands_and_version(rel):
    src = (rel / "firmware/fm_box_bridge/fm_box_bridge.ino").read_text()
    fw = set(re.findall(r'strcmp\(cmd, "([A-Z]+)"\)', src))
    assert fw == {"PING", "STATUS", "POWER", "RESET"}
    assert f'#define FW_VERSION "{BOX_FW}"' in src


def test_protocol_doc_lists_every_command(rel):
    doc = rel / "docs/protocol.md"
    src = (rel / "firmware/fm_mega/fm_mega.ino").read_text()
    text = doc.read_text()
    for c in set(re.findall(r'strcmp\(cmd, "([A-Z]+)"\)', src)) | set(re.findall(r'strcmp\(a\[0\], "([A-Z]+)"\)', src)):
        assert re.search(r"[`,]" + c + r"\b", text), f"{c} missing from docs/protocol.md"


def test_mega_fault_bits_match(rel):
    src = (rel / "firmware/fm_mega/fm_mega.ino").read_text()
    from fmarm.arm import MEGA_FAULTS
    bits = {int(v, 16): k for k, v in re.findall(r"#define F_(\w+)\s+0x([0-9A-Fa-f]+)", src)}
    assert set(bits) == set(MEGA_FAULTS)
    for b, name in bits.items():
        assert MEGA_FAULTS[b].startswith(name), (name, MEGA_FAULTS[b])


def test_box_fault_bits_match(rel):
    src = (rel / "firmware/fm_box_bridge/fm_box_bridge.ino").read_text()
    from fmarm.arm import BOX_FAULTS
    bits = {int(v, 16): k for k, v in re.findall(r"#define BF_(\w+)\s+0x([0-9A-Fa-f]+)", src)}
    assert set(bits) == set(BOX_FAULTS)
