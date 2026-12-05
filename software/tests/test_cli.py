from fmarm.cli import main


def test_joints(capsys):
    assert main(["joints"]) == 0
    out = capsys.readouterr().out
    assert "J5: axis (1, 0, 0), limits [-95, 70]" in out   # CP3 final limits (interference pose scan)


def test_current_reminder(capsys):
    assert main(["diag", "current"]) == 0
    out = capsys.readouterr().out
    assert "R100 (0.100 ohm) -> Vref = 0.96 V" in out and "0.85 A RMS" in out


def test_sim_demo(capsys):
    assert main(["--sim", "demo"]) == 0
    out = capsys.readouterr().out
    assert "arm state : ESTOP" in out and out.rstrip().count("arm state : ENABLED") >= 2


def test_sim_refusal_exit_code(capsys):
    assert main(["--sim", "enable"]) == 2       # no motor power yet
    assert "VMOT_LOW" in capsys.readouterr().err


def test_bad_limit(capsys):
    assert main(["--sim", "move", "J2", "150"]) == 4


def test_box_only_commands(capsys):
    assert main(["--sim", "box", "status"]) == 0
    assert "relay open" in capsys.readouterr().out
    assert main(["--sim", "box", "on"]) == 0
    assert "relay CLOSED" in capsys.readouterr().out



def test_cli_move_waits_and_keeps_link_alive(sim_arm, capsys):
    # A 20 s CLI move must not be cut short by the Mega's 2 s host timeout: _follow polls until arrival.
    from fmarm.cli import _follow
    arm, sim, t = sim_arm
    arm.power_on(); arm.enable()
    arm.move("J1", 120, speed=20)            # 20 % of 30 deg/s = 6 deg/s -> ~20 s
    _follow(arm, no_wait=False)
    st = arm.status()
    assert abs(st.pos[0] - 120) < 1e-6 and not (st.faults & 0x80)
    assert "arrived" in capsys.readouterr().out
