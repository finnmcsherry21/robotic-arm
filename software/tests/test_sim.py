import pytest

from fmarm import DeviceError, LinkTimeout
from fmarm.arm import Arm
from fmarm.transport import SimTransport


def ready(arm, sim):
    arm.power_on()
    arm.enable()


def test_starts_off_and_latched(sim_arm):
    arm, sim, t = sim_arm
    b = arm.box_status()
    assert not b.relay and b.vmot == 0
    st = arm.status()
    assert st.state == "DISABLED"
    with pytest.raises(DeviceError, match="VMOT_LOW"):
        arm.enable()


def test_power_enable_move(sim_arm):
    arm, sim, t = sim_arm
    ready(arm, sim)
    arm.move("J2", 30, speed=100)
    t.sleep(1.0)
    st = arm.status()
    assert st.moving & 0b10 and 17 < st.pos[1] < 19          # 18 deg/s for J2
    t.sleep(2.0)
    st = arm.wait_idle()
    assert abs(st.pos[1] - 30) < 1e-6 and abs(st.enc[1] - 30) < 0.1


def test_estop_cuts_power_and_needs_software_reset(sim_arm):
    arm, sim, t = sim_arm
    ready(arm, sim)
    arm.move("J3", 100)
    t.sleep(0.5)
    sim.press_estop()
    t.sleep(0.1)
    st = arm.status()
    assert st.state == "ESTOP" and st.faults & 0x1 and st.vmot == 0
    assert not st.moving
    b = arm.box_status()
    assert not b.relay and b.estop_pressed and b.faults & 0x1
    # still pressed: power on refused
    with pytest.raises(DeviceError):
        arm.power_on()
    sim.release_estop()
    # released but nothing comes back by itself
    t.sleep(1.0)
    assert not arm.box_status().relay and arm.status().state == "ESTOP"
    arm.power_on()                    # the software reset
    assert arm.status().state == "DISABLED"
    arm.enable()
    assert arm.status().state == "ENABLED"


def test_estop_event_reaches_host(sim_arm):
    arm, sim, t = sim_arm
    ready(arm, sim)
    sim.press_estop()
    ev = t.poll_events()
    assert [e.fields for e in ev] == [["EVT", "ESTOP"]]


def test_software_estop(sim_arm):
    arm, sim, t = sim_arm
    ready(arm, sim)
    arm.estop()
    assert not arm.box_status().relay
    assert arm.status().state == "ESTOP"


def test_host_side_limits(sim_arm):
    arm, sim, t = sim_arm
    ready(arm, sim)
    with pytest.raises(ValueError):
        arm.move("J2", 111)                   # CP3 final limit +110
    with pytest.raises(ValueError):
        arm.move_joints([0, 0, 0, 0, 71])     # CP3 final J5 limit +70
    with pytest.raises(ValueError):
        arm.grip(5)
    with pytest.raises(ValueError):
        arm.servo(61)


def test_firmware_side_limits(sim_arm):
    arm, sim, t = sim_arm
    ready(arm, sim)
    with pytest.raises(DeviceError, match="LIMIT"):
        arm.a("MOVE", "J1", 151)
    with pytest.raises(DeviceError, match="LIMIT"):
        arm.jog("J4", 200)


def test_limit_switch_fault_and_recovery(sim_arm):
    arm, sim, t = sim_arm
    ready(arm, sim)
    arm.move("J2", 50)
    t.sleep(1.0)
    sim.open_limit("J2")                     # over-travel switch trips
    t.sleep(0.01)
    st = arm.status()
    assert st.state == "FAULT" and st.faults & 0x40 and st.limit_joints == ["J2"]
    arm.a("RESET")
    rec = arm.enable()
    assert rec == ["J2"]
    p = arm.status().pos[1]
    with pytest.raises(DeviceError, match="LIMIT"):
        arm.move("J2", p + 1)                # further into the switch: refused
    arm.move("J2", 0)                        # back toward zero: allowed
    t.sleep(0.2)
    sim.open_limit("J2", False)              # switch closes as it backs off
    t.sleep(5)
    assert arm.wait_idle().state == "ENABLED"


def test_encoder_loss_faults(sim_arm):
    arm, sim, t = sim_arm
    ready(arm, sim)
    sim.unplug_encoder("J4")
    t.sleep(0.01)
    st = arm.status()
    assert st.state == "FAULT" and st.faults & 0x4 and st.fault_joints == 0b1000
    arm.a("RESET")
    with pytest.raises(DeviceError, match="ENCODER"):
        arm.enable()


def test_enable_syncs_from_absolute_encoders(sim_arm):
    arm, sim, t = sim_arm
    sim.set_joint_angle("J3", 12.5)           # moved by hand while off
    ready(arm, sim)
    assert abs(arm.status().pos[2] - 12.5) < 0.1


def test_movej_coordinated(sim_arm):
    arm, sim, t = sim_arm
    ready(arm, sim)
    T = arm.move_joints([30, None, -20, 10, 5])
    assert T > 0
    st = arm.wait_idle()          # polls the arm (keeps the 2 s host watchdog fed)
    assert [round(x, 3) for x in st.pos] == [30, 0, -20, 10, 5]


def test_servos(sim_arm):
    arm, sim, t = sim_arm
    ready(arm, sim)
    arm.servo(-30); arm.grip(55)
    st = arm.status()
    assert st.j6 == -30 and st.grip == 55
    sim.press_estop()
    st = arm.status()
    assert st.j6 is None and st.grip is None


def test_relay_weld_detected(sim_arm):
    arm, sim, t = sim_arm
    arm.power_on()
    sim.weld_relay()
    arm.power_off()
    t.sleep(0.1)
    b = arm.box_status()
    assert b.faults & 0x08
    with pytest.raises(DeviceError, match="RELAY_WELDED|faults still present"):
        arm.power_on()


def test_lost_reply_is_retried(sim_arm):
    arm, sim, t = sim_arm
    t.drop_next = 1
    assert arm.ping()["arm"].startswith("fm-mega")
    assert t.stats["retries"] == 1


def test_jog_is_not_retried(sim_arm):
    arm, sim, t = sim_arm
    ready(arm, sim)
    arm.keepout = False        # the keep-out guard asks STATUS first (retried); this test drops the JOG frame itself
    t.drop_next = 1
    with pytest.raises(LinkTimeout):
        arm.jog("J1", 5)
    assert t.stats["retries"] == 0


def test_link_down():
    t = SimTransport(realtime=False)
    t.sim.link_up = False
    arm = Arm(t)
    with pytest.raises(LinkTimeout):
        arm.status()
    assert arm.box_status().relay is False      # box still answers


def test_diag_raw_jog_and_calibration(sim_arm):
    arm, sim, t = sim_arm
    arm.power_on()
    arm.diag_on()
    arm.diag_jog_raw("J3", 400, 400)
    t.sleep(2)
    st = arm.status()
    assert abs(st.pos[2] - 400 / 333.333333) < 1e-3
    arm.diag_off()
    arm.cal_motor_sign("J3", -1)
    arm.cal_encoder_sign("J3", -1)
    z = arm.cal_zero("J3")
    arm.cal_done()
    kv = arm.cal_get()
    assert kv["msign"].split(";")[2] == "-1" and kv["zero"].split(";")[2] == str(z)


def test_direct_mode_has_no_box():
    t = SimTransport(realtime=False, direct=True)
    arm = Arm(t)
    with pytest.raises(DeviceError, match="NO_BOX"):
        arm.box_status()
    arm.power_on()           # bench supply: only resets arm faults
    arm.enable()
    assert arm.status().state == "ENABLED"


def test_uncalibrated_refuses_enable():
    t = SimTransport(realtime=False, calibrated=False)
    arm = Arm(t)
    arm.power_on()
    with pytest.raises(DeviceError, match="NOT_CALIBRATED"):
        arm.enable()


def test_host_watchdog_stops_motion(sim_arm):
    arm, sim, t = sim_arm
    ready(arm, sim)
    arm.move("J1", 120)               # 4 s move at 30 deg/s
    t.sleep(2.5)                      # laptop goes quiet for > 2 s
    st = arm.status()
    assert not st.moving and st.faults & 0x80 and 55 < st.pos[0] < 80
    assert st.state == "ENABLED"      # warning only: still holding position
