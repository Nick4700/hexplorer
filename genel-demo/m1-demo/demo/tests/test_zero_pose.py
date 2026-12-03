"""Tests of the M1 zero-pose sketch without hardware and without any other module.

1. the generated table is up to date and follows calibration.yaml (board, channel, pulse, ticks), all 18 servos;
2. the generator REFUSES a zero pose outside the joint limits or a pulse outside a servo's limits;
3. the real zero_pose.ino is compiled with -Werror and RUN on the PC against a fake Arduino core that logs every pin and
   I2C action: servos are off first, the 18 channels get the right pulses while OE is still high, then OE goes low;
   the commands release (o) and raw pulse (s) behave.

Run (from m1-demo/):  ./run_tests.sh
"""
import copy
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

M1 = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(M1 / "tools"))
import gen_zero_pose as gz  # noqa: E402

CAL = yaml.safe_load((M1 / "interfaces" / "calibration.yaml").read_text())
GEOM = yaml.safe_load((M1 / "geometry" / "geometry.yaml").read_text())
SERVOS = sorted(CAL["servos"], key=lambda s: s["index"])
OE_PIN = 27


def expected_ticks(s):
    us = CAL["center_us"] + s["direction"] * (0.0 + s["offset"]) * CAL["us_per_rad"]
    return int(round(us * 4096 / 20000.0))


# ------------------------------------------------------------------ 1: the table

def test_generated_table_is_up_to_date():
    r = subprocess.run([sys.executable, str(M1 / "tools" / "gen_zero_pose.py"), "--check"], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


def test_table_has_18_servos_in_calibration_order():
    text = (M1 / "demo" / "esp32" / "zero_pose" / "zero_pose_table.h").read_text()
    rows = [l for l in text.splitlines() if l.startswith("  {") and "//" in l]
    assert len(rows) == 18
    for row, s in zip(rows, SERVOS):
        fields = row.split("//")[0].strip().strip("{},").split(",")
        board, channel = int(fields[0]), int(fields[1])
        assert board == (0 if s["leg"].startswith("L") else 1) and channel == s["channel"]
        assert int(fields[3]) == expected_ticks(s)
        assert row.rstrip().endswith("%s %s" % (s["leg"], s["joint"]))


def test_placeholder_calibration_gives_1500_us_everywhere():
    if any(s["offset"] != 0 or s["direction"] != 1 for s in SERVOS):
        pytest.skip("calibration.yaml is no longer the placeholder")
    assert all(expected_ticks(s) == round(1500 * 4096 / 20000) for s in SERVOS)      # 307 ticks


def test_zero_pose_is_inside_every_limit_of_the_real_geometry():
    gz.check_zero_pose_is_allowed(GEOM)          # raises SystemExit if not


# ------------------------------------------------------------------ 2: the generator refuses unsafe input

def test_generator_refuses_zero_outside_a_joint_limit():
    bad = copy.deepcopy(GEOM)
    bad["joint_limits"]["femur"]["min"] = 0.1       # femur cannot reach 0 any more
    with pytest.raises(SystemExit, match="femur"):
        gz.check_zero_pose_is_allowed(bad)


def test_generator_refuses_zero_outside_the_coupled_table():
    bad = copy.deepcopy(GEOM)
    for r in bad["joint_limits"]["coupled_femur_tibia"]["table"]:
        if abs(r["q_femur"]) < 1e-9:
            r["q_tibia_max"] = -0.1
    with pytest.raises(SystemExit, match="coupled"):
        gz.check_zero_pose_is_allowed(bad)


def test_generator_refuses_an_offset_that_needs_a_pulse_outside_the_servo_limits(monkeypatch):
    bad = copy.deepcopy(CAL)
    bad["servos"][4]["offset"] = 2.0               # 1500 + 2.0 * 636.6 us = 2773 us > max_us 2500
    real_load = gz.load
    monkeypatch.setattr(gz, "load", lambda p: bad if str(p).endswith("calibration.yaml") else real_load(p))
    with pytest.raises(SystemExit, match="outside its limits"):
        gz.render()


# ------------------------------------------------------------------ 3: the real sketch, run against a fake Arduino core

@pytest.fixture(scope="session")
def harness(tmp_path_factory):
    exe = tmp_path_factory.mktemp("zp") / "host_harness"
    r = subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", str(M1 / "demo" / "tests" / "arduino_stubs"),
                        "-I", str(M1 / "demo" / "esp32" / "zero_pose"), str(M1 / "demo" / "tests" / "host_harness.cpp"),
                        "-o", str(exe)], capture_output=True, text=True)
    assert r.returncode == 0, "zero_pose.ino does not compile with -Werror:\n" + r.stderr
    return exe


def run_sketch(exe, *commands):
    r = subprocess.run([str(exe), *commands], capture_output=True, text=True, timeout=20)
    assert r.returncode == 0, r.stderr
    return r.stdout.splitlines()


def i2c(line):
    parts = line.split()
    return int(parts[1], 16), [int(b, 16) for b in parts[2:]]


def channel_writes(lines):
    """I2C writes of 5 bytes starting at a LEDn register (0x06 + 4*ch): (addr, channel, on, off)."""
    out = []
    for l in lines:
        if l.startswith("I2C"):
            addr, b = i2c(l)
            if len(b) == 5 and b[0] >= 0x06:
                out.append((addr, (b[0] - 0x06) // 4, b[1] | b[2] << 8, b[3] | b[4] << 8))
    return out


def test_setup_servos_off_first_then_18_pulses_then_outputs_on(harness):
    lines = run_sketch(harness)
    setup = lines[:lines.index("AFTER_SETUP")]
    oe = [(k, int(l.split()[2])) for k, l in enumerate(setup) if l.startswith("PIN %d " % OE_PIN)]
    assert oe[0][1] == 1, "the very first thing must be OE high (servos off)"
    assert oe[-1][1] == 0, "outputs must be enabled at the end of setup"
    first_servo_write = next(k for k, l in enumerate(setup) if l.startswith("I2C") and len(i2c(l)[1]) == 5)
    assert oe[0][0] < first_servo_write, "OE was not high before the first pulse was written"
    zero_writes = channel_writes(setup)
    last_oe_low = oe[-1][0]
    pulse_lines = [k for k, l in enumerate(setup) if l.startswith("I2C") and len(i2c(l)[1]) == 5]
    assert all(k < last_oe_low for k in pulse_lines), "a pulse was written after OE went low"
    assert len(zero_writes) == 18
    got = {(a, ch): off for a, ch, on, off in zero_writes}
    for s in SERVOS:
        addr = 0x40 if s["leg"].startswith("L") else 0x41
        assert got[(addr, s["channel"])] == expected_ticks(s), s
    assert all(on == 0 for _, _, on, _ in zero_writes)


def test_both_boards_are_set_to_50_hz(harness):
    setup = run_sketch(harness)
    prescale = [i2c(l) for l in setup if l.startswith("I2C") and i2c(l)[1][:1] == [0xFE]]
    assert sorted(a for a, _ in prescale) == [0x40, 0x41]
    assert all(b == [0xFE, 121] for _, b in prescale)


def test_release_command_turns_every_channel_off_and_oe_high(harness):
    lines = run_sketch(harness, "o")
    after = lines[lines.index("AFTER_SETUP"):]
    offs = [i2c(l) for l in after if l.startswith("I2C")]
    assert len(offs) == 18 and all(b[1:] == [0, 0, 0, 0x10] for _, b in offs)
    pins = [l for l in after if l.startswith("PIN %d " % OE_PIN)]
    assert pins[0] == "PIN %d 1" % OE_PIN


def test_raw_pulse_command_is_limited_and_reports_the_offset(harness):
    lines = run_sketch(harness, "s 3 1600", "s 3 99999", "s 40 1500")
    msgs = [l for l in lines if l.startswith("SERIAL # servo 3")]
    assert "offset_rad %.4f" % ((1600 - CAL["center_us"]) / (SERVOS[3]["direction"] * CAL["us_per_rad"])) in msgs[0]
    assert "at %.1f us" % SERVOS[3]["max_us"] in msgs[1]                       # limited to the servo's own maximum
    assert any("servo must be 0..17" in l for l in lines)
    clamped = channel_writes(lines[lines.index("AFTER_CMD 1"):lines.index("AFTER_CMD 2")])      # the 99999 us request
    assert clamped == [(0x41, SERVOS[3]["channel"], 0, round(SERVOS[3]["max_us"] * 4096 / 20000.0))]


def test_unknown_command_prints_help_and_changes_nothing(harness):
    lines = run_sketch(harness, "x")
    after = lines[lines.index("AFTER_SETUP"):]
    assert any("commands:" in l for l in after) and not any(l.startswith("I2C") for l in after)
