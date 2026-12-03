"""Protocol rule 9: the C (protocol.h) and Python (hexproto.py) definitions are checked against each other.

A small C++ program is generated from the Python field list. It includes the real interfaces/protocol.h and prints
sizeof() and offsetof() for every field. A renamed, removed or reordered field fails to compile or gives another
offset, so this test fails as soon as the two sides drift.
"""
import importlib.util
import math
import os
import re
import shutil
import subprocess
import sys

import pytest

import hexproto as hp

_cxx = shutil.which("c++") or shutil.which("clang++") or shutil.which("g++")
# no system C++ compiler (Windows by default, minimal Linux): use zig's, if install.py installed it
CXX = [_cxx] if _cxx else [sys.executable, "-m", "ziglang", "c++"] if importlib.util.find_spec("ziglang") else None
PROTOCOL_H = hp.REPO / "interfaces" / "protocol.h"


@pytest.fixture(scope="module")
def c_layout(tmp_path_factory):
    if not CXX:
        pytest.skip("no C++ compiler")
    d = tmp_path_factory.mktemp("probe")
    lines = ['#include <cstddef>', '#include <cstdio>', f'#include "{PROTOCOL_H}"', "int main() {"]
    for sname, layout in hp.LAYOUTS.items():
        lines.append(f'  printf("{sname} size %zu\\n", sizeof({sname}));')
        for field, _, _ in layout:
            if sname != "HexHeader" and field in dict((f, 0) for f, _, _ in hp.HEADER):
                lines.append(f'  printf("{sname} {field} %zu\\n", offsetof({sname}, hdr) + offsetof(HexHeader, {field}));')
            else:
                lines.append(f'  printf("{sname} {field} %zu\\n", offsetof({sname}, {field}));')
    lines += ["  return 0;", "}"]
    src = d / "probe.cpp"
    src.write_text("\n".join(lines))
    exe = d / ("probe.exe" if os.name == "nt" else "probe")
    r = subprocess.run(CXX + ["-std=c++17", "-Wno-invalid-offsetof", str(src), "-o", str(exe)],
                       capture_output=True, text=True)
    assert r.returncode == 0, "probe did not compile, protocol.h and hexproto.py differ:\n" + r.stderr
    out = subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout
    res = {}
    for line in out.splitlines():
        s, f, v = line.split()
        res[(s, f)] = int(v)
    return res


@pytest.mark.parametrize("sname", list(hp.LAYOUTS))
def test_sizes_match_c(c_layout, sname):
    assert hp.size(hp.LAYOUTS[sname]) == c_layout[(sname, "size")]


@pytest.mark.parametrize("sname", list(hp.LAYOUTS))
def test_offsets_match_c(c_layout, sname):
    for field, off in hp.offsets(hp.LAYOUTS[sname]).items():
        assert off == c_layout[(sname, field)], f"{sname}.{field}"


def test_constants_match_c():
    text = PROTOCOL_H.read_text(encoding="utf-8")
    def define(name):
        return int(re.search(rf"#define\s+{name}\s+(0x[0-9a-fA-F]+|\d+)", text).group(1), 0)
    assert define("HEX_PROTOCOL_VERSION") == hp.VERSION
    assert define("HEX_MAGIC") == hp.MAGIC
    assert define("HEX_PORT_COMMAND") == hp.PORT_COMMAND
    assert define("HEX_PORT_TELEMETRY") == hp.PORT_TELEMETRY
    assert define("HEX_NUM_JOINTS") == hp.NUM_JOINTS and define("HEX_NUM_TOF") == hp.NUM_TOF
    actions = re.search(r"enum HexAction[^{]*\{([^}]*)\}", text).group(1)
    names = [m.lower() for m in re.findall(r"HEX_ACTION_(\w+)", actions)]
    assert names == hp.ACTIONS
    states = re.search(r"enum HexRobotState[^{]*\{([^}]*)\}", text).group(1)
    assert [m.lower() for m in re.findall(r"HEX_STATE_(\w+)", states)] == hp.STATES


def test_round_trip_command():
    c = hp.default_command(seq=7)
    c.update(v_forward=0.03, yaw_rate=-0.2, action=hp.ACTIONS.index("stop"), action_counter=3)
    back = hp.decode(hp.pack(hp.COMMAND, c))
    assert back[0] == hp.MSG_COMMAND
    for k, v in c.items():
        assert math.isclose(back[1][k], v, rel_tol=1e-6, abs_tol=1e-7), k


def test_round_trip_telemetry():
    t = hp.header(hp.MSG_TELEMETRY, 5)
    t.update(t_ms=1, state=2, faults=3, last_cmd_seq=4, q_cmd=[0.1 * i for i in range(18)],
             foot_pos=[0.01 * i for i in range(18)], roll=0.1, pitch=-0.1, yaw=1.0, upside_down=0,
             tof_mm=[100, 200, 300, 400, 500, 600, hp.TOF_INVALID], bus_voltage=7.4, current=1.5, power=11.1,
             energy=0.5, battery_state=0, gait_phase=0.25, swing_mask=0b101010, loop_time_us=900)
    kind, back = hp.decode(hp.pack(hp.TELEMETRY, t))
    assert kind == hp.MSG_TELEMETRY
    assert back["tof_mm"] == t["tof_mm"] and back["swing_mask"] == 0b101010
    assert all(math.isclose(a, b, abs_tol=1e-6) for a, b in zip(back["q_cmd"], t["q_cmd"]))


def test_bad_packets_are_dropped():
    good = hp.pack(hp.COMMAND, hp.default_command())
    assert hp.decode(good)[0] == hp.MSG_COMMAND
    assert hp.decode(good[:-1]) == (None, "length")
    assert hp.decode(b"\x00\x00" + good[2:]) == (None, "magic")
    wrong_version = bytearray(good); wrong_version[2] = hp.VERSION + 1
    assert hp.decode(bytes(wrong_version)) == (None, "version")
    assert hp.decode(b"HX") == (None, "short")