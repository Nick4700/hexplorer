"""Build M4's C kinematics as a shared library, so the kinematic robot calls the real motion code.

    python setup_m4.py [path/to/m4-demo]

Works on macOS, Linux and Windows (with gcc/clang, e.g. MinGW-w64 or LLVM). No CMake or GoogleTest needed:
M4's CMake wants GoogleTest for its tests; here we only need the library. M4's hexlib.py loads
build/libhexplorer_motion.so; macOS and Windows load a library under that name too, so M4's code is untouched.
"""
import os
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "laptop" / "common"))
sys.path.insert(0, str(HERE.parent / "sim"))


def find_compiler():
    for c in (os.environ.get("CC"), "cc", "gcc", "clang"):
        if c and shutil.which(c):
            return shutil.which(c)
    return None


def build(m4_dir=None, quiet=False):
    from virtual_robot import find_m4_dir
    m4 = Path(m4_dir) if m4_dir else find_m4_dir()
    if m4 is None or not (m4 / "src" / "kinematics.c").exists():
        raise SystemExit("setup_m4: M4 folder (m4-demo) not found; pass it as an argument or set HEX_M4_DIR")
    cc = find_compiler()
    if cc is None:
        raise SystemExit("setup_m4: no C compiler (cc / gcc / clang). The app still runs with --robot fake.")
    gen = m4 / "build" / "generated"
    gen.mkdir(parents=True, exist_ok=True)
    subprocess.run([sys.executable, str(m4 / "tools" / "gen_geometry.py"), str(m4 / "geometry.yaml"),
                    str(gen / "hx_geometry.h")], check=True)
    out = m4 / "build" / "libhexplorer_motion.so"
    cmd = [cc, "-std=c17", "-O2", "-shared", "-I", str(m4 / "include"), "-I", str(gen),
           str(m4 / "src" / "kinematics.c"), "-o", str(out)]
    if os.name != "nt":
        cmd.insert(3, "-fPIC")
        cmd.append("-lm")
    subprocess.run(cmd, check=True)
    if not quiet:
        print(f"setup_m4: built {out}")
    return out


if __name__ == "__main__":
    build(sys.argv[1] if len(sys.argv) > 1 else None)