"""Build M4's C kinematics as a shared library, so the kinematic robot calls the real motion code.

    python setup_m4.py [path/to/m4-demo]

Works on macOS, Linux and Windows. No CMake or GoogleTest needed: M4's CMake wants GoogleTest for its tests; here
we only need the library. M4's hexlib.py loads build/libhexplorer_motion.so; macOS and Windows load a library under
that name too, so M4's code is untouched.

Compilers are tried in this order: $CC, cc, gcc, clang, then the zig C compiler if the pip package "ziglang" is
installed (install.py installs it when nothing else works). A compiler only counts if this Python can load the
library it built: an old 32-bit MinGW gcc on a 64-bit Python, or a clang without C headers, is skipped.
"""
import importlib.util
import os
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "laptop" / "common"))
sys.path.insert(0, str(HERE.parent / "sim"))


def compilers():
    """Candidate compiler commands, best first."""
    seen = set()
    for c in (os.environ.get("CC"), "cc", "gcc", "clang"):
        path = c and shutil.which(c)
        if path and path not in seen:
            seen.add(path)
            yield [path]
    if importlib.util.find_spec("ziglang") is not None:
        yield [sys.executable, "-m", "ziglang", "cc"]


def _loads(lib):
    """True if this Python can load the library (checked in a child process, so the file is not kept locked)."""
    r = subprocess.run([sys.executable, "-c", "import ctypes, sys; ctypes.CDLL(sys.argv[1])", str(lib)],
                       capture_output=True)
    return r.returncode == 0


def build(m4_dir=None, quiet=False):
    from virtual_robot import find_m4_dir
    m4 = Path(m4_dir) if m4_dir else find_m4_dir()
    if m4 is None or not (m4 / "src" / "kinematics.c").exists():
        raise SystemExit("setup_m4: M4 folder (m4-demo) not found; pass it as an argument or set HEX_M4_DIR")
    gen = m4 / "build" / "generated"
    gen.mkdir(parents=True, exist_ok=True)
    subprocess.run([sys.executable, str(m4 / "tools" / "gen_geometry.py"), str(m4 / "geometry.yaml"),
                    str(gen / "hx_geometry.h")], check=True)
    out = m4 / "build" / "libhexplorer_motion.so"
    tried = []
    for cc in compilers():
        cmd = cc + ["-std=c17", "-O2", "-shared", "-I", str(m4 / "include"), "-I", str(gen),
                    str(m4 / "src" / "kinematics.c"), "-o", str(out)]
        if os.name != "nt":
            cmd += ["-fPIC", "-lm"]
        r = subprocess.run(cmd, capture_output=True, text=True)
        name = "zig (pip package ziglang)" if len(cc) > 1 else cc[0]
        if r.returncode == 0 and _loads(out):
            if not quiet:
                print(f"setup_m4: built {out} with {name}")
            return out
        tried.append(name)
        out.unlink(missing_ok=True)
    raise SystemExit("setup_m4: no working C compiler (tried: %s). Run install.py, or pip install ziglang. "
                     "The app still runs with --robot fake." % (", ".join(tried) or "none found"))


if __name__ == "__main__":
    build(sys.argv[1] if len(sys.argv) > 1 else None)