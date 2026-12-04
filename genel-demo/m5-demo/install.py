"""One-step setup of the M5 demo on Windows, Linux and macOS. Needs only Python 3.11+.

    python install.py            # Windows
    python3 install.py           # Linux / macOS
    python install.py --test     # the same, then run the tests

What it does (each step is skipped when it is already done, so running it again is safe):
  1. creates the virtual environment .venv
  2. installs the Python packages from requirements.txt into it
  3. downloads the dashboard libraries (three.js, urdf-loader, uPlot) into dashboard/node_modules, exactly the
     versions in dashboard/package-lock.json, checked against their hashes. Node/npm is not needed.
  4. builds M4's C kinematics (demo/setup_m4.py) with the first C compiler that works. If there is none (Windows has no
     C compiler by default), it installs the zig C compiler from PyPI into .venv ("ziglang"): no admin rights, no
     system-wide install.
"""
import argparse
import base64
import hashlib
import io
import json
import os
import shutil
import subprocess
import sys
import tarfile
import urllib.request
import venv
from pathlib import Path

HERE = Path(__file__).resolve().parent
VENV = HERE / ".venv"
PY = VENV / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
DASH = HERE / "dashboard"


def step(n, msg):
    print(f"\n[{n}/4] {msg}", flush=True)


def run(cmd, **kw):
    sys.stdout.flush()
    return subprocess.run([str(c) for c in cmd], **kw)


def make_venv():
    step(1, "virtual environment (.venv)")
    if PY.exists():
        print("  already there")
    else:
        # Debian/Ubuntu ship Python without ensurepip (package python3-venv), so a venv cannot get pip the usual way.
        # Then the venv is made without pip and pip comes from PyPA's official get-pip.py: no sudo needed.
        has_ensurepip = run([sys.executable, "-c", "import ensurepip"], capture_output=True).returncode == 0
        venv.create(VENV, with_pip=has_ensurepip)
        print("  created")
    if run([PY, "-m", "pip", "--version"], capture_output=True).returncode == 0:
        return
    print("  this Python has no ensurepip; installing pip into .venv with get-pip.py")
    with urllib.request.urlopen("https://bootstrap.pypa.io/get-pip.py", timeout=120) as resp:
        (VENV / "get-pip.py").write_bytes(resp.read())
    if run([PY, VENV / "get-pip.py", "-q", "--disable-pip-version-check"]).returncode:
        v = f"{sys.version_info.major}.{sys.version_info.minor}"
        raise SystemExit(f"  could not install pip. On Debian/Ubuntu: sudo apt install python{v}-venv, "
                         "delete .venv and run this script again.")


def pip_install():
    step(2, "Python packages (requirements.txt)")
    r = run([PY, "-m", "pip", "install", "--disable-pip-version-check", "-q", "-r", HERE / "requirements.txt"])
    if r.returncode:
        raise SystemExit("  pip install failed (see above)")
    print("  done")


def dashboard_libs():
    step(3, "dashboard libraries (dashboard/node_modules)")
    lock = json.loads((DASH / "package-lock.json").read_text(encoding="utf-8"))
    pkgs = {k: v for k, v in lock["packages"].items() if k.startswith("node_modules/")}
    for key, meta in pkgs.items():
        dest = DASH / key
        pj = dest / "package.json"
        if pj.exists() and json.loads(pj.read_text(encoding="utf-8")).get("version") == meta["version"]:
            print(f"  {key[13:]} {meta['version']}: already there")
            continue
        with urllib.request.urlopen(meta["resolved"], timeout=120) as resp:
            data = resp.read()
        algo, digest = meta["integrity"].split("-", 1)
        if base64.b64encode(hashlib.new(algo, data).digest()).decode() != digest:
            raise SystemExit(f"  {meta['resolved']}: hash does not match package-lock.json, not installed")
        shutil.rmtree(dest, ignore_errors=True)
        dest.mkdir(parents=True)
        with tarfile.open(fileobj=io.BytesIO(data), mode="r:gz") as tf:
            members = []
            for m in tf.getmembers():
                parts = m.name.split("/", 1)  # npm tarballs keep everything under one top folder ("package/")
                if len(parts) == 2 and parts[1]:
                    m.name = parts[1]
                    members.append(m)
            kw = {"filter": "data"} if hasattr(tarfile, "data_filter") else {}
            tf.extractall(dest, members=members, **kw)
        print(f"  {key[13:]} {meta['version']}: downloaded")


def m4_library():
    step(4, "M4's C kinematics (demo/setup_m4.py)")
    if run([PY, HERE / "demo" / "setup_m4.py"]).returncode == 0:
        return True
    print("  -> no working C compiler here; installing the zig C compiler into .venv (pip package ziglang)")
    if run([PY, "-m", "pip", "install", "--disable-pip-version-check", "-q", "ziglang"]).returncode:
        print("  could not install ziglang", flush=True)
        return False
    return run([PY, HERE / "demo" / "setup_m4.py"]).returncode == 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--test", action="store_true", help="run the tests at the end")
    a = ap.parse_args()
    if sys.version_info < (3, 11):
        raise SystemExit(f"Python 3.11 or newer is needed (this is {sys.version.split()[0]})")
    os.chdir(HERE)
    make_venv()
    pip_install()
    dashboard_libs()
    m4_ok = m4_library()

    py = r".venv\Scripts\python" if os.name == "nt" else ".venv/bin/python"
    print("\nSetup finished." + ("" if m4_ok else
          "\nM4's kinematics could not be built: the app falls back to the fake robot, 6 tests fail."))
    print(f"Start the app:   {py} demo/hexplorer_app.py\nRun the tests:   {py} -m pytest")
    if a.test:
        sys.exit(run([PY, "-m", "pytest"]).returncode)


if __name__ == "__main__":
    main()
