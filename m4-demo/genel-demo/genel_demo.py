"""Genel demo: M4 ve M5 demolari tek komutla.

    python genel_demo.py                    # uygulama penceresi: kinematik robot (M4 gait + C IK), test kamerasi
    python genel_demo.py --robot mujoco     # MuJoCo fizik robotu, ayni UDP protokolunun arkasinda
    python genel_demo.py --robot fake       # M4 kodu olmadan
    python genel_demo.py --auto             # cmd_auto uzerinde basit davranis programi
    python genel_demo.py --browser          # pencere yerine tarayici
    python genel_demo.py test               # M5 testleri (33)
    python genel_demo.py test-mujoco        # MuJoCo robotunun testleri (gercek zamanli, ~1 dk)
    python genel_demo.py --robot mujoco --m3   # + M3 algilama programi (perception konusu)
    python genel_demo.py test-m3            # M3 testleri (PR #2'nin 14 testi + m3-demo/tests)

Klasor duzeni:
    m4-demo/                  M4'un kodu (gait.py, hexlib.py, C kinematik kutuphanesi, MuJoCo)
    m4-demo/genel-demo/
        m5-demo/              Mehmet'in PR #1 kodu, DEGISTIRILMEDI (yalnizca requirements.txt'e numpy eklendi)
        geometry/ config/ interfaces/   main'den salt-okunur kopya (M1, M2, config). Hicbiri elle duzenlenmez.
        genel_demo.py         bu dosya: M4 klasorunu M5 koduna tanitir

M5 kodu, "repo kokunu" kendi klasorunun ustu sayar. Burada o kok genel-demo/. M4 klasoru ise bir ust klasordur,
bu yuzden HEX_M4_DIR burada ayarlanir.
"""
import os
import runpy
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
M4_DIR = HERE.parent
M5_DIR = HERE / "m5-demo"

os.environ.setdefault("HEX_M4_DIR", str(M4_DIR))


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "test-mujoco":
        sys.exit(subprocess.call([sys.executable, "-m", "pytest", "-s", "-p", "no:cacheprovider", "tests",
                                  *sys.argv[2:]], cwd=HERE))
    if len(sys.argv) > 1 and sys.argv[1] == "test":
        sys.exit(subprocess.call([sys.executable, "-m", "pytest", *sys.argv[2:]], cwd=M5_DIR))
    if len(sys.argv) > 1 and sys.argv[1] == "test-m3":
        # once M3'un kendi testleri (PR #2), sonra bu klasordeki M3 demo testleri
        rc = subprocess.call([sys.executable, "-W", "ignore", "-m", "unittest", "discover", "-s",
                              "laptop/tests/perception"], cwd=HERE)
        rc2 = subprocess.call([sys.executable, "-m", "pytest", "-s", "-p", "no:cacheprovider", "m3-demo/tests",
                               *sys.argv[2:]], cwd=HERE)
        sys.exit(rc or rc2)
    if "--m3" in sys.argv:
        # M3 algilama programi uygulamayla birlikte baslar: telemetriyi okur, `perception` konusunu yayinlar
        sys.argv.remove("--m3")
        sys.path.insert(0, str(HERE / "m3-demo"))
        import asyncio
        import threading
        import m3_bridge
        threading.Thread(target=lambda: asyncio.run(m3_bridge.run("ws://127.0.0.1:8765")), daemon=True).start()
    sys.path.insert(0, str(M5_DIR))
    sys.path.insert(0, str(M5_DIR / "sim"))
    if "--robot" in sys.argv and sys.argv[sys.argv.index("--robot") + 1:][:1] == ["mujoco"]:
        # M5'in uygulamasi 'mujoco' bilmez; fizik robotu kinematik robotun yerine takilir (m5-demo degismez)
        import mujoco_robot
        mujoco_robot.install()
        sys.argv[sys.argv.index("--robot") + 1] = "kinematic"
    sys.argv[0] = str(M5_DIR / "hexplorer_app.py")
    runpy.run_path(sys.argv[0], run_name="__main__")


if __name__ == "__main__":
    main()
