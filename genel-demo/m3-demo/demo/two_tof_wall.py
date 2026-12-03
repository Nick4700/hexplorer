"""M3 demo 3: iki ToF sensoru ile duvar mesafesi ve acisi, canli.

    python two_tof_wall.py --port /dev/ttyUSB0 --baseline 0.10      # ESP32'den (two_tof_wall.ino)
    python two_tof_wall.py --source stdin --baseline 0.10           # satirlari baska yerden ver
    python two_tof_wall.py --source sim                              # donanimsiz: salinan sahte duvar

Hesap M3'un kendi kodudur (laptop/perception: Terrain.wall, PerceptionPipeline), burada yeniden yazilmadi.
Iki sensor, sol yan sensor cifti (slot 3 = on, slot 4 = arka) yerine konur: x = +-baseline/2, y = 0,
yani koordinat merkezi iki sensorun ORTASIDIR.

Cikti:
  dist  = ortadan duvara DIK uzaklik (m). Duvar egikse, isin boyunca okunan degerden kucuktur: D * cos(aci).
  angle = duvarin sensor eksenine (+x, on-arka dogrusu) gore acisi. 0 = duvar sensor sirasina paralel,
          + = on sensor duvardan daha UZAK (duvar on tarafta uzaklasiyor).
Gonyeyle karsilastir: duvari sensor dogrusuna paralelken 0 say, sonra egimi olc.
Dogruluk: aci hatasi ~ atan(okuma hatasi / baseline). VL53L0X ~ +-3 mm: 10 cm aralikta ~ +-1.7 derece.
"""
import argparse
import copy
import math
import sys
import time
import warnings
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))

from laptop.perception.config import load_config  # noqa: E402
from laptop.perception.pipeline import PerceptionPipeline  # noqa: E402

LEVEL = {"roll_rad": 0.0, "pitch_rad": 0.0, "upside_down": False}
MAX_RANGE_MM = 1200        # VL53L0X varsayilan mod menzili (geometry.yaml: range_m)
FRONT_SLOT, REAR_SLOT = 3, 4


def bench_config(baseline_m):
    """M3'un ornek geometrisi, sol cift iki sensore ayarli: x = +-baseline/2, y = 0."""
    cfg = copy.deepcopy(load_config(ROOT / "laptop" / "tests" / "perception" / "geometry.example.yaml"))
    cfg["tof"][FRONT_SLOT].update(x_m=baseline_m / 2, y_m=0.0)
    cfg["tof"][REAR_SLOT].update(x_m=-baseline_m / 2, y_m=0.0)
    return cfg


def to_m(mm):
    """ESP32 satirindaki mm degerini M3'un bekledigi degere cevir: gecerliyse metre, degilse 'out_of_range'/None."""
    if mm is None or mm <= 0:
        return None                      # okuma yok / zaman asimi
    if mm >= MAX_RANGE_MM:
        return "out_of_range"            # sensor duvari goremedi
    return mm / 1000.0


class WallMeter:
    def __init__(self, baseline_m):
        if not 0.01 <= baseline_m <= 1.0:
            raise ValueError("baseline metre cinsinden olmali (ornek 0.10)")
        self.baseline = baseline_m
        self.pipe = PerceptionPipeline(bench_config(baseline_m))

    def update(self, front_mm, rear_mm):
        """-> {'distance_m', 'angle_deg'} ya da None (iki sensorden biri gecersiz)."""
        tof = [None, None, None, None, None, None, None]
        tof[FRONT_SLOT], tof[REAR_SLOT] = to_m(front_mm), to_m(rear_mm)
        wall = self.pipe.step(tof, attitude=LEVEL)["data"]["walls"]["left"]
        if wall is None:
            return None
        return {"distance_m": wall["distance_m"], "angle_deg": math.degrees(wall["angle_rad"])}


def parse_line(line):
    """'front_mm:304,rear_mm:296' -> (304, 296). '#...' ve bozuk satirlar -> None."""
    line = line.strip()
    if not line or line.startswith("#"):
        return None
    try:
        fields = dict(part.split(":") for part in line.split(","))
        return int(fields["front_mm"]), int(fields["rear_mm"])
    except (ValueError, KeyError):
        return None


def sim_lines(baseline_m, seconds=None):
    """Donanimsiz deneme: duvar 0.30 m'de, aci -20..+20 derece salinir; 3 mm gurultu."""
    import random
    rng = random.Random(1)
    t0 = time.monotonic()
    while seconds is None or time.monotonic() - t0 < seconds:
        t = time.monotonic() - t0
        ang, dist = math.radians(20 * math.sin(t * 0.8)), 0.30
        f = (dist + baseline_m / 2 * math.tan(ang)) * 1000 + rng.gauss(0, 3)
        r = (dist - baseline_m / 2 * math.tan(ang)) * 1000 + rng.gauss(0, 3)
        yield "front_mm:%d,rear_mm:%d" % (round(f), round(r))
        time.sleep(0.05)


def serial_lines(port, baud):
    import serial   # pyserial
    with serial.Serial(port, baud, timeout=1) as ser:
        while True:
            raw = ser.readline()
            if raw:
                yield raw.decode("utf-8", "replace")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--baseline", type=float, default=0.10, help="iki sensor arasi mesafe, metre (CETVELLE OLC)")
    ap.add_argument("--source", choices=["serial", "stdin", "sim"], default=None)
    ap.add_argument("--port", help="seri port, orn. /dev/ttyUSB0 ya da COM5 (verilirse --source serial)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--rate", type=float, default=5.0, help="ekrana saniyede en cok kac satir (0 = sinirsiz)")
    a = ap.parse_args()
    source = a.source or ("serial" if a.port else "sim")
    if source == "serial" and not a.port:
        ap.error("--source serial icin --port gerekli")
    warnings.simplefilter("ignore", UserWarning)
    meter = WallMeter(a.baseline)
    lines = (serial_lines(a.port, a.baud) if source == "serial" else
             sim_lines(a.baseline) if source == "sim" else sys.stdin)
    print(f"# baseline {a.baseline * 1000:.0f} mm, kaynak: {source}. Cikmak icin Ctrl+C", file=sys.stderr)
    last = 0.0
    try:
        for line in lines:
            pair = parse_line(line)
            if pair is None:
                continue
            res = meter.update(*pair)
            now = time.monotonic()
            if a.rate > 0 and now - last < 1.0 / a.rate:
                continue
            last = now
            if res is None:
                print("dist  ---     angle  ---      (on %4d mm, arka %4d mm: gecersiz okuma)" % pair, flush=True)
            else:
                print("dist %6.3f m  angle %+6.1f deg   (on %4d mm, arka %4d mm)" %
                      (res["distance_m"], res["angle_deg"], *pair), flush=True)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
