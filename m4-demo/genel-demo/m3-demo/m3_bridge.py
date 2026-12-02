"""M3 algilama programi, M5'in koprusune bagli: telemetriyi okur, `perception` konusunu yayinlar.

    python m3_bridge.py                          # ws://127.0.0.1:8765 (genel_demo.py ya da gercek koprü)
    python genel_demo.py --robot mujoco --m3     # uygulama ile birlikte baslat

PR #2'nin kendi kopru dongusu (laptop/perception/__main__.py bridge_loop) eski semayi bekler (tof_m, roll_rad,
bool bayrak); M5'in gercek telemetrisi tof_mm, roll, pitch ve 0/1 bayragi tasir, o dongu her paketi `unknown` yapar.
Burada ayni M3 kodu (PerceptionPipeline + adaptor) kullanilir, sema donusumu adaptorun isidir.

Duruş yuksekligi: M3'un sensor yukseklikleri geometry.yaml'daki nominal durusa gore hesaplanir (femur ekseni 45 mm).
M5'in varsayilan durusu sifir poz (53.8 mm); o durusta duz zemin "ucurum" gibi gorunur. Telemetrideki ayak
konumlarindan gercek govde yuksekligi okunur ve sensor yukseklikleri her pakette ona gore ayarlanir
(M3 README: "Degisen govde yuksekligiyle kestirim icin M1/M4'un anlik zemin referansi gerekir").
"""
import argparse
import asyncio
import json
import sys
import warnings
from pathlib import Path
from time import monotonic

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))

from laptop.perception.config import load_config  # noqa: E402
from laptop.perception.pipeline import PerceptionPipeline, unknown_packet  # noqa: E402

TELEMETRY_TIMEOUT_S = 1.0   # telemetri susarsa perception 'unknown' olur (M3 karari)


def make_pipeline(geometry=None, m3_config=None):
    geometry = geometry or ROOT / "geometry" / "geometry.yaml"
    m3_config = m3_config or ROOT / "config" / "perception.yaml"
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", UserWarning)   # M1 yaml sensorleri 'placeholder': M3 uyari verir
        cfg = load_config(geometry, m3_config)
    return PerceptionPipeline(cfg)


class StanceAdapter:
    """Telemetriden gercek govde yuksekligini okuyup M3'un sensor yuksekliklerini ona gore ayarlar."""

    def __init__(self, pipeline):
        self.pipe = pipeline
        terrain = pipeline.terrain
        cfg = pipeline.config
        self.origin_nominal = float(cfg["standing_origin_z_m"])
        self.sensor_dz = [s["z_floor_m"] - self.origin_nominal for s in terrain.sensors]   # govde orijinine gore
        self.top_dz = float(cfg["H_m"]) - self.origin_nominal
        self.origin = self.origin_nominal

    def body_height_from(self, data):
        """Govde orijininin zeminden yuksekligi = en alcak ayagin govde z'sinin eksisi (ayaklar yerde)."""
        feet = data.get("foot_pos")
        if not feet or len(feet) != 18:
            return None
        h = -min(feet[2::3])
        return h if 0.02 < h < 0.3 else None

    def process(self, packet):
        data = packet.get("data", packet)
        h = self.body_height_from(data)
        if h is not None:
            self.origin = h
            terrain = self.pipe.terrain
            for s, dz in zip(terrain.sensors, self.sensor_dz):
                s["z_floor_m"] = h + dz
            terrain.H = h + self.top_dz
        return self.pipe.process_packet(packet)


async def run(url="ws://127.0.0.1:8765", pipeline=None, stop=None, log=None):
    """Kopruye baglan, telemetri geldikce perception yayinla. Baglanti koparsa yeniden dener."""
    from websockets.asyncio.client import connect
    from websockets.exceptions import ConnectionClosed

    adapter = StanceAdapter(pipeline or make_pipeline())
    stop = stop or asyncio.Event()
    async for ws in connect(url):
        adapter.pipe.reset()
        deadline = monotonic() + TELEMETRY_TIMEOUT_S
        try:
            while not stop.is_set():
                try:
                    remaining = max(0.0, deadline - monotonic())
                    packet = json.loads(await asyncio.wait_for(ws.recv(), timeout=remaining))
                    if packet.get("topic") != "telemetry":
                        continue
                    out = adapter.process(packet)
                except TimeoutError:
                    adapter.pipe.reset()
                    out = unknown_packet()
                except (ValueError, TypeError, KeyError, AttributeError) as exc:
                    if log:
                        log(f"m3: telemetri islenemedi ({exc!r})")
                    adapter.pipe.reset()
                    out = unknown_packet()
                deadline = monotonic() + TELEMETRY_TIMEOUT_S
                if out is not None:
                    await ws.send(json.dumps(out, allow_nan=False))
            return
        except ConnectionClosed:
            continue


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bridge", default="ws://127.0.0.1:8765")
    ap.add_argument("--geometry", type=Path)
    ap.add_argument("--m3-config", type=Path)
    a = ap.parse_args()
    print(f"m3: perception, kopru {a.bridge}", file=sys.stderr)
    try:
        asyncio.run(run(a.bridge, make_pipeline(a.geometry, a.m3_config), log=lambda m: print(m, file=sys.stderr)))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
