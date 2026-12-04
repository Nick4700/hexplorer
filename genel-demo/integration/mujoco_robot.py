"""Ucuncu sanal robot: MuJoCo fizigi, gercek UDP protokolunun arkasinda (manual 12.3 adim 3, M5 P6).

    python mujoco_robot.py                 # UDP 4210'dan komut alir, 4211'e telemetri yollar (bridge'e)
    python genel_demo.py --robot mujoco    # uygulama + bridge + bu robot, tek komut

Nasil calisir
- Komutlari kabul eden, dogrulayan, durum makinesini ve watchdog'u calistiran kisim M5'in VirtualRobot sinifidir
  (m5-demo/sim/virtual_robot.py, degistirilmedi). Bu dosya yalnizca hareketi degistirir:
- Eklem hedefleri, kinematik robotla AYNI: M4'un gait.py'si + C IK + limit korumasi (KinematicMotion).
- Bu hedefler MuJoCo servolarina gider (M4'un modeli: tools/gen_mujoco.py, geometry.yaml'dan uretilir,
  18 servo, 0.216 N*m sinir). Fizik 500 Hz, kontrol 50 Hz.
- Telemetrideki roll, pitch, yaw, konum ve ters-donme bayragi fizikten gelir (kinematik robotta bunlar tahmindi).
- ToF isinlari ayni arenada atilir. Arena duvarlari fizik modelinde de VARDIR: robot duvardan gecemez.
"""
import argparse
import asyncio
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
GENEL = HERE.parent
M4_DIR = GENEL / "m4-demo" / "gait"      # the gait folder: python/, tools/, build/, geometry.yaml
M5_DIR = GENEL / "m5-demo"
for p in (M5_DIR / "laptop" / "bridge", M5_DIR / "laptop" / "common", M5_DIR / "sim"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import hexproto as hp  # noqa: E402
import virtual_robot as vr  # noqa: E402

PARTS = ("coxa", "femur", "tibia")
START_XY = (-0.4, -0.3)    # VirtualRobot'un arenadaki baslangic konumu (self.x, self.y)
WALL_HALF_THICK = 0.005
WALL_HALF_HEIGHT = 0.05


def arena_xml(arena, offset):
    """Arena duvarlari (2D dogru parcalari) MuJoCo kutulari olarak. offset: arena koordinatindan fizik dunyasina."""
    out = []
    for k, ((x1, y1), (x2, y2)) in enumerate(arena.segs):
        cx, cy = (x1 + x2) / 2 + offset[0], (y1 + y2) / 2 + offset[1]
        half = math.hypot(x2 - x1, y2 - y1) / 2
        ang = math.atan2(y2 - y1, x2 - x1)
        out.append('<geom name="arena_wall_%d" type="box" pos="%.5f %.5f %.5f" size="%.5f %.5f %.5f" '
                   'euler="0 0 %.6f" rgba="0.55 0.55 0.7 1" contype="1" conaffinity="1" '
                   'friction="0.8 0.02 0.001"/>' % (k, cx, cy, WALL_HALF_HEIGHT, half, WALL_HALF_THICK,
                                                   WALL_HALF_HEIGHT, ang))
    return "\n".join(out)


class MujocoMotion(vr.KinematicMotion):
    """Hedef acilar KinematicMotion'dan; bu sinif onlari fizik servolarina verir ve gercek durusu okur."""

    name = "mujoco"

    def __init__(self, geom, m4_dir=M4_DIR, with_arena=True):
        super().__init__(geom, m4_dir)
        sys.path.insert(0, str(Path(m4_dir) / "tools"))
        sys.path.insert(0, str(Path(m4_dir) / "python"))
        import mujoco  # noqa: E402
        import gen_mujoco  # noqa: E402
        self.mj = mujoco
        xml = gen_mujoco.build_xml(self.hexlib.GEOMETRY)
        if with_arena:
            walls = arena_xml(vr.Arena(), (-START_XY[0], -START_XY[1]))
            xml = xml.replace("</worldbody>", walls + "</worldbody>", 1)
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        self.act = {}
        for leg in hp.LEG_ORDER:
            for p in PARTS:
                self.act[(leg, p)] = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{leg}_{p}")
        self.jnt = {}
        for leg in hp.LEG_ORDER:
            for p in PARTS:
                j = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"{leg}_{p}")
                self.jnt[(leg, p)] = self.model.jnt_qposadr[j]
        self.torso = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "torso")
        self.femur_axis_dz = self.hexlib.GEOMETRY["leg_chain"]["femur_axis_offset_z"]["value"]
        self.dt_phys = float(self.model.opt.timestep)
        self.acc = 0.0
        self.placed = False
        self.torque_frac = 0.0     # en yuklu servonun tork orani (stall torkuna gore), son kontrol adimi
        self.stall = geom["servo"]["stall_torque"]["value"]

    def place(self, q, femur_height):
        """Ilk adim: govdeyi, hedef durus aciyla zemine yerlestir (M4'un mujoco_stand.place'i gibi)."""
        m, d = self.model, self.data
        self.mj.mj_resetData(m, d)
        d.qpos[0:3] = [0.0, 0.0, femur_height - self.femur_axis_dz]
        d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        for i, leg in enumerate(hp.LEG_ORDER):
            for j, p in enumerate(PARTS):
                d.qpos[self.jnt[(leg, p)]] = q[3 * i + j]
                d.ctrl[self.act[(leg, p)]] = q[3 * i + j]
        self.mj.mj_forward(m, d)
        self.placed = True

    def step(self, dt, cmd, walking, femur_height):
        q = super().step(dt, cmd, walking, femur_height)
        if not self.placed:
            self.place(q, femur_height)
        for i, leg in enumerate(hp.LEG_ORDER):
            for j, p in enumerate(PARTS):
                self.data.ctrl[self.act[(leg, p)]] = q[3 * i + j]
        self.acc += dt
        n = int(self.acc / self.dt_phys)
        self.acc -= n * self.dt_phys
        peak = 0.0
        for _ in range(n):
            self.mj.mj_step(self.model, self.data)
            peak = max(peak, float(abs(self.data.actuator_force).max()))
        if n:
            self.torque_frac = peak / self.stall
        return q

    def pose(self):
        """(x, y, z, yaw, pitch, roll, ters_mi) fizikten. Euler ZYX; pitch + = ileri eksen asagi (M3/M5 sozlesmesi)."""
        if not self.placed:
            return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, False
        R = self.data.xmat[self.torso].reshape(3, 3)
        x, y, z = self.data.xpos[self.torso]
        yaw = math.atan2(R[1, 0], R[0, 0])
        pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
        roll = math.atan2(R[2, 1], R[2, 2])
        return float(x), float(y), float(z), yaw, pitch, roll, bool(R[2, 2] < 0)


class MujocoRobot(vr.VirtualRobot):
    """M5'in VirtualRobot'u; yalnizca durus ve konum fizikten alinir."""

    def send_telemetry(self, now, q, v_bus, bstate, faults, loop_us):
        m = self.motion
        if isinstance(m, MujocoMotion) and m.placed:
            x, y, _, yaw, pitch, roll, upside = m.pose()
            self.x, self.y = START_XY[0] + x, START_XY[1] + y    # ToF isinlari bu konumdan atilir
            self.yaw, self.pitch, self.roll = yaw, pitch, roll
            self.upside = upside
        else:
            self.upside = False
        self.seq += 1
        t = hp.header(hp.MSG_TELEMETRY, self.seq)
        t.update(t_ms=int((now - self.t0) * 1000) & 0xFFFFFFFF, state=self.state, faults=faults,
                 last_cmd_seq=self.cmd["seq"], q_cmd=q, foot_pos=m.feet,
                 roll=self.roll, pitch=self.pitch, yaw=self.yaw, upside_down=1 if self.upside else 0,
                 tof_mm=self.tof(), bus_voltage=v_bus, current=self.current, power=v_bus * self.current,
                 energy=self.energy, battery_state=bstate, gait_phase=m.phase, swing_mask=m.swing_mask,
                 loop_time_us=min(loop_us, 0xFFFF))
        if self.transport is not None:
            self.transport.sendto(hp.pack(hp.TELEMETRY, t), self.bridge)


def make_motion(geom):
    m4 = vr.find_m4_dir() or M4_DIR
    return MujocoMotion(geom, m4)


def install():
    """M5'in virtual_robot modulune 'mujoco' turunu tanit: vr.serve(...) artik MujocoRobot kurar.
    m5-demo dosyalari degismez; yalnizca bellekteki isimler degisir."""
    vr.VirtualRobot = MujocoRobot
    vr.make_motion = lambda kind, geom: make_motion(geom)


async def serve(host="0.0.0.0", port=hp.PORT_COMMAND, bridge_host="127.0.0.1", telemetry_port=hp.PORT_TELEMETRY,
                **kw):
    geom = hp.geometry()
    robot = MujocoRobot(make_motion(geom), bridge_host, telemetry_port, **kw)
    loop = asyncio.get_running_loop()
    transport, _ = await loop.create_datagram_endpoint(lambda: robot, sock=hp.udp_socket(host, port))
    return robot, transport, asyncio.create_task(robot.run())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=hp.PORT_COMMAND)
    ap.add_argument("--bridge", default="127.0.0.1")
    a = ap.parse_args()

    async def go():
        robot, _, task = await serve(port=a.port, bridge_host=a.bridge)
        print(f"mujoco robot: commands on UDP {a.port}, telemetry to {a.bridge}:{hp.PORT_TELEMETRY} at 50 Hz")
        await task

    try:
        asyncio.run(go())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
