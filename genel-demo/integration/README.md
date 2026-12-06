# integration: the modules together

Every module folder (`m1-demo` ... `m5-demo`) runs and tests **alone**. This folder is the only place that connects them:
the combined launcher, the MuJoCo physics robot behind the real UDP protocol, and the tests that need more than one module.

| File | What |
|---|---|
| `genel_demo.py` | Starts M5's app on top of the other modules; also `test-contract`, `test-mujoco`, `test-m2-bridge`, `test-m3-bridge`, `test-mN` |
| `mujoco_robot.py` | The third virtual robot: M4's gait as targets, MuJoCo physics (M4's model), M5's `VirtualRobot` for the protocol side |
| `tests/test_contract.py` | M1 to M5 use the same enums, leg order, sensor slots, fault bits, `perception` message, **and every module's copy of `interfaces/`, `config/`, `geometry.yaml`, `hexproto.py`, `orientation.h` is identical** |
| `tests/test_mujoco_robot.py` | 5 end-to-end tests: bridge + UDP + WebSocket + physics robot |
| `tests/test_m3_on_m5_bridge.py` | M3 on M5's real bridge and M4's robot (4 tests) |
| `tests/test_m2_behind_m5_bridge.py` | M2's firmware behind M5's real bridge (4 tests) |
| `reference/` | a pristine copy of main's `interfaces/` and `config/`: the contract test compares every module's copy with it |

One-time setup (Python 3.11+):
```
python3 -m venv ~/venvs/genel-demo
~/venvs/genel-demo/bin/pip install mujoco numpy pyyaml websockets pillow pywebview pytest pyserial opencv-contrib-python-headless
```
Run (from this folder; the commands are listed at the top of `genel_demo.py`):
```
~/venvs/genel-demo/bin/python genel_demo.py --robot mujoco          # app window, physics robot
~/venvs/genel-demo/bin/python genel_demo.py --robot mujoco --m3     # + M3 perception
~/venvs/genel-demo/bin/python genel_demo.py --robot firmware        # M2's firmware core as the robot
~/venvs/genel-demo/bin/python genel_demo.py test-contract           # fast cross-module checks
```
In the window: press Arm, hold W. Space = STOP. For autonomous mode start with `--auto`, press "Autonomous".

## MuJoCo robotu nasil bagli

```
dashboard -WebSocket-> bridge -UDP 4210-> MujocoRobot -> M4 gait + limit korumasi -> 18 eklem hedefi
                         ^                                     |
                         +------UDP 4211 telemetri <-----------+-- MuJoCo (500 Hz): roll, pitch, yaw, konum
```

- Komut dogrulama, kelepce, tek seferlik eylemler, durum makinesi, watchdog: M5'in `VirtualRobot` sinifi (ayni).
- Eklem hedefleri: kinematik robotla ayni sinif (`KinematicMotion`). MuJoCo servolari bu hedefleri izler.
- Telemetrideki roll/pitch/yaw ve ters-donme bayragi **fizikten** gelir (kinematik robotta tahmindi).
- Arenanin duvarlari (1.6 x 1.2 m kutu + blok) fizik modelinde de var: robot duvardan gecemez, ToF isinlari ayni duvarlara.

## Sonuclar (bu bilgisayarda olculdu)

| Olcum | Sonuc |
|---|---|
| M5 testleri | 33 / 33 gecti |
| MuJoCo robot testleri | 5 / 5 gecti |
| Yuruyus, tripod, komut 40 mm/s, adim yuksekligi 20 mm | fizik **40.1 mm/s**, M4 matematigi 40.0 mm/s (%100); roll/pitch < 0.2 deg; en yuklu servo %31 |
| Dashboard (headless Chromium) | WALKING, ikiz 26 Hz (soz >= 5 Hz), 5 grafik canli, kamera 15 fps, konsolda hata yok |
| Otonom mod (`auto_stub`, 85 s) | kaynak `auto`; duvara 214 mm yaklasip dondu (yaw 0 -> 111 deg); carpmadi; egim 0.2 deg |

Gercek ekranda (pywebview penceresi, gamepad) denenmedi: bu oturumda ekran yoktu.

## M4 ciktilarina gore bulgular (M5 ekibine iletilecek)

1. **`m5-demo/requirements.txt`'te `numpy` yoktu.** M1'in `geometry/tools/gen_urdf.py` betigi ister, temiz kurulumda 1 test dusuyordu.
2. **(Cozuldu 2026-12-06: config artik ust sinir = varsayilan = 15 mm.) Adim yuksekligi varsayilani 30 mm** (`config/gait_params.yaml`) v1 bacaklara fazla: limit korumasi adimi kisaltir
   (40 mm/s komutta 23.6 mm/s). Uygulama bu yuzden 20 mm ile baslar. MuJoCo 20 mm'de komutu tam tutturur.
   M4 onerisi: config varsayilanini 20 mm yap.
3. **Duruş yuksekligi iki tanimli:** M5 sifir pozu kullanir (femur ekseni 53.8 mm, H = 85.4 mm); M4'un demolari 45 mm'de
   durur (H = 76.6 mm). Slider'da `body_height = -9 mm` M4'un duruşunu verir. Ekip H'nin tanimini secmeli.
4. **MuJoCo robotu dogru calisiyor ama P6'nin tamami degil:** labirent dongusu (M4'un `maze_walk.py`'si) hala UDP'nin arkasinda degil;
   arenada tek blok var, labirent yok. `auto_stub` yalnizca "duvarda don" der. Sonraki adim: M4'un `wall_follow.py` mantigini
   `cmd_auto` programi yapmak ve arenayi labirente cevirmek.
5. **Servo akimi:** `current` hala M5'in modeli (hiz bagli), MuJoCo servo torkundan hesaplanmiyor.
