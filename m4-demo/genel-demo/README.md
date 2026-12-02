# Genel demo: M4 + M5 + MuJoCo, tek uygulama

Her sey simulasyon, robot yok. M4'un hareket kodu (gait + C IK), M5'in uygulamasi (bridge, dashboard, 3D ikiz,
sanal robotlar) ve M4'un MuJoCo fizigi bir arada. Fizik robotu da **gercek UDP protokolunun arkasinda**:
bridge ve dashboard onu gercek robottan ayirt edemez (M5 P6).

## Calistir

Bir kez kurulum (Python 3.11+; Node gerekmez, JS kutuphaneleri `m5-demo/dashboard/node_modules/` icinde hazir):

```
python3 -m venv ~/venvs/genel-demo
~/venvs/genel-demo/bin/pip install mujoco numpy pyyaml websockets pillow pywebview pytest pyserial opencv-contrib-python-headless
```

Baslat (klasor: `m4-demo/genel-demo/`):

```
~/venvs/genel-demo/bin/python genel_demo.py --robot mujoco     # uygulama penceresi, MuJoCo fizik robotu
~/venvs/genel-demo/bin/python genel_demo.py                    # kinematik robot (M4 gait + IK, fizik yok)
~/venvs/genel-demo/bin/python genel_demo.py --robot mujoco --auto   # + otonom mod icin basit davranis programi
~/venvs/genel-demo/bin/python genel_demo.py --robot mujoco --browser   # pencere yerine tarayici
~/venvs/genel-demo/bin/python genel_demo.py test               # M5'in 33 testi
~/venvs/genel-demo/bin/python genel_demo.py test-mujoco        # MuJoCo robotunun 5 testi (gercek zamanli, ~30 s)
~/venvs/genel-demo/bin/python genel_demo.py --robot mujoco --m3   # + M3 algilama programi (`perception` konusu)
~/venvs/genel-demo/bin/python genel_demo.py test-m3            # M3 testleri: PR #2'nin 14'u + m3-demo'nun 76'si
```

Pencere: ARM'a bas, W tusunu basili tut. Otonom icin `--auto` ile baslat, "Autonomous"a bas. Space = STOP.
(Linux'ta pywebview penceresi GTK ya da Qt ister; olmazsa uygulama kendisi tarayiciyi acar.)

## Neler var

| Yol | Ne |
|---|---|
| `genel_demo.py` | Baslatici: M4 klasorunu M5 koduna tanitir, `--robot mujoco` secenegini ekler |
| `mujoco_robot.py` | **Yeni.** MuJoCo robotu: hedef acilar M4'un gait'inden, fizik MuJoCo'dan, UDP protokolu M5'in VirtualRobot'undan |
| `tests/test_mujoco_robot.py` | **Yeni.** 5 uctan uca test (bridge + UDP + WebSocket) |
| `m5-demo/` | Mehmet'in PR #1 kodu, **degistirilmedi** (tek fark: `requirements.txt`'e `numpy` eklendi) |
| `geometry/`, `config/`, `interfaces/` | `main`'den salt-okunur kopya (M1, M2, config). Branch `main`'e yetisince gerekmez |
| `laptop/`, `firmware/`, `tools/`, `config/perception.yaml` | M3'un kodu, **PR #2'den (Ahmet) degistirilmeden** (yalnizca PR'in `laptop/README.md` ve `laptop/pyproject.toml` degisiklikleri alinmadi) |
| `m3-demo/` | **Yeni.** M3 demolari icin eksik parcalar: ESP32 sketch'leri, iki sensorlu duvar okuyucu, M5 koprusune bagli M3 istemcisi, testler. `m3-demo/README.md` |
| `../` (m4-demo) | M4'un gercek kodu: `python/gait.py`, `hexlib.py`, C kutuphanesi, MuJoCo modeli |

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
2. **Adim yuksekligi varsayilani 30 mm** (`config/gait_params.yaml`) v1 bacaklara fazla: limit korumasi adimi kisaltir
   (40 mm/s komutta 23.6 mm/s). Uygulama bu yuzden 20 mm ile baslar. MuJoCo 20 mm'de komutu tam tutturur.
   M4 onerisi: config varsayilanini 20 mm yap.
3. **Duruş yuksekligi iki tanimli:** M5 sifir pozu kullanir (femur ekseni 53.8 mm, H = 85.4 mm); M4'un demolari 45 mm'de
   durur (H = 76.6 mm). Slider'da `body_height = -9 mm` M4'un duruşunu verir. Ekip H'nin tanimini secmeli.
4. **MuJoCo robotu dogru calisiyor ama P6'nin tamami degil:** labirent dongusu (M4'un `maze_walk.py`'si) hala UDP'nin arkasinda degil;
   arenada tek blok var, labirent yok. `auto_stub` yalnizca "duvarda don" der. Sonraki adim: M4'un `wall_follow.py` mantigini
   `cmd_auto` programi yapmak ve arenayi labirente cevirmek.
5. **Servo akimi:** `current` hala M5'in modeli (hiz bagli), MuJoCo servo torkundan hesaplanmiyor.
