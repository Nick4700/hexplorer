# M3 demolari: eksik parcalar ve guncel sisteme baglanti

M3'un kodu bu klasorun kokunde (PR #2, Ahmet, **degistirilmedi**): `laptop/perception/`, `firmware/src/estimation/orientation.h`,
`tools/perception/`. Bu klasor PR'da olmayan, demolar icin gereken parcalari ekler.

| Dosya | Ne |
|---|---|
| `demo/esp32/imu_tilt/` | **Demo 1.** MPU6050 -> ESP32 -> Seri Cizici: roll, pitch ve ters-donme bayragi |
| `demo/esp32/two_tof_wall/` | **Demo 3.** Iki VL53L0X -> ESP32: iki mesafeyi seri porta yazar |
| `demo/two_tof_wall.py` | **Demo 3.** Seri porttan (ya da stdin / sim) okur, duvar mesafesi ve acisini canli yazar (M3'un `Terrain.wall` hesabi) |
| `demo/m3_bridge.py` | M3'u M5'in koprusune baglar: telemetriyi okur, `perception` konusunu yayinlar |
| `demo/tests/` | 118 test, donanimsiz (M5 koprusu yerine sahte kopru kullanir) |

Testler (bu klasorden, baska modul gerekmez): `PY=~/venvs/genel-demo/bin/python ./run_tests.sh` (PR #2'nin 14 testi + C++ testi + buradaki 77). Gercek M5 koprusu ve M4 robotuyla: `cd ../integration && python genel_demo.py test-m3-bridge`; uygulamayla birlikte: `python genel_demo.py --robot mujoco --m3`.

## Demo 1: egim ve ters donme (MPU6050)

Parcalar: ESP32 DevKit, MPU6050 modulu, 4 kablo. Ek Arduino kutuphanesi gerekmez.

```
MPU6050 VCC -> ESP32 3V3     SDA -> GPIO21     AD0 -> GND (adres 0x68)
MPU6050 GND -> ESP32 GND     SCL -> GPIO22
```

1. Arduino IDE'de `demo/esp32/imu_tilt/imu_tilt.ino` dosyasini ac (yanindaki `orientation.h` ve `mpu6050_si.h` ile birlikte kalmali). Kart: ESP32 Dev Module.
2. Yukle, Seri Cizici'yi 115200'de ac. **Ilk 2 saniye karti durgun tut** (jiroskop sifir noktasi olculur).
3. Modul duz dururken cip yukari, X ileri, Y sol, Z yukari olsun. Cizgiler: `roll_deg`, `pitch_deg`, `flipped` (ters = 100, degil = 0).
4. Dene: yana yatir (roll), one egip arkaya (pitch, + = burun asagi), tamamen ters cevir: `flipped` ~120 derecede 100 olur, geri
   cevirirken ~100 derecede 0'a duser (histerezis, titrememesi icin).

Bilgisayarda dogrulandi (gercek karta yuklenmedi): ham MPU6050 sayilarindan (jiroskop sifir kaymasi dahil) dik -> 30 derece egim ->
ters -> geri zinciri; bayrak 110-135 derecede acilir, 80-112'de kapanir; `.ino` Arduino taklit basliklariyla `-Werror` ile derlenir.
**Gercek ESP32 ve MPU6050 ile denenmedi.** Egim dogrulugu icin gonye ya da telefon egim olcerle karsilastir.

## Demo 3: iki ToF ile duvar mesafesi ve acisi

Parcalar: ESP32, 2 x VL53L0X, 2 ek kablo (XSHUT). Aralarindaki mesafeyi **cetvelle olc** (`--baseline`).

```
iki VL53L0X: VCC -> 3V3, GND -> GND, SDA -> GPIO21, SCL -> GPIO22 (ayni hat)
on sensor XSHUT -> GPIO25      arka sensor XSHUT -> GPIO26
```

On sensor = govdenin +x (ileri) tarafi. Ikisi de ayni duvara bakar. Arduino Library Manager'dan "VL53L0X" (Pololu) kur.

```
~/venvs/genel-demo/bin/python demo/two_tof_wall.py --port /dev/ttyUSB0 --baseline 0.10     # Windows: --port COM5
~/venvs/genel-demo/bin/python demo/two_tof_wall.py --source sim                              # donanimsiz deneme
```

Cikti: `dist 0.300 m  angle +10.0 deg  (on 304 mm, arka 296 mm)`.
- **angle**: duvarin sensor dogrusuna gore acisi. 0 = paralel. + = on sensor duvardan daha uzak.
- **dist**: iki sensorun *ortasindan* duvara **dik** uzaklik. Duvar egikse, isin boyunca okunan degerden kucuktur (D x cos aci);
  seritle olcerken ortadan, duvara dik olc.
- Beklenen doguluk: aci hatasi ~ atan(okuma hatasi / aralik). VL53L0X ~ +-3 mm: 10 cm aralikta ~ +-1.7 derece, gonye karsilastirmasinda +-3 derece makul.
  Aralik buyudukce aci daha dogru olur (20 cm: ~ +-0.9 derece).
- M3 son 3 okumanin medyanini alir: ani bir degisimde sonuc 2 ornek gec oturur.
- Bir sensor okuyamazsa ya da 1.2 m ustu ise `dist ---`: sonuc uretilmez.

Bilgisayarda dogrulandi: 3 aralik x 3 uzaklik x 7 aci (63 durum) analitik sonucla 0.01 derece ve 0.1 mm icinde ayni.
**Gercek sensorlerle denenmedi.**

## M5 koprusune baglanti (guncel sistem)

`m3_bridge.py`, PR #2'nin `__main__.py` icindeki kopru dongusunun yerine kullanilir. Iki fark:

1. **Sema.** PR'in dongusu `tof_m`, `roll_rad`, bool bayrak bekler; M5'in gercek telemetrisi (`protocol.h`) `tof_mm`, `roll`, `pitch`
   ve 0/1 bayragi tasir, dongu her paketi `KeyError` ile `unknown` yapar. Burada ayni M3 kodu, PR'in kendi adaptoruyle kullanilir.
2. **Durus yuksekligi.** M3'un sensor yukseklikleri geometry.yaml'daki nominal durusa gore hesaplanir (femur ekseni 45 mm). M5'in
   varsayilan durusu sifir poz (53.8 mm): o durusta duz zemin `ledge_candidate` ("ucurum") gorunur. `m3_bridge.py` gercek govde
   yuksekligini telemetrideki ayak konumlarindan okur ve sensor yukseklikleri ile H'yi her pakette ona gore ayarlar.

Sonuc (MuJoCo robotu, tam uygulama): saniyede 25 `perception` paketi, `ahead: clear`, sol duvar 0.898 m (gercek 0.90), sag duvar 0.297 m (gercek 0.30).
Testler: ayni duzeltme olmadan varsayilan durusta `ledge_candidate` cikar (kontrol testi), duzeltmeyle iki durusta da `clear`.

## M3 / M1 / M5 ekibine iletilecekler

1. **PR #2 kopru dongusu** M5 semasini okuyamiyor (yukari, madde 1). Duzeltme kucuk: dongu `PerceptionPipeline.process_packet` kullansin.
2. **Duruş yuksekligi iki tanimli** (M5 sifir poz 53.8 mm, M4 ve M3 45 mm). Ortak H tanimi gerekli; o zamana kadar `m3_bridge.py` telafi eder.
3. **M3'un kendi uyarisi gercek:** M1'in sensor yerlesimi (placeholder) on-alt sensoru zeminden 44.6 mm yukseklikte koyuyor, %30 H = 35 mm.
   %30 H'lik bir basamak bu isinin altindan gecebilir. Sensor yuksekligi M1 ile birlikte gozden gecirilmeli.
4. **README'deki "adaptor kopru akisini destekler" cumlesi** su an dogru degil (madde 1).
