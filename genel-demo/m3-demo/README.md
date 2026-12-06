# M3 demolari: eksik parcalar ve guncel sisteme baglanti

M3'un kodu bu klasorun kokunde (PR #2, Ahmet, **degistirilmedi**): `laptop/perception/`, `firmware/src/estimation/orientation.h`,
`tools/perception/`. Bu klasor PR'da olmayan, demolar icin gereken parcalari ekler.

## Gecerli donanim: Arduino Mega + ESP32-CAM + 1 ToF + 1 jiroskop

Demo masasi: **Arduino Mega 2560**, **1 x MPU6050** (jiroskop + ivmeolcer), **1 x VL53L0X** (ToF) ve **1 x ESP32-CAM**.
Gercek robotta 7 ToF olacak (`geometry.yaml`); bu masada tek sensor, gercek robotun **slot 1 (front_low, one bakan alcak isin)** yerine konur.

| Dosya | Ne |
|---|---|
| `demo/mega/mega_sensors/mega_sensors.ino` | **Mega sketch'i.** MPU6050 + VL53L0X okur, saniyede 20 satir yazar. M3 hesabi yok (AVR'ye sigmaz), bilgisayarda |
| `demo/mega/mega_sensors/mpu6050_si.h` | Ham sayilari SI birimine cevirir (`esp32/imu_tilt/` ile ayni dosya, testle denetlenir) |
| `demo/esp32/cam_snapshot/cam_snapshot.ino` | **ESP32-CAM sketch'i.** Wi-Fi uzerinden `http://<ip>/capture` ile 320x240 JPEG verir. Mega'ya kabloyla bagli degil |
| `demo/mega_bench.py` | **Bilgisayar tarafi.** Mega'nin satirlarini ve kamera resmini M3'un kendi kodundan (`PerceptionPipeline`) gecirir |
| `demo/m3_bridge.py` | M3'u M5'in koprusune baglar: telemetriyi okur, `perception` konusunu yayinlar (robotun 7 ToF'u icin, masadan bagimsiz) |
| `demo/tests/` | donanimsiz testler (M5 koprusu yerine sahte kopru kullanir) |
| `demo/esp32/imu_tilt/`, `demo/esp32/two_tof_wall/`, `demo/two_tof_wall.py` | **Eski ESP32 demolari** (ESP32 + 2 ToF, duvar acisi). Mega masasinda kullanilmaz, silinmedi, asagida |

Testler (bu klasorden, baska modul gerekmez): `PY=~/venvs/genel-demo/bin/python ./run_tests.sh`. Gercek M5 koprusu ve M4 robotuyla: `cd ../integration && python genel_demo.py test-m3-bridge`; uygulamayla birlikte: `python genel_demo.py --robot mujoco --m3`.

### Baglanti

```
Mega 20 (SDA) ---- MPU6050 SDA ---- VL53L0X SDA        ikisi ayni I2C hattinda (adresler 0x68 ve 0x29, cakismaz)
Mega 21 (SCL) ---- MPU6050 SCL ---- VL53L0X SCL
Mega 5V  -> MPU6050 VCC (GY-521 karti)   ve   VL53L0X VIN (Pololu/Adafruit karti, regulatorlu)
Mega GND -> ikisinin GND'si.   MPU6050 AD0 -> GND.   Ek pull-up direnci KOYMA (kartlarda var)

ESP32-CAM: 5V ve GND'si ayri bir 5 V kaynaktan (en az 500 mA); GND'yi Mega GND ile birlestir. Veri kablosu yok.
```
- Cip tek basina bir VL53L0X yalnizca 3.3 V'tur: regulatorlu kart kullan ya da 3.3 V pininden besle.
- MPU6050 duz dursun: cip yukari, X ileri, Y sol, Z yukari. ToF ileri (+X) baksin.
- Mega'nin USB'sinden gelen 5 V ESP32-CAM icin zayif kalir (kamera 300-400 mA tepe ceker, "Brownout detector" ile resetlenir).

### Kurulum
1. Arduino IDE -> Library Manager -> **"VL53L0X" (Pololu)** kur. Kart: "Arduino Mega or Mega 2560". `mega_sensors.ino`'yu ac (yanindaki `mpu6050_si.h` ile kalmali), yukle.
2. **ESP32-CAM:** Espressif ESP32 kart paketini kur, kart "AI Thinker ESP32-CAM". `cam_snapshot.ino` icinde `WIFI_SSID` ve `WIFI_PASSWORD` yaz. AI-Thinker'da USB cipi yoktur: FTDI/USB-seri adaptor, yukleme sirasinda IO0 -> GND jumper'i, sonra jumper'i cikar, reset. Seri Monitor (115200) IP adresini yazar. Tarayicida `http://<ip>/capture` bir resim vermeli.
3. Bilgisayar (Mega'nin seri portunu bul: Linux `/dev/ttyACM0`, Windows `COM5`):

```
PY=~/venvs/genel-demo/bin/python
$PY demo/mega_bench.py --port /dev/ttyACM0                                    # Mega: egim + one bakan mesafe
$PY demo/mega_bench.py --port /dev/ttyACM0 --cam http://192.168.1.50/capture  # ... + hedef isareti (kamera)
$PY demo/mega_bench.py --source sim                                           # donanimsiz deneme
$PY demo/mega_bench.py --source sim --image demo/samples/marker_id7.png       # hedef isareti dosyadan (generate_test_inputs.py uretir)
```
Mega'yi resetledikten sonra **ilk 2 saniye durgun tut** (jiroskop sifir noktasi olculur).

### Cikti

```
roll  +24.6  pitch   +0.0  upright  | ahead: obstacle (go_around) at 0.150 m  (tof 150 mm)  | marker 7: bearing +3.2 deg, range 0.62 m
```
- **roll / pitch**: derece. pitch + = burun asagi, roll + = sag taraf asagi (M3/M5 sozlesmesi). **UPSIDE-DOWN**: ters donme bayragi (~120 derecede acilir, ~100'de kapanir).
- **ahead**: tek ToF'un soyleyebildigi iki sey var. `L`'den (= govde uzunlugu, 0.203 m) yakin bir sey varsa M3 `go_around` der ve mesafeyi verir; yoksa `clear to 0.20 m` yazilir.
  Bu M3'un `clear`'i **degildir**: M3 `clear` icin iki duz isin ve acili isin birlikte "bos" demeli. Tek isin bos zemin ile ucurumu, alcak basamagi ya da uzaktaki duvari ayirt edemez.
  Duvar acisi (iki yan sensor) ve basamak yuksekligi/ucurum (acili isin) bu masada **yok**.
- **marker**: kamera resminde ArUco kimlik 7 bulunursa yonu (`bearing`, + = sola) ve mesafesi. Isaret yoksa satirda gorunmez.
- Bir okuma yoksa `no reading`; ToF 1.2 m'nin ustunde ise "menzil disi" sayilir ve `clear` olur.

### Ne denendi, ne denenmedi
Bilgisayarda dogrulandi (31 test): Mega sketch'i Arduino taklit basliklariyla `-Wall -Wextra -Werror` ile ve **AVR'nin C++ surumu (gnu++11) ile** derleniyor; sketch'in yazdigi satir bicimi ile okuyucu ayni anahtarlari kullaniyor; dik/egim/ters donme/geri zinciri; engel mesafesi; tek hatali okumanin medyanla bastirilmasi;
Mega'nin resetlenmesi ya da uzun susmasi suzgeci yeniden baslatiyor; 320x240 resimde isaret bulma (elle hesap: derinlik = 300 x 0.08 / 80 = 0.30 m + kamera 0.084 m = 0.384 m); sahte bir web sunucusundan JPEG cekme.
**Gercek Mega, MPU6050, VL53L0X ve ESP32-CAM ile denenmedi.** Ozellikle:
- `cam_snapshot.ino` bu bilgisayarda **derlenmedi** (ESP32 kart paketi yok). ESP32 cekirdegi 2.x ise `pin_sccb_sda/scl` alanlari `pin_sscb_sda/scl` diye gececebilir.
- Kameranin `intrinsics` degerleri tahmindir (odak 300 px). Gercek kamera icin satranc tahtasiyla kalibre edilmeli; o zamana kadar isaret mesafesi metre-duzeyinde guvenilmez.
- ToF olcumu: sensoru ve engeli cetvelle olc, `tof` degerini karsilastir (VL53L0X ~ +-3 mm, 1.2 m'ye kadar).
- Egim dogrulugu icin gonye ya da telefon egim olcerle karsilastir.

## Eski demo 1: egim ve ters donme (ESP32 + MPU6050, Mega masasinda kullanilmaz)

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

## Eski demo 3: iki ToF ile duvar mesafesi ve acisi (ESP32 + 2 ToF, Mega masasinda kullanilmaz)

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
