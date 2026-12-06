# Çalışma notları: M3 algılama (perception) (ayrıntılı)

İngilizce sürüm: `STUDY.md`. Demo senaryosu: `DEMO_GUIDE.md`. Donanım demoları (ESP32 bağlantıları): `README.md`.

Bu dosya nasıl kullanılır: Bölüm A fikirleri anlatır, Bölüm B kodu dosya dosya gezer, Bölüm C sonuçlar ve dürüst
sınırlardır, Bölüm D bir hocanın sorabileceği soruları cevaplarıyla verir, Bölüm E öğrenme planı, Bölüm F sözlüktür.
A'dan C'ye bir kez oku, sonra D'yi sesli olarak çalış. Sayılar bu klasördeki kodla ölçüldü (M1'in geometri v1'i);
kontrol etmek için `DEMO_GUIDE.md` içindeki komutları yeniden çalıştır.

M3'ün kendi kodu Ahmet'in PR #2'sidir (`laptop/perception/`, `firmware/src/estimation/`), değiştirilmeden
kopyalandı. Etrafındaki parçalar (ESP32 sketch'leri, iki sensörlü duvar ölçer, M5 köprüsüne bağlantı, testler) bu klasörde.

---------------------------------------------------------------------------------------------------

# BÖLÜM A: FİKİRLER

## A1. M3 nedir ve demo neyi kanıtlar
M3, Hexplorer altı ayaklı robotunun "gözleri ve iç kulağıdır". Ham sensör sayılarını diğer modüllerin kullanabileceği
birkaç gerçeğe çevirir. Dört söz (modül dokümanı):

| Söz | Anlamı | Nerede |
|---|---|---|
| P1 | Öndeki engeller ve basamaklar, 1 L (bir gövde boyu) içinde | `terrain.py` |
| P2 | Yan duvarlar: mesafe ve açı | `terrain.py` (`Terrain.wall`) |
| P3 | Yönelim (roll, pitch) ve ters dönme bayrağı | `orientation.h` (ESP32), `orientation.py` (laptop) |
| P4 | ArUco hedef işareti: gövdeye göre nerede | `vision.py` |

Henüz robot yok. Demo her sözün tek başına çalıştığını gösterir:

| Demo | Ne gösterir | Gerekenler |
|---|---|---|
| 1 | IMU'dan eğim ve ters dönme | Arduino Mega + MPU6050 (`mega_bench.py`) ya da yalnızca bilgisayar zinciri |
| 2 | Yedi ToF mesafesinden engel sınıfları | yalnızca bilgisayar |
| 3 | İki ToF sensöründen duvar mesafesi ve açısı (eski ESP32 masası; güncel masada tek ToF var, aşağıya bak) | ESP32 + 2 x VL53L0X (ya da `--source sim`) |
| 4 | ArUco işaretinin konumu | yalnızca bilgisayar (bir PNG) |
| + | Hepsi canlı, tam uygulamanın içinde | `genel_demo.py --robot mujoco --m3` |

## A2. Sensörler, 60 saniyede
- **Yedi ToF sensörü** (VL53L0X, time of flight = uçuş süresi: küçük bir lazer, ışığın bir yüzeye gidip gelme süresini ölçer).
  Menzil 1.2 m'ye kadar, doğruluk yaklaşık +-3 mm, yaklaşık 25 derecelik bir koni (ince çizgi değil). Yuva sırası sabittir
  (manual 5.3) ve M1'in yaml'ında, M2'nin firmware'inde ve M3'ün kodunda aynıdır (`../integration/tests/test_contract.py` kontrol eder):

  | Yuva | 0 | 1 | 2 | 3 | 4 | 5 | 6 |
  |---|---|---|---|---|---|---|---|
  | Ad | front_high | front_low | front_angled (30 derece aşağı) | left_front | left_rear | right_front | right_rear |

  (Eski taslaklar ve M2'deki bir yorum 2. yuvaya `front_mid` diyordu; M1'in v1 yaml'ı `front_angled` der. Kabloda yalnızca yuva numarası gider.)
- **IMU** (MPU6050): 3 eksenli ivmeölçer (m/s^2) ve 3 eksenli jiroskop (rad/s).
- **Kamera** (ESP32-CAM): 320 x 240 görüntü, yalnızca laptop'ta kullanılır.
- Gövde ekseni: x ileri, y sol, z yukarı. Roll + = sağ taraf aşağı, pitch + = burun aşağı (M3/M5 sözleşmesi).
- **H** = duruş yüksekliği (v1 ile canlı değer: 116.6 mm), **L** = gövde boyu (203 mm). "1 L" = 203 mm.

## A3. Yönelim (P3): "yukarı" nerede?
IMU iki kusurlu sinyal verir:
- **ivmeölçer** yer çekimini ölçer, yani aşağının nerede olduğunu söyler, ama gürültülüdür ve robot hızlanınca yanılır (her adım onu sarsar);
- **jiroskop** dönme hızını ölçer, pürüzsüz ve hızlıdır, ama toplamak (integral) küçük hatayı zamanla **kaydırır** (drift).

M3 ikisini **tamamlayıcı filtre** (complementary filter) ile birleştirir. Tek bir vektörü izler: `up` (dünyanın yukarı yönü, gövde koordinatlarında):
1. **Jiroskopla tahmin et.** `up`'ı jiroskop ekseni etrafında `|gyro| * dt` açısı kadar döndür (Rodrigues dönme formülü).
2. **İvmeölçerle düzelt.** `up`'ı ölçülen yer çekimi yönüne `gain = dt / (0.35 + dt)` kadar çek. Bu 0.35 s'lik bir zaman sabitidir: hızlı kısmı jiroskop yönetir, yavaş kaymayı yer çekimi düzeltir.
3. **İvmeölçere yalnızca uzunluğu yaklaşık 1 g iken güven**: 7.8 ile 11.8 m/s^2. Robot sarsılırken o örnek düzeltmede kullanılmaz.
4. **Kötü örnekleri reddet**: sonlu değil, `dt <= 0` ya da `dt > 0.25 s`. İlk geçerli yer çekimi örneği `up`'ı başlatır.
5. Çıktı: `roll = atan2(up_y, up_z)`, `pitch = atan2(-up_x, hypot(up_y, up_z))`.

**Histerezisli ters dönme bayrağı.** `up_z < -0.5` (yaklaşık 120 derece eğim) bayrağı açar; `up_z > -0.174` (yaklaşık 100 derece) kapatır. İki ayrı eşik, robot sınırda sallanırken bayrağın titremesini önler. Yalnızca roll ve pitch bunu yapamaz: 90 dereceden sonra roll ve pitch belirsizdir, ama `up` vektörü değildir.

Aynı algoritma iki kez var: `firmware/src/estimation/orientation.h` (C++17, ESP32'de çalışır, içinde I2C yok, örnekleri M2 verir) ve `laptop/perception/orientation.py` (Python, test ve tekrar oynatma için). Bir test ikisinin aynı sonucu verdiğini kontrol eder.

ESP32 sketch'inde (demo 1): `mpu6050_si.h` ham 16 bitlik sayıları SI birimine çevirir (ivmeölçer +-4 g = g başına 8192 sayı, jiroskop +-500 derece/s = derece/s başına 65.5 sayı) ve ilk 2 saniye jiroskop sıfır noktasını (bias) ölçer, bu yüzden **başlangıçta kartı durgun tut**.

## A4. Öndeki engeller ve basamaklar (P1)
Üç ToF sensörü öne bakar: `front_high` (yatay, yüksek), `front_low` (yatay, alçak) ve `front_angled` (30 derece aşağı). `Terrain.update` öndekini altı türden birine (`ahead.kind`) sınıflar:

| Tür | Anlamı | Kural (kısa) |
|---|---|---|
| `clear` | 1 L içinde bir şey yok | yüksek ve alçak ikisi de geçerli, ikisi de L'den uzak |
| `go_around` | duvar ya da çok büyük bir şey | ikisi de yakın; ya da biri yakın ama geçilebilirlik testi başarısız; ya da yalnızca eğik ışın bir şey görüyor (alçak basamak: üstü ya da daha yüksek basamağın yüzü olabilir) |
| `climb_candidate` | bacakların çıkabileceği basamak | yalnızca alçak ışın yakın, yüksek ışın L'den ötede serbest ve kestirilen yükseklik en çok tırmanma sınırı kadar (`config/perception.yaml` içinde `climb_limit_m` = 26 mm, M4'ün robotunun tırmanabildiği; varsayılan H'nin %30'u). Eğik ışın basamağın üstüne, dik yüzün arkasına düşmeli |
| `crawl_candidate` | altından geçilecek çıkıntı | yalnızca yüksek ışın yakın, alçak ışın serbest ve yüksek ışın konisinin alt kenarı H'nin %60'ı artı bir tolerans üstünde |
| `ledge_candidate` | zemin aşağı düşüyor | aşağı ışın zeminden tolerans kadar fazla aşağı okuyor ve alçak ışın bir şey görmüyor |
| `unknown` | anlaşılamıyor | eksik ya da geçersiz veri, ya da robot ters |

**Basamak yüksekliği kestirimi.** Aşağı eğik ışık, basamağın yüzüne ya da üstüne çarpar. Sensör yüksekliği `z`, açı `a` (30 derece artı gövde pitch'i) ve okuma `d` ile: `height = z - d * sin(a)`. Çarpma noktası `x = x_s + d cos(a)` alçak ışının gördüğü dik yüzde ya da gerisindeyse basamak kabul edilir. Bu yalnızca robot düzken kullanılır (roll ve pitch 0.05 rad altında, yaklaşık 2.9 derece), çünkü eğik gövde ışını değiştirir.

**Neden "aday"?** Tek bir ışın engelin genişliğini ya da derinliğini ölçemez. M3 "bu tırmanılabilir görünüyor" der; kararı M4'ün davranışı ve operatör verir.

**Mesafeler ve filtre.** Her yuva son üç okumayı tutar ve **medyanı** kullanır (ani bir sapma silinir; gerçek bir değişim 2 örnek sonra görünür). "Menzil dışı" (sensör 1.2 m içinde bir şey görmedi) "geçersiz"den (okuma yok) ayrı tutulur: menzil dışı yararlı bilgidir (yol açık), geçersiz değildir.

**Tolerans** `0.006 m` (`config/perception.yaml`): bunun altındaki yükseklik farkı gürültüdür.

## A5. Duvarlar (P2)
Bir yan çift (aynı yandaki ön ve arka sensör) duvar üzerinde iki nokta verir. Sol çift için, sensör konumları `(x_f, y_f)`, `(x_r, y_r)` ve okumalar `d_f`, `d_r` ile:
duvar noktaları `(x_f, y_f + d_f)` ve `(x_r, y_r + d_r)`'dir (sağda işaret ters). Aralarındaki doğru şunu verir:
- **açı** = `atan2(dy, dx)`, gövdenin +x eksenine göre; 0 paralel demektir, artı ön sensör duvardan daha uzak demektir;
- **mesafe** = gövde merkezinden bu doğruya dik uzaklık.

Mesafe dik olduğu için, duvar eğikse **tek bir ışın okumasından küçüktür** (`D cos(açı)`).

**Doğruluk.** Açı hatası yaklaşık `atan(okuma hatası / sensör aralığı)`. +-3 mm ve 10 cm aralıkla yaklaşık +-1.7 derece; 20 cm ile yaklaşık +-0.9 derece. Aralık ne kadar geniş, açı o kadar iyi.

Eski demo 3 masada iki sensör (bir ESP32, iki VL53L0X) ve aynı `Terrain.wall` kodunu kullanırdı; yalnızca iki sensör `x = +-baseline/2`'ye konur. Demo için hiçbir şey yeniden yazılmadı.

**Güncel masa (Arduino Mega + ESP32-CAM + 1 ToF + 1 MPU6050).** Tek ToF duvar açısı veremez, bu yüzden duvar demosu bu masada yok. Tek sensör, gerçek `geometry.yaml`'ın slot 1'ine (`front_low`, öne bakan alçak ışın) konur; `demo/mega_bench.py` onu ve MPU6050'yi M3'ün kendi `PerceptionPipeline`'ına verir. Tek ışınla M3 şunu söyleyebilir: L'den (0.203 m) yakın bir şey `go_around` ve mesafesi. `clear` diyemez (bunun için iki düz ışın ve açılı ışın birlikte "boş" demeli); betik bilerek daha zayıf bir cümle yazar: `clear to 0.20 m`. Mega yalnızca sensörleri okur ve satır yazar (8 bitlik AVR, C++ standart kütüphanesi isteyen `orientation.h`'yi çalıştıramaz); eğim ve ters dönme laptop'ta, aynı algoritmanın Python ikizi `orientation.py` ile hesaplanır. ESP32-CAM Wi-Fi ile resim veren bir kameradır (`/capture`, 320 x 240), laptop okur; Mega'ya kabloyla bağlı değildir.

## A6. Hedef işareti (P4)
**ArUco işareti**, resimde kolay bulunan, ID'si olan siyah beyaz bir karedir. 4x4 sözlüğü, ID 7, kenar 8 cm kullanıyoruz.
1. OpenCV resimde işaretin köşelerini bulur ve ID'yi okur. Başka ID'ler yok sayılır.
2. `solvePnP` (Perspective-n-Point, mod `IPPE_SQUARE`) resimdeki 4 köşeyi, gerçek işaret boyunu ve kamera iç parametrelerini alır, işaretin **kamera çerçevesindeki** yerini verir.
3. Sabit bir dönüşüm (`optical_to_body_rotation`) ve kameranın gövdedeki yeri (`camera_origin_body_m`) bunu **gövde çerçevesine** çevirir.
4. Çıktı: `position_body_m` (x ileri, y sol, z yukarı), `bearing_rad = atan2(y, x)`, `range_m = hypot(x, y)`.

El kontrolü (demo 4): test resmi işareti 80 piksel genişliğinde çizer; odak uzaklığı 300 px ve kenar 0.08 m ile derinlik `300 * 0.08 / 80 = 0.30 m`. Örnek kamera gövde merkezinin 0.10 m önünde, yani cevap yaklaşık 0.40 m. Program 0.404 m yazar. Doğru.

Kamera görüntü boyutu kalibrasyonla aynı olmalıdır (320 x 240), yoksa program reddeder (`--allow-resize` yeniden ölçekler).

## A7. Algılama mesajı
Her şey M3'ten `perception` konusunda tek bir JSON mesajı olarak çıkar (manual 10.3):
```
{"topic": "perception", "data": {
   "ahead":       {"kind": "climb_candidate", "distance_m": 0.12, "height_m": 0.0249, "ledge": false},
   "walls":       {"left": {"distance_m": 0.33, "angle_rad": 0.0}, "right": {...} | null},
   "orientation": {"roll_rad": 0.0, "pitch_rad": 0.0, "upside_down": false},
   "marker":      {"id": 7, "position_body_m": [x, y, z], "bearing_rad": ..., "range_m": ...} | null }}
```
`ahead.kind` değerlerinin kümesi ortak sözleşmenin parçasıdır ve `../integration/tests/test_contract.py` içinde kontrol edilir.

M3'ün giriş adaptörleri (`adapters.py`) üç biçimi kabul eder ve normalleştirir: M3'ün kendi JSON'u (metre), `protocol.h`'deki robot telemetrisi (`tof_mm`, `0xFFFF` = geçersiz; `roll`, `pitch`, `upside_down` 0/1) ve MuJoCo CSV kayıtları.

## A8. M3 diğerlerine nasıl bağlanır
```
robot (M2 / fizik) --UDP telemetri--> M5 köprüsü --WebSocket "telemetry"--> m3_bridge.py --"perception"--> köprü --> dashboard, M4 davranışı
```
`demo/m3_bridge.py` telemetriyi (7 ToF mesafesi, roll, pitch, bayrak, ayak konumları) okur ve `perception` yayınlar. Yolda iki şeyi düzeltir:
1. PR #2'nin kendi döngüsü M3'ün eski alan adlarını (`tof_m`, `roll_rad`) bekliyordu ve her gerçek paketi `unknown` yapıyordu. Adaptör katmanı gerçek adları zaten biliyor, `m3_bridge.py` onu kullanır.
2. **Duruş yüksekliği.** M3 sensör yüksekliklerini nominal duruş için hesaplar (femur ekseni zeminden 45 mm). M5'in varsayılan duruşu sıfır pozdur (53.8 mm). Yanlış yükseklikte düz zemin uçurum gibi görünür. `m3_bridge.py` gerçek gövde yüksekliğini telemetrideki ayak konumlarından okur ve her pakette sensör yüksekliklerini ona göre ayarlar. Bir test, bu düzeltme olmadan sahte uçurumun çıktığını gösterir.

Telemetri 1 s susarsa algılama `unknown` olur (bilinçli bir M3 kararı: veri yoksa tahmin yok).

---------------------------------------------------------------------------------------------------

# BÖLÜM B: KOD, DOSYA DOSYA

| Dosya | Ne yapar | Neden oku |
|---|---|---|
| `firmware/src/estimation/orientation.h` | ESP32'de roll, pitch, ters dönme (yalnızca başlık, yaklaşık 90 satır) | A3 |
| `laptop/perception/orientation.py` | aynısı Python'da | A3 |
| `laptop/perception/terrain.py` | ToF filtresi, öndeki sınıflar, duvarlar (yaklaşık 130 satır) | A4, A5 |
| `laptop/perception/vision.py` | ArUco bulma + `solvePnP` + çerçeve değişimi | A6 |
| `laptop/perception/adapters.py` | üç giriş biçimi tek biçime | A7 |
| `laptop/perception/pipeline.py` | `PerceptionPipeline`: ToF + yönelim + işaret girer, tek paket çıkar | A7 |
| `laptop/perception/config.py` | M1'in geometri yaml'ını ve `config/perception.yaml`'ı yükler | sayıların kaynağı |
| `laptop/perception/__main__.py` | komut satırı (`--once`, `--stdin`, `--replay`, `--vision-only`, `--bridge`) | çalıştırma |
| `config/perception.yaml` | tolerans, düzlük sınırı, işaret ID'si, boyu, kamera kalibrasyonu | ayar |
| `tools/perception/generate_test_inputs.py` | sentetik işaret PNG'leri ve örnek kayıtlar üretir | demo 4 |
| `tools/perception/orientation_cli.cpp` | bir IMU CSV'sini `orientation.h`'ye verir | donanımsız demo 1 |
| `demo/mega/mega_sensors/` | **güncel masa.** Mega sketch'i: MPU6050 + bir VL53L0X, SI birimli satır yazar; `mpu6050_si.h` (sayıdan SI'ya, bias) | masa demosu |
| `demo/esp32/cam_snapshot/` | **güncel masa.** ESP32-CAM sketch'i: Wi-Fi ile resim sunucusu `/capture` (QVGA) | masa demosu, işaret |
| `demo/mega_bench.py` | **güncel masa.** Mega satırlarını (ve kamera resimlerini) okur, M3'ü çalıştırır, eğimi, öndekini ve işareti yazar | masa demosu |
| `demo/esp32/imu_tilt/` | eski: ESP32 demo 1 sketch'i (`orientation.h`'yi ESP32'de çalıştırır) | eski demo 1 |
| `demo/esp32/two_tof_wall/` | eski: demo 3 sketch'i, iki VL53L0X, XSHUT adres hilesi | eski demo 3 |
| `demo/two_tof_wall.py` | eski: seri satırları okur, duvar mesafesi ve açısını yazar | eski demo 3 |
| `demo/m3_bridge.py` | M5 köprüsünde M3, duruş düzeltmesiyle | A8 |
| `demo/tests/` | 149 test (donanımsız; M5 köprüsü yerine sahte köprü) | kanıt |
| `laptop/tests/perception/` | M3'ün kendi 14 testi (1'i atlanır) | kanıt |
| `firmware/test/estimation/orientation_test.cpp` | C++ testi, `Orientation: PASS` yazar | kanıt |

## Testler neyi kanıtlar (ve nasıl)
- **Sketch'ler derleniyor**: iki `.ino` da küçük Arduino taklit başlıklarına (`demo/tests/arduino_stubs/`) karşı `-Werror` ile derlenir. Bu, gerçek kartta denemenin yerini tutmaz.
- **Ham sayıdan eğime**: ham MPU6050 sayıları (jiroskop sıfır kaymasıyla) aynı C++ filtresinden geçer; dik, 30 derece, ters ve geri beklenen açıları verir; bayrak 110-135 derecede açılır, 80-112 derecede kapanır (histerezis).
- **Duvar matematiği**: 3 aralık x 3 uzaklık x 7 açı (63 durum) analitik sonuçla 0.01 derece ve 0.1 mm içinde aynı. Geçersiz ya da menzil dışı yanlış sayı değil `None` verir. Docstring'deki hata bütçesi kontrol edilir.
- **Köprü** (burada küçük bir sahte köprüye, `../integration` içinde M5'in gerçek köprüsüne ve M4'ün robotuna karşı): M3 `protocol.h` biçimindeki telemetriyi okur ve iki duvarı bulur; düz zemin iki duruşta `clear`; duruş düzeltmesi **olmadan** zemin yanlışlıkla uçurum görünür (kontrol testi); telemetri durunca algılama `unknown` olur.
- **Sözleşme**: yuva konumları ve `ahead.kind` değerleri M1 ve diğerleriyle uyumlu (`../integration/tests/test_contract.py`).

---------------------------------------------------------------------------------------------------

# BÖLÜM C: SONUÇLAR VE DÜRÜST SINIRLAR

## Sonuçlar (burada ölçüldü)
| Madde | Sonuç |
|---|---|
| M3 testleri | 14 (PR #2, eşlik testi dahil) + 149 (bu klasör, ayrıca C++ testi) geçti: `./run_tests.sh` |
| C++ yönelim testi | `Orientation: PASS` |
| `telemetry.example.jsonl` tekrar oynatma | `clear`, `climb_candidate` (0.12 m, 24.9 mm), `unknown` (ters), `crawl_candidate`, `go_around` |
| İşaret demosu | ID 7, 0.404 m'de, bearing 0.07 derece (el hesabı 0.40 m) |
| Duvar demosu (sim) | mesafe 0.30 m, açı salınımı izler (0'dan yaklaşık 10 dereceye) |
| Tam uygulamada (MuJoCo robotu) | saniyede 25 `perception` paketi, `ahead: clear`, sol duvar 0.898 m (gerçek 0.90), sağ duvar 0.297 m (gerçek 0.30) |

## Sözleri TUTMAYAN ya da kanıtlanmayan şeyler
1. **Hiçbir donanım denenmedi.** Sketch'ler derleniyor (kamera sketch'i burada derlenmiyor bile: ESP32 kart paketi yok) ve zincir bilgisayarda kontrol edildi, ama gerçek Mega, ESP32-CAM, MPU6050 ya da VL53L0X'te hiçbir şey çalışmadı. Doğruluk sayıları formüllerden (ve onlara karşı 63 durumluk kontrolden) geliyor, cetvelle ölçülmedi.
2. **M1'in sensör yerleşimi geçici (placeholder) (bkz. `FIXES.md`).** `front_low` sensörü zeminden 44.6 mm yüksekte, ama H'nin %30'u 35 mm. Tam %30 H'lik bir basamak bu ışının altından geçebilir. M3 buna uyarı verir (`--strict-front-low` hata yapar). Çözmek için M1 sensörü alçaltmalı ya da M3 alçak basamakları görmenin ikinci bir yolunu bulmalı.
3. **Tek ışın, tek koni.** Basamak yalnızca "aday": genişlik ve derinlik bilinmiyor. İki ışın arasındaki ince bir engel kaçabilir.
4. **Uçurum algılayıcı zayıf.** Tek başına menzil dışı bir aşağı ışın düşüşü kanıtlamaz (koyu ya da parlak zemin aynı görünür). Manual 3.2'nin hedefidir, aday olarak işaretlidir.
5. **Duruşa bağımlılık.** Basamak yüksekliği, bir duruş için ölçülmüş sensör yüksekliklerini kullanır. Köprü bunu ayak konumlarından düzeltir; gerçek robotta M1/M4 zemin referansını vermeli. H'nin kendisinin projede iki tanımı var (sıfır poz 85.4 mm, M4 duruşu 76.6 mm): ekip birini seçmeli.
6. **Kamera kalibre değil.** İç parametreler (odak 300 px) varsayım. Gerçek mesafede işaret doğruluğu denenmedi; tek test resmi sentetik.
7. **ToF yüzeyleri.** Uçuş süresi sensörleri cam, mat siyah ve çok parlak yüzeylerde ve parlak güneşte zorlanır. Manual arenayı mat, açık renkli yüzeylerle sınırlar.
8. **Filtre gecikmesi.** 3 örneklik medyan ani bir değişimin 2 örnek geç görünmesine yol açar.
9. **Titreşim.** Yönelim filtresi temiz veriyle denendi. Gerçek yürüyüş titreşim ekler; 7.8 - 11.8 m/s^2 kapısı yardım eder, ama zaman sabiti (0.35 s) hareket eden robotta ayarlanmadı.

## Simülasyonun sınırları (hoca söylemeden sen söyle)
- MuJoCo ToF ışınları ince çizgilerdir, gerçek sensörün 25 derecelik konisi vardır.
- Simüle IMU mükemmeldir (gürültü yok, bias yok).
- Algılama mesajını M4'ün davranışı henüz kullanmıyor; labirent demosu kendi idealleştirilmiş üç mesafesini kullanıyor.

---------------------------------------------------------------------------------------------------

# BÖLÜM D: BİR HOCANIN SORABİLECEĞİ SORULAR (cevaplarıyla)

**S1. Modülün tam olarak nedir ve demon neyi kanıtlıyor?**
M3 ham ToF, IMU ve kamera verisini gerçeklere çevirir: önde ne var, duvarlar nerede, gövde ne kadar eğik, hedef işareti nerede. Demo, robot olmadan dört sözün her birinin tek başına çalıştığını kanıtlar: eğim ve ters dönme, engel sınıfları, duvar mesafesi ve açısı, işaret konumu. Ayrıca aynı kodun M5'in köprüsüne bağlı tam uygulamanın içinde çalıştığını gösterir.

**S2. Neden tamamlayıcı filtre, neden yalnızca ivmeölçer ya da yalnızca jiroskop değil?**
İvmeölçer ortalamada doğrudur ama gürültülüdür ve hızlanmadan etkilenir (yürüyüş onu sarsar). Jiroskop pürüzsüzdür ama küçük bir hatayı yavaş bir kaymaya dönüştürür. Tamamlayıcı filtre hızlı kısmı jiroskoptan, yavaş kısmı yer çekiminden alır. Birkaç satır aritmetiktir, ESP32'ye uygundur ve matris kütüphanesi gerektirmez. Kalman filtresi aynı işi daha fazla ayarla yapar.

**S3. Neden roll ve pitch'i doğrudan değil de "up" vektörünü izliyorsun?**
Açı olarak roll ve pitch'in tekillikleri vardır ve sarılırlar (pitch 90 derecede roll tanımsızdır). Up vektörü her zaman tanımlıdır; roll, pitch ve ters dönme testi hepsi ondan çıkar. Ters dönme bayrağının her açıda çalışmasının nedeni budur.

**S4. Histerezis ne işe yarar?**
Sınırda sinyal titrer. Tek eşikle bayrak açılıp kapanır. İki eşikle (açmak için 120 derece, kapatmak için 100) bir kez değişir ve kalır. M4'ün kendini doğrultması ve M2'nin güvenlik mantığı kararlı bir bayrağa ihtiyaç duyar.

**S5. İvmeölçerin uzunluğu yaklaşık 1 g değilken neden yok sayıyorsun?**
Durgunken ivmeölçer uzunluğu yer çekimine (9.81 m/s^2) eşittir. Çok fazla ya da az okuyorsa robot hızlanıyor ya da bir şeye çarpıyordur ve yön yer çekimi değildir. Kullanırsam kestirim eğilir. 7.8 ile 11.8 m/s^2 arasını kabul ediyorum.

**S6. Robot bir basamağın tırmanılabilir olduğuna nasıl karar verir?**
Alçak ışın yakın bir yüzey görür. 30 derece aşağı bakan ışın basamağa çarpar; okumasından `z - d sin(a)` yüksekliğini hesaplarım (gövde pitch'i açıya eklenir). Yüksek ışın 1 L içinde bir şey görmüyorsa ve yükseklik H'nin en çok %30'u ise sınıf `climb_candidate` olur. Proje sözü budur (%30 H tırman). Yakındaki diğer her şey `go_around`.

**S7. Neden "tırmanılabilir" değil de yalnızca "aday"?**
Tek ışın genişliği ya da derinliği ölçemez. İnce bir direk ile geniş bir basamak aynı görünür. Karar, birkaç konumdan bakabilen M4'ün davranışına ya da operatöre aittir.

**S8. Neden üç okumanın medyanı?**
ToF sensörleri ara sıra yanlış değer verir. Medyan bir sapmayı siler ve yalnızca iki örnek gecikme getirir. Ortalama sapmayı sonuca yayar.

**S9. İki mesafe okumasından açı ve mesafe nasıl çıkar?**
Her okuma duvarda bir nokta verir (sensör konumu artı yan eksen boyunca okuma). İki nokta bir doğru yapar. Doğrunun eğimi açıdır; gövde merkezinden doğruya dik uzaklık mesafedir. Duvar eğikse dik uzaklık tek bir okumadan küçüktür.

**S10. Duvar açısı ne kadar doğru?**
Yaklaşık `atan(sensör hatası / aralık)`. VL53L0X (+-3 mm) ve 10 cm aralıkla yaklaşık +-1.7 derece; 20 cm ile yaklaşık +-0.9. Formülü bilgisayarda 63 geometride kontrol ettim. Donanımda ölçmedim.

**S11. İşaretin konumu resimden nasıl çıkar?**
OpenCV ArUco karesinin dört köşesini bulur. Gerçek kenar uzunluğu (8 cm) ve kamera kalibrasyonu bilindiği için `solvePnP` işaretin kamera çerçevesindeki 3B konumunu hesaplar. Sabit bir dönüşüm ve kameranın gövdedeki yeri gövde çerçevesindeki konumu verir; oradan bearing ve range'i hesaplarım.

**S12. Kamera ya da bir sensör bozulursa ne olur?**
Eksik ya da geçersiz veri `unknown` ya da `null` olur; M3 asla tahmin etmez. Telemetri bir saniye susarsa tüm algılama `unknown` olur. Ters durumda da ışınlar yanlış yöne baktığı için ahead ve walls `unknown` olur.

**S13. M3'ün diğer modüllerle uyumlu olduğunu nereden biliyorsun?**
Ortak sözleşme (`protocol.h`, `conventions.md`) kodla kontrol edilir: `../integration/tests/test_contract.py` M3'ün sensör yuvalarının M1'in yaml'ında yazan yerde olduğunu, `ahead.kind` değerlerinin üzerinde anlaşılan küme olduğunu ve algılama mesajında M4 ve M5'in okuduğu alanların bulunduğunu kontrol eder. C++ yönelim kodu ve Python kopyası birbirine karşı test edilir.

**S14. Tasarımda neyin yanlış olduğunu buldun?**
M1'in `front_low` sensörü 44.6 mm'de ve H'nin %30'u 35 mm; yani %30'luk bir basamak ışının altından geçebilir. Ayrıca proje H'yi iki türlü tanımlıyor (sıfır poz ve M4'ün duruşu). M3 bunu köprüde telafi eder, ama ekip anlaşmalı. Ve PR #2'nin köprü döngüsü yanlış alan adlarını okuyordu; `m3_bridge.py` bunu düzeltir.

**S15. Bu gerçek donanım mı?**
Hayır. Her şey bilgisayarda ya da simülasyonda çalışır; ESP32 sketch'leri derlenir ama bir kartta çalıştırılmadı. README hangi parçaların nasıl kontrol edildiğini söyler.

---------------------------------------------------------------------------------------------------

# BÖLÜM E: NASIL ÖĞRENİLİR (yaklaşık 4 saat)
1. `DEMO_GUIDE.md` ile dört demoyu çalıştır (30 dk). Önce izle, sonra oku.
2. `orientation.h`'yi oku (45 dk). Bir telefonu ya da IMU'yu elinde eğ ve bakmadan önce roll, pitch ve bayrağı tahmin et.
3. `terrain.py` içindeki `update`'i oku (45 dk). Robotu yandan, üç ışın ve bir basamakla kağıda çiz: 10 cm, 20 cm, 30 cm'de hangi sınıfı alırsın?
4. `Terrain.wall`'u oku (20 dk). Aralık 0.10 m, okumalar 304 ve 296 mm ile bir örneği elle çöz (açı `atan(8/100)`, yaklaşık 4.6 derece).
5. `vision.py`'yi oku ve 0.40 m'lik işaret hesabını yeniden yap (30 dk).
6. `m3_bridge.py`'yi ve üç köprü testini oku (30 dk). Yanlış yükseklikte düz zeminin neden uçurum göründüğünü anlat.
7. Bilerek bir şeyi boz ve hatayı oku: medyanı ortalamaya çevir, duvar işaretini ters çevir, 1 g kapısını kaldır (30 dk).
8. Bölüm D'yi kendi sözlerinle sesli çalış (45 dk).

# BÖLÜM F: SÖZLÜK
- **ToF**: uçuş süresi mesafe sensörü (VL53L0X). **FOV**: görüş alanı (25 derecelik koni). **Yuva (slot)**: bir ToF sensörünün sabit numarası (0'dan 6'ya).
- **IMU**: eylemsizlik ölçüm birimi (MPU6050): ivmeölçer + jiroskop. **Roll / pitch**: yana / öne-arkaya eğim. **Yaw**: yön (M3 ölçmez).
- **Tamamlayıcı filtre**: hızlı sinyal bir sensörden, yavaş sinyal diğerinden. **Bias**: durgun jiroskopun sabit hatası. **Histerezis**: bayrak titremesin diye iki eşik.
- **Medyan**: bir listenin ortadaki değeri. **Menzil dışı**: sensör azami mesafe içinde bir şey görmüyor. **Geçersiz**: okuma yok.
- **H / L**: duruş yüksekliği / gövde boyu. **Aday**: ikinci bir görüşe ihtiyacı olan tahmin.
- **ArUco**: ID'si olan kare işaret. **PnP (Perspective-n-Point)**: resimdeki bilinen noktalardan bir nesnenin 3B konumunu bulmak. **İç parametreler (intrinsics)**: kameranın odak uzaklığı ve merkezi (piksel).
- **Gövde çerçevesi**: x ileri, y sol, z yukarı, başlangıç gövde merkezi. **Telemetri**: robotun laptop'a raporu. **Konu (topic)**: WebSocket üzerinde adlandırılmış mesaj kanalı (`perception`).
- **Stub**: testte gerçek kütüphanenin yerine geçen küçük sahte dosya (Arduino başlıkları).
