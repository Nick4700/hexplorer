# M5 sunum rehberi (yaklaşık 10 dakika)

Her şey simülasyon, robot yok. Terminali `m5-demo/` klasöründe aç. Hazırlığı sunumdan önce bir kez yap.

## Hazırlık
```
.venv/bin/python -m pytest          # "33 passed" demeli
.venv/bin/python demo/hexplorer_app.py   # uygulama penceresi açılır
```
Yedek: pencere sorun çıkarırsa `--browser` ile aynı uygulama tarayıcıda açılır.

## Ekranın düzeni
- **Üst çubuk:** robotun durumu (IDLE / ARMED / WALKING / STOPPED), bağlantı, batarya. Sağda kırmızı **STOP**.
- **Sol panel:** Control (Arm, Remote/Autonomous, yön tuşları, Stand/Crouch/Sit) ve Gait (Tripod/Wave + 4 kaydırıcı).
- **Orta:** 3D ikiz ve kamera.
- **Alt:** 5 grafik (Joint angles, Foot paths, Gait phase, Roll & pitch, Voltage & current) ve **Link** kartı
  (telemetri Hz, komut Hz, gecikme, ikiz Hz, komut kaynağı, kayıt).

## Tek cümlelik hikâye
"M5 operatörün tarafı: robota giden tek kapı olan bridge, canlı dashboard ve 3D ikiz, kayıt/tekrar oynatma ve
gerçek protokolü konuşan sanal robotlar. Sanal robotu gerçek robotla değiştirince bridge'in üstünde hiçbir şey
değişmiyor."

## 1. Mimari (1 dk)
- Robot ↔ bridge: UDP 4210 (komut, 20 Hz) ve 4211 (telemetri, 50 Hz). Paketler git'teki `protocol.h`'nin aynısı.
- Bridge ↔ programlar: WebSocket 8765 üzerinden JSON konular.
- Sanal robot da gerçek UDP portlarını kullanıyor, yani dashboard aradaki farkı bilmiyor.
- Bütün sayılar git'ten okunuyor: geometry.yaml v1 (M4 ile aynı dosya), `conventions.md`'deki bacak sırası
  (L1 R1 L2 R2 L3 R3), `config/`.

## 2. Yürüyüş, ikiz ve grafikler, P1 + P2 (2 dk)
1. **Arm**'a bas. Robot sıfır pozda durur (conventions.md: H burada tanımlı).
2. Step height 20 mm'de başlar. Uygulama bunu geometry.yaml'dan hesaplıyor; config'deki 30 mm bacaklara fazla, 3. adıma bak.
   Bu ayarlarla düz, çapraz, geri ve yerinde dönerek sürüşte hiç uyarı çıkmaz.
3. **W** tuşunu basılı tut: tripod yürüyüş. Üst çubukta durum **WALKING · REMOTE** olur.
4. Link kartında `3D twin 25 Hz ✓` görünür (söz ≥ 5 Hz).
5. Beş grafiği tek tek göster. Ayak yolunda yan görünüşteki yarım elips adım yüksekliği kadar kalkar.
6. Söyle: "Açıları M4'ün gerçek C IK kodu üretiyor; ikiz M1'in URDF'si, geometry.yaml'dan üretilmiş."

## 3. Canlı parametreler, P3 (1.5 dk)
- **Wave**'e bas: Gait phase grafiğinde bacaklar arkadan öne teker teker kalkar.
- **Step length**, **Speed**, **Body height**: etkisi ikizde ve grafiklerde görülür.
- **Step height**'ı 40 mm'ye çıkar: sol panelde sarı not çıkar ("the robot makes the steps smaller, lifts about 24 mm").
  Söyle: "Robot bacakların yapamayacağı bir pozu hiç göndermiyor. Her isteği M4'ün IK'sıyla bütün adım boyunca kontrol
  ediyor, sığmıyorsa adımı küçültüyor ve bunu raporluyor (kural 5: robot sınırlar). Config'deki 30 mm varsayılanı v1
  bacaklarına fazla, bu M4'ün bulgusu." Sonra 20 mm'ye geri al.

## 4. Kontrol, modlar ve güvenlik, P4 (2 dk)
Ayrı bir terminalde: `.venv/bin/python demo/auto_stub.py` (M4'ün davranış programının yerine geçen basit bir program).
1. **Autonomous**'a bas: yön tuşları kilitlenir, Link kartında komut kaynağı "behavior" olur, robot kendi yürür.
2. **STOP** (ya da Space): durum anında **STOPPED** olur ve kırmızı bant çıkar. Söyle: "Stop her modda ve her
   kaynaktan geçer, bir sonraki tick'i beklemez. Test 0.2 saniyenin altında olduğunu kontrol ediyor."
3. **Clear stop**, sonra **Arm**. **Remote**'a dön.
4. Gamepad varsa: sol çubukla sür. A = arm, B = stop, Y = mod.
5. Watchdog: bridge ölünce robot 1 s içinde kendini durduruyor (`test_watchdog_stops_robot_when_bridge_dies`).

## 5. Video, P5 (1 dk)
Kamera kartının altındaki değerleri sayfa kendisi ölçüyor: `320×240 ✓ · 15 fps ✓ · delay ~5 ms ✓`. Test akışı
ESP32-CAM ile aynı MJPEG formatında. Gerçek kamera için "stream URL" kısmına `http://hexcam.local:81/stream` yaz.

## 6. Kayıt ve tekrar oynatma, S4 (1 dk)
Link kartında "Recording ● … packets" yazar; bridge her paketi `data/recordings/` klasörüne kaydediyor. Uygulamayı
kapat ve `demo/hexplorer_app.py --robot replay` ile aç: son oturum robot yerine oynar. Söyle: "Robotsuz hata ayıklama
böyle yapılıyor."

## 7. Testler (30 sn)
`.venv/bin/python -m pytest -v`: 33 test. Öne çıkanlar:
- `protocol.h` gerçek C++ derleyicisiyle derleniyor ve her alanın ofseti Python tarafıyla karşılaştırılıyor (kural 9).
- Bacak sırası `conventions.md` ve `calibration.yaml` ile karşılaştırılıyor.
- M4'ün geometry.yaml kopyası M1'inkiyle bayt bayt aynı mı, ona bakılıyor.

## P6 (MuJoCo) sorulursa
"Fizik simülasyonu M4'ün demosunda: aynı gait kodu MuJoCo'da yürüyor, basamak çıkıyor, labirent planını yürüyor.
Bir sonraki adım o robotu da bu UDP protokolünün arkasına koymak (üçüncü sanal robot)."

## Gelebilecek sorular
- **Neden uygulama, web değil mi?** Kod web teknolojisi (three.js, uPlot). Pencere işletim sisteminin kendi web
  motoru (pywebview): Windows'ta WebView2, Mac'te WebKit, Linux'ta GTK/Qt. Aynı kod her yerde çalışıyor.
- **İkiz neden "commanded" açı gösteriyor?** Servolar açık çevrim, ölçülen açı yok. Belgede böyle söz verildi.
- **Çapraz sürerken adım neden kısalıyor?** 40 mm adımla dönerken bacaklar sınıra çıkıyor (M4'ün bulgusu). Robot
  virajda adımı ve dönüşü birlikte kısaltıyor; bu normal davranış, o yüzden uyarı vermiyor.
- **İkiz neden akıcı, telemetri 25 Hz değil mi?** Sayfa iki rapor arasında ikizi yumuşakça kaydırıyor (yaklaşık 40 ms
  gecikme). Sadece robotun bildirdiği pozlar gösteriliyor.
- **Paket kaybolursa?** Her komut tam durumu taşıyor; bir sonraki paket düzeltir. Tek seferlik eylemlerde sayaç var:
  stop 10 paket boyunca tekrar gelse de bir kez çalışır (test var).
- **Belgeyle git çelişirse?** Git geçerli. Örnek: belgede MG996R/3S, git'te MG90S/2S. Git'in kendi içindeki
  çelişkiler README'de "Open points" altında listeli (batarya config'i 3S, varsayılan adım yüksekliği 30 mm).
- **Gerçek robota geçiş?** `--robot none --robot-host hexplorer.local`. Bridge'in üstünde hiçbir şey değişmez.