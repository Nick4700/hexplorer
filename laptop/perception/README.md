# Hexplorer M3 — Perception

Kapsam: Design Manual §5.3, §5.7, §6, §9 (M3), §10–12.

| Dosya | Görev |
|---|---|
| `firmware/src/estimation/orientation.h` | ESP32 üzerinde MPU6050 örneklerinden roll, pitch ve ters dönme bayrağı |
| `laptop/perception/terrain.py` | Yedi ToF okumasından ön engel sınıfı, basamak ve yan duvar kestirimi |
| `laptop/perception/vision.py` | ArUco ID ve işaret merkezinin gövde koordinatlarındaki konumu |
| `laptop/perception/orientation.py` | `orientation.h` algoritmasının bağımsız laptop testi için Python eşleniği |
| `laptop/perception/config.py` | `geometry.example.yaml`, M1 `geometry/geometry.yaml` ve `interfaces/geometry.yaml` yükleyici |
| `laptop/perception/adapters.py` | M3 JSON, `protocol.h` (`tof_mm`, `roll`/`pitch`, `0/1`) ve MuJoCo CSV adaptörleri |
| `laptop/perception/pipeline.py` | ToF + IMU/attitude + ArUco girdilerini birleştiren `PerceptionPipeline` |
| `laptop/perception/__main__.py` | WebSocket köprüsü ve bağımsız CLI (`--once`, `--stdin`, `--replay`, `--vision-only`) |
| `config/perception.yaml` | M1 `geometry/geometry.yaml` ile kullanım için M3 varsayılan kamera/tolerans ayarları |
| `tools/perception/orientation_cli.cpp` | `orientation.h` için `stdin`/CSV/`--once` C++17 CLI aracı |
| `tools/perception/generate_test_inputs.py` | Sentetik ArUco PNG, `protocol.h` JSONL, IMU+ToF JSONL ve MuJoCo CSV üreticisi |
| `laptop/tests/perception/` | Python birim testleri, köprü testi ve örnek telemetri/geometri/IMU dosyaları |
| `firmware/test/estimation/orientation_test.cpp` | C++17 yönelim birim testi |

## Kurulum ve Test (Ana Repo Kökünden)

Tüm komutlar `hexplorer/` kök dizininden çalıştırılır.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install "websockets>=13" "numpy>=1.26" "opencv-contrib-python>=4.9" "pyyaml>=6"
.\.venv\Scripts\python.exe -m unittest discover -s laptop/tests/perception -v
```

*(Alternatif olarak `uv` veya sistem Python ortamıyla `laptop/pyproject.toml` bağımlılıkları kurulabilir.)*

C++ test ve CLI derlemesi (`g++` gerekir):

```powershell
mkdir build -Force | Out-Null
g++ -std=c++17 -Wall -Wextra -Werror -pedantic firmware/test/estimation/orientation_test.cpp -o build/orientation_test.exe
g++ -std=c++17 -Wall -Wextra -Werror -pedantic tools/perception/orientation_cli.cpp -o build/orientation_cli.exe
.\build\orientation_test.exe
.\build\orientation_cli.exe laptop/tests/perception/imu.example.csv
```

C++ testi `Orientation: PASS` yazar. Python testleri 1 L ve %30 H sınırlarını, geçersiz okumaları, duvar geometrisini ve filtreyi, doğru/yanlış ArUco ID'sini, örnek MJPEG videoyu, WebSocket zaman aşımını (yalnızca `status` gelmeye devam ederse 1 sn sonra `unknown`), M1/interfaces geometri adaptasyonunu ve C++↔Python yönelim eşliğini doğrular.

## Bağımsız Çalıştırma Modları (Diğer Modüller Olmadan)

1. **Sentetik demo girdilerini üret (isteğe bağlı, bir kez):**

```powershell
.\.venv\Scripts\python.exe tools/perception/generate_test_inputs.py --out-dir build/samples
```

2. **Tek seferlik (`--once`) — ToF + isteğe bağlı görsel veya ham IMU:**

```powershell
.\.venv\Scripts\python.exe -m laptop.perception `
  --geometry laptop/tests/perception/geometry.example.yaml --once `
  --tof out_of_range,0.12,0.177,0.29,0.25,0.27,0.27 --roll 0 --pitch 0
```

3. **Akış / interaktif `stdin` (`--stdin`) — M3 JSON, `protocol.h` JSON veya `imu` JSONL:**

```powershell
'{"tof_mm":[1500,120,177,250,250,270,270],"roll":0,"pitch":0,"upside_down":0}' |
  .\.venv\Scripts\python.exe -m laptop.perception --geometry laptop/tests/perception/geometry.example.yaml --stdin
```

4. **Kayıt oynatma (`--replay`) — JSONL veya MuJoCo CSV (`geometry/python/demo_mujoco.py --csv`):**

```powershell
.\.venv\Scripts\python.exe -m laptop.perception `
  --geometry laptop/tests/perception/geometry.example.yaml `
  --replay laptop/tests/perception/telemetry.example.jsonl

.\.venv\Scripts\python.exe -m laptop.perception `
  --geometry geometry/geometry.yaml --m3-config config/perception.yaml `
  --replay build/samples/mujoco_sample.csv
```

Kayıt oynatmada `telemetry.example.jsonl` için sırasıyla `clear`, `climb_candidate`, `unknown` (ters), `crawl_candidate`, `go_around` üretilir.

> Not: M1'in placeholder `geometry/geometry.yaml` dosyasında `front_low` sensör yüksekliği (`z_floor_m > 0.3 * H`) nedeniyle `Terrain` başlatılırken `UserWarning` verir ve çalışmaya devam eder. Katı kontrol için `--strict-front-low` bayrağı kullanılabilir.

5. **Yalnızca kamera / ArUco (`--vision-only`) — PNG, video dosyası veya yerel webcam (`0`):**

```powershell
.\.venv\Scripts\python.exe -m laptop.perception `
  --geometry laptop/tests/perception/geometry.example.yaml --vision-only `
  --image build/samples/marker_id7.png

.\.venv\Scripts\python.exe -m laptop.perception `
  --geometry laptop/tests/perception/geometry.example.yaml --vision-only `
  --video 0 --allow-resize --max-frames 100
```

## M3 kararları

- ToF sırası §5.3'teki 0–6 sırasıdır. Geçerli mesafelerde son üç örneğin medyanı kullanılır. Menzil dışı ile geçersiz ölçüm ayrı tutulur. Eşik, ön sensörün yatay ölçümünde 1 L olarak uygulanır.
- Ön-alt sensör yakın bir yükselti görürse, aşağı bakan sensörün merkez ışınından yaklaşık yükseklik ve vuruş konumu hesaplanır. Tırmanma adayı için üst yol açık olmalı ve kestirilen yükseklik en fazla %30 H olmalı. Sürünme adayı için ön-alt okuma açık olmalı ve ön-üst koninin alt kenarı %60 H ve ölçüm payının üstünde kalmalı. Duvar, yüksek engel ve belirsiz engel `go_around` döndürür. Sürünme ve tırmanma çıktıları M4 için adaydır; tek bir ışın koridorun tüm genişliğini veya derinliğini ölçemez.
- Ön basamak ve kenar kestiriminde dik duruş için ölçülmüş sensör yüksekliği kullanılır. Pitch ışın açısını düzeltir. Açı yükselirse yükseklik kestirimi kapatılır. Değişen gövde yüksekliğiyle kestirim için M1/M4'ün anlık zemin referansı gerekir.
- Yan sensör çiftlerinin vuruş noktalarından duvar doğrusu bulunur. Çıktı gövde merkezinden dik uzaklık ve +x ekseninden imzalı açıdır. Ters konumda ön ve yan sonuçlar geçersizleşir.
- Yönelim filtresi jiroskopla yerçekimi ekseninin gövdeye göre dönüşünü izler ve ivmeölçerle düzeltir. Ters dönme için yaklaşık 120° giriş ve 100° çıkış histerezisi kullanılır.
- Düşen zemin bir `ledge_candidate` olarak işaretlenir. Kenar algılama §3.2 hedefidir ve menzil dışı dönüş tek başına düşüşü kanıtlamaz.

## M1, M2, M4 ve M5 entegrasyonu

1. M1 gerçek `H`, `L` ve sensör pozlarını `geometry/geometry.yaml` (veya `interfaces/geometry.yaml`) dosyasına sağlar. `laptop/tests/perception/geometry.example.yaml` yalnızca test örneğidir. Gerçek kamera için akış çözünürlüğünde iç kalibrasyon, distorsiyon, optik eksenden gövdeye dönüşüm, ölçülmüş ArUco kenarı, sözlük ve ID `config/perception.yaml` içine girilir.
2. M2, `Orientation::update` metoduna yeni gövde eksenli örnek verir (m/s², rad/s, saniye). Fonksiyon aynı döngüde M4 seviyeleme ve ters dönme mantığına roll, pitch ve bayrak sağlar. Dönüş `false` ise o örnek yayımlanmamalıdır. Kestirici I²C işlemi başlatmaz.
3. Manuel §10.3 WebSocket köprü akışında giriş hem M3 şemasını (`tof_m`, `roll_rad`, `pitch_rad`, `upside_down`) hem `protocol.h` alanlarını (`tof_mm`, `roll`, `pitch`) adaptör katmanıyla destekler. Yayın `{"topic":"perception","data":{...}}` biçimindedir; `marker.position_body_m` bileşenleri x ileri, y sol, z yukarıdır.
4. Canlı çalışma komutu:

```powershell
.\.venv\Scripts\python.exe -m laptop.perception `
  --geometry geometry/geometry.yaml --m3-config config/perception.yaml `
  --bridge ws://localhost:8765 --camera http://hexcam.local:81/stream
```

## Robot üzerinde doğrulama

Düz zeminde ve manuel §5.7'deki mat, açık renkli yüzeylerle başla. Ön duvarı, %30 H ve üstündeki basamağı, geçilebilir üst engeli 1 L çevresinde ölçerek `ahead` çıktısıyla karşılaştır. İki yanda duvarı bilinen mesafe ve açılara getir. Robot dikken, eğikken ve tersken M2 telemetrisindeki roll, pitch ve ters bayrağına bak. İşareti bilinen konumlara yerleştirip `position_body_m` çıktısını ölçümle karşılaştır. M2'nin döngü zamanlaması telemetrisinden ToF okuması sırasında servo güncellemelerini kontrol et.
