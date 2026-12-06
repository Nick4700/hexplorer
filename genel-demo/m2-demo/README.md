# M2 firmware: ana ESP32 yazilimi

`firmware/` klasorunun (ESP32 DevKit, PlatformIO, Arduino-ESP32, C++17) calisan bir ilk surumu. Bu klasor ana reponun duzenini izler:
`firmware/` (src, test, Makefile, platformio.ini), `tools/gen_tables.py`, `interfaces/`, `config/`, `geometry/` (M1 yaml + referans kinematik),
`laptop/common/hexproto.py` (protokolun Python aynasi, sahte kopru icin) ve `firmware/src/estimation/orientation.h` (M3'un dosyasinin kopyasi).
**Tek basina calisir**: baska modul gerekmez. Hepsi: `./run_tests.sh`.

Spec: M2 P1 servo cikisi, P2 telemetri, P3 baglanti kopunca <= 1 s'de duruş, P4 OE e-stop + pil. P5 (kamera) `firmware-cam/`, burada yok.

**Durum:** cekirdek (haberlesme, durum makinesi, guvenlik, servo cikisi) bilgisayarda tam test edildi ve M5'in gercek
kopru koduyla uctan uca calisti. ESP32'ye ozgu katman (`src/esp32/`) yalnizca Arduino taklit basliklariyla **derlendi**:
gercek karta yuklenmedi, gercek PCA9685, VL53L0X, MPU6050, INA226 ile denenmedi.

## Yapi

```
firmware/src/
  hal/        hal.h (donanim arayuzu), servo_out.* (aci -> darbe, eklem sinirlari, bagli femur/tibia tablosu)
  comms/      comms.* (UDP paket dogrulama, sinirlama, "yalnizca en yeni komut"), seqlock.h (iki cekirdek arasi devir)
  fsm/        controller.* (kontrol dongusu + durum makinesi: boot, idle, armed, active, fault, estop)
  safety/     safety.* (pil izleme, e-stop girisi), faults.h (hata bitleri)
  motion/     motion.h (M4 kutuphanesinin giris noktasi + gecici StubMotion)
  generated/  hex_tables.h  <- ../tools/gen_tables.py uretir, elle duzenlenmez (git'e girmez: make kendisi uretir)
  estimation/ orientation.h (M3'un dosyasi, kopya)
  esp32/      hal_esp32.cpp (PCA9685, VL53L0X, MPU6050, INA226), udp_link.cpp (Wi-Fi + UDP, cekirdek 0), main.cpp, pins.h
  host/       mock_hal.*, sim_main.cpp (ayni cekirdek UDP sunucusu olarak, sahte donanimla)
tools/gen_tables.py   calibration.yaml + geometry.yaml + config/ + M1'in referans kinematigi -> hex_tables.h (M4'un C IK'siyle ayni sonuc, 2e-16 icinde)
firmware/test/        test_core.cpp (C++ birim testleri), test_firmware_udp.py (UDP uctan uca, sahte kopruyle), stubs/ (Arduino taklit basliklari)
```

## Nasil calisir (manual 6.1, M2 8)

- **Iki cekirdek.** Cekirdek 1: kontrol gorevi, 50 Hz. Cekirdek 0: Wi-Fi ve UDP; kontrol gorevine yalnizca *en yeni*
  komutu verir (`SeqLock`), telemetri aninin fotografini okur. Wi-Fi gecikmesi servolara ulasamaz.
- **Bir tick:** en yeni komut -> durum makinesi -> hareket adimi -> eklem sinirlari -> hiz siniri -> **servo yazimi** ->
  sensor okuma (IMU her tick, 7 ToF ve guc olcumu sirayla biri) -> telemetri. Servo yazimi her zaman sensorlerden once
  (testle denetlenir). ToF her 8 tick'te bir (~6 Hz).
- **Durum makinesi.** `idle`: OE kapali, hicbir kanalda darbe yok. `armed`: servolar durus pozuna gider (once darbeler,
  **bir tick sonra** OE), 0.5 s oturur. `active`: hareket kutuphanesi calisir. `estop` ve `fault`: OE kapali, darbe yok.
- **Baglanti kopmasi (P3).** 0.5 s (`config/network.yaml`) gecerli komut yoksa: `comm_lost` bayragi, hareket kutuphanesine
  `stop` verilir, eklemler en cok 5 rad/s hizla durus pozuna gider. Robot **armed kalir**, servolar durus pozunu tutar;
  sonraki gecerli komut kaldigi yerden devam ettirir (Wi-Fi titremesi yeniden arm istemez). Ayni kod uzaktan ve otonom
  modda gecerlidir. En kotu pozdan olculen sure: 760 ms (birim testi), uctan uca 549 ms. Sinir 1000 ms.
- **E-stop.** Uc yol, hepsi OE'yi kapatir ve servo darbelerini keser: fiziksel dugme (GPIO4, 3 tick filtre),
  panodaki e-stop (= `stop` eylemi, yeni sayaçla; M5'in sozlesmesi), pil kesilmesi (`fault`). `estop` kendiliginden cikmaz:
  kopru `armed = 0` gonderince `idle` olur; dugme basiliyken cikilmaz. Pil kesilmesi yeniden baslatmaya kadar kilitli.
- **Pil.** INA226 gerilimi 2 s'lik suzgecten gecer (servo yukunde dusen gerilim yanlis alarm vermesin). Uyari: LED/buzzer yanip
  soner, `battery_state` 1; gerilim esigin 0.2 V ustune cikinca temizlenir. Kesme: kilitli.
- **Eksik donanim.** Acilista bulunamayan sensor hata bayragi olur, o ozellik kapanir, robot calismaya devam eder
  (IMU yok: egim/ters-donme yok; INA226 yok: pil kesmesi yok, donanim buzzer'i yine calisir; ToF yok: o slot 0xFFFF).
  PCA9685 yoksa `fault`: arm edilemez.
- **Kalibrasyon paketi.** Yalnizca `idle`'da kabul edilir: tek servo ham aciya gider, 3 s tutulur, sonra birakilir.
  `armed`/`active`'de yok sayilir.
- **Paket dogrulama (kural 3 ve 5).** Sihirli sayi, surum, tur, tam uzunluk; NaN/sonsuz, gecersiz enum -> paket atilir.
  Sayilar `config/gait_params.yaml` araliklarina kirpilir. Eski ya da tekrarlanan `seq` atilir; baglanti koptuktan sonra
  `seq` yeniden baslayabilir (kopru yeniden baslatilmis olabilir).

## Hata bitleri (`safety/faults.h`)

Bit 0-6: M5 demosunun onerisi, **degistirilmeden** kullanildi (`comm_lost`, `joint_limit`, `battery_warning`,
`battery_cutoff`, `estop`, `ik_unreachable`, `limited`). Bit 7-10 M2'nin eklemesi: `imu_missing`, `power_missing`,
`tof_missing`, `servo_driver`. M5'in `hexproto.py` `FAULTS` sozlugunde bit 7-10 yok: panoda isimsiz gorunur. **Anlasilmali,
sonra `protocol.h`'ye tasinmali.**

## Calistir (bilgisayarda, donanimsiz)

```
PY=~/venvs/genel-demo/bin/python ./run_tests.sh                 # tum M2 testleri, tek basina (~20 s)
cd firmware && make test                                        # yalnizca C++ birim testleri
cd firmware && make build/m2_sim && build/m2_sim --vbat-script "0:8.2,2:7.0,8:6.3"   # tek basina, hata enjeksiyonlu
# diger modullerle birlikte (../integration icinden):
cd ../integration && python genel_demo.py --robot firmware     # uygulama, robot yerine M2 firmware cekirdegi
cd ../integration && python genel_demo.py test-m2-bridge       # M5'in GERCEK koprusuyle ayni testler
```

`m2_sim` secenekleri: `--port`, `--tele-port`, `--no-pca`, `--no-imu`, `--no-ina`, `--vbat-script sn:volt,...`.

Testler:
- `make test`: 781 kontrol (kalibrasyon matematigi, eklem sinirlari ve bagli tablo, paket dogrulama, seq/yeniden esleme,
  SeqLock iki is parcaciginda yirtilmiyor, durum gecisleri, arm sirasi, baglanti kopmasi en kotu pozdan, pil ve filtre, e-stop
  her durumdan, kalibrasyon, tick sirasi, sensor siralamasi, telemetri icerigi, eksik donanim).
- `firmware/test/test_firmware_udp.py`: tablo guncel mi; ESP32 kaynaklari `-Werror` ile derleniyor; telemetri/komut boyutlari Python
  yansimasiyla ayni; **sahte kopru** (80 satir, ayni UDP paketleri; M5'in gercek koprusuyle ayni testler `integration/` icinde) ile: telemetri 50 Hz, komut 20 Hz, arm, yurume, baglanti kopmasi <1 s ve
  devam, panodaki e-stop 31 ms'de, 400 bozuk paket (rastgele, kesik, uzun, NaN) robotu bozmuyor, pil uyarisi ve kesme,
  eksik sensorler, eksik servo surucusu.

## Gercek karta yuklerken

1. `lib_deps`'teki kutuphaneler PlatformIO tarafindan inecek. `firmware/src/esp32/pins.h` GPIO numaralari **onerilmis**: `electrical/`
   yalnizca I2C hatti ve adresleri belirliyor. M1'in kablo duzeniyle onaylanmali. OE hattina 10k pull-up sart (acilista servolar kapali kalsin).
2. Wi-Fi: `firmware/src/esp32/secrets.h` olustur (`#define WIFI_SSID "..."`, `#define WIFI_PASS "..."`); git'e koyma.
3. **Ilk acilista robot hareketsiz, bacaklar havada ve servo guc hatti kapali** olsun. Once `idle`'da servo 0'a kalibrasyon paketi,
   sonra tek bacak. `calibration.yaml` su an yer tutucu (offset 0, yon +1): her servo sifir poz aparatinda olculup doldurulmali,
   sonra `python tools/gen_tables.py` (bu klasorden).
4. Gercek hareket icin `StubMotion` yerine M4'un kutuphanesi baglanmali (`HexMotion::step`). M4'un su an C'de yalnizca IK/FK'si var;
   yuruyus Python'da. Stub durus pozunda durur, hareket komutunda tum femurleri +-0.2 rad salar (sadece tezgah testi).
5. INA226 sont direnci `kShuntOhm = 2 mOhm` **tahmin** (M1 henuz belirlemedi). VL53L0X'ler her acilista XSHUT ile sirayla adreslenir.

## M1, M4, M5, M3 ekibine iletilecekler

1. **Pil: 2S (karar 2026-12-06; `config/battery.yaml` artik 2S: 8.4 / 7.2 / 6.8 V).** Eski soru: 2S mi 3S mi? `geometry.yaml` v1 (M4'un kopyasi) 2S ve MG90S, main'deki `config/battery.yaml` 3S diyor. Eşikler hucre basina
   ayni (uyari 3.6 V, kesme 3.4 V); uretec `--cells 2` ile 7.2 / 6.8 V uretiyor. **6 V'luk servo regulatoru icin 6.8 V kesme payi dar:**
   bir buck'in 6.0-6.5 V'u tutabilmesi icin ~0.5 V pay gerekir. M1 regulator ve pil secimini birlikte gozden gecirmeli.
2. **Servo: MG90S mi MG996R mi?** `calibration.yaml` (M2) 500-2500 us ve 180 derece varsayiyor; ikisi icin de makul ama gercek uc
   noktalar olculmeli. v1 geometri yaml'i MG90S diyor, main dokumanlari MG996R.
3. **M5: `stop` eylemi = e-stop** (robot `estop` durumunda kilitli, OE kapali, bacaklar sarkar). Bu M5'in virtual_robot davranisi;
   firmware ayni yorumu yapar. Eger "dur ama ayakta kal" istenirse ayri bir eylem gerekir: `HEX_ACTION_STOP` iki isi birden yapamaz.
4. **Ortak hata bitleri** (yukarida): 7-10 `protocol.h` ve `hexproto.py`'ye eklenmeli.
5. **M4:** `step` giris noktasi `(komut, dt, stop) -> 18 aci + ayak konumu + faz + swing_mask`. Kutuphane C++17 ve Arduino'suz olmali
   (kural 8). Firmware her tick'te sonucu eklem sinirlarindan ve 5 rad/s hiz sinirindan gecirir; sinira takilirsa `joint_limit` bayragi 1 s yanar.
6. **M3:** `orientation.h` aynen kullanildi. Telemetride `yaw` hep 0: M3'un tahmincisi yalnizca roll, pitch ve ters-donme veriyor.
7. **Yok / yapilmadi:** `firmware-cam/` (kamera, P5), ToF refleksi (`HEX_FEAT_TOF_REFLEX`) ve IMU ile seviyeleme (`HEX_FEAT_LEVELING`)
   (ikisi hareket kutuphanesinin isi), OTA, `yaw`.
