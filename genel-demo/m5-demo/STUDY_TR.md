# Çalışma notları: M5 simülasyon, köprü (bridge) ve dashboard (ayrıntılı)

İngilizce sürüm: `STUDY.md`. Demo senaryosu: `DEMO_GUIDE.md` (ve Mehmet'in özgün `DEMO_GUIDE_TR.md` dosyası). Kod özeti: `README.md`.

Bu dosya nasıl kullanılır: Bölüm A fikirleri anlatır, Bölüm B kodu dosya dosya gezer, Bölüm C sonuçlar ve dürüst
sınırlardır, Bölüm D bir hocanın sorabileceği soruları cevaplarıyla verir, Bölüm E öğrenme planı, Bölüm F sözlüktür.
A'dan C'ye bir kez oku, sonra D'yi sesli olarak çalış. Sayılar bu bilgisayarda `genel-demo/` içindeki kodla ölçüldü;
kontrol etmek için `DEMO_GUIDE.md` içindeki komutları yeniden çalıştır.

Bu klasördeki M5 kodu Mehmet'in PR #1'idir, değiştirilmeden kopyalandı (tek değişiklik: `requirements.txt`'e `numpy` eklendi).
Bu çalışma dosyaları yalnızca dokümandır. Fizik robotu (`../integration/mujoco_robot.py`) ve modüller arası testler (`../tests/`)
M4 tarafından M5'in etrafına eklendi, M5'in kodunu değiştirmez.

---------------------------------------------------------------------------------------------------

# BÖLÜM A: FİKİRLER

## A1. M5 nedir ve demo neyi kanıtlar
M5, Hexplorer altı ayaklı robotunun **operatör tarafıdır**: robotla konuşan ve ne yaptığını gösteren, laptop'taki her şey.
Henüz robot olmadığı için M5 ayrıca gerçek protokolü konuşan **sanal robotlar** sağlar. Altı söz:

| Söz | Anlamı | Nerede |
|---|---|---|
| P1 | 3B ikiz en az 5 Hz, 18 eklem açısının hepsi | `dashboard/twin.js` |
| P2 | En az 5 canlı grafik | `dashboard/app.js`, `index.html` |
| P3 | Beş yürüyüş parametresi, canlı | `bridge.py` `set_params`, kaydırıcılar |
| P4 | Gamepad ya da GUI kontrolü; uzaktan ve otonom mod; her zaman çalışan bir stop | `bridge.py` hakemlik, `app.js` |
| P5 | En az 320 x 240, 10 fps ve üstü, gecikme 1 s altı video | `dashboard/video.js` |
| P6 | MuJoCo robotu ve labirent döngüsü | `../integration/mujoco_robot.py` (fizik robotu); labirent döngüsü hâlâ M4'ün kendi betiği |

Demo, yalnızca simülasyonda, operatör zincirinin baştan sona çalıştığını kanıtlar: dashboard, köprü, protokol, robot. Ve sanal robotu daha sonra gerçeğiyle, köprünün üstündeki hiçbir şeyi değiştirmeden değiştirebileceğini gösterir.

## A2. Mimari tek resimde
```
                        WebSocket JSON, port 8765                 UDP, 4210 (komut, 20 Hz) ve 4211 (telemetri, 50 Hz)
 dashboard / programlar <------------------------->   KÖPRÜ    <------------------------------------------------>   robot
 (tarayıcı penceresi)     konular: telemetry, status,   (tek geçit)                                     (sanal: kinematik, MuJoCo, M2 firmware çekirdeği;
                          cmd_remote, cmd_auto,                                                          sonra: gerçek ESP32)
                          params, mode, perception
 kamera:  ESP32-CAM  --HTTP MJPEG, port 81-->  dashboard video paneli (sayfa boyutu, fps ve gecikmeyi kendisi ölçer)
```
Bu resimden çıkan kurallar:
- **Robota yalnızca köprü UDP ile konuşur.** Dashboard ve davranış programları (M3, M4) köprüyle WebSocket üzerinden konuşur. Yani sanal ve gerçek robot, köprünün üstündeki her şeye aynı görünür.
- Robot her zaman **gerçektir**: dashboard robotun raporladığını (telemetri) gösterir, gönderileni değil.

## A3. Protokol (M2 ile ortak)
Üç sabit ikili mesaj (`interfaces/protocol.h`, `hexproto.py` içinde aynası): **Command** (laptop'tan robota), **Telemetry** (robottan laptop'a), **Calibration** (bir servoyu ham açıya götür, yalnızca boştayken). Little-endian, sıkıştırılmış (packed), metin yok; her mesaj bir başlıkla başlar: sihirli sayı `0x4858` ("HX"), sürüm, tür, sıra numarası.

Bilmen gereken dokuz kural (`interfaces/protocol.md`):
1. **Olay değil durum gönder.** Her komut istenen durumun tamamını taşır, 20 Hz'de. Kayıp paketi bir sonrakisi düzeltir.
2. **Tek seferlik eylemler sayaç kullanır** (stand, sit, crouch, stop...). Robot sayaç değişince eylemi çalıştırır; tekrarlanan paket eylemi iki kez çalıştırmaz, kaybolan paket eylemi yok edemez (sonraki aynı sayacı taşır).
3. **Her paketin sürümü var**; uyuşmazlar atılır.
4. **Sabit düzen**; yeni alanlar yalnızca sona eklenir.
5. **Robot her şeyi doğrular ve sınırlar.**
6. **Watchdog robota aittir**: 0.5 s içinde geçerli komut yoksa, her modda güvenli durma.
7. **Robot raporlar, laptop gösterir.**
8. **Hakemliği yalnızca köprü yapar**: hangi kaynağın aktif olduğunu seçer; stop her zaman geçer.
9. **C ve Python tanımları bir testle birbirine karşı kontrol edilir.** `laptop/tests/bridge/test_protocol.py`, `protocol.h`'yi içeren küçük bir C++ programı derler ve boyutu ve her alanın ofsetini Python aynasıyla karşılaştırır.

Kablodaki enum'lar: gait (tripod, wave, ripple = hedef), eylem (none, stand, sit, crouch, self_right, stop, climb), robot durumu (boot, idle, armed, active, fault, estop), özellik bitleri (leveling, auto self-right, ToF reflex). Kablodaki bacak sırası **L1 R1 L2 R2 L3 R3**; geometri yaml'ı aynı bacaklara başka sırada FL FR ML MR RL RR der, bu yüzden `hexproto.py` ikisi arasındaki eşlemeyi tek yerde yapar. Ortak parçalar `../integration/tests/test_contract.py` içinde birlikte kontrol edilir.

## A4. Köprü (`bridge.py`)
Bir UDP soketi ve bir WebSocket sunucusu olan tek bir `asyncio` programı.
- **Gönderir**: tüm komut durumunu sabit 20 Hz'de.
- **Hakemlik.** Dashboard modu `remote` ya da `autonomous`. Uzaktan modda hareket (ileri, yan, dönüş) `cmd_remote` konusundan; otonom modda `cmd_auto`'dan gelir. 0.5 sn'den uzun süre susan kaynak "hareket yok" sayılır (çöken bir davranış programı robotu yürürken bırakmamalı). Mod değişince yeni kaynak konuşana kadar "hareket yok"tan başlar.
- **Stop her zaman geçer.** Herhangi bir kaynaktan, herhangi bir modda gelen `stop` eylemi ya da `estop` konusu tüm hareketi sıfırlar ve bir sonraki tick beklenmeden hemen gönderilir.
- **Parametreler** (beşi: gait, adım yüksekliği, adım uzunluğu, hız, gövde yüksekliği) `config/gait_params.yaml` aralıklarına kırpılır.
- **Telemetri** çözülür, zenginleştirilir (durum adı, hata adları, geçersiz ToF null) ve tarayıcıya 25 Hz'de (her ikinci paket) gönderilir; `status` bağlantı durumunu, hızları, gecikmeyi, kaynağı ve kaydı bildirir.
- **Aktarma**: `perception` (M3'ten) dashboard'a ve davranış programlarına iletilir.
- **Kayıt.** Giren ve çıkan her UDP paketi zaman damgasıyla `data/recordings/session-*.jsonl` içine yazılır. `sim/replay.py` kaydı sahte robot olarak oynatır; robotsuz hata ayıklanır.
- **HTTP** sunucusu (port 8000, yalnızca localhost) dashboard dosyaları ve URDF için.

## A5. Sanal robotlar
Hepsi **M2'nin tarafını** oynar, ortak tek bir sınıfla: `VirtualRobot` (`sim/virtual_robot.py`):
- **Doğrulama**: boyut, sihirli sayı, sürüm, tür, sonlu sayılar, geçerli enum'lar; kötü paketler atılır. (Eski ya da tekrarlanan sıra numaralarını bu sınıf değil, M2'nin firmware çekirdeği kontrol eder.)
- Config aralıklarına **kırpma**.
- **Eylem sayacı**: sayaç değişince eylem çalışır. `stop` robotu `estop` durumuna sokar; `stand`, `sit` ve `crouch` duruşu değiştirir; `self_right` (iptal edildi) ve `climb` (önerildi) burada yok sayılır.
- **Durum makinesi**: boot, idle, armed, active; fault; estop. Arm: idle'dan armed'a; hareket onu active yapar; 1 sn hareket yoksa armed'a döner. Disarm, estop'u temizler.
- **Watchdog**: 0.5 sn geçerli komut yoksa `comm_lost` hatası ve durma.
- **Pil modeli** (gerilim zamanla ve yükle düşer; eşikler `config/battery.yaml`'dan) ve M1'in yaml'ındaki gerçek sensör konumlarıyla duvarlı bir arenaya (1.6 x 1.2 m, bir blok) atılan **ToF ışınları**.

Yalnızca 18 eklem açısının nereden geldiği farklıdır:
| Robot | Açılar nereden | Fizik | Kullanım |
|---|---|---|---|
| `fake` | basit uydurma bir hareket | yok | M4 kodu gerekmez |
| `kinematic` | M4'ün gait üreteci ve C ters kinematiği | yok | varsayılan |
| `mujoco` (`../integration/mujoco_robot.py`) | M4'ün gait'i hedef olarak; MuJoCo servoları izler | yer çekimi, sürtünme, tork sınırı | roll, pitch, yaw ve ters dönme bayrağı fizikten gelir |
| `firmware` (`../m2-demo/firmware`) | PC için derlenmiş M2'nin gerçek firmware çekirdeği (UDP sunucusu, sahte donanım) | yok | aynı UDP'nin arkasındaki robot tarafı C++ kodu |
| `replay` | kaydedilmiş bir oturum | yok | robotsuz hata ayıklama |

**Limit koruması** (protokol kuralı 5: robot yapamadığını sınırlar). Bir istek kullanılmadan önce kinematik robot, M4'ün IK'si ve limit kontrolüyle tüm yürüyüş döngüsünü kontrol eder. Bacaklar yapamıyorsa: önce adım yüksekliği düşürülür (bu `limited` hata biti olarak raporlanır ve sarı bir not gösterilir), sonra adım uzunluğu ve dönüş birlikte kısaltılır (normal, sessiz). Böylece dashboard ne isterse istesin robot eklem sınırlarının dışında bir poz göndermez. Adım, dönüş ve yüksekliklerdeki değişimlerin hızı sınırlıdır; bir tuş basışı ya da kaydırıcı sıçraması bacağı sıçratmaz.

## A6. Dashboard (`dashboard/`)
Bir web sayfası (three.js, urdf-loader, uPlot); yerel bir pencerede (pywebview) ya da tarayıcıda gösterilir.
- **Üst çubuk:** robot durumu, bağlantı, pil, büyük kırmızı **STOP** (Space).
- **Control:** Arm, Remote / Autonomous, sürüş tuşları (W A S D ya da oklar; ya da gamepad: sol çubuk sürer, A = arm, B = stop, Y = mod), Stand, Crouch, Sit.
- **Gait:** Tripod / Wave ve adım yüksekliği, adım uzunluğu, hız ve gövde yüksekliği kaydırıcıları, aralıklar `config/gait_params.yaml`'dan.
- **3B ikiz:** M1'in URDF'si (`geometry.yaml`'dan üretilmiş, gerçek mesh'lerle), 18 **komut verilmiş** açıyla poz verilir; ayrıca roll, pitch, yaw, ayaklardan çıkan gövde yüksekliği ve yaml sensör konumlarından yedi ToF ışını.
- **Kamera paneli:** sayfa MJPEG akışının çözünürlüğünü, saniyedeki kare sayısını ve gecikmesini kendisi ölçer.
- **Beş grafik:** eklem açıları, ayak yolları (üst ve yan), yürüyüş fazı (yerdeki her ayak için bir çubuk), roll ve pitch, gerilim ve akım.
- **Link kartı:** telemetri Hz, komut Hz, gecikme, ikiz Hz, komut kaynağı, kayıt.

İkiz **komut verilmiş** açıları gösterir, çünkü servolar açık çevrimdir (açı geri beslemesi yok): bu belgelerde bilinçli bir sözdür. Bir paket boyunca görülen hata bayrağı ekranda kısa süre tutulur, böylece 50 Hz'de yanıp sönmez.

## A7. Sayılar nereden geliyor
"Kaynak git'tir." M5'in koduna robotla ilgili hiçbir şey elle yazılmaz: bacak sırası `conventions.md`'den, geometri `geometry.yaml`'dan (M1 v1), URDF ondan üretilir, portlar ve watchdog `config/network.yaml`'dan, parametre aralıkları `config/gait_params.yaml`'dan. Bir test (`laptop/tests/bridge/test_sources.py`) kodu elle yazılmış geometri için tarar. Git kendi içinde çelişirse M5 dosyayı olduğu gibi kullanır ve çelişkiyi "açık noktalar" altında listeler.

## A8. Diğer modüller nasıl bağlanır
- **M4:** kinematik robot M4'ün `gait.py` ve C IK kodunu çağırır; fizik robotu MuJoCo'yu M4'ün gait'iyle sürer. Gerçek davranış programı (labirent, duvar takibi) `cmd_auto` gönderen sıradan bir WebSocket programı olarak bağlanacak. Bugün `auto_stub.py` yerini tutuyor: ileri yürü, ön ToF 0.25 m'den az okuyunca sola dön.
- **M3:** `../m3-demo/demo/m3_bridge.py` `telemetry`'yi okur ve köprüden `perception` yayınlar.
- **M2:** `--robot firmware` sanal robotun yerine M2'nin firmware çekirdeğini çalıştırır; gerçek robotta yalnızca adres değişir (`--robot none --robot-host hexplorer.local`).

---------------------------------------------------------------------------------------------------

# BÖLÜM B: KOD, DOSYA DOSYA

| Dosya | Ne yapar | Neden oku |
|---|---|---|
| `laptop/common/hexproto.py` | `protocol.h`'nin Python aynası: alan düzenleri, pack, unpack, doğrulama, bacak eşlemesi | A3 |
| `laptop/bridge/bridge.py` | UDP + WebSocket + HTTP, hakemlik, kayıt (yaklaşık 350 satır) | A4 |
| `sim/virtual_robot.py` | `VirtualRobot` (doğrulama, durum makinesi, watchdog, pil, ToF), `FakeMotion`, limit korumalı `KinematicMotion`, `Arena` | A5 |
| `sim/replay.py` | kaydı sahte robot olarak oynatır | kayıt |
| `sim/test_cam.py` | ESP32-CAM biçiminde MJPEG test akışı, her karede zaman damgası | video |
| `demo/auto_stub.py` | yerine geçen davranış programı | A8 |
| `demo/hexplorer_app.py` | her şeyi başlatır ve yerel pencereyi açar | çalıştırma |
| `demo/setup_m4.py` | M4'ün C kütüphanesini her işletim sisteminde derler | çalıştırma |
| `dashboard/index.html`, `app.js` | sayfa: durum, kontroller, grafikler, klavye, gamepad | A6 |
| `dashboard/twin.js` | 3B ikiz (URDF + roll/pitch/yaw + ToF ışınları) | A6 |
| `dashboard/video.js` | boyut, fps ve gecikme ölçen MJPEG paneli | P5 |
| `laptop/tests/bridge/test_protocol.py` | C ve Python karşılaştırması: boyutlar, ofsetler, sabitler, gidiş-dönüş, kötü paketler | kural 9 |
| `laptop/tests/bridge/test_sources.py` | M4'ün yaml'ı M1'inkine eşit; URDF güncel; bacak sırası; elle yazılmış geometri yok | A7 |
| `laptop/tests/bridge/test_system.py` | uçtan uca: gerçek köprü, gerçek UDP, sanal robotlar | kanıt |
| `../integration/mujoco_robot.py`, `../integration/tests/test_mujoco_robot.py` | aynı UDP'nin arkasında fizik robotu ve 5 testi | A5 |
| `../integration/tests/test_contract.py` | M1'den M5'e aynı enum'lar, bacak sırası, yuvalar | A3 |

## Testler neyi kanıtlar (`m5-demo/tests/` içinde 33)
- **Protokol**: boyutlar ve her alan ofseti `protocol.h`'nin gerçek C++ derlemesiyle aynı; sabitler ve enum'lar aynı; mesajlar gidiş-dönüş yapar; rastgele, kısa, uzun ve NaN paketler atılır.
- **Kaynaklar**: M4'ün `geometry.yaml`'ı M1'inkiyle bayt bayt aynı; URDF güncel (M1'in kendi üreteci `--check` ile); her kablo eklemi URDF'de var; duruş yüksekliği sıfır poz; kablodaki bacak sırası `conventions.md` ve `calibration.yaml` ile uyumlu; M5 kodunda elle yazılmış geometri sayısı yok.
- **Sistem** (tek süreçte gerçek köprü ve robot, gerçek UDP ve WebSocket üzerinden): hızlar (telemetri yaklaşık 50 Hz, komut yaklaşık 20 Hz) ve config; moda göre hakemlik; susan kaynak hareket yok demek; **stop her kaynaktan ve her modda geçer, robota 0.2 sn altında ulaşır ve 10 pakette tekrarlansa da bir kez çalışır**; parametreler kırpılır; köprü ölünce yürüyen robot 1 sn içinde durur; kinematik robot M4'ün IK'sine eşit; yürürken bacaklar hareket eder; **limit koruması her pozu eklem sınırları içinde tutar**; yürüme, dönme, geri gitme ve durma hiçbir bacağı sıçratmaz; kalibrasyon yalnızca boştayken kabul edilir; kayıt ve tekrar oynatma.

---------------------------------------------------------------------------------------------------

# BÖLÜM C: SONUÇLAR VE DÜRÜST SINIRLAR

## Sonuçlar (bu bilgisayarda ölçüldü)
| Madde | Sonuç |
|---|---|
| M5 testleri | 33 / 33 geçti (`./run_tests.sh`, tek başına; kullandığı M4 gait kodu `gait/` içine kopyalı) |
| Fizik robotu testleri | 5 / 5 geçti, gerçek zamanlı |
| Yürüyüş, tripod, komut 40 mm/s, adım yüksekliği 20 mm | fizik 40.1 mm/s, M4'ün matematiği 40.0; roll ve pitch 0.2 derece altında; en yüklü servo stall torkunun %31'i |
| Dashboard (başsız tarayıcı) | durum WALKING, ikiz 26 Hz (söz 5 Hz ve üstü), 5 grafik canlı, kamera 15 fps, konsolda hata yok |
| Otonom mod (`auto_stub`, 85 sn, fizik robotu) | komut kaynağı `auto`; duvara 214 mm yaklaşıp döndü (yaw 0'dan 111 dereceye); çarpmadı; eğim 0.2 derece |
| Bağlantı | telemetri yaklaşık 50 Hz, komut 20 Hz, watchdog 0.5 sn, stop 0.2 sn altında |

## Kanıtlanmayan ya da açık olanlar
1. **Gerçek robot, kamera ya da gamepad yok.** Her şey sanal robotlara karşı çalıştı. Bu sayıları ölçen oturumda ekran olmadığı için yerel pencere ve gamepad gerçek bir ekranda denenmedi.
2. **P6 kısmen karşılandı.** MuJoCo robotu UDP protokolünün arkasında çalışıyor, ama labirent döngüsü (M4'ün `maze_walk.py`'si) henüz onun arkasında değil ve arenada labirent değil tek blok var. `auto_stub` yalnızca "duvarda dön" der. Sonraki adım: M4'ün duvar takibi mantığını gerçek bir `cmd_auto` programı yapmak ve labirent arenası.
3. **Servo akımı uydurma.** `current`, servo torkundan değil, M5'in basit modelinden (hıza bağlı) gelir.
4. **Ölçülen değil komut verilen.** İkiz ve grafikler komut verilen açıları gösterir. Gerçek servolarda geri besleme yok, bu bilinçli, ama sıkışmış bir servoyu göstermez.
5. **Git'te açık noktalar** (`README.md`'de listeli): `config/battery.yaml`'da 3S, `geometry.yaml`'da 2S pil; varsayılan adım yüksekliği 30 mm v1 bacaklar için fazla (uygulama 20 mm ile başlar ve bunu söyler); **H'nin iki tanımı var** (M5: sıfır poz, 85.4 mm; M4: 76.6 mm, `body_height = -9 mm` M4'ün duruşunu verir); 7'den 10'a hata bitleri M2'nin firmware'inde var ama `hexproto.py` ve `protocol.h`'de henüz yok (dashboard onları çıplak sayı olarak gösterir).
6. **Güvenlik.** WebSocket ve HTTP sunucusu yalnızca localhost'u dinler; giriş yok. UDP düz metin. Bir bilgisayardaki demo için uygun, paylaşılan Wi-Fi'deki robot için değil.
7. **Limit koruması yalnızca sanal robotta.** Gerçek servolar hareket etmeden önce M2'nin firmware'inin de aynı korumaya (ya da aynı tabloya) ihtiyacı var.

## Simülasyonun sınırları (hoca söylemeden sen söyle)
- Kinematik robotun fiziği yok: düşemez, kayamaz, sıkışamaz. Fizik robotunda yalnızca arenanın duvarları var.
- Kamera, gerçek ESP32-CAM biçiminde zaman damgalı bir test akışıdır; gerçek kamera M2'nindir.
- Wi-Fi gecikmesi ve paket kaybı simüle edilmiyor (localhost'ta UDP).

---------------------------------------------------------------------------------------------------

# BÖLÜM D: BİR HOCANIN SORABİLECEĞİ SORULAR (cevaplarıyla)

**S1. Modülün tam olarak nedir ve demon neyi kanıtlıyor?**
M5 operatör tarafıdır: köprü, 3B ikiz ve beş grafikli dashboard, kayıt ve tekrar oynatma, gerçek protokolü konuşan sanal robotlar. Demo, tüm zincirin simülasyonda baştan sona çalıştığını ve sanal robotun gerçeğiyle, köprünün üstündeki hiçbir şeyi değiştirmeden değiştirilebileceğini kanıtlar.

**S2. Ortada neden bir köprü var? Dashboard neden doğrudan robotla konuşmuyor?**
Tek geçit, kuralların tek yerde olması demektir: robotu hangi kaynağın kontrol ettiğine karar verir, stop'un her zaman geçmesini sağlar, her şeyi kaydeder ve robotun UDP biçimini tarayıcıdan uzak tutar. Diğer her program (algılama, davranış, dashboard) yalnızca WebSocket ve JSON'a ihtiyaç duyar.

**S3. Köprü ile robot arasında neden UDP?**
Komutlar saniyede 20 kez tam durum olarak gönderilir; kayıp bir paket 50 ms'ye mal olur ve sonraki onu düzeltir. TCP eski komutları geç yeniden gönderir, bu kontrol için kaybetmekten kötüdür. Bağlantının tamamen kopmasını robotun watchdog'u karşılar.

**S4. "Olay değil durum gönder" ne demek?**
Her komut robotun şimdi yapması gereken her şeyi içerir (mod, hareket, beş parametre, eylem). Robotun bir olay dizisini hatırlaması gerekmez. "Stand" gibi tek seferlik eylemler sayaç kullanır; tekrarlanan paket eylemi tekrar etmez, kaybolan paket eylemi kaybettirmez.

**S5. Bağlantı kopsa ne olur? Laptop programı çökerse?**
Köprü göndermeyi bırakırsa robotun watchdog'u (0.5 sn) her modda kararlı bir durma başlatır. Bir davranış programı çökerse hareketi 0.5 sn sonra "bayat" olur ve köprü sıfır hareket gönderir. Bir test, robot yürürken köprüyü öldürür ve robotun 1 sn içinde durduğunu, yani proje sözünü kontrol eder.

**S6. STOP'un her zaman çalıştığından nasıl emin oluyorsun?**
Herhangi bir kaynaktan, herhangi bir modda gelen stop tüm hareketi sıfırlar ve 20 Hz tick'ini beklemeden hemen gönderilir. Robot onu sayaçlı bir eylem olarak ele alır, yani tekrar gelse de bir kez çalışır. Bir test onu dashboard'dan, davranış programından ve otonom modda bir uzaktan komuttan 0.2 sn altında ölçer.

**S7. Protokol C (robot) ve Python (laptop) arasında nasıl tutarlı kalır?**
Kural 9: bir test, `protocol.h`'yi içeren küçük bir C++ programı derler ve boyutu ve her alanın ofsetini Python aynasıyla karşılaştırır. Biri tek taraflı değişirse test düşer. Modüller arası test ayrıca M1, M2, M3, M4 ve M5 arasında enum'ları, bacak sırasını ve sensör yuvalarını karşılaştırır.

**S8. "Sanal robot" nedir ve neden inandırıcıdır?**
Robotun UDP portunu dinleyen ve M2'nin rolünü oynayan bir programdır: paketleri doğrular, değerleri kırpar, eylem sayacını ve durum makinesini çalıştırır, bir watchdog'u, bir pil modeli ve duvarlı bir arenaya ışın atan ToF sensörleri vardır. 18 açı M4'ün gerçek gait kodundan gelir. Dashboard onu gerçek robottan ayıramaz, çünkü yalnızca protokolü görür.

**S9. Limit koruması nedir?**
Bacakların yapamadığını dashboard değil robot reddeder (protokol kuralı 5). Sanal robot bir isteği kullanmadan önce tüm yürüyüş döngüsünü M4'ün IK'si ve limit kontrolüyle denetler. Adım gövde yüksekliği için fazla yüksekse adım yüksekliğini düşürür ve bunu raporlar (`limited` biti, dashboard'da sarı not); bir viraj daha kısa adım gerektiriyorsa adımı ve dönüşü birlikte kısaltır. Böylece robot eklem sınırlarının dışında bir poz göndermez.

**S10. İkiz neden gerçek değil de komut verilen açıları gösteriyor?**
Servolarda konum geri beslemesi yok, yalnızca komut verilen açı biliniyor. Belgeler tam olarak bunu söz verir. Sıkışmış ya da bağlantısı kopmuş bir servonun ikizde görünmeyeceği anlamına gelir, bu bilinen bir sınırdır.

**S11. 3B ikiz nasıl yapıldı?**
M1'in URDF'si `geometry.yaml`'dan üretilir (linkler, eklemler, limitler, mesh'ler). Sayfa onu three.js içinde urdf-loader ile yükler, 18 eklemi telemetriden isimleriyle ayarlar, gövdeyi roll, pitch ve yaw ile döndürür ve gövde yüksekliğini ayaklardan alır. Güncellemeler 25 Hz'de gelir; sayfa iki telemetri paketi arasında yumuşakça kaydırır. Söz 5 Hz'dir.

**S12. Robot olmadan dashboard ve köprüyü nasıl test edersin?**
Uçtan uca testler gerçek köprüyü ve bir sanal robotu tek süreçte başlatır ve gerçek UDP ve WebSocket üzerinden konuşur: hızları, hakemliği, stop süresini, watchdog'u, kırpmayı, kalibrasyonu, kaydı ve tekrar oynatmayı kontrol eder. Sayfanın kendisi için başsız bir tarayıcı çalıştırdım ve Link kartını ve konsolu okudum.

**S13. Kayıt ve tekrar oynatma ne işe yarar?**
Köprü her paketi zaman damgasıyla yazar. `--robot replay` son oturumu sahte robot olarak oynatır; bir sorunu yeniden üretebilir ve robotsuz grafiklere bakabilirsin. Gerçek robot olduğunda ana hata ayıklama aracıdır.

**S14. Neyin yanlış ya da açık olduğunu buldun?**
Varsayılan adım yüksekliği (30 mm) v1 bacaklar için fazla, bu yüzden uygulama 20 mm ile başlar; pil config'i 3S, geometri 2S diyor; proje duruş yüksekliği H'yi iki türlü tanımlıyor; M2'nin firmware'inde M5 ve `protocol.h`'nin henüz bilmediği hata bitleri var; labirent döngüsü henüz protokolün arkasında değil. Hiçbiri gizlenmedi: README'de ve `STUDY.md` Bölüm C'de.

**S15. Bu gerçek donanım mı?**
Hayır. Yalnızca simülasyon: sanal robotlar, bir test kamera akışı ve (isteğe bağlı) MuJoCo'daki fizik robotu ile PC için derlenmiş M2 firmware çekirdeği. Gerçek robot için komut `--robot none --robot-host hexplorer.local --cam http://hexcam.local:81/stream`.

---------------------------------------------------------------------------------------------------

# BÖLÜM E: NASIL ÖĞRENİLİR (yaklaşık 5 saat)
1. Demoyu `DEMO_GUIDE.md` ile çalıştır (40 dk). Her şeye tıkla. Link kartına bak.
2. `interfaces/protocol.md` ve `protocol.h`'yi oku (30 dk). Dokuz kuralı kendi sözlerinle söyle.
3. `bridge.py`'yi oku (60 dk): `handle`, `active_motion`, `build_command`, `action`. Bir W tuşu basışının klavyeden bir eklem açısına yolunu çiz.
4. `sim/virtual_robot.py` içindeki `VirtualRobot`'u oku (45 dk): `validate`, `update_state`, `tick`.
5. `KinematicMotion.guard`'ı oku (30 dk). 40 mm adım yüksekliğinde ne olacağını tahmin et, sonra dene.
6. `dashboard/app.js` ve `twin.js`'yi oku (45 dk). STOP düğmesinin mesajını nerede gönderdiğini bul.
7. `tests/test_system.py`'yi oku (30 dk). Stop testini ve watchdog testini seç ve zamanı nasıl ölçtüklerini anlat.
8. Bilerek bir şeyi boz ve hatayı oku: Python düzeninde bir baytı kaydır, bayat kaynak kontrolünü kaldır, watchdog'u 5 sn yap (30 dk).
9. Bölüm D'yi kendi sözlerinle sesli çalış (45 dk).

# BÖLÜM F: SÖZLÜK
- **Köprü (bridge)**: robot (UDP) ile laptop programları (WebSocket) arasındaki tek geçit programı. **Dashboard**: operatörün web sayfası. **İkiz (twin)**: robotun pozunu yansıtan 3B model.
- **UDP**: basit, hızlı, yeniden gönderme olmayan ağ protokolü. **WebSocket**: sayfa ile sunucu arasında iki yönlü bağlantı. **JSON**: yapılı veri için metin biçimi. **MJPEG**: JPEG resimlerden oluşan video akışı.
- **Telemetri**: robotun raporu (durum, 18 açı, eğim, sensörler, pil). **Komut**: laptop'un istediği durumun tamamı. **Seq**: paket numarası. **Eylem sayacı**: her tek seferlik eylemde bir kez değişir.
- **Hakemlik (arbitration)**: robotu hangi kaynağın kontrol edeceğini seçmek. **Bayat (stale)**: 0.5 sn'den eski. **Watchdog**: komutlar kesilirse robotu durduran zamanlayıcı.
- **Durum makinesi**: boot, idle, armed, active, fault, estop. **E-stop**: acil durdurma. **Hata biti**: hata maskesinin bir biti (örneğin `comm_lost`).
- **Sanal robot**: protokolde robotun tarafını oynayan program. **Kinematik robot**: açılar M4'ün gait ve IK'sinden, fizik yok. **Fizik robotu**: MuJoCo bacakları yer çekimi ve sürtünmeyle sürer.
- **Limit koruması**: bacakların yapamadığı isteği kısaltan, robot tarafındaki kontrol. **Komut verilen açı**: robota gitmesi söylenen açı (ölçülen değil).
- **URDF**: robot tanım dosyası (linkler, eklemler, mesh'ler). **ToF ışını**: bir mesafe sensörünün arenaya atılan ışını.
- **Sözleşme (contract)**: her modülün üzerinde anlaştığı ortak tanımlar (`protocol.h`, `conventions.md`).
