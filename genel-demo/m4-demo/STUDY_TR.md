# Çalışma notları: M4 yürüyüş (gait), kinematik ve davranış (ayrıntılı)

İngilizce sürüm: `STUDY.md`. Demo senaryosu: `DEMO_GUIDE.md`. Durum: `STATUS.md`. M1 için inceleme: `GEOMETRY_REVIEW.md`.

Bu dosya nasıl kullanılır: Bölüm A fikirleri anlatır, Bölüm B kodu dosya dosya gezer, Bölüm C sonuçlar ve dürüst
sınırlardır, Bölüm D bir hocanın sorabileceği soruları cevaplarıyla verir, Bölüm E öğrenme planı, Bölüm F sözlüktür.
A'dan C'ye bir kez oku, sonra D'yi sesli olarak çalış. Buradaki bütün sayılar geometri v1 (M1, 2026-12-01) üzerinde
ölçüldü; kontrol etmek için komutları yeniden çalıştırabilirsin.

---------------------------------------------------------------------------------------------------

# BÖLÜM A: FİKİRLER

## A1. M4 nedir ve demo neyi kanıtlar?
M4, Hexplorer altı bacaklı robotunun (18 servo) "bacak beynidir". Üç iş yapar:
1. **Kinematik.** Bir bacağın ayak konumu ile üç eklem açısı arasında dönüşüm (`src/kinematics.c`).
2. **Yürüyüş (gait).** Altı bacağın ne zaman kalkacağına, nereye basacağına ve gövdenin nasıl ilerleyeceğine karar vermek (`python/gait*.py`).
3. **Davranış.** Mesafe sensörlerine bakarak robotun nereye gideceğine karar vermek (`../laptop/behavior/wall_follow.py`, `maze.py`).

Henüz robot yok. Demo, bu parçaların her birinin tek başına simülasyonda çalıştığını gösterir:

| Demo | Ne gösterir | Komut |
|---|---|---|
| 1 | Bacak IK/FK ve testler | `./build/test_kinematics` |
| 2 | Ayak adım döngüsü grafiği | `python3 python/step_cycle_plot.py --leg ML` |
| 3 | Tripod/dalga animasyonu, 5 canlı parametre | `python3 python/gait_animation.py` |
| 4 | Labirentte duvar takibi | `python3 ../laptop/behavior/maze_demo.py --seed 3` |
| + | Fizik (MuJoCo): durma, yürüme, dönme, tırmanma, bacaklı labirent | `./mj.sh python/mujoco_walk.py --view` |

## A2. Robot 60 saniyede
- Altı bacak, her birinde üç eklem: **coxa** (bacağı yana çevirir, ekseni yukarı), **femur** (kaldırır, ekseni yana), **tibia** (alt bacak, ekseni yana).
- Bacaklar: FL, ML, RL (sol taraf, önden arkaya) ve FR, MR, RR (sağ taraf). Kalça konumları: ön (+0.070, ±0.046 m), orta (0, ±0.064), arka (-0.070, ±0.046). Bacak yönleri (yaw) ±45°, ±90°, ±135°.
- Ölçüler (`geometry.yaml`, M1 yazdı): femur 36 mm, tibia 53.8 mm, femur ekseni kalça ekseninden 20 mm dışarıda ve 31.6 mm aşağıda, ayak düzlemi yana 14.5 mm kaymış (sağda +, solda -).
- Sıfır pozu: coxa düz dışarı, femur yatay, tibia dümdüz aşağı.
- İşaretler: coxa + = yukarıdan bakınca saat yönünün tersi; femur + = diz yukarı; tibia + = ayak dışa doğru.
- Servolar: 18 x MG90S, durma torku (stall) 0.216 N*m (6 V katalog değeri). Kütle 0.812 kg. Gövde yaklaşık 203 x 179 mm.
- Tripod grupları: A = FL, MR, RL; B = FR, ML, RR. Bir grubun üç bacağı hep birlikte sallanır (swing).
- Koordinat sistemleri: **gövde sistemi** (orijin gövde merkezi, x ileri, y sol, z yukarı) ve **bacak sistemi** (orijin coxa ekseni üzerinde, x dışarı). `hx_body_to_leg` / `hx_leg_to_body` ikisi arasında çevirir.

## A3. Kinematik, adım adım
**FK** (açılardan ayağa). Bacağın kendi düzleminde (coxa dönüşünden sonra) femur yataydan `a = q2` açıyla yukarı bakar, tibia yönü `(sin b, -cos b)` olur, `b = q2 + q3`:
```
px = 0.02 + Lf cos(a) + Lt sin(b)          pz = -0.0316 + Lf sin(a) - Lt cos(b)
x = cos(q1) px - sin(q1) l                  y = sin(q1) px + cos(q1) l          z = pz        (l = ayak yanal kayması)
```
**IK** (ayaktan açılara), `hx_leg_ik`. Kapalı form, döngü yok:
1. Ayak düzlemi `l` kadar kaymış olduğu için düzlemdeki uzaklık `u = sqrt(x² + y² - l²)`. Karekökün içi negatifse ayak kendi düzleminden bile kalça eksenine yakın demektir: ulaşılamaz.
2. Coxa: `q1 = atan2(y, x) - atan2(l, u)`. (`atan2(l, u)` terimi olmasaydı coxa duruş pozunda yaklaşık 19° yanlış olurdu. Proje belgelerinin formülünün bu robotta farklı olduğu tek yer burası.)
3. Düz iki bağlantılı kola indirge: `r = u - 0.02` (femur ekseninden yatay uzaklık), `h = z + 0.0316` (femur eksenine göre yükseklik).
4. Kosinüs teoremi dizi verir: `sin q3 = (r² + h² - Lf² - Lt²) / (2 Lf Lt)`. Sağ taraf [-1, 1] dışındaysa hedef çok uzak ya da çok yakındır: ulaşılamaz. Diz-yukarı çözümü seçilir (diğer çözüm bacağı geriye büker).
5. Femur: `q2 = atan2(h, r) - atan2(-Lt cos q3, Lf + Lt sin q3)`.

CLAUDE.md'deki elle hesap, testlerde doğrulandı: r = 22.5 mm, h = -45 mm için q2 = 11.6°, q3 = -25.4°. Bu her bacağın duruş pozudur.

Neden kapalı form: birkaç `sqrt`, `atan2`, `asin` çağrısıdır; hızlı ve deterministiktir, ESP32 altı bacağı her kontrol adımında hesaplayabilir. Kullanılabilir çalışma alanında tekillik (singularity) yoktur.
Bilinen sınır: IK `u > 0` varsayar; kalça ekseninin gerisindeki bir ayak çözülemez (tablo yaklaşık 6 mm geriye izin veriyor; bu belgelendi).

**Eklem sınırları** (`hx_check_limits`): coxa ±35° (sert sınır); femur -45° ile +60°; tibia -60° ile +50°; ve 8 satırlı bir **bağlı (coupled) tablo** (femur açısı -> izin verilen tibia aralığı), çünkü bazı femur/tibia çiftlerinde parçalar çarpışır. İki satır arasında iki satırın kesişimi kullanılır (güvenli seçim). Bunun üstüne femur ve tibia için **5° pay (margin)** bırakılır, servolar sınırın tam kenarında çalışmaz.

## A4. Yürüyüş tarzları (gait)
- **Faz (phase)**: her bacağın fazı döngü başına 0'dan 1'e gider. Faz **duty** değerinin altındaysa ayak yerdedir (stance), üstündeyse havadadır (swing). Duty = döngünün yerde geçen oranı.
- **Tripod**: A ve B grupları, faz kaymaları 0 ve 0.5, duty 0.5. Her zaman üç ayak yerde. Hızlı.
- **Dalga (wave)**: bir seferde bir bacak, sıra RR, MR, FR, RL, ML, FL, kayma = -indeks/6, duty 5/6. Her zaman beş ayak yerde. Yavaş ama en kararlı.
- **Ayak yolu** (`python/gait_path.py`): stance = düz çizgi, gövdeye göre geriye; swing = ileriye yumuşatılmış eğri, `u = -0.5 cos(pi t)` (kalkışta ve inişte hız sıfır) ve kaldırma `H sin(pi t)^1.5`. Düz sinüs kaldırmalı ilk sürüm eklem sınırlarını aşıyordu, çünkü ayak hâlâ geride iken yüksekteydi.
- **Gövde hızı** = adım uzunluğu x frekans / duty. Tripod: 40 mm x 0.5 Hz / 0.5 = 40 mm/s = 0.20 gövde boyu/s (hedef >= 0.15).
- **Geri yürüme**: negatif adım uzunluğu. **Dönme**: `yaw_step` = adım başına gövde dönüşü; her ayak ayrıca gövde merkezi etrafında yay çizer (gövde sisteminde `yaw_step * u` kadar döndürülür, sonra bacak sistemine çevrilir). Dönüş hızı = yaw_step x frekans / duty.
- **Gövde yüksekliği** femur ekseninin yerden yüksekliğidir (30-55 mm, nominal 45 mm). Daha alçakta bacaklar menzil dışına çıkar.

## A5. Demo 3'ün beş canlı parametresi
Yürüyüş tipi, adım yüksekliği, adım uzunluğu, hız, gövde yüksekliği. Aralıklar `config/gait_params.yaml` ve yaml dosyasından gelir. Config'teki 30 mm varsayılan adım yüksekliği bu robota uymaz (bacaklar nominal yükseklikten yaklaşık 15 mm'de sınıra ulaşır), bu yüzden demo 15 mm ile başlar. Bir poz sınırı aşarsa ayak kırmızı olur.

### Parametre yöneticisi (P6, `python/params.py`)
Modül şartnamesi "her biri görünür etki yapan beş yürüyüş parametresi" ve "aralık kontrolü" yapan, "değişiklikleri yalnızca güvenli anlarda" uygulayan bir parametre yöneticisi ister. `ParameterManager`, istek ile bacaklar arasında üç iş yapar:
1. **Aralık kontrolü.** Her değer `config/gait_params.yaml` aralığına kırpılır; sayı olmayan değer yok sayılır; ripple yürüyüşü (hedef, yapılmadı) reddedilir. Her değişiklik bir notla bildirilir (protokol kuralı 5).
2. **Limit koruması.** Tüm yürüyüş döngüsü (240 faz), gövdenin yolda geçtiği her yükseklikte eklem sınırları içinde kalmalı (sınırlar yüksekliğe göre tekdüze değil; koruma, daha seyrek örneklemede kaçan, döngünün %1'i genişliğinde bir bant buldu). Önce adım yüksekliği, sonra adım uzunluğu düşürülür. Yönetici *istenen* ile *verilen*i ayrı tutar: kısaltılan adım, sonraki bir istek yer açınca kendiliğinden geri gelir.
3. **Güvenli anlar.** Orta-duruştaki ayak, adım uzunluğu ve yüksekliği ne olursa olsun nominal konumdadır; her bacak yeni değerleri orada alır: ayak sıçramaz. Hız yalnızca saatin hızını değiştirir. Gövde yüksekliği 80 mm/s ile ve yalnızca her bacağın o anki adım değerleri bir sonraki yüksekliğe uyuyorsa hareket eder. Yeni yürüyüş türü durmayı bekler: adım uzunluğu ve yüksekliği 0 olur, altı ayak da nominal noktada durur, yürüyüş değişir, eski değerler döner.

Görünür etki, ayaklarda ölçüldü: yürüyüş türü havada 3 bacak (tripod) ya da 1 (wave); adım yüksekliği 12 -> 22 mm kalkış; adım uzunluğu 20 -> 40 mm adım ve iki kat gövde hızı; hız 0.3 -> 0.6 çevrim/s; gövde yüksekliği -15 mm duruş ayaklarını 15 mm alçaltır. MuJoCo robotunda ölçülen hız her ayarda yürüyüş matematiğine eşittir.

## A6. Davranış: labirent
- Labirent: döngüsüz (ağaç), tohumdan (seed) derinlik öncelikli aramayla oyulur; hedef = başlangıçtan yol uzunluğuna göre en uzak hücre (BFS). Hücre genişliği 0.35 m (demo varsayımı: ayaklar yaklaşık 0.256 m açıklık kaplar).
- Sensörler: simüle ön/sol/sağ mesafeler (uçuş süresi, ToF; en büyük menzil yaml'dan). Robotun yanındaki duvar yaklaşık yarım hücre, açıklık bir hücre veya daha fazla okunur.
- Kural `decide()`: solda açıklık varsa sola dön, yoksa önde açıklık varsa ileri, yoksa sağa, yoksa geri dön. Döngüsüz labirentte eli duvarda tutmak hep hedefe ulaştırır, çünkü duvarlar tek parça bağlı bir eğridir.
- `maze_walk.py`: plan yürüyüş komutlarına dönüşür (bir hücre = 35 mm adımlarla 5 döngü = 0.35 m; bir dönüş = yön doğru olana kadar olduğu yerde dönme). Simüle IMU yaw değerine P denetleyici (dönüş hızı = 1.0 x yön hatası) robotu düz tutar.

## A7. Neden bir "üretici" (generator) ve neden MuJoCo
- **Sabit kodlanmış sayı yok**: `geometry.yaml` -> `tools/gen_geometry.py` -> `build/generated/hx_geometry.h` -> C kodu. CMake üreticiyi otomatik çalıştırır. M1 v1'i yayınlayınca tek dosyayı değiştirdim ve her şey takip etti. Sadece 3 test sabitinde eski sayı vardı.
- **Python, C kodunu çağırır** (paylaşımlı kütüphane, `ctypes`), yani grafikler ve animasyonlar robotun kullanacağı aynı kodu kullanır.
- **MuJoCo** bir fizik motorudur. Yerçekimi, temas, sürtünme ve servo tork sınırı ekler. İki model: M1'in CAD modeli (varsayılan) ve benim modelim (`tools/gen_mujoco.py`, basit şekiller, yaml'dan üretilir, `--my-model`). Aynı yürüme sayılarını verirler; bu bir çapraz kontroldür.

---------------------------------------------------------------------------------------------------

# BÖLÜM B: KOD, DOSYA DOSYA

| Dosya | Ne yapar | Neden oku |
|---|---|---|
| `geometry.yaml` | M1'in sayıları (v1). Elle asla değiştirme. | her sayının kaynağı |
| `tools/gen_geometry.py` | yaml -> `HX_*` sabitleri ve tabloları içeren C başlığı | "sabit kodlama yok" fikri |
| `include/hexplorer/kinematics.h`, `src/kinematics.c` | FK, IK, sınırlar, koordinat dönüşümü (C17, yaklaşık 100 satır) | A3 |
| `CMakeLists.txt` | statik kütüphane, Python için paylaşımlı kütüphane ve testleri derler | parçalar nasıl bağlanır |
| `test/test_kinematics.cpp` | 17 GoogleTest testi, M1'in 762 satırlık referansı dahil | kanıt |
| `python/hexlib.py` | ctypes sarmalayıcı + yaml erişimi + `nominal_foot` | Python <-> C |
| `python/gait_path.py` | bir ayağın bir döngüdeki yolu | A4 |
| `python/gait.py` | altı bacak, tripod/dalga zamanlaması, gövde hızı, `leg_states` | A4 |
| `python/step_cycle_plot.py` | demo 2 | grafikler |
| `python/params.py`, `params_demo.py`, `test_params.py` | P6: parametre yöneticisi, demosu ve 19 testi | A5 |
| `python/gait_animation.py` | demo 3 (matplotlib, kaydırıcılar) | A5 |
| `../laptop/behavior/maze.py`, `wall_follow.py`, `maze_demo.py` | demo 4 | A6 |
| `tools/gen_mujoco.py` | yaml -> MuJoCo XML (18 eklem, kp 2.0 konum servoları, tork sınırı 0.216) | A7 |
| `python/mujoco_stand.py`, `mujoco_walk.py` | durma ve yürüme testleri, görüntüleyici, GIF, `--turn`, `--step-up`, `--m1-model` | fizik sonuçları |
| `../laptop/behavior/maze_walk.py` | labirent planını fizik robotuna yürütür | A6 |
| `python/test_*.py` | 63 test (gait ve fizik 50, davranış 13; 17.si MuJoCo ister) | kanıt |
| `tools/audit_geometry.py` | yaml'ı proje vaatlerine karşı kontrol eder, kapak tablosu dahil | tasarım bulguları |
| `mj.sh` | python3'ü MuJoCo venv paketleri görünür halde çalıştırır | MuJoCo çalıştırma |
| `python/mujoco_selfright_try.py` | iptal edilen deney, kayıt olarak duruyor | geçmiş |

## Testler neyi, nasıl kanıtlıyor
- **Elle hesaplar**: senin sayıların (11.6°/-25.4° ve 40.9°/-46.0°).
- **Sıfır pozu ve işaretler**: q = 0'da ayak bacak sisteminde (0.056, l, -0.0854) konumundadır.
- **Gidiş-dönüş**: IK sonra FK başlangıç noktasını verir (6 bacakta binlerce rastgele poz).
- **Referans (oracle)**: M1'in `ik_test_vectors.csv` dosyasının 762 satırının hepsi: açılar 1e-6 rad içinde; `not_allowed` satırları sınır kontrolünce işaretlenir; `unreachable` satırları başarısız olmalı (750 çözüldü, 90 izin verilmeyen işaretlendi, 12 ulaşılamaz).
- **MuJoCo ve C**: 1.200 rastgele pozda MuJoCo'daki ayak konumu C FK ile 9 basamağa kadar aynı. Zemin kuvveti robot ağırlığına %2 içinde eşit. Femur torku ağırlık/6 x erişim değerine %15 içinde uyuyor.
- **Yürüyüşler**: tripod grupları birlikte sallanır; dalga bir bacağı sırayla, arkadan öne sallar; basan ayaklar kaymaz; varsayılan ayarlarda bütün pozlar sınırlar içinde; swing yumuşak başlar ve biter; geri yürüme ileri yürümenin aynasıdır.
- **Davranış**: 125 rastgele labirent: hep hedefe ulaşır, duvardan geçmez, sonsuz döngüye girmek yerine vazgeçer.
- **Testlerin yakaladığı hata**: ilk dalga yürüyüşü önden arkaya gidiyordu (faz kaymasında işaret hatası).

---------------------------------------------------------------------------------------------------

# BÖLÜM C: SONUÇLAR VE DÜRÜST SINIRLAR

## Sonuçlar (geometri v1, MuJoCo, katalog torku)
| Test | Sonuç |
|---|---|
| Duruş, altı bacak | yükseklik 44.5 mm (hedef 45), eğim 0.06°, en yüklü servo stall'un %13'ü |
| Üç bacak üstünde (tripod duruşu) | en yüklü femur servosu %34 (erişim 22.5 mm), %46 (30 mm), %62 (40 mm) |
| Tripod yürüyüşü, 40 mm adım, 0.5 döngü/s | 39.7 mm/s = 0.20 L/s (tahminin %99'u), eğim < 0.5°, femur tepe torku stall'un %46'sı |
| Dalga yürüyüşü, 0.85 döngü/s | 0.21 L/s, femur tepesi %71 (yumuşatmadan önce %94); 1.0 döngü/s'de %100'e ulaşır |
| Geri yürüme | tahmin edilen hızın %96'sı, sapma yok |
| Olduğu yerde dönme, adım başına 15° | 14.5°/s (tahmin 15°/s) |
| Tırmanma | gövde 55 mm ve adım yüksekliği 26 mm iken 20, 23 (= 0.3 H) ve 26 mm basamaklar; 30 mm basamak engeller |
| Bacaklı labirent (4x3) | 10 hamle, 7 dönüş, 175 s, en kötü konum hatası 32 mm (tolerans 47 mm) |

## Proje vaatlerini KARŞILAMAYANLAR (ayrıntı GEOMETRY_REVIEW.md'de)
- **Çömelme <= 0.6 H ve 0.8 H aralığından geçme**: en alçak yürüme pozu H'nin %80'i. %60'a ulaşmak için femur ekseni 14 mm'de olmalı; yaml en az 30 mm diyor.
- **Kapak**: H gövdenin üstüne kadar ölçülür. Son robotta kapak var, yani H büyür (kapak kalça servolarını örterse yaklaşık 95 mm). Kapak gövdeyle birlikte hareket eder, ayakta da çömelmişken de aynı yüksekliği ekler: oranlar kötüleşir (%84-87) ve 0.3 H, 23 mm'den 28.5 mm'ye çıkar.
- **Adım yüksekliği**: duruş yüksekliğinde en çok yaklaşık 15 mm (5° pay ile). Config buna uyduruldu (üst sınır = varsayılan = 15 mm, 2026-12-06).
- **Kısa bacaklar** (36 + 53.8 mm; ilk taslakta 80 + 120 mm) ve **zayıf servolar** (MG90S 0.216 N*m; belgeler MG996R 0.98 N*m varsaymıştı). Kağıt üstünde tork payı iyi, ama gerçek servolar yaklaşık yarısını verebilir.
- **Kendini doğrultma (self-righting)**: maliyet nedeniyle iptal (daha güçlü servo). Tek deneyim de başarısız oldu.

## Simülasyonun sınırları (hoca söylemeden önce sen söyle)
- Labirent duvarları fizik modelinde kutu olarak vardır; labirent çalışması duvar temaslarını sayar (0 beklenir) ve konum tahminini (dead reckoning) de kontrol eder.
- Servolar basit konum servosu olarak modellendi (kp, sönüm, tork sınırı), ölçülmedi. Gerçek servolarda boşluk (backlash), gerilim düşmesi ve sınırlı hız var.
- Atalet kütle merkezi etrafında varsayıldı; sürtünme yaml'daki kauçuk değeri; zemin düz ve rijit.
- Yaml'daki sensör verileri (konumlar, menzil) M1 montajları tasarlayana kadar yer tutucudur.
- Labirent yönü (simüle IMU) dışında her şey açık döngüdür.

---------------------------------------------------------------------------------------------------

# BÖLÜM D: HOCANIN SORABİLECEĞİ SORULAR (cevaplarıyla)

**S1. Modülünüz tam olarak nedir ve demonuz neyi kanıtlıyor?**
M4, "bu yürüyüşle ileri git" isteğini 18 eklem açısına çevirir ve sensörlere bakarak nereye gidileceğine karar verir. Demo, yalnızca simülasyonda, bacak matematiğinin doğru olduğunu (testler ve M1'in 762 referans satırı), yürüyüşlerin kararlı ve eklem sınırları içinde olduğunu, labirent davranışının hedefe ulaştığını ve fizik robotunun tahmin edilen hızda yürüdüğünü kanıtlar.

**S2. Neden sayısal çözücü yerine kapalı form ters kinematik?**
Üç eklemli bir bacağın tam çözümü vardır: kosinüs teoremi ve atan2. Hızlıdır (birkaç trigonometri çağrısı), deterministiktir (yakınsama sorunu ve başlangıç tahmini yok), ve ESP32'nin altı bacak için her kontrol adımında çalıştırması yeterince ucuzdur. Sayısal çözücüler yalnızca fazlalıklı veya karmaşık zincirlerde gerekir.

**S3. Bacağınızın IK'sını türetin.**
Ayak düzlemi yana `l` kadar kaymış. u = sqrt(x² + y² - l²); q1 = atan2(y, x) - atan2(l, u). Bacak düzleminde r = u - 0.02 ve h = z + 0.0316. Diz, kosinüs teoreminden gelir: sin q3 = (r² + h² - Lf² - Lt²)/(2 Lf Lt). Sonra q2 = atan2(h, r) - atan2(-Lt cos q3, Lf + Lt sin q3).

**S4. Coxa açısında neden `atan2(l, u)` terimi var? Ders kitabındaki formülde yok.**
Ders kitabı, ayağın kalça eksenini içeren bir düzlemde hareket ettiğini varsayar. Burada ayak düzlemi yana 14.5 mm kaymış durumda. Düzeltme olmadan coxa açısı duruş pozunda yaklaşık 19° yanlış olur. M1 paketi de aynısını not ediyor ve test vektörleri doğruluyor.

**S5. Hangi IK çözümünü ve neden seçiyorsunuz? Tekillik var mı?**
Diz-yukarı (q3 `asin`'den), bu robotun hep kullandığı dal; diğeri bacağı geriye büker. Çalışma alanı içinde tekillik yok. Tam gerildiğinde (|sin q3| = 1) bacak düzdür ve o yönde hareketliliği yoktur. Bilinen sınır: kalça ekseninin gerisindeki ayaklar (u < 0) çözülemez; bağlı tablo bunun yaklaşık 6 mm'sine izin veriyor ve bu belgelendi.

**S6. Kinematiğinizin doğru olduğunu nasıl biliyorsunuz?**
Dört bağımsız kontrol: (1) modül belgelerindeki elle hesaplanmış değerler (11.6°/-25.4°), (2) binlerce rastgele pozda gidiş-dönüş (IK sonra FK), (3) M1'in `ik_test_vectors.csv` dosyasının 762 satırının tamamı (açılar 1e-6 rad içinde; izin verilmeyen ve ulaşılamaz satırlar doğru sınıflanıyor), (4) fizik modelindeki ayak konumu, 1.200 rastgele pozda FK'mla 9 basamağa kadar aynı.

**S7. Eklem sınırları nasıl ele alınıyor?**
Coxa ±35°, femur ve tibia aralıkları ve 8 satırlı bağlı femur/tibia tablosu (bazı çiftler çarpışır). Satırlar arasında iki komşunun kesişimini alıyorum (temkinli). Femur ve tibia için 5° pay ekliyorum. Yürüyüş kodu kötü bir pozda çökmez: bir durum bildirir (animasyonda kırmızı ayak); yürüyüş adımı kısaltmalıdır.

**S7b. Beş canlı parametreyi nasıl güvenle ele alıyorsunuz? (P6)**
İstek ile bacaklar arasında bir `ParameterManager`. Her değeri config aralığına kırpar ve bunu söyler, ripple hedefini reddeder ve bir limit koruması çalıştırır: gövdenin yolda geçtiği her yükseklikte tüm yürüyüş döngüsünü kontrol eder, sığana kadar önce adım yüksekliğini, sonra adım uzunluğunu düşürür. Değişiklikler güvenli anlarda olur: her bacak yeni adım uzunluğunu ya da yüksekliğini orta-duruşta alır, çünkü orada ayak konumu bunlara bağlı değildir, yani ayak sıçramaz; yürüyüş türü yalnızca altı ayak yerdeyken durduktan sonra değişir. Bir test dakikalarca rastgele istek yağdırır ve hiçbir ayağın tick başına 0.6 m/s'den hızlı gitmediğini, hiçbir pozun eklem sınırı dışına çıkmadığını kontrol eder; bir kontrol testi, yönetici olmadan adım uzunluğunu döngü ortasında değiştirmenin sıçrama yapacağını gösterir.

**S8. Neden sayıları elle yazmak yerine yaml'dan C başlığı üretiyorsunuz?**
Tek doğruluk kaynağı. Geometri M1'in; onlar değiştiriyor, ben yaml'ı hiç düzenlemiyorum. v1, v0'ın yerine geçtiğinde (femur ekseni 8.5 mm kaydı, sınırlar değişti) tek dosyayı değiştirdim ve kod takip etti. Sadece üç test sabitinde eski sayı vardı. Bu, kopyala-yapıştır hatalarının tüm sınıfını ortadan kaldırır.

**S9. Hareket kütüphanesi için neden C17, geri kalanı için neden Python?**
Hareket kütüphanesi ileride ESP32 üzerinde çalışmalı; C taşınabilir, deterministik ve bağımlılıksızdır. Python ve matplotlib grafik ve animasyon için en hızlı yoldur. Python aynı C kütüphanesini `ctypes` ile çağırır, yani demo gerçek kodu sınar. (Ekiple açık bir soru var: gait README'si C++17, CLAUDE.md C17 diyor.)

**S10. Tripod ve dalga yürüyüşlerini açıklayın. Hangisini ne zaman kullanırsınız?**
Tripod: üçer bacaklık iki grup dönüşümlü çalışır, duty 0.5, hep üç ayak yerde. Hızlı (burada 0.20 gövde boyu/s), düz zemin için varsayılan. Dalga: bir seferde bir bacak, duty 5/6, hep beş ayak yerde. Daha yavaş (0.5 döngü/s'de 0.12 L/s), en kararlı; engebeli zeminde veya tork tepeleri önemliyse.

**S11. Gövde hızı yürüyüş parametreleriyle nasıl ilişkili?**
hız = adım uzunluğu x frekans / duty. Stance sırasında ayak bir adım uzunluğu kadar geri gider ve stance duty/frekans saniye sürer. Tripod: 0.04 x 0.5 / 0.5 = 40 mm/s. MuJoCo 39.7 mm/s ölçtü (%99).

**S12. Ayak yolu nasıl çalışıyor ve swing neden yumuşatılmış?**
Stance: gövde hızında geriye düz çizgi (ayak kaymamalı). Swing: ileri ve yukarı bir eğri. İleri hareketi `-0.5 cos(pi t)` ile yumuşatıyorum, böylece kalkışta ve inişte hız sıfır; kaldırma `sin^1.5`. Bu, 0.85 döngü/s'de dalga yürüyüşünün servo tork tepesini stall'un %94'ünden %71'ine indirdi. Düz sinüs kaldırma eklem sınırlarını aşıyordu (geride iken yüksek ayak); bir test yakaladı.

**S13. Adım yüksekliğiniz 15 mm ama config eskiden 30 mm diyordu. Neden? (Artık config de 15 mm diyor.)**
Nominal duruş yüksekliğinden bacaklar yaklaşık 15 mm'de eklem sınırlarına ulaşıyor (5° payla; paysız 19 mm). Bu bir tasarım bulgusu: bacak kısa ve bağlı tablo dar. Seçenekler: config varsayılanını düşürmek, gövdeyi yükseltmek (55 mm yükseklikte 26 mm) veya M1'den tabloyu genişletmesini istemek. `GEOMETRY_REVIEW.md`'de bildirdim.

**S14. Kinematik animasyonunuz varken neden MuJoCo'da simüle ediyorsunuz?**
Animasyon sadece geometriyi gösterir. MuJoCo yerçekimi, temas, sürtünme, kütle ve servo tork sınırlarını ekler; böylece robotun gerçekten durup yürüdüğünü ve servoların ne kadar zorlandığını gösterebilir. Kinematiğin gösteremeyeceği şeyleri gösterdi: tahminin %1'i içinde hız, çok düşük sürtünmede bile kayma olmaması ve tork payları.

**S15. MuJoCo sonucuna ne kadar güvenilir? Simülasyon-gerçek farkı nedir?**
Erken bir tahmin olarak orta düzeyde. Servo modeli basit bir konum servosu (katalogdan kp, sönüm, tork sınırı); boşluk, gerilim düşmesi veya hız sınırı yok. Atalet kütle merkezi etrafında varsayıldı, zemin düz ve rijit. İki modelle (benimki ve M1'in CAD modeli) çapraz kontrol ettim: aynı sonuçlar. Özellikle tork payları basılmış test bacağında ölçülmeli.

**S16. Yaml, femur servosunun 25-30 mm erişimin ötesinde tork sınırına yakın olduğunu söylüyor, ama simülasyonunuz 30 mm'de %46 gösteriyor. Hangisi doğru?**
İkisi tutarlı olabilir. Benim sayım katalog stall torkunu (0.216 N*m) kullanıyor. Uyarı, gerçek servolar yaklaşık yarısını verirse (yaml'ın kendisi gerçek birimlerin sıklıkla daha zayıf olduğunu söylüyor) veya dinamik yükler eklenirse geçerli olur. Yani simülasyon kağıt üzerinde pay gösteriyor, kanıt değil; gerçek bir bacakta ölçüm bunu çözer.

**S17. Labirent algoritmanızı açıklayın. Sol el kuralı neden işe yarıyor?**
Döngüsüz bir labirentte (ağaç) duvarlar ada içermeyen tek bir bağlı eğri oluşturur; bu yüzden duvarı takip etmek her koridoru gezer ve hedefte biter. Robot yalnızca üç mesafe kullanır (ön, sol, sağ), ToF sensörleri gibi: sol açıksa sola dön, değilse ileri, değilse sağa, değilse geri dön. Her koridor en fazla iki kez geçilir. 125 rastgele labirent test edilir.

**S18. Labirentte döngü olsaydı?**
O zaman sol el kuralı bir ada etrafında sonsuza dek dönebilir. Proje döngüsüz labirent vaat ediyor. Kod, sonsuz döngü yerine hamle sınırından sonra vazgeçer (test edildi). Döngüler için Tremaux veya flood fill gibi bir haritalama algoritması gerekir.

**S19. Davranış bacaklara nasıl bağlanıyor?**
`maze_walk.py`: plan yürüyüş komutlarına dönüşür: bir hücre, 35 mm adımlarla 5 döngü (0.35 m), bir dönüş, olduğu yerde dönme. Simüle IMU yaw'ına P denetleyici her dönüşü bitirir ve yönü tutar. Geri besleme olmadan yön kaydı ve konum hatası 177 mm'ye ulaştı (duvara çarpardı); geri beslemeyle 47 mm toleransa karşı 32 mm. Bu açık döngü ile geri besleme farkıdır.

**S20. Robot nasıl dönüyor ve geri yürüyor?**
Geri = negatif adım uzunluğu (aynı yolun aynası). Dönme = her ayak ayrıca gövde merkezi etrafında `yaw_step * u` kadar yay çizer (gövde sisteminde döndürme, sonra `hx_body_to_leg` ile bacak sistemine çevirme). Olduğu yerde dönme adım başına 20°'ye kadar sınırlar içinde; ama 40 mm adımlarla birleşince adım başına 5° bile sınırları aşıyor, yani virajlar kısa adım ister. Ölçülen: 14.5°/s, tahmin 15°/s.

**S21. Tırmanabiliyor mu? Sayılar nedir?**
Proje 0.3 H tırmanmayı vaat ediyor. H çıplakken 76.6 mm, yani 23 mm. Gövde 55 mm'ye yükseltilip adım yüksekliği 26 mm yapılınca robot 20, 23 ve 26 mm basamakları aştı (açık döngü); 30 mm basamak engelledi. Nominal 45 mm yükseklikte tırmanamaz (en çok 15 mm adım yüksekliği).

**S22. H nedir ve kapak eklenince ne değişir?**
H, duruş pozunda yerden gövdenin üstüne kadar yüksekliktir: bugün 76.6 mm (çıplak). Son robotta kapak var, yani H daha büyük (kapak kalça servolarını örterse yaklaşık 95 mm). Kapak gövdeyle hareket eder, ayakta ve çömelmişken aynı miktarı ekler: çömelmiş yüksekliğin H içindeki payı %80'den %84-87'ye çıkar. Çömelme (<= %60) ve aralık (<= %80) vaatleri zorlaşır, 0.3 H de 23'ten 28.5 mm'ye çıkar. Ekip H'yi kapaklı son robot üzerinden tanımlamalı.

**S23. Hangi proje vaatleri karşılanmıyor, neden? Ne öneriyorsunuz?**
0.6 H'ye çömelme ve 0.8 H aralık (en alçak poz H'nin %80'i; femur ekseni 14 mm olmalı, yaml en az 30 mm diyor), adım yüksekliği (15 mm, vaat 20-30 mm) ve kendini doğrultma (servo maliyeti için iptal). Nedenler: kısa bacaklar (36 + 53.8 mm) ve zayıf servolar. Öneriler: daha uzun bacaklar veya daha düşük en az gövde yüksekliği, genişletilmiş bağlı sınır tablosu, ölçülmüş servo torku ve H'nin net tanımı. Hepsi M1 için yazıldı.

**S24. Bağlı (coupled) sınır tablosu nedir, neden gerekli?**
Femur ve tibia aralıkları birbirine bağlı (bazı kombinasyonlarda parçalar birbirine veya gövdeye çarpar). M1'in CAD analizi 8 satır veriyor: her femur açısı için izin verilen tibia aralığı. Kodum temkinli ara değer alıyor (iki komşu satırın kesişimi). Örnek: femur 60° iken tibia yalnızca -60° ile -15° arasında olabilir.

**S25. Kontrol neden 50 Hz, fizik neden 500 Hz?**
Hobi servoları 50 Hz PWM ile sürülür (PCA9685 50 Hz çalışır), yani komutlar 50 Hz'den hızlı değişemez. Fiziğin kararlı temas simülasyonu için daha küçük bir zaman adımına (2 ms) ihtiyacı var.

**S26. Bunu gerçek robotta nasıl test edersiniz?**
Önce basılmış tek test bacağı (M1'in G1'i): IK hedeflerini verip ayak konumunu ve servo akımını modelle karşılaştırırım; gerçek tork ve hızı ölçerim. Sonra tam robot bir standda, sonra düşük hızda tripod yürüyüşü. Kalibrasyon (sıfırda darbe genişliği, yön, mikrosaniye başına derece) M2'nin yazılımına ait; M4 eklem açılarını yaml'daki kurala göre verir.

**S27. Sırada ne yapardınız, neler eksik?**
Açık işler: uzun adımlı virajlar, IMU ve ToF kullanan kapalı döngü yürüyüş (engeller, eğimler), ölçülmüş servo verisi ve ekiple H, adım yüksekliği varsayılanı ve C17/C++17 konusunda anlaşmak. Kendini doğrultma iptal.

**S28. Çalışmayı nasıl organize ettiniz, git'i nasıl kullandınız?**
Her şey `genel-demo/m4-demo/` içinde `ali/m4-demo` dalında; `main`'e dokunulmadı ve değişiklikler pull request ile girer. Yaml M1'in dosyası ve hiç düzenlenmez. Her değişiklikte testler çalışır (C için `ctest`, Python için `unittest`). Depoda `README.md` (nasıl çalıştırılır), `STATUS.md` (yapıldı, yapılmadı, açık noktalar) ve bu çalışma dosyası var.

**S29. Hepsini kendiniz mi yazdınız? Yapay zeka ne yaptı?**
Dürüst ol. Claude Code'u yönlendirmemle bir yardımcı olarak kullandım: kodun ve testlerin çoğunu o yazdı; hedefleri ben koydum, sonuçları kontrol ettim, kararları (örneğin kendini doğrultmayı iptal etmek, kapak sorusu, hangi servoyu varsaymak) ben verdim ve her parçayı açıklayabilirim. Bu çalışma dosyası ve testler bunun için var. (S2-S7 ve S10-S13 cevaplarını notsuz bil.)

**S30. Bulduğunuz en büyük sorun neydi ve ne öğrendiniz?**
Tasarım birkaç vaadi karşılamıyor (çömelme, aralık, adım yüksekliği) ve kapak durumu kötüleştiriyor; bunu demoda saklamak yerine M1 için sayılarla yazdım. Teknik dersler: oran gereksinimi paydanın neyi içerdiğine bağlıdır; açık döngü kayar, geri besleme düzeltir (labirent yönü); testler gerçek hataları yakalar (dalga sırası, sinüs kaldırma); ve tek kaynak dosyadan kod üretmek tasarım değişikliğini ucuz yaptı.

---------------------------------------------------------------------------------------------------

# BÖLÜM E: NASIL ÖĞRENİLİR (yaklaşık 5 saat)
1. Dört demoyu `DEMO_GUIDE.md` ile çalıştır (30 dk). Önce izle, sonra oku.
2. `src/kinematics.c`'yi yanında `test/test_kinematics.cpp` ile oku (45 dk). Bir nokta için IK'yı elle yeniden hesapla.
3. `python/gait_path.py` ve `gait.py` oku (45 dk). Kağıda bir tripod ve bir dalga döngüsü çiz (faz 0, 0.25, 0.5, 0.75'te hangi bacaklar havada).
4. `wall_follow.py` (`decide`) ve `maze.py` oku (45 dk). 3x3 bir labirenti sol el kuralıyla elle çöz.
5. `mujoco_walk.py` (kontrol döngüsü) ve `maze_walk.py` oku (45 dk).
6. Bilerek bir şey boz ve hatayı oku: IK'da bir işareti çevir, bir tripod grubunu değiştir, dalga sırasını değiştir, `atan2(l, u)` terimini sil (40 dk).
7. `GEOMETRY_REVIEW.md` ve `STATUS.md` oku; her açık noktayı tek cümleyle anlatmaya hazır ol (30 dk).
8. Bölüm D'yi kendi kelimelerinle sesli çalış (60 dk).

# BÖLÜM F: SÖZLÜK
- **IK / FK**: ters / ileri kinematik. **DOF**: serbestlik derecesi (18). **Coxa, femur, tibia**: üç bacak eklemi (kalça dönüşü, uyluk, baldır).
- **Stance / swing**: ayak yerde / havada. **Duty**: döngünün stance'ta geçen oranı. **Faz (phase)**: döngüdeki konum (0-1).
- **Tripod / dalga yürüyüşü**: bir seferde üç bacak / bir seferde bir bacak.
- **Stall torku**: servonun verebileceği en yüksek tork (MG90S için 0.216 N*m). **kp**: modelde konum servosunun sertliği.
- **Bağlı sınırlar (coupled limits)**: birbirine bağlı femur/tibia sınırları. **Pay (margin)**: sınıra güvenlik mesafesi (5°).
- **Oracle (referans)**: test için güvenilir cevap dosyası. **Açık döngü / kapalı döngü**: geri beslemesiz / geri beslemeli.
- **H**: duruş pozunda yerden gövdenin üstüne yükseklik (çıplak 76.6 mm). **ToF**: uçuş süresi mesafe sensörü. **IMU**: atalet sensörü (yaw ve eğim verir).
- **Git**: **commit** dalında bir anlık görüntü kaydeder; **push** onu GitHub'a yükler; **pull request** dalını `main`'e birleştirmeyi ister. `main`'e doğrudan dokunmayız.
