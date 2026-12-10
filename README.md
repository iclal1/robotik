# Otonom Küp İtme Robotu · ROS 2

**CSE412 / BYM412 Robotik Yarışması.** Diferansiyel sürüşlü robotumuz 6 × 4 m'lik arenada üç renkli küpü bulur ve her birini kendi renginin hedef bölgesine iter. Robot görevi tamamen otonom yapar, insan müdahalesi yoktur.

![Gazebo arenası](docs/phase2_gazebo_final.png)

> **Bu sayfa (`main`) projenin resmî (teslim) sürümüdür:** gorev_s17_teslim, 7 Aralık 2026. Aşağıdaki komutlar onu çalıştırır.
> Diğer sürümler için: [Tüm sürümler](#tüm-sürümler-ve-nasıl-çalıştırılır).

---

## Çalıştırma

Ortam: **Ubuntu 22.04 · ROS 2 Humble · Gazebo Fortress**

```bash
# 0) Sadece ilk sefer: ROS 2 Humble, Gazebo Fortress ve bağımlılıkları kurar
./install.sh

# 1) Derle (reponun kök klasöründe)
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# 2) Görevi başlat (Gazebo penceresi açılır)
ros2 launch competition_bringup hizli_gorev.launch.py
```

Görev bitince terminalde `x/3 RGB delivery checks passed in … simulated seconds` satırı çıkar.

Pencereler olmadan (daha hızlı simülasyon) çalıştırmak için:
`ros2 launch competition_bringup hizli_gorev.launch.py gui:=false`

RViz'i de açmak için `rviz:=true` (simülasyonu belirgin şekilde yavaşlatır).

### Takılırsa
Önceki koşudan kalan süreçler ya da ROS kilit dosyaları yeni koşunun başlamasını engelleyebilir. Belirtisi: görev `Waiting for Nav2…` satırında kalır ya da `RTPS_TRANSPORT_SHM Error` görünür. Çözüm:

```bash
pkill -f "ign gazebo"; pkill -f ros2; pkill -f rviz2
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
```

WSL'de en garantisi PowerShell'de `wsl --shutdown` çalıştırıp Ubuntu'yu yeniden açmaktır.

---

## Sonuçlar

**gorev_s17_teslim** (7 Aralık 2026), aynı bilgisayarda art arda 6 koşu (pencereler kapalı):

| Koşu | Sonuç | Süre |
|---|---|---|
| 1 | 3 / 3 | 200,4 s |
| 2 | 3 / 3 | 203,7 s |
| 3 | 3 / 3 | 236,5 s |
| 4 | 3 / 3 | **193,6 s** |
| 5 | 3 / 3 | 205,1 s |
| 6 | 3 / 3 | 245,2 s |

**6 koşuda 6 tam başarı**, ortanca 204,4 s, ortalama 214,1 s. Sınır 480 s; süreler simülasyon zamanıdır. 236,5 s ve 245,2 s'lik koşularda bir yerleşme denemesi tekrarlandı (kurtarma çalıştı, küp atlanmadı).

Aynı gün aynı koşullarda önceki sürümler:

| Sürüm | Tam başarı | 3/3 koşuların süresi |
|---|---|---|
| gorev_s04_hizli_nav2 | 0 / 5 | – (5 Aralık'ta iki kez: 191,3 s ve 215,0 s) |
| gorev_s13_mavi_son_parca | 5 / 7 | 184–208 s |
| gorev_s14_bekleme_sayaci | 4 / 5 | 188–236 s |
| gorev_s15_mavi_pay_esigi | 5 / 6 | 184–215 s |
| gorev_s16_mavi_rota_bolme | 6 / 6 | 200–233 s (ortanca 210 s) |
| **gorev_s17_teslim** (16 + yüklü itme 0,25 m/s, geri çekilme 0,30 m/s) | **6 / 6** | **194–245 s (ortanca 204 s)** |

Aynı mavi köşe çözümünü kullanan sürümlerin (16, 17 ve aynı davranıştaki 18) toplamı: **18 koşuda 17 tam başarı**. Tek başarısız koşuda kırmızı bir kez küpün dibinde takılıp atlandı.

### Güvenilirlik ve hız düzeltmeleri (gorev_s11 … gorev_s17)
gorev_s04_hizli_nav2'nin hızları korunarak tekrar koşularında görülen atlama nedenleri giderildi:

| Sorun | Düzeltme |
|---|---|
| Köşede itme öncesi hizalama 4–16 mm tolerans dışı → küp atlanıyordu | Köşe toleransı 6,5 cm; başarısızlıkta gözlem noktasına dönüp yeniden planlama (gorev_s06, gorev_s07, gorev_s12) |
| İtme durdu, küp kıpırdamadı → ilk denemede atlanıyordu | Ölçülen küp konumundan bir kez yeniden yanaşma (gorev_s11_ilerlemesiz_itme) |
| Mavi son segmentte B duvarı ucunda dönerken takılma | 2. segment 10 cm daha doğuda bitiyor, dönüşten önce küpün 0,50 m arkasına düz gidiliyor (gorev_s13_mavi_son_parca) |
| "Takıldı" sayacı hata sonrası sıfırlanmıyordu → hiçbir yeniden deneme gerçekten çalışmıyordu | Sayaç hata anında sıfırlanıyor (gorev_s14_bekleme_sayaci) |
| **Mavi köşe:** robotun duracağı nokta güney duvarına 32 cm, planlayıcı 0 ± 4 mm boşluk buluyordu (kalan bütün atlamaların nedeni) | Mavinin ilk itmesi ikiye bölündü: önce ~30° ile (−1,00; −0,85)'e, sonra açık alanda ~55° ile (−0,45; −0,05)'e. Köşedeki boşluk +21…+27 mm'ye çıktı (gorev_s16_mavi_rota_bolme) |
| Teslim edilmiş küplerin kamera görüntüsü engel sanılıyordu | Teslim edilmiş küpler kayıtlı konum + LiDAR ile korunuyor (gorev_s07_teslim_edilen_kup_filtresi) |

Bedeli: mavinin fazladan bir itmesi, ortalama ~20 s. gorev_s17_teslim bunun bir kısmını yüklü itme hızını 0,22 → 0,25 m/s ve geri çekilme hızını 0,21 → 0,30 m/s yaparak geri aldı (ortanca 210 → 204 s).

---

## Tüm sürümler ve nasıl çalıştırılır

| Sürüm | Tarih | Süre | Branch | Komut |
|---|---|---|---|---|
| **Resmî sürüm (teslim), gorev_s17_teslim** | 7 Aralık 2026 | **194–245 s** (6 koşuda 6 × 3/3) | `main` | `ros2 launch competition_bringup hizli_gorev.launch.py` |
| gorev_s16_mavi_rota_bolme (aynı rota, düşük itme hızı) | 6 Aralık 2026 | 200–233 s (6 koşuda 6 × 3/3) | `main` | `ros2 launch competition_bringup gorev_s16_mavi_rota_bolme.launch.py gui:=true` |
| gorev_s13_mavi_son_parca (daha hızlı, mavi köşede ara sıra atlıyor) | 6 Aralık 2026 | 184–208 s (7 koşuda 5 × 3/3) | `main` | `ros2 launch competition_bringup gorev_s13_mavi_son_parca.launch.py` |
| Önceki hızlı sürüm, gorev_s04_hizli_nav2 | 5 Aralık 2026 | 191–215 s (tekrarlarda küp atlıyor) | `main` | `ros2 launch competition_bringup gorev_s04_hizli_nav2.launch.py` |
| İlk çalışan sürüm, cube_pusher | 28 Kasım 2026 | 262–283 s | `ilk-surum-262-283sn-28kasim` | `ros2 launch competition_bringup competition_task.launch.py` |
| Tüm görev denemeleri (o daldaki eski adlarıyla chatgpt v8–v16, iclalversion1–10) | 4–5 Aralık 2026 | 3/3 olanlar 191–226 s | `arsiv-denemeler-4-5aralik` | sadece inceleme için |
| Hızlandırma ölçüm notları | 5 Aralık 2026 | – | `arsiv-hizlandirma-notlari-5aralik` | sadece inceleme için |

Başka bir sürümü indirip çalıştırmak (örnek: ilk sürüm):

```bash
git clone -b ilk-surum-262-283sn-28kasim https://github.com/iclal1/robotik.git robotik_ilk
cd robotik_ilk
source /opt/ros/humble/setup.bash
colcon build --symlink-install && source install/setup.bash
ros2 launch competition_bringup competition_task.launch.py
```

Etiketler: `v5.0-gorev-s17-teslim` = resmî (teslim) sürüm, `v4.0-iclalversion16` (= gorev_s16), `v3.0-iclalversion13` (= gorev_s13), `v2.0-191sn` (= gorev_s04), `v1.0-263sn` = ilk çalışan sürüm.

---

## Mimari

```mermaid
flowchart LR
    subgraph SIM[Gazebo Fortress]
        R[Robot<br/>LiDAR · RGB kamera · odometri]
    end
    R -- ros_gz_bridge --> S[/scan · /camera · /odom/]
    S --> L[AMCL + map_server<br/>kayıtlı SLAM haritası]
    S --> D[cube_detector<br/>RGB küp tespiti]
    L --> N[Nav2<br/>Navfn + Regulated Pure Pursuit]
    D --> M[Görev düğümü<br/>gorev_s17_teslim]
    L --> M
    N <--> M
    M --> G[cmd_vel_guard<br/>güvenlik katmanı]
    G -- cmd_vel --> R
```

| Katman | Ne yapar |
|---|---|
| **Algı** | LiDAR ile engel ve konum. RGB kamera ile küpün rengini, merkezini ve hedefe giriş durumunu ölçer. |
| **Konumlama** | Önceden SLAM Toolbox ile çıkarılan harita ve AMCL. |
| **Planlama** | Nav2 küpün arkasındaki hazırlık noktasına götürür. İtme rotaları duvar geçitlerinden geçen sabit segmentlerdir. |
| **Görev** | Durum makinesi: yaklaş → hizalan → it → hedefi RGB ile doğrula → geri çekil → sıradaki küp. Kurtarma davranışları da burada. |
| **Güvenlik** | Engel bekçisi (LiDAR, harita, küp konumları, kamera) çarpışma riskinde hareketi durdurur. |

---

## Depo yapısı

```
src/
├── competition_bringup/
│   ├── launch/
│   │   ├── hizli_gorev.launch.py                    ← görevi başlatan komut
│   │   ├── gorev_s17_teslim.launch.py ← görevin asıl launch dosyası
│   │   ├── competition.launch.py                    ← arena + sensör köprüleri
│   │   ├── competition_mapping.launch.py            ← SLAM ile harita çıkarma
│   │   └── competition_nav2.launch.py               ← kayıtlı harita + Nav2
│   ├── scripts/
│   │   ├── gorev_s17_teslim.py                        ← görev düğümü
│   │   ├── cube_detector_competition_final_v4.py    ← RGB küp tespiti
│   │   └── …                                        ← görev zinciri ve temel modüller
│   └── config/                                      ← Nav2, köprü ve harita ayarları
├── competition_robot_description/                   ← robot URDF/xacro
└── competition_simulation/                          ← arena dünyası
maps/                                                ← SLAM ile çıkarılan haritalar
docs/                                                ← kurulum, çalıştırma ve mimari notları
```

**Görev zinciri.** `gorev_s17_teslim.py` önceki sürümlerin üzerine kuruludur; her halka bir öncekini içe aktarır:
`kup_itici_t03 … t06` → `kup_itici_t08 … t16` → `gorev_s00 … s04` → `gorev_s06, s07` → `gorev_s11 … s17`.
Bu dosyaların hepsi görevin çalışması için gereklidir. Her dosyanın başındaki açıklama, o sürümün hangi koşuda görülen hangi sorunu çözdüğünü anlatır.

**Dosya adları.** `kup_itici_tNN_*` temel itme ve güvenlik katmanıdır, `gorev_sNN_*` bunun üzerine eklenen görev düzeltmeleridir. Numara sırayı, adın geri kalanı sürümün ne değiştirdiğini söyler. 10 Aralık 2026'da yeniden adlandırıldılar; kod değişmedi.

| Yeni ad | Eski ad | Ne değiştirdi |
|---|---|---|
| kup_itici_t03_temel_gorev | cube_pusher_competition_final_v3 | Temel görev: rotalar, itme, geri çekilme, çarpışma koruması |
| kup_itici_t04_rgb_dogrulama | cube_pusher_competition_final_v4 | Kesintisiz geçiş ve kamerayla teslim doğrulaması |
| kup_itici_t05_yesil_genis_donus | cube_pusher_competition_final_v5 | Yeşilin ilk itmesinde daha geniş, kamerayla denetlenen dönüş |
| kup_itici_t06_yesil_hizalama | cube_pusher_competition_final_v6 | Yeşil hizalama döngüsü kamera hatalarıyla kapatıldı |
| kup_itici_t08_kose_yerlesme | cube_pusher_chatgpt_v8 | Köşedeki kırmızı/mavi için korumayı hesaba katan yerleşme |
| kup_itici_t09_yarim_itmeye_devam | cube_pusher_chatgpt_v9 | Yarım kalan itmeye yeniden ölçüp devam |
| kup_itici_t10_kose_ilk_temas | cube_pusher_chatgpt_v10 | Köşe küpünde ilk temas hizalaması |
| kup_itici_t11_baslangica_donmeden | cube_pusher_chatgpt_v11 | Kurtarmada eski rotayı baştan oynatmama |
| kup_itici_t12_kose_pay_esigi | cube_pusher_chatgpt_v12 | Köşe planlayıcısının pay eşiği |
| kup_itici_t13_olculen_kupe_devam | cube_pusher_chatgpt_v13 | Ölçülen küp konumundan devam |
| kup_itici_t14_arkadan_yaklasma | cube_pusher_chatgpt_v14 | Kayan küpe önce arkasından yaklaşma |
| kup_itici_t15_arka_poz_iyilestirme | cube_pusher_chatgpt_v15 | Arka yaklaşma pozunun inceltilmesi |
| kup_itici_t16_surekli_itme | cube_pusher_chatgpt_v16 | Kamerayla yönlendirilen kesintisiz itme |
| gorev_planlayici | iclalversion_planner | Köşe pozu geometri yardımcıları |
| gorev_s00_geri_once_kurtarma | iclalversion | Önce geri çekilip ölçen küp kurtarma |
| gorev_s01_kose_olcumu | iclalversion1 | Köşede kamera ölçümü düzeltmeleri |
| gorev_s02_esnek_hizalama | iclalversion2 | Hizalama toleransı 7 cm |
| gorev_s03_hizli_yuklu_itme | iclalversion3 | Daha hızlı yüklü itme, kırmızı 2. parça ucu |
| gorev_s04_hizli_nav2 | iclalversion4 | Nav2 0,64 m/s ve süre kazançları (191 s) |
| gorev_s06_kose_yeniden_deneme | iclalversion6 | Köşe itmesinden önce yeniden deneme |
| gorev_s07_teslim_edilen_kup_filtresi | iclalversion7 | Teslim edilmiş küpü engel sanmama |
| gorev_s11_ilerlemesiz_itme | iclalversion11 | Duran itmeye bir kez yeniden bağlanma |
| gorev_s12_kose_gozlemden_tekrar | iclalversion12 | Köşede gözlem noktasından yeniden deneme |
| gorev_s13_mavi_son_parca | iclalversion13 | Mavi son parça: önce 0,50 m geriye düz git |
| gorev_s14_bekleme_sayaci | iclalversion14 | Hata sonrası bekleme sayacı sıfırlanır |
| gorev_s15_mavi_pay_esigi | iclalversion15 | Mavi köşe pay eşiği −5 mm (deneme) |
| gorev_s16_mavi_rota_bolme | iclalversion16 | Mavinin ilk itmesi ikiye bölündü |
| **gorev_s17_teslim** | iclalversion17 | Yüklü itme 0,25 m/s, geri çekilme 0,30 m/s — teslim sürümü |


### Diğer modlar

```bash
# Sadece arena ve sensörler
ros2 launch competition_bringup competition.launch.py gui:=true rviz:=true

# SLAM ile yeni harita çıkarma (./run.sh de bunu yapar)
ros2 launch competition_bringup competition_mapping.launch.py gui:=false rviz:=true
```

---

## Ekip

| | GitHub |
|---|---|
| İclal | [iclal1](https://github.com/iclal1) |
| Kaan Tunalı | [KaanTunali](https://github.com/KaanTunali) |
| Mehmet Alper Kocaoğlu | [mehmetalper04](https://github.com/mehmetalper04) |

Ayrıntılı dokümanlar: [kurulum](docs/SETUP_TR.md) · [çalıştırma](docs/RUN_GUIDE_TR.md) · [mimari](docs/ARCHITECTURE.md) · [bilinen sorunlar](docs/KNOWN_ISSUES.md)
