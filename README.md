# Otonom Küp İtme Robotu · ROS 2

**CSE412 / BYM412 Robotik Yarışması.** Diferansiyel sürüşlü robotumuz 6 × 4 m'lik arenada üç renkli küpü bulur ve her birini kendi renginin hedef bölgesine iter. Robot görevi tamamen otonom yapar, insan müdahalesi yoktur.

![Gazebo arenası](docs/phase2_gazebo_final.png)

> **Bu sayfa (`main`) projenin resmî (teslim) sürümüdür:** iclalversion4, 5 Aralık 2026. Aşağıdaki komutlar onu çalıştırır.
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

# 2) Görevi başlat (Gazebo ve RViz pencereleri açılır)
ros2 launch competition_bringup hizli_gorev.launch.py
```

Görev bitince terminalde `x/3 RGB delivery checks passed in … simulated seconds` satırı çıkar.

Pencereler olmadan (daha hızlı simülasyon) çalıştırmak için:
`ros2 launch competition_bringup hizli_gorev.launch.py gui:=false rviz:=false`

### Takılırsa
Önceki koşudan kalan süreçler ya da ROS kilit dosyaları yeni koşunun başlamasını engelleyebilir. Belirtisi: görev `Waiting for Nav2…` satırında kalır ya da `RTPS_TRANSPORT_SHM Error` görünür. Çözüm:

```bash
pkill -f "ign gazebo"; pkill -f ros2; pkill -f rviz2
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
```

WSL'de en garantisi PowerShell'de `wsl --shutdown` çalıştırıp Ubuntu'yu yeniden açmaktır.

---

## Sonuçlar

| Tarih | Sonuç | Süre |
|---|---|---|
| 5 Aralık 2026 | 3 / 3 | **191,3 s** |
| 5 Aralık 2026 | 3 / 3 | **215,0 s** |
| 6 Aralık 2026 | 2 / 3 (mavi 2. segmentte güvenlik durdurması, atlandı) | 165,7 s |

Sınır 480 s. Süreler simülasyon zamanıdır.

---

## Tüm sürümler ve nasıl çalıştırılır

| Sürüm | Tarih | Süre | Branch | Komut |
|---|---|---|---|---|
| **Resmî sürüm (teslim), iclalversion4** | 5 Aralık 2026 | **191–215 s** | `main` | `ros2 launch competition_bringup hizli_gorev.launch.py` |
| İlk çalışan sürüm, cube_pusher | 28 Kasım 2026 | 262–283 s | `ilk-surum-262-283sn-28kasim` | `ros2 launch competition_bringup competition_task.launch.py` |
| Tüm görev denemeleri (chatgpt v8–v16, iclalversion1–10) | 4–5 Aralık 2026 | 3/3 olanlar 191–226 s | `arsiv-denemeler-4-5aralik` | sadece inceleme için |
| Hızlandırma ölçüm notları | 5 Aralık 2026 | – | `arsiv-hizlandirma-notlari-5aralik` | sadece inceleme için |

Başka bir sürümü indirip çalıştırmak (örnek: ilk sürüm):

```bash
git clone -b ilk-surum-262-283sn-28kasim https://github.com/iclal1/robotik.git robotik_ilk
cd robotik_ilk
source /opt/ros/humble/setup.bash
colcon build --symlink-install && source install/setup.bash
ros2 launch competition_bringup competition_task.launch.py
```

Etiketler: `v2.0-191sn` = resmî (teslim) sürüm, `v1.0-263sn` = ilk çalışan sürüm.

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
    D --> M[Görev düğümü<br/>iclalversion4]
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
│   │   ├── competition_task_iclalversion4.launch.py ← görevin asıl launch dosyası
│   │   ├── competition.launch.py                    ← arena + sensör köprüleri
│   │   ├── competition_mapping.launch.py            ← SLAM ile harita çıkarma
│   │   └── competition_nav2.launch.py               ← kayıtlı harita + Nav2
│   ├── scripts/
│   │   ├── iclalversion4.py                         ← görev düğümü
│   │   ├── cube_detector_competition_final_v4.py    ← RGB küp tespiti
│   │   └── …                                        ← görev zinciri ve temel modüller
│   └── config/                                      ← Nav2, köprü ve harita ayarları
├── competition_robot_description/                   ← robot URDF/xacro
└── competition_simulation/                          ← arena dünyası
maps/                                                ← SLAM ile çıkarılan haritalar
docs/                                                ← kurulum, çalıştırma ve mimari notları
```

**Görev zinciri.** `iclalversion4.py` önceki sürümlerin üzerine kuruludur; her halka bir öncekini içe aktarır:
`cube_pusher_competition_final_v3 → v6` → `cube_pusher_chatgpt_v8 → v16` → `iclalversion → iclalversion4`.
Bu dosyaların hepsi görevin çalışması için gereklidir.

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
