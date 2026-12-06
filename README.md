# Otonom Küp İtme Robotu · ROS 2

**CSE412 / BYM412 Robotik Yarışması.** Diferansiyel sürüşlü robotumuz 6 × 4 m'lik arenada üç renkli küpü bulur ve her birini kendi renginin hedef bölgesine iter. Robot görevi tamamen otonom yapar, insan müdahalesi yoktur.

![Gazebo arenası](docs/phase2_gazebo_final.png)

| | |
|---|---|
| **Sonuç** | 3 / 3 küp hedefte |
| **Süre** | **191,3 s** ve **215,0 s** (iki tam koşu, sınır 480 s) |
| **Ortam** | Ubuntu 22.04 · ROS 2 Humble · Gazebo Fortress |
| **Görev sürümü** | `iclalversion4` |

---

## Hızlı başlangıç

```bash
# 1) Kurulum (ROS 2 Humble + Gazebo Fortress + bağımlılıklar), sadece ilk sefer
./install.sh

# 2) Derleme
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# 3) Yarışma görevi
ros2 launch competition_bringup competition_task_iclalversion4.launch.py gui:=true rviz:=true
```

`gui:=true` Gazebo penceresini, `rviz:=true` RViz'i açar. Önceki koşudan açık kalan süreçler varsa önce şunu çalıştırın:
`pkill -f "ign gazebo"; pkill -f ros2; pkill -f rviz2`

Görev bitince terminalde `3/3` ve toplam süre yazar.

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
├── competition_bringup/          # launch, config, görev ve algı düğümleri
│   ├── launch/
│   │   ├── competition_task_iclalversion4.launch.py   ← yarışma görevi
│   │   ├── competition.launch.py                      ← arena + sensör köprüleri
│   │   ├── competition_mapping.launch.py              ← SLAM ile harita çıkarma
│   │   └── competition_nav2.launch.py                 ← kayıtlı harita + Nav2
│   ├── scripts/
│   │   ├── iclalversion4.py                ← görev düğümü (giriş noktası)
│   │   ├── cube_detector_competition_final_v4.py
│   │   └── …                               ← görev zinciri ve temel modüller
│   └── config/                             ← Nav2, köprü ve harita ayarları
├── competition_robot_description/  # robot URDF/xacro
└── competition_simulation/         # arena dünyası
maps/                               # SLAM ile çıkarılan haritalar
docs/                               # kurulum, çalıştırma ve mimari notları
```

**Görev zinciri.** `iclalversion4.py` önceki sürümlerin üzerine kuruludur ve her halka bir öncekini içe aktarır:
`cube_pusher_competition_final_v3 → v6` → `cube_pusher_chatgpt_v8 → v16` → `iclalversion → iclalversion4`.
Bu dosyaların hepsi görevin çalışması için gereklidir.

---

## Diğer modlar

```bash
# Sadece arena ve sensörler
ros2 launch competition_bringup competition.launch.py gui:=true rviz:=true

# SLAM ile yeni harita çıkarma (./run.sh de bunu yapar)
ros2 launch competition_bringup competition_mapping.launch.py gui:=false rviz:=true
```

---

## Sürümler ve branch'ler

| Ad | İçerik |
|---|---|
| `main` · etiket `v2.0-191sn` | **Teslim sürümü** (bu sayfa) |
| `teslim-oncesi-tum-denemeler` | Teslim sürümünün sadeleştirilmeden önceki hâli: tüm görev sürümleri ve launch dosyaları |
| `ilk-calisan-surum-madde11` · etiket `v1.0-263sn` | İlk çalışan sürüm: tek launch, 262–283 s |
| `kaan-hizlandirma-denemeleri` | Hızlandırma denemeleri (iclalversion1–7) ve ölçüm notları |

---

## Ekip

| | GitHub |
|---|---|
| İclal | [iclal1](https://github.com/iclal1) |
| Kaan Tunalı | [KaanTunali](https://github.com/KaanTunali) |
| Mehmet Alper Kocaoğlu | [mehmetalper04](https://github.com/mehmetalper04) |

Ayrıntılı dokümanlar: [kurulum](docs/SETUP_TR.md) · [çalıştırma](docs/RUN_GUIDE_TR.md) · [mimari](docs/ARCHITECTURE.md) · [bilinen sorunlar](docs/KNOWN_ISSUES.md)
