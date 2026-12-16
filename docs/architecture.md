# Mekanisme dan arsitektur sistem

## 1. Tujuan dan batas sistem saat ini

KY123 bergerak di world satu lantai dengan dua roda belakang penggerak dan dua caster depan. Model Gazebo menyediakan visual/collision/inertia, joint, plugin DiffDrive, dan sensor LiDAR 2D. ROS 2 menerima scan, joint roda, dan perintah gerak dari Gazebo. SLAM Toolbox membangun peta secara online async dan memuat pose graph pada sesi localization. Nav2 memakai peta baseline dan TF localization untuk uji goal. RViz menampilkan peta, scan, pose, footprint, dan jalur Nav2. [Dimensi dan asumsi](model-world.md) memisahkan angka yang diberikan pengguna dari perkiraan model.

```mermaid
flowchart LR
  K[Keyboard sementara] -->|Gazebo Transport| D[DiffDrive KY123]
  R[Nav2] --> B[ros_gz_bridge]
  B -->|/wheelchair/cmd_vel| D
  D --> O[Gazebo /wheelchair/odom]
  L[LiDAR Gazebo /wheelchair/scan] --> B
  O --> B
  B -->|/scan| S[SLAM Toolbox async]
  B -->|/wheel_states dan /cmd_vel_observed| T[odom_tf.py]
  T -->|/odom| V[RViz]
  T -->|odom → base_link| F[TF]
  X[static_transform_publisher] -->|base_link → lidar_link| F
  S -->|map → odom, /map| F
  S --> V
  F --> V
  B --> V
```

**Dua jalur kendali dipakai bergantian.** `drive-keyboard.sh` mengirim ke Gazebo secara langsung: `i` maju (0,25 m/s), `,` mundur, `j/l` putar (0,50 rad/s), `k` atau spasi berhenti. Nav2 mengirim `/cmd_vel` ke bridge. Jangan menjalankan dua pengirim gerak sekaligus. `run-stack.sh` adalah launcher gabungan opsional, sedangkan terminal terpisah lebih mudah untuk debug.

## 2. Model mekanik dan dinamika

Model SDF memuat `base_link`, dua link roda belakang, dua pasangan swivel/roll caster, dudukan LiDAR, aki, serta dua motor. Rangka utama menghubungkan dudukan ke caster dan roda; cross bar memberi detail penopang. Footrest tersambung ke frame, bukan mengambang. Motor digambarkan dekat roda belakang dengan sambungan yang terlihat. Joystick dan aki dimodelkan sebagai aksesori; joystick fisik yang akan dipakai belum direplikasi sebagai input elektronik.

| Kelompok joint | Joint | Fungsi dalam simulasi |
|---|---|---|
| Roda belakang | `left_drive_joint`, `right_drive_joint` | Putaran roda untuk DiffDrive |
| Caster depan | `left/right_caster_swivel_joint` | Putar arah caster |
| Caster depan | `left/right_caster_roll_joint` | Putar roda caster |
| Komponen tetap | `lidar_mount_joint`, `battery_pack_fixed_joint`, `left/right_motor_fixed_joint` | Pemasangan ke struktur |

Total yang dilaporkan generator: **11 link, 10 joint, 33,9 kg** (baseline 33,7 kg beserta aki, ditambah model LiDAR 0,2 kg). Posisi CoG model dari penjumlahan massa/inersia tiap link: **(-0,134; 0; 0,315) m** relatif terhadap model frame. Saat spawn `(19,8; 9,0; 0,01) m`, posisi CoG dunia menjadi sekitar `(19,666; 9,0; 0,325) m`. Bola/sumbu oranye CoG di Gazebo hanya visual dan tidak menambah massa/collision. Distribusi massa, CoG, dan inertia masih estimasi sehingga belum bisa dipakai sebagai hasil pengukuran kestabilan kursi fisik.

DiffDrive memakai separasi roda belakang **0,59 m** dan radius roda **0,16 m**. Hubungan kinematik ideal: `v = r(ω_R + ω_L)/2` dan `ω = r(ω_R - ω_L)/b`, dengan `r = 0,16 m`, `b = 0,59 m`. `/odom` mengintegrasikan kecepatan joint roda pada mode encoder ON dan perintah gerak pada mode OFF. `/odom_gazebo` berisi odometri DiffDrive sebagai referensi simulasi. Kontak caster, toleransi pintu, dan slip perlu divalidasi lewat uji gerak dinamis.

## 3. Sensor, bridge, dan koordinat

LiDAR simulasi berada di atas bar lurus pada posisi relatif `base_link` **x=0,39, y=0, z=0,70 m**. Profil awal: sapuan 360°, 1.440 sampel/putaran, 5,5 Hz, rentang 0,15–12 m. Batas 12 m memakai asumsi revisi A1M8-R5; revisi unit fisik belum diketahui. Bila unit adalah R4/lama, batas maks simulasi dan SLAM harus disesuaikan menjadi 6 m. Model belum mensimulasikan semua sifat optik/derau sensor nyata. Celah scan jauh di depan yang pernah terlihat bisa muncul dari rentang maksimal dan geometri pengamatan; diagnosis harus dimulai dari `/scan` mentah, bukan langsung menyetel algoritma SLAM.

| Dari Gazebo | Di ROS 2 | Arah |
|---|---|---|
| `/clock` | `/clock` | Gazebo → ROS |
| `/wheelchair/scan` | `/scan` | Gazebo → ROS |
| `/wheelchair/wheel_states` | `/wheel_states` | Gazebo → ROS |
| `/wheelchair/imu/{1,2,3}` | `/imu_{1,2,3}/raw` | Gazebo → ROS |
| `/model/mysella_ky123/pose` | `/gazebo/ky123_pose` | Gazebo → ROS |
| `/wheelchair/cmd_vel` (observasi) | `/cmd_vel_observed` | Gazebo → ROS |
| `/wheelchair/odom` | `/odom_gazebo` | Gazebo → ROS |
| `/wheelchair/cmd_vel` | `/cmd_vel` | ROS → Gazebo |

Rantai TF yang diharapkan saat SLAM aktif: `map → odom → base_link → lidar_link`. `odom_tf.py` menerbitkan estimasi `/odom` dan TF dinamis, dan static publisher membentuk `base_link → lidar_link`. Frame `map` ada setelah SLAM Toolbox aktif. RViz memakai Fixed Frame `map` dan `use_sim_time=true`; koordinat `map` dan world Gazebo tidak harus identik, tetapi arah serta perpindahan kursi harus konsisten. Model SDF 3D tampil di Gazebo. Profil RViz mapping, localization, replay, dan Nav2 dipilih sesuai sesi.

## 4. Pemetaan dan data yang dapat diulang

`slam_params.yaml` menjalankan SLAM Toolbox **online async** dengan resolusi peta 0,05 m, update peta 2 s, rentang LiDAR 0,15–12 m, ambang gerak 0,15 m/0,15 rad, dan `scan_queue_size: 1` agar antrean scan tidak menumpuk pada komputer yang lebih lambat. Ini profil awal, bukan hasil benchmark Raspberry Pi 4 8 GB. `record-inputs.sh` merekam clock, TF, scan, roda, IMU, pose SLAM, odometri, mode encoder, peta, serta target, jalur, status Nav2 dan pose aktual Gazebo bila tersedia. `save-map.sh` menyimpan pose graph SLAM Toolbox dan occupancy map `.pgm/.yaml`. Peta hanya mencakup bagian yang diamati LiDAR; lakukan lintasan balik untuk loop closure dan tinjau bukaan pintu serta dinding ganda.

SLAM Toolbox localization telah diuji dengan pose graph baseline. Nav2 membaca `/nav2/baseline_map`, `/scan`, `/odom`, dan TF. Perbandingan Cartographer 2D, benchmark Raspberry Pi, pengalihan manual–otonom, dan prototipe fisik merupakan tahap lanjutan. [Hasil uji dan batas analisis](proposal-ky123.md)

## 5. Struktur kode

- `WheelChairSimul/generate_mysella_ky123.py`: menghasilkan model SDF; hasil aktif di `WheelChairSimul/wheelchair_simul/models/mysella_ky123/model.sdf`.
- `work/tower2_world_plan/layout_v2.py` dan `build_world.py`: geometri dan SDF world; `build_combined.py`: memasukkan KY123 ke world dan menghitung CoG.
- `work/tower2_world_plan/ros_stage1/`: bridge, TF, launcher tahap 1.
- `work/tower2_world_plan/ros_stage2/`: parameter SLAM, RViz, perekam input, penyimpan peta.
- `work/tower2_world_plan/ros_stage3/`: fusion IMU, panel web dan monitoring replay.
- `work/tower2_world_plan/ros_nav2/`: launcher Nav2, costmaps, profil RViz, dan pengukur selisih satu goal.
- `work/tower2_world_plan/keyboard_transport/` dan `keyboard_gz.py`: kendali sementara Gazebo Transport.
- `outputs/tower2_world_v2/`: world yang dibangun, data layout, pratinjau, dan ruang hasil map/bag lokal.
