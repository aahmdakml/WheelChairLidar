# WheelChairLidar — simulasi KY123 di Tower 2

Repositori ini memuat model kursi roda elektrik KY123, lingkungan Gazebo lantai 2 Tower 2, jembatan Gazebo–ROS 2, dan alur pemetaan 2D dengan SLAM Toolbox. Fokus saat ini ialah **simulasi geometri, gerak, LiDAR, odometri, dan pembuatan peta**. Pengguna kursi roda, kendali ESP32/Raspberry Pi, perpindahan manual–otonom, localization final, dan navigasi otonom belum diimplementasikan.

![Pratinjau model KY123 dari beberapa sudut](outputs/ky123_gazebo_model_preview_v5.png)

## Mulai cepat

Diuji dengan ROS 2 Lyrical dan Gazebo pada Linux. Jalankan setiap komponen dari direktori akar repo di terminal terpisah. Detail instalasi, urutan, hasil yang diharapkan, dan pemecahan masalah ada di [panduan mulai](docs/getting-started.md).

```bash
# Terminal 1: Gazebo; klik Play setelah terbuka
./work/tower2_world_plan/run-with-ky123.sh

# Terminal 2: bridge, odom TF, static TF LiDAR
./work/tower2_world_plan/ros_stage1/run-ros-stage1.sh

# Terminal 3: pemetaan async
./work/tower2_world_plan/ros_stage2/run-slam.sh

# Terminal 4: visualisasi (opsional)
./work/tower2_world_plan/run-rviz.sh

# Terminal 5: kontrol sementara via Gazebo Transport
./work/tower2_world_plan/drive-keyboard.sh
```

Untuk percobaan algoritma yang adil, mulai [perekaman input](work/tower2_world_plan/ros_stage2/record-inputs.sh) sebelum kursi bergerak. Setelah lintasan cukup, jalankan [penyimpanan peta](work/tower2_world_plan/ros_stage2/save-map.sh) **sebelum** menghentikan SLAM.

## Baca dokumentasi

- [Mekanisme, model, arsitektur, dan TF](docs/architecture.md)
- [Panduan lengkap: instalasi sampai map tersimpan](docs/getting-started.md)
- [Progres, bukti visual, batasan, dan tahap berikutnya](docs/progress.md)
- [Asumsi ukuran dan world](docs/model-world.md)

Kode sumber utama: [generator model](WheelChairSimul/generate_mysella_ky123.py), [SDF KY123](WheelChairSimul/wheelchair_simul/models/mysella_ky123/model.sdf), [layout Tower 2](work/tower2_world_plan/layout_v2.py), [generator world](work/tower2_world_plan/build_world.py), [penggabung KY123](work/tower2_world_plan/build_combined.py), [bridge ROS](work/tower2_world_plan/ros_stage1/bridge.yaml), dan [parameter SLAM](work/tower2_world_plan/ros_stage2/slam_params.yaml).

Semua dimensi yang berasal dari sketsa/foto adalah **baseline simulasi**, belum pengukuran metrologi kursi fisik. Satuan geometri SDF dan denah: meter; massa: kilogram; sudut: radian.
