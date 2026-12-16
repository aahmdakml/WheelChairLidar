# WheelChairLidar — simulasi KY123 di Tower 2

Repositori ini memuat model kursi roda elektrik KY123, lingkungan Gazebo lantai 2 Tower 2, jembatan Gazebo–ROS 2, tiga IMU simulasi dengan panel fusion, dan alur pemetaan 2D dengan SLAM Toolbox. Fokus saat ini ialah **simulasi geometri, gerak, LiDAR, odometri, IMU, dan pembuatan peta**. Pengguna kursi roda, kendali ESP32/Raspberry Pi, perpindahan manual–otonom, localization final, dan navigasi otonom belum diimplementasikan.

![Pratinjau model KY123 dari beberapa sudut](outputs/ky123_gazebo_model_preview_v5.png)

## Jalankan berurutan

Diuji dengan ROS 2 Lyrical dan Gazebo pada Linux. **Setiap nomor menggunakan terminal baru; biarkan terminal sebelumnya tetap berjalan.** Di komputer ini, awali setiap terminal dengan (sesuaikan path jika repo dipindah):

```bash
cd /home/akmal/Documents/Codex/2026-11-22/ini-x20/WheelChairLidar
```

1. **Gazebo + kursi:** `./work/tower2_world_plan/run-with-ky123.sh` — tunggu world terbuka, lalu klik **Play**.
2. **Bridge ROS + TF:** `./work/tower2_world_plan/ros_stage1/run-ros-stage1.sh` — tunggu pesan “ROS tahap 1 aktif”. Ini menerbitkan `/clock`, `/scan`, `/odom`, dan tiga topic IMU mentah.
3. **Panel tiga IMU:** `./work/tower2_world_plan/ros_stage3/run-imu-panel.sh` — buka <http://127.0.0.1:8765>. Tahap ini boleh dilewati bila hanya menguji LiDAR/SLAM.
4. **SLAM:** `./work/tower2_world_plan/ros_stage2/run-slam.sh` — jalankan bila ingin membuat peta. Tunggu status `active` dan topic `/map`.
5. **RViz:** `./work/tower2_world_plan/run-rviz.sh` — lihat peta, scan, dan pose. Gazebo harus tetap **Play**. Model 3D kursi terlihat di Gazebo; di RViz posenya ditunjukkan panah/TF.
6. **Rekaman percobaan (opsional):** `./work/tower2_world_plan/ros_stage2/record-inputs.sh percobaan_01` — mulai **sebelum** kursi bergerak. Gunakan nama percobaan baru setiap kali.
7. **Gerakkan kursi:** `./work/tower2_world_plan/drive-keyboard.sh` — fokus pada terminal ini; `i` maju, `,` mundur, `j/l` putar, `k` atau spasi berhenti.
8. **Simpan peta:** setelah selesai menjelajah, jalankan `./work/tower2_world_plan/ros_stage2/save-map.sh percobaan_01` di terminal baru **sebelum** menghentikan SLAM.

Untuk cek cepat setelah tahap 2/3/4, buka terminal baru, jalankan `set +u; source /opt/ros/lyrical/setup.bash`, lalu:

```bash
ros2 topic echo /scan --once --qos-reliability best_effort --field header.frame_id
ros2 topic echo /imu/data_fused --once --field header.frame_id  # bila tahap 3 aktif
ros2 lifecycle get /slam_toolbox                     # bila tahap 4 aktif: active [3]
```

Setelah peta tersimpan, hentikan perekaman dan terminal lain dengan `Ctrl+C`. Jika memulai ulang, pastikan sesi Gazebo, bridge, SLAM, dan panel lama sudah tertutup agar tidak ada proses ganda. Panduan lengkap dan cara debug ada di [getting started](docs/getting-started.md); status fusion IMU dijelaskan di [tahap 3](work/tower2_world_plan/ros_stage3/README.md).

## Baca dokumentasi

- [Mekanisme, model, arsitektur, dan TF](docs/architecture.md)
- [Panduan lengkap: instalasi sampai map tersimpan](docs/getting-started.md)
- [Progres, bukti visual, batasan, dan tahap berikutnya](docs/progress.md)
- [Asumsi ukuran dan world](docs/model-world.md)

Kode sumber utama: [generator model](WheelChairSimul/generate_mysella_ky123.py), [SDF KY123](WheelChairSimul/wheelchair_simul/models/mysella_ky123/model.sdf), [layout Tower 2](work/tower2_world_plan/layout_v2.py), [generator world](work/tower2_world_plan/build_world.py), [penggabung KY123](work/tower2_world_plan/build_combined.py), [bridge ROS](work/tower2_world_plan/ros_stage1/bridge.yaml), dan [parameter SLAM](work/tower2_world_plan/ros_stage2/slam_params.yaml).

Semua dimensi yang berasal dari sketsa/foto adalah **baseline simulasi**, belum pengukuran metrologi kursi fisik. Satuan geometri SDF dan denah: meter; massa: kilogram; sudut: radian.
