# WheelChairLidar — simulasi KY123 di Tower 2

Repositori ini memuat simulasi kursi roda elektrik KY123 di Tower 2, integrasi Gazebo–ROS 2, panel sensor, pemetaan dan localization dengan SLAM Toolbox, serta uji goal pendek dengan Nav2. Driver perangkat keras, kendali motor/rem fisik, dan pengalihan manual–otonom otomatis masih dalam tahap rancangan.

Untuk proposal, lihat [ringkasan metode, hasil, dan gambar pendukung](docs/proposal-ky123.md).

![Pratinjau model KY123 dari beberapa sudut](outputs/ky123_gazebo_model_preview_v5.png)

## Jalankan berurutan

Diuji dengan ROS 2 Lyrical dan Gazebo pada Linux. **Setiap nomor menggunakan terminal baru; biarkan terminal sebelumnya tetap berjalan.** Di komputer ini, awali setiap terminal dengan (sesuaikan path jika repo dipindah):

```bash
cd /home/akmal/Documents/SKRIPSI/software/src/WheelChair
```

1. **Gazebo + kursi:** `./work/tower2_world_plan/run-with-ky123.sh` — tunggu world terbuka, lalu klik **Play**.
2. **Bridge ROS + TF:** `./work/tower2_world_plan/ros_stage1/run-ros-stage1.sh` — tunggu pesan “ROS tahap 1 aktif”. Ini menerbitkan `/clock`, `/scan`, `/odom`, dan tiga topic IMU mentah.
3. **Panel sensor (LiDAR, roda, odometri, IMU):** `./work/tower2_world_plan/ros_stage3/run-imu-panel.sh` — buka <http://127.0.0.1:8765>. Tahap ini boleh dilewati bila hanya menguji LiDAR/SLAM.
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

## Rekam dan putar ulang trial

Di panel sensor, klik **Mulai rekam**, lalu **Stop & simpan bag** setelah
lintasan selesai. Gunakan **Simpan peta** untuk mengekspor hasil SLAM.
Putar ulang bag dengan `./work/tower2_world_plan/ros_stage2/replay-trial.sh NAMA_TRIAL --rviz`.
Lihat [panduan trial dan replay](work/tower2_world_plan/ros_stage3/README.md).

## Replay RF2O standalone

Uji odometri LiDAR dengan rosbag Encoder ON ulang pada domain ROS terpisah. [Panduan build, replay, dan pemeriksaan](work/tower2_world_plan/ros_rf2o/README.md). [Trial Gazebo dan perbandingan pose di web dan RViz](work/tower2_world_plan/ros_rf2o/TRIAL.md).

## Nav2 di Gazebo

Lihat [urutan terminal dan uji satu goal dengan peta baseline](work/tower2_world_plan/ros_nav2/README.md).

[Laporan debug RF2O–Nav2, grafik A/B, CSV, dan cara reproduksi](docs/rf2o-nav2-debug.md).

## Baca dokumentasi

- [Mekanisme, model, arsitektur, dan TF](docs/architecture.md)
- [Panduan lengkap: instalasi sampai map tersimpan](docs/getting-started.md)
- [Progres, bukti visual, batasan, dan tahap berikutnya](docs/progress.md)
- [Asumsi ukuran dan world](docs/model-world.md)

Kode sumber utama: [generator model](WheelChairSimul/generate_mysella_ky123.py), [SDF KY123](WheelChairSimul/wheelchair_simul/models/mysella_ky123/model.sdf), [layout Tower 2](work/tower2_world_plan/layout_v2.py), [generator world](work/tower2_world_plan/build_world.py), [penggabung KY123](work/tower2_world_plan/build_combined.py), [bridge ROS](work/tower2_world_plan/ros_stage1/bridge.yaml), dan [parameter SLAM](work/tower2_world_plan/ros_stage2/slam_params.yaml).

Semua dimensi yang berasal dari sketsa/foto adalah **baseline simulasi**, belum pengukuran metrologi kursi fisik. Satuan geometri SDF dan denah: meter; massa: kilogram; sudut: radian.

## Progres simulasi P0–M6

[Status milestone](docs/progress.md) ·
[Hasil M1 R1 multi-IMU, 10 seed](docs/m1-r1-imu.md) ·
[Paket bukti dan data proposal](docs/proposal-data/README.md) ·
[Panduan replay Gazebo, RViz, dan dashboard](docs/ky123-sprint-progress.md).

Gate operasional P0–M4 dan M5-lite lulus. Benchmark M5 lintas seed memuat
129 trial sah, termasuk 106 kelulusan gate dan 23 trial pembanding.
M6 R7–R8 lulus pada 6/6 trial. Pada [benchmark R1/R9](docs/m6-rcl-planner-benchmark.md),
Dijkstra lulus 9/10 nominal dan 10/10 A10. [Uji misi berulang dan endurance](docs/m6-endurance.md)
mencapai 12/12 goal selama 60 menit. [Uji R5](docs/m6-r5.md) lulus dengan 40 trial yang diaudit. [Uji beban R6](docs/m6-r6.md) gagal pada profil CPU/RAM yang diuji.
