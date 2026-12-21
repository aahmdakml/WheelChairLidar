# M1 · R1 nominal dan jumlah IMU

**Snapshot parsial, 21 Desember 2026.** Evaluasi selesai pada **8/10 seed**
(351–358), dengan 32 hasil estimator. Pada pengambilan pertama, gate
navigasi R1 lulus pada 8/10 seed. Seed 355 dan 359 berhenti di W4.
Pengulangan 355 mencapai W8 dan masuk evaluasi. Pengulangan 359 dihentikan
saat W8 sedang berjalan. Rosbag 360 mencapai W8 dan sudah ditutup. Replay
360 dihentikan sebelum hasil evaluasi disimpan.

## Metode

- Rute R1 nominal memakai enam goal W2–W6 dan W8, NavFn Dijkstra, serta model
  KY123 tanpa pengguna. Mask LiDAR bernilai 2 dan visual kursi roda memakai
  flag 1 agar pantulan bodi dikecualikan.
- Setiap seed memakai satu rosbag MCAP dari Gazebo. RF2O dijalankan ulang
  dari scan dan TF statis. Tiga node EKF dari robot_localization memakai
  keluaran RF2O yang sama dan gyro Z dari 1, 2, atau 3 IMU. Encoder
  dikecualikan dari keempat varian. Kanal tunggal dan pasangan kanal
  dirotasi antar-seed. Bias gyro dikoreksi dari 10 detik fase diam.
- Evaluasi memakai pose aktual Gazebo sebagai referensi. Pose awal
  disetarakan dalam SE(2) pada timestamp bersama. RMSE dihitung dari goal
  pertama hingga hasil W8. RPE dihitung dari perubahan relatif pose pada
  interval 2 detik, lalu diringkas sebagai RMSE. Cakupan timestamp bersama
  mencapai 100% pada delapan seed yang dinilai.

## Hasil sementara

Median dari delapan nilai per seed. Galat yang lebih kecil lebih baik.

| Varian | RMSE posisi (m) | RMSE yaw (°) | RPE posisi (m) | RPE yaw (°) |
|---|---:|---:|---:|---:|
| RF2O | 0.1065 | 0.7407 | 0.0022 | 0.0421 |
| EKF + 1 IMU | 0.1071 | 0.7547 | 0.0079 | 0.0508 |
| EKF + 2 IMU | 0.1060 | 0.7479 | 0.0079 | 0.0470 |
| EKF + 3 IMU | 0.1078 | 0.7501 | 0.0079 | 0.0457 |

RF2O memiliki RPE posisi dan yaw terendah pada kedelapan seed. Di antara
varian EKF, median RPE yaw turun dari 0,0508° dengan 1 IMU menjadi 0,0457°
dengan 3 IMU. EKF dengan 2 IMU memiliki median RMSE posisi terendah
dan memperbaiki RMSE posisi pada 6/8 seed dibanding RF2O.
Selisih median RMSE posisi RF2O dan EKF 2 IMU sekitar 0,5 mm.
Hasil parsial ini belum cukup untuk menetapkan jumlah IMU final.

![RMSE dan RPE per seed untuk empat varian](assets/ky123-m1-m6/m1-r1-imu-partial.png)

## Bukti

[Tabel per seed](proposal-data/m1-r1-imu/metrics-per-seed.csv) ·
[Selisih berpasangan](proposal-data/m1-r1-imu/paired-delta-vs-rf2o.csv) ·
[Grafik PDF](proposal-data/m1-r1-imu/metrics-per-seed.pdf) ·
[Gate navigasi pengambilan awal](proposal-data/m1-r1-imu/initial-navigation-trials.csv) ·
[Audit delapan input replay](proposal-data/m1-r1-imu/capture-audit.csv) ·
[ZIP data dan konfigurasi](proposal-data/m1-r1-imu/evidence.zip) ·
[Manifest rosbag](proposal-data/m1-r1-imu/manifest.json)

ZIP memuat pose sejajar per timestamp, hasil per seed, konfigurasi SDF dan
Nav2, status pengambilan, dan metadata 12 rosbag. Manifest mencantumkan lokasi
relatif dan checksum rosbag mentah yang tersimpan pada workspace simulator.

## Melanjutkan pengujian

Seed 360 bisa langsung direplay dari bag yang tersimpan. Seed 359 perlu
direkam lagi sampai rute lengkap. Jalankan perintah ini dari akar repo
setelah ROS Lyrical dan workspace RF2O terpasang.

```bash
source /opt/ros/lyrical/setup.bash
suite="outputs/tower2_world_v2/experiments/ky123_m1_m6/M1-r1-imu/r1-20261221T035226_351043"
python3 work/tower2_world_plan/ros_rf2o/evaluate-m1-r1.py "$suite" --seed 360
python3 work/tower2_world_plan/ros_nav2/run-m1-r1.py --resume "$suite" --recapture 359
```

Untuk seed 359, gunakan opsi `--seed 359 --bag <folder-bag-pengulangan>`
pada evaluator. Setelah semua hasil per seed tersimpan, jalankan evaluator
dengan argumen folder suite untuk memperbarui tabel dan grafik.
