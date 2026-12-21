# M1 · R1 nominal dan jumlah IMU

**Evaluasi lengkap pada 10/10 seed, 21 Desember 2026.** Empat varian
dievaluasi pada masing-masing seed 351–360, total 40 hasil dari 10 rosbag
Gazebo. Seed 359 direkam ulang hingga selesai di W8. Seed 360 memakai
rosbag pengambilan awal. Data delapan seed sebelumnya dipertahankan.

Pada pengambilan awal, 8/10 seed lulus gate navigasi R1. Seed 355 dan 359
berhenti di W4. Masing-masing masuk evaluasi setelah ada pengulangan rute
lengkap. Salah satu pengulangan seed 359 sebelumnya dihentikan saat
menjalankan W8. Manifest menyimpan seluruh percobaan itu. Gate navigasi
terpenuhi pada 10/10 rekaman yang dipakai untuk replay.

## Metode

- R1 nominal memakai enam goal W2–W6 dan W8, NavFn Dijkstra, serta KY123
  tanpa pengguna. LiDAR memakai mask 2 dan visual kursi memakai flag 1
  agar pantulan bodi dikecualikan.
- Setiap seed memakai satu rosbag MCAP. RF2O dihitung ulang dari scan dan
  TF statis. Tiga node EKF dari robot_localization menerima keluaran RF2O
  yang sama serta gyro Z dari 1, 2, atau 3 IMU. Kanal tunggal dan pasangan
  kanal dirotasi antar-seed. Bias gyro dikoreksi dari 10 detik fase diam.
  Encoder dikecualikan dari semua estimator replay.
- Pose aktual Gazebo menjadi referensi. Pose awal disetarakan dalam SE(2)
  pada timestamp bersama. RMSE mencakup goal pertama sampai hasil W8. RPE
  memakai perubahan relatif pose pada interval 2 detik dan diringkas
  sebagai RMSE. Cakupan timestamp terkecil adalah
  100,0%.

## Hasil 10 seed

Median dari 10 hasil per varian. Satuan RPE posisi dan yaw mengikuti
kolom RMSE masing-masing.

| Varian | RMSE posisi (m) | RMSE yaw (°) | RPE posisi (m) | RPE yaw (°) |
|---|---:|---:|---:|---:|
| RF2O | 0.0971 | 0.7153 | 0.0022 | 0.0421 |
| EKF + 1 IMU | 0.0995 | 0.7266 | 0.0079 | 0.0508 |
| EKF + 2 IMU | 0.0980 | 0.7189 | 0.0079 | 0.0470 |
| EKF + 3 IMU | 0.0984 | 0.7183 | 0.0079 | 0.0457 |

Jumlah seed dengan galat lebih kecil daripada RF2O pada replay berpasangan.

| Varian | RMSE posisi | RMSE yaw | RPE posisi | RPE yaw |
|---|---:|---:|---:|---:|
| EKF + 1 IMU | 6/10 | 5/10 | 0/10 | 0/10 |
| EKF + 2 IMU | 7/10 | 7/10 | 0/10 | 0/10 |
| EKF + 3 IMU | 6/10 | 6/10 | 0/10 | 0/10 |

RF2O memberi RPE posisi dan yaw terendah pada kesepuluh seed. EKF 2 IMU memperbaiki RMSE posisi dan yaw pada 7/10 seed terhadap RF2O, dengan median selisih berpasangan yang kecil. Di antara EKF, 3 IMU memberi median RPE yaw terendah pada kondisi nominal ini.

![RMSE dan RPE untuk empat varian pada seed 351–360](assets/ky123-m1-m6/m1-r1-imu.png)

## Hasil seed 359 dan 360

| Seed | Varian | RMSE posisi (m) | RMSE yaw (°) | RPE posisi (m) | RPE yaw (°) |
|---:|---|---:|---:|---:|---:|
| 359 | RF2O | 0,0942 | 0,6826 | 0,0022 | 0,0440 |
| 359 | EKF + 1 IMU | 0,0979 | 0,6504 | 0,0082 | 0,0590 |
| 359 | EKF + 2 IMU | 0,0958 | 0,6704 | 0,0082 | 0,0664 |
| 359 | EKF + 3 IMU | 0,0947 | 0,6807 | 0,0082 | 0,0559 |
| 360 | RF2O | 0,0918 | 0,7116 | 0,0023 | 0,0381 |
| 360 | EKF + 1 IMU | 0,0910 | 0,6971 | 0,0075 | 0,0466 |
| 360 | EKF + 2 IMU | 0,0910 | 0,7032 | 0,0075 | 0,0433 |
| 360 | EKF + 3 IMU | 0,0912 | 0,6865 | 0,0075 | 0,0419 |

## Bukti

[Tabel lengkap per seed](proposal-data/m1-r1-imu/metrics-per-seed.csv) ·
[Selisih berpasangan](proposal-data/m1-r1-imu/paired-delta-vs-rf2o.csv) ·
[Grafik PDF](proposal-data/m1-r1-imu/metrics-per-seed.pdf) ·
[Gate navigasi pengambilan awal](proposal-data/m1-r1-imu/initial-navigation-trials.csv) ·
[Audit input replay](proposal-data/m1-r1-imu/capture-audit.csv) ·
[ZIP data dan konfigurasi](proposal-data/m1-r1-imu/evidence.zip) ·
[Manifest rosbag](proposal-data/m1-r1-imu/manifest.json)

ZIP memuat pose per timestamp, hasil per seed, konfigurasi SDF dan Nav2,
status pengambilan, serta metadata 13 rosbag. Manifest mencantumkan
lokasi relatif dan checksum berkas mentah pada workspace simulator.

## Reproduksi

Jalankan dari akar repo dengan ROS Lyrical dan workspace RF2O terpasang.

```bash
source /opt/ros/lyrical/setup.bash
suite="outputs/tower2_world_v2/experiments/ky123_m1_m6/M1-r1-imu/r1-20261221T035226_351043"
python3 work/tower2_world_plan/ros_rf2o/evaluate-m1-r1.py "$suite" --seed 359 --bag "outputs/tower2_world_v2/experiments/nav_batch_20261221_041805_655696_622046/ekf-rf2o-imu3-wheel-off/bag"
python3 work/tower2_world_plan/ros_rf2o/evaluate-m1-r1.py "$suite" --seed 360
python3 work/tower2_world_plan/ros_rf2o/evaluate-m1-r1.py "$suite"
```
