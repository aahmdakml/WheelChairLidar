# Rute panjang dengan profil gerak tanh

Empat capture berjalan pada tujuh waypoint dan titik spawn yang sama.
Gunakan nominal serta seed 11, 29, dan 47. Satu seed menentukan variasi
masing-masing segmen pada target v, target yaw rate, waktu respons, dan
waktu diam, masing-masing dalam ±12% dari profil nominal. Perubahan
perintah dibatasi oleh respons tanh berdasarkan waktu simulasi.
Batas akselerasi perintah adalah 0,24 m/s² pada sumbu maju dan 0,75 rad/s²
pada putaran. Pengurangan kecepatan menjelang waypoint dan pada bukaan
lobi juga memakai kurva halus. Sensor memakai konfigurasi nominal.

## Lihat dan rekam live

Dari root repo, set `trial=./work/tower2_world_plan/ros_rf2o/run-trial.sh`
pada setiap terminal.

1. `"$trial" gazebo` — buka simulator pada world standar.
2. `"$trial" ros --fusion` — mulai bridge, RF2O, fusion IMU, dan EKF.
3. `"$trial" panel` — buka <http://127.0.0.1:8768>. Tunggu scan muncul.
4. `"$trial" rviz --software --fusion --long` — tampilkan jejak pose dan
   titik scan LiDAR yang ditempatkan menurut pose aktual untuk visualisasi.
5. Nominal: `"$trial" start --fusion --scene corridor --route long`.
   Untuk variasi, tambahkan salah satu `--seed 11`, `--seed 29`,
   atau `--seed 47`.

Mulai ulang Gazebo dan node estimasi dari spawn yang sama untuk tiap
capture. Panel live menunjukkan seed, fase, perintah kecepatan dan
akselerasi, roda, gyro Z gabungan, scan, serta galat/RMSE RF2O dan EKF.
Terminal 5 mencetak path bag dan hasil setelah selesai.

## Bandingkan empat estimator

1. `"$trial" panel --benchmark` — buka <http://127.0.0.1:8770>.
2. `"$trial" rviz --software --benchmark --long`.
3. `"$trial" benchmark PATH_BAG` — tekan Spasi untuk memulai. Opsi
   `--rate 2` mempercepat replay; clock tetap memakai waktu simulasi.

Replay memakai bag yang sama untuk RF2O asli, EKF RF2O, EKF RF2O + gyro Z,
dan EKF RF2O + gyro Z + encoder vx. Saat capture live, RViz menampilkan
pose aktual, RF2O, dan EKF yang sedang berjalan. Overlay empat varian
ditampilkan saat evaluasi replay, dengan Gazebo hanya sebagai pose
referensi rekaman. Ringkasan membandingkan varian dalam seed yang sama,
lalu melihat rentang hasil antar-seed.

Untuk membuat ringkasan dan grafik dari empat folder hasil benchmark:

```bash
source /opt/ros/lyrical/setup.bash
python3 work/tower2_world_plan/ros_rf2o/compare-motion-runs.py FOLDER_OUTPUT \
  HASIL_NOMINAL HASIL_SEED_11 HASIL_SEED_29 HASIL_SEED_47
```

## Hasil

| Profil | Durasi simulasi | Jarak aktual | Pasangan yang dibandingkan | RMSE RF2O | RMSE EKF RF2O | RMSE EKF + gyro | RMSE EKF + gyro + encoder |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Nominal | 178,42 s | 37,00 m | 986 | 8,423 m | 8,423 m | 8,423 m | 8,410 m |
| Seed 11 | 181,73 s | 37,01 m | 1.003 | 8,463 m | 8,463 m | 8,463 m | 8,450 m |
| Seed 29 | 177,73 s | 37,01 m | 982 | 8,302 m | 8,302 m | 8,303 m | 8,289 m |
| Seed 47 | 179,21 s | 37,00 m | 990 | 8,276 m | 8,276 m | 8,277 m | 8,264 m |

Seed 11 melewatkan satu timestamp saat replay karena pasangan untuk
keempat varian tidak lengkap. Semua skor seed 11 memakai 1.003 pasangan
yang sama. Tiga run lain memiliki cakupan penuh. Peak akselerasi
perintah linear pada status yang direkam 0,238–0,239 m/s² dan peak
akselerasi perintah putar sekitar 0,638–0,642 rad/s².

Dengan konfigurasi ini, encoder menurunkan RMSE posisi sekitar
1,25–1,33 cm relatif terhadap RF2O pada keempat profil, tetapi galat
posisi akhir varian encoder tetap 10,50–10,72 m. Keempat run selesai
dan mencapai waypoint akhir di Gazebo.

| Profil | ID rosbag | Folder benchmark |
| --- | --- | --- |
| Nominal | `rf2o_ekf_long_tanh_nominal_20261218_152647_199229` | `compare_20261218_153019_053885` |
| Seed 11 | `rf2o_ekf_long_tanh_seed11_20261218_152750_043133` | `compare_20261218_153125_220755` |
| Seed 29 | `rf2o_ekf_long_tanh_seed29_20261218_152758_615954` | `compare_20261218_153131_180454` |
| Seed 47 | `rf2o_ekf_long_tanh_seed47_20261218_152803_343208` | `compare_20261218_153137_108121` |

Ringkasan gabungan berada di `outputs/tower2_world_v2/experiments/tanh_motion_20261218_152647`.
