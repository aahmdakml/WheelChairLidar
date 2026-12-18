# Rute panjang KY123 di Tower 2

Untuk perbandingan gerak nominal dan seeded, lihat [profil tanh](MOTION-SEEDS.md).

Rute mengambil bentuk keluar-masuk lorong dan loop di lobi barat dari
acuan lintasan pengguna. Waypoint dinyatakan dalam koordinat world Tower 2,
dengan awal di (19,8; 9,0) m. Bukaan lobi dilewati sepanjang y ≈ 8,75 m.

| Fase | Waypoint (X; Y) m |
| --- | --- |
| 1. Lorong sisi timur | (23,0; 9,0) |
| 2. Lorong menuju barat | (10,0; 8,75) |
| 3. Masuk lobi barat | (5,0; 8,75) |
| 4. Lurus ke selatan lobi | (5,0; 3,0) |
| 5. Belok ke barat | (3,0; 3,0) |
| 6. Kembali ke utara | (3,0; 8,75) |
| 7. Akhir loop lobi | (5,0; 8,75) |

## Rekam rute

Jalankan perintah di lima terminal dari root repo, dengan
`trial=./work/tower2_world_plan/ros_rf2o/run-trial.sh` pada tiap terminal.

1. `"$trial" gazebo`
2. `"$trial" ros --fusion`
3. `"$trial" panel`
4. `"$trial" rviz --software --fusion` (opsional saat capture)
5. `"$trial" start --fusion --scene corridor --route long`

Trial diam selama 20 detik simulasi lalu mengikuti waypoint otomatis
pada world standar. Pose Gazebo membimbing manuver saat capture dan
menjadi acuan evaluasi. Encoder dan ketiga IMU direkam, dan terminal
mencetak path bag begitu perekaman selesai.

## Bandingkan dari satu bag

Setelah capture, jalankan tiga terminal berikut. Profil benchmark
default memakai domain 66 dan panel di <http://127.0.0.1:8770>.

1. `"$trial" panel --benchmark`
2. `"$trial" rviz --software --benchmark --long`
3. `"$trial" benchmark PATH_BAG` lalu tekan Spasi.

Replay ini tidak mengirim perintah ke kursi. Empat estimator menggunakan
data dari bag yang sama. Nama fase dan galat per segmen tersedia saat
playback dan di hasil CSV/JSON. Gunakan
`python3 work/tower2_world_plan/ros_rf2o/plot-long-route.py FOLDER_HASIL_BENCHMARK`
untuk membuat gambar lintasan di denah Tower 2 dan kurva galat XY.

## Hasil pengujian

Capture `rf2o_ekf_long_20261218_143643_842972` selesai dalam 165,97 s
simulasi, termasuk diam awal, dengan lintasan aktual 36,84 m. Titik pusat
kursi melewati bukaan barat di y ≈ 8,751 m. Benchmark
`compare_20261218_143957_587107` diputar pada 2× dan memuat 917 pasangan
dengan timestamp yang sama, tanpa pasangan terlewat.

| Varian | RMSE XY | Galat XY akhir | Galat yaw maksimum |
| --- | ---: | ---: | ---: |
| RF2O | 8,457 m | 10,919 m | 6,82° |
| EKF RF2O | 8,458 m | 10,924 m | 8,04° |
| EKF RF2O + gyro | 8,458 m | 10,930 m | 6,85° |
| EKF RF2O + gyro + encoder | 8,442 m | 10,920 m | 7,08° |

Untuk RF2O, galat XY sekitar 3,13 m sesudah segmen timur, 9,15 m pada
akhir perjalanan lorong menuju barat, dan 11,04 m saat memasuki lobi.
Pada konfigurasi bobot yang sama seperti benchmark pendek, encoder
menurunkan RMSE sepanjang rute sekitar 0,016 m, sedangkan galat akhir
praktis sama. Jejak estimasi menggambar belokan lobi di lokasi yang sudah
bergeser akibat galat yang terakumulasi di lorong.
