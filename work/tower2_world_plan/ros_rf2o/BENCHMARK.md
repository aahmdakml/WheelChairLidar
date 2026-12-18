# Benchmark empat varian odometri KY123

Untuk pengujian lorong dan loop lobi barat, lihat [rute panjang Tower 2](LONG-ROUTE.md).

Per skenario, satu rosbag Gazebo berisi RF2O asli, scan, tiga IMU, hasil
fusion IMU, pengukuran joint roda, dan pose aktual. Replay memakai keluaran
RF2O yang sudah dihitung dari scan pada bag itu dan menjalankan tiga EKF
paralel. Pose aktual dipakai oleh pemeriksa untuk menghitung galat.
Jalur replay tidak menerbitkan perintah gerak atau TF odometri dari bag.

| Warna | Varian |
| --- | --- |
| Biru muda | RF2O asli |
| Ungu | EKF dengan pose RF2O |
| Merah muda | EKF dengan pose RF2O dan gyro Z hasil fusion |
| Hijau | EKF dengan pose RF2O, gyro Z, dan encoder `vx` |
| Jingga | Pose aktual Gazebo |

Untuk kedua varian gyro, bias dan varians dihitung dari 10 detik awal
fase diam pada bag, dengan floor varians `1e-6 (rad/s)^2`. Pose RF2O
punya bobot awal yang sama di ketiga EKF. Encoder memberi kecepatan badan
maju `vx = r(ωL + ωR)/2`, dengan `r=0,16 m` dan simpangan baku awal
`0,03 m/s`. Kecepatan lateral, yaw roda, dan akselerometer tidak difusikan.
Tiga EKF menerbitkan topik masing-masing dan TF dinamisnya dinonaktifkan
selama perbandingan.

## Ulangi perbandingan dengan bag yang tersedia

Dari root repo, jalankan di tiga terminal terpisah.

1. `./work/tower2_world_plan/ros_rf2o/run-trial.sh panel --benchmark`
2. `./work/tower2_world_plan/ros_rf2o/run-trial.sh rviz --software --benchmark`
3. `./work/tower2_world_plan/ros_rf2o/run-trial.sh benchmark PATH_BAG`

Buka <http://127.0.0.1:8770>. Tekan Spasi di Terminal 3 untuk mulai
atau menjeda. Profil benchmark memakai domain ROS 66 secara default.
Setelah player selesai, terminal menampilkan path CSV dan ringkasan JSON.
Ganti bag di Terminal 3 untuk skenario lain. Muat ulang panel dan restart
RViz bila ingin mengosongkan tampilan sebelumnya.

Bag dengan encoder yang tersedia:

- Lorong standar `outputs/tower2_world_v2/bags/rf2o_ekf_20261218_142303_503958`
- Dinding depan `outputs/tower2_world_v2/bags/rf2o_ekf_20261218_142317_432644`

## Rekam ulang dengan Gazebo

Ikuti [urutan rekam multi-IMU](FUSION.md). Saat menjalankan `start --fusion`,
`/wheel_states` ikut masuk rosbag. Gunakan bag yang tercetak setelah
`bag lengkap=True` sebagai input benchmark. Bag lama sebelum perubahan
ini tidak memiliki topik roda sehingga belum dapat dipakai untuk varian
encoder. Lakukan capture baru per skenario, lalu pakai bag tersebut untuk
keempat varian.

Pada replay, pemeriksa memasangkan semua hasil di timestamp RF2O. Pose EKF
diinterpolasi di antara dua pesan dengan selang maksimal 0,2 s. Origin
semua sumber diselaraskan pada pasangan pertama yang lengkap. CSV menyimpan
galat posisi dan yaw per fase, sedangkan JSON mencatat jumlah pasangan,
cakupan, dan ringkasan galat.

## Hasil awal

Kedua bag memberi 263 pasangan pose, tanpa pasangan terlewat. Posisi aktual
setelah stabil sekitar 1,997 m di lorong dan 1,996 m di skenario dinding.

| Varian | X setelah maju, lorong | RMSE XY lorong | X setelah maju, dinding | RMSE XY dinding |
| --- | ---: | ---: | ---: | ---: |
| RF2O | 0,011 m | 1,302 m | 1,704 m | 0,212 m |
| EKF RF2O | 0,011 m | 1,303 m | 1,703 m | 0,212 m |
| EKF RF2O + gyro | 0,011 m | 1,303 m | 1,703 m | 0,213 m |
| EKF RF2O + gyro + encoder | 0,012 m | 1,293 m | 1,703 m | 0,212 m |

Integral kecepatan maju mentah dari encoder pada fase lurus memberi sekitar
1,994 m di lorong dan 1,995 m dekat dinding. Pada konfigurasi ini,
penambahan `vx` belum memulihkan posisi EKF setelah fase maju. Di lorong,
X EKF dengan encoder sempat mencapai 0,078 m ketika bergerak lalu kembali
dekat posisi RF2O setelah stabil. Pengamatan ini konsisten dengan pose
absolut RF2O yang terus menarik estimasi pada bobot saat ini. Semua varian
tetap menggunakan bobot pose RF2O yang sama dalam uji ini.
