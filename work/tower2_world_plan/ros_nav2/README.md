# Goal pertama Nav2 di Gazebo

Nav2 memakai peta baseline `20261216_141104_241199_encoder_on.yaml/.pgm`
melalui `/nav2/baseline_map`. SLAM Toolbox memakai pasangan pose graph
trial baseline yang sama untuk localization dan menyediakan `map → odom`.
Nav2 membaca `/odom` dengan encoder ON, memakai `/scan` pada costmap lokal,
dan mengirim `Twist` ke bridge `/cmd_vel`.

Footprint konservatif dalam `base_link`: X −0,48 hingga +0,53 m, Y ±0,37 m,
ditambah padding 0,02 m. Ujung visual pijakan mencapai X +0,521 m, termasuk
bibir pijakan. Lebar kotak juga mencakup joystick, roda, dan pegangan.
Ini konfigurasi awal untuk lorong lebar. Uji pintu sempit perlu footprint yang
lebih rapat dan verifikasi clearance di simulasi. Kecepatan maju maksimum
0,20 m/s, toleransi goal 0,15 m dan 0,20 rad. Pohon perilaku awal
merencanakan dan mengikuti jalur, dengan penghentian saat goal atau kegagalan.

Tutup replay, mapping, atau sesi Gazebo lama. Dari akar repo, jalankan
satu perintah per terminal. Biarkan proses sebelumnya berjalan.

1. `./work/tower2_world_plan/run-with-ky123.sh`, lalu klik **Play**.
2. `./work/tower2_world_plan/ros_stage1/run-ros-stage1.sh`.
3. `./work/tower2_world_plan/ros_stage2/run-localization.sh`.
4. `./work/tower2_world_plan/ros_nav2/run-nav2.sh`. Tunggu sampai lifecycle
   manager menampilkan **Managed nodes are active**.
5. `./work/tower2_world_plan/run-rviz.sh --nav2`.

Pastikan peta, scan, pose SLAM, costmap dan polygon footprint terlihat.
Dengan kursi di pose awal, pilih **Nav2 Goal** dan klik lalu seret panah di
tengah lorong sekitar 1,5 m di depan kursi, searah lorong. Target uji nominal
dalam frame **map** adalah X 1,5 m, Y 0 m, yaw 0. Periksa jalur, gerakan
Gazebo, status berhasil, dan kursi berhenti. Gunakan **Cancel** di panel
Navigation 2 untuk membatalkan goal atau **Pause** di Gazebo untuk
menghentikan simulasi segera. Jalankan hanya satu sumber perintah gerak.
Launcher keyboard harus ditutup selama uji Nav2.

Opsional: mulai panel web dan recorder sebelum mengirim goal. Bag dapat
merekam `/plan`, status goal, serta `/gazebo/ky123_pose` sebagai referensi
pose aktual model Gazebo dalam koordinat world. Pose aktual tersedia pada
model Gazebo baru hasil build launcher. Topik ini tidak masuk ke TF navigasi.

## Rekam target dan ukur posisi akhir

Mulai ulang Nav2 untuk mengaktifkan introspeksi action yang menyimpan koordinat
goal asli. Setelah Nav2 aktif, buka terminal baru dari akar repo:

```bash
./work/tower2_world_plan/ros_stage2/record-inputs.sh nav2_goal_pendek_01
```

Tunggu sampai recorder berlangganan `/plan`, `/pose`, `/gazebo/ky123_pose`,
dan event `/navigate_to_pose/_action/send_goal/_service_event`. Kirim tepat
satu **Nav2 Goal** dari RViz. Saat status **Succeeded** dan kursi berhenti,
tunggu sekitar 3 detik agar pose akhir ikut tersimpan, lalu tekan **Ctrl+C**
di terminal recorder. Gunakan nama baru untuk trial berikutnya.

```bash
source /opt/ros/lyrical/setup.bash
python3 work/tower2_world_plan/ros_nav2/compare-goal.py nav2_goal_pendek_01
```

Bag tersimpan di `outputs/tower2_world_v2/bags/`. Analisis menampilkan target,
posisi terakhir SLAM, posisi aktual Gazebo dalam koordinat peta, serta selisih
X, Y, jarak 2D, dan arah. Untuk konversi koordinat Gazebo, peta baseline
memakai pose spawn world sebagai origin map. Gunakan launcher dan baseline
yang sama untuk analisis ini. Analisis memakai pose SLAM terakhir yang
tersedia dan mencetak waktunya terhadap status **Succeeded**.

## Batch pembanding estimator

Jalankan dari akar repo. Launcher menyalakan Gazebo, bridge, estimator,
localization, Nav2, recorder, dan panel web untuk batch. Setiap varian
memulai simulasi di pose yang sama, menerima satu goal Nav2 dalam frame
`map`, dan punya domain ROS serta partisi Gazebo tersendiri.

```bash
./work/tower2_world_plan/ros_nav2/run-batch.sh --list
./work/tower2_world_plan/ros_nav2/run-batch.sh --goal 1.5 0.0 0.0 --seed 11 --jobs 5
```

Goal memakai X dan Y dalam meter serta yaw dalam radian. Semua varian yang
tersedia otomatis masuk antrean. `--jobs 5` menjalankan hingga lima sesi
bersamaan. `--jobs 0` menjalankan semuanya serentak dan sempat menyebabkan
tekanan memori serta swap di mesin uji. `--variants` menerima satu atau
beberapa nama dari daftar. Gunakan `--port` dan rentang `--domain` berbeda
jika membuka lebih dari satu batch. Default panel
[KY123 Batch](http://127.0.0.1:8772).

Matriks awal berisi dua baseline (encoder dan RF2O), delapan kombinasi
EKF/UKF dengan RF2O, 1–4 IMU dan encoder ON, dua kombinasi EKF/UKF
dengan RF2O, tiga IMU dan encoder OFF, serta dua kombinasi EKF/UKF
dengan gyro tiga IMU dan encoder ON tanpa RF2O. Semua memakai scan LiDAR
untuk localization dan costmap. `--list` juga menampilkan integrasi
yang masih tertunda.

Pilih varian yang sedang aktif di web untuk melihat pose aktual dan estimasi,
scan, kecepatan roda, status, RMSE XY/yaw, dan jarak akhir ke goal. Untuk
mengamati varian yang sama di GUI, salin partisi dan domain dari panel.
Jalankan masing-masing baris di terminal terpisah. Goal sudah dikirim oleh batch.

```bash
GZ_PARTITION="<partisi dari panel>" gz sim -g
ROS_DOMAIN_ID="<domain dari panel>" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  ./work/tower2_world_plan/run-rviz.sh --nav2
```

Hasil tersimpan di `outputs/tower2_world_v2/experiments/nav_batch_*`.
Buka `summary.csv` untuk perbandingan dan folder tiap varian untuk
`pose.csv`, log, serta rosbag yang mencakup pose aktual Gazebo, odometri
dan TF, scan, rencana, serta target eksplisit `/batch/goal` pada rekaman baru.
Untuk membuka kembali hasil di panel, gunakan
`./work/tower2_world_plan/ros_nav2/run-batch.sh --view <folder-batch>`.

## Debug RF2O dari satu goal

[Laporan hasil A/B dan data pose](../../../docs/rf2o-nav2-debug.md).

Jalankan satu varian dengan waktu untuk memasang GUI. Batch mencetak
direktori hasil serta port panel. Web menampilkan posisi X terhadap waktu.
Pose RF2O mentah memakai origin odom saat spawn. Pose aktual Gazebo
ditransformasikan ke origin spawn yang sama. Pose Nav2 berasal dari
`map → base_link`, termasuk koreksi localization.

```bash
./work/tower2_world_plan/ros_nav2/run-batch.sh \
  --variants rf2o-baseline --jobs 1 --goal 1.5 0 0 --seed 11 --observe 45 --port 8780
```

Buka [panel trial RF2O](http://127.0.0.1:8780). Dari terminal lain,
jalankan perintah berikut setelah menyalin partisi, domain, dan direktori
batch. Jika Gazebo menunjukkan tombol **Play**, klik sekali agar waktu
simulasi maju. Batch mengirim goal otomatis setelah masa tunggu.

```bash
source /opt/ros/lyrical/setup.bash
GZ_PARTITION="<partisi dari panel>" gz sim -g
```

```bash
source /opt/ros/lyrical/setup.bash
ROS_DOMAIN_ID="<domain dari panel>" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  QT_QPA_PLATFORM=xcb rviz2 -d "<direktori batch>/rf2o-nav.rviz" \
  --ros-args -p use_sim_time:=true
```

RViz menampilkan tiga lintasan. Oranye untuk aktual Gazebo, biru untuk
RF2O, dan hijau untuk pose Nav2. CSV dan rosbag menyimpan ketiganya.
Untuk mengulang hasil pembanding, tambahkan `--show-self-returns`.
Konfigurasi default batch menyembunyikan visual kursi dari pemindaian GPU
LiDAR saja. GUI Gazebo tetap menampilkan kursi. Masker ini adalah pengaturan
simulasi. Pada perangkat fisik, ketinggian bidang scan dan potensi halangan
dari bodi kursi perlu diukur untuk menentukan penempatan atau filter scan.
