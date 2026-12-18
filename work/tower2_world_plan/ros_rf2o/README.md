# RF2O standalone dari rosbag KY123

Untuk mengulang manuver dan merekam pose aktual, buka [panduan trial Gazebo](TRIAL.md).

Uji ini memakai bag `20261216_161925_003936_encoder_on` dari trial localization.
Player hanya membaca `/scan` dan `/tf_static` serta membuat `/clock` dari waktu
replay. RF2O mengestimasi gerak dari LiDAR dan menerbitkan `/odom_rf2o` dengan
frame `odom` dan child frame `base_link`. Estimasi dimulai dari pose identitas.
TF dinamis dinonaktifkan untuk uji ini. Domain default 44 dibatasi ke localhost.
Untuk memakai domain lain, set `KY123_RF2O_DOMAIN_ID` ke nilai yang sama pada
semua terminal uji.

## Build di ROS 2 Lyrical

```bash
cd ~/Documents/SKRIPSI/software/src/WheelChair
./work/tower2_world_plan/ros_rf2o/build-rf2o.sh
```

Build memerlukan Git, colcon, compiler C++20, ROS 2 Lyrical, eigen3_cmake_module,
dan header Eigen serta Boost. Source [MAPIRlab RF2O](https://github.com/MAPIRlab/rf2o_laser_odometry/tree/b38c68e46387b98845ecbfeb6660292f967a00d3)
dipin ke commit yang sama pada tiap build. Overlay disimpan di
`outputs/tower2_world_v2/experiments/rf2o_ws` dan bisa dipindahkan dengan
`KY123_RF2O_WS`. Patch mengganti API build dan header untuk Lyrical, menunggu
TF LiDAR sebelum inisialisasi, memakai quaternion identitas untuk pose awal,
serta menangani gradien temporal nol supaya IRLS tidak menghitung bobot dengan
pembagi nol ketika scan berurutan identik.

## Jalankan per terminal

**Terminal 1** — RF2O

```bash
cd ~/Documents/SKRIPSI/software/src/WheelChair
./work/tower2_world_plan/ros_rf2o/replay-rf2o.sh node
```

**Terminal 2** — panel web monitor RF2O

```bash
cd ~/Documents/SKRIPSI/software/src/WheelChair
./work/tower2_world_plan/ros_rf2o/replay-rf2o.sh panel
```

Buka <http://127.0.0.1:8767>. Panel menampilkan sapuan LiDAR, posisi X/Y,
yaw, dan grafik X/Y 30 detik terakhir. Panel mengikuti waktu replay, sehingga
grafik berhenti saat playback dijeda. Panel berjalan dalam mode hanya baca.
Jika port 8767 sudah terpakai, gunakan `KY123_RF2O_PANEL_PORT` pada perintah panel.

**Terminal 3** — player, siap dalam keadaan jeda

```bash
cd ~/Documents/SKRIPSI/software/src/WheelChair
./work/tower2_world_plan/ros_rf2o/replay-rf2o.sh bag
```

**Terminal 4** — pemeriksaan opsional selama 60 detik waktu simulasi

```bash
cd ~/Documents/SKRIPSI/software/src/WheelChair
./work/tower2_world_plan/ros_rf2o/replay-rf2o.sh check --seconds 60
```

Kembali ke Terminal 3 dan tekan **Spasi** untuk mulai atau jeda. Untuk
memeriksa hampir seluruh bag, gunakan `check --seconds 220` sejak awal replay.
Untuk bag lain, berikan path yang sama ke perintah `panel` dan `bag`.
Akhiri sesi dengan Ctrl+C. Mulai ulang node, player, dan panel untuk
menginisialisasi pose baru dan mengosongkan grafik.

## Pemeriksaan manual

Di terminal lain, jalankan perintah berikut satu per satu saat replay berjalan.

```bash
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=44 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic list
ros2 topic info /odom_rf2o -v
ros2 run tf2_ros tf2_echo base_link lidar_link --ros-args -p use_sim_time:=true
ros2 topic echo /odom_rf2o --field pose.pose
```

- Pastikan ada `/scan`, `/clock`, `/tf_static`, dan satu publisher
  `/odom_rf2o`. Posisi LiDAR terhadap kursi seharusnya `[0.39, 0.00, 0.70] m`.
- Pemeriksaan kontinuitas mengharapkan laju median ≥4 Hz, jeda antarpesan
  ≤0,5 s, timestamp odometri cocok dengan scan, nilai finite, dan loncatan XY
  ≤0,5 m per langkah. Profil LiDAR bag ini tercatat sekitar 5,52 Hz.
- Periksa posisi stabil sewaktu kursi diam, translasi berubah sewaktu kursi
  berjalan, arah yaw sesuai belokan, dan log RF2O tidak berulang kali melaporkan
  estimasi gagal. Pose RF2O berawal dari origin lokal.
- Bag ini bisa menunjukkan kontinuitas dan perubahan pose. Validasi akurasi
  posisi/yaw perlu satu bag baru yang merekam `/gazebo/ky123_pose` sebagai
  acuan terpisah dan mencakup diam 20 s, lintasan lurus ≥2 m, serta putar ±90°.

## Hasil replay Encoder ON ulang

| Pengukuran | 60 s, laju 1× | 220 s, laju 2× |
| --- | ---: | ---: |
| Pesan scan / RF2O | 336 / 334 | 1.221 / 1.220 |
| Laju median scan dan RF2O | 5,52 Hz | 5,52 Hz |
| Jeda maksimum scan dan RF2O | 0,181 s | 0,181 s |
| Odometri invalid | 0 | 0 |
| Langkah XY maksimum | 0,0043 m | 0,1132 m |

Pada sekitar 60 s pertama, RF2O berakhir di `(0,074; 0,662) m`.
Odometri roda `/odom_gazebo` dari bag yang sama, dinyatakan relatif terhadap
pose awalnya, membaca sekitar 7,6 m ke depan. Ini perbandingan dengan baseline
roda. Bag ini belum memuat pose aktual model yang diperlukan untuk mengukur
galat terhadap ground truth.

Kontinuitas lulus, tetapi arah dan jarak belum cocok untuk menjadikan RF2O
sebagai input EKF. Pada segmen awal yang dianalisis, sekitar 41% pembacaan di
sektor depan ±12° tidak finite. Ada juga sekitar 15 beam yang hampir selalu
mengembalikan jarak sekitar 0,33 m di sektor belakang-kanan. Uji terkontrol
dengan pose aktual dan geometri depan yang jelas diperlukan untuk memisahkan
pengaruh bentuk lorong, jangkauan LiDAR, dan pantulan dari model kursi.
