# Tahap 2 — peta LiDAR dengan slam_toolbox

Tahap ini memakai `/scan`, `/odom`, dan TF dari tahap 1. Odometri Gazebo adalah
baseline simulasi, bukan hasil estimasi LiDAR/IMU kursi fisik.

## Profil sensor simulasi

LiDAR pada `WheelChairSimul/wheelchair_simul/models/mysella_ky123/model.sdf`
disetel mengikuti RPLIDAR A1M8-R5: sapuan 360°, 1.440 titik per putaran,
5,5 putaran per detik (sekitar 7.920 titik/detik), dan rentang 0,15–12 m.
Parameter `min_laser_range` serta `max_laser_range` di `slam_params.yaml`
disamakan dengan rentang tersebut. Batas 12 m berlaku untuk model R5;
datasheet menyebut A1M8-R4 dan versi lebih lama hanya sampai 6 m. Jika unit
fisik ternyata R4, ubah `ray/range/max` di SDF serta `max_laser_range` dan
`scan_buffer_maximum_scan_distance` di YAML menjadi 6 m, lalu mulai ulang
Gazebo dan SLAM. Area yang tidak menghasilkan pantulan dalam batas jangkauan
dapat tetap abu-abu (belum diketahui) sampai terlihat dari sudut lain.

Model ini memakai sampel sudut seragam dan belum meniru variasi kecepatan
putaran, kualitas pantulan permukaan, atau galat jarak yang bergantung pada
jarak. Cocok sebagai profil geometri dan timing awal, bukan emulasi penuh
sensor fisik.

Jalankan dari akar repo. Panduan lengkap ada di [`../../../docs/getting-started.md`](../../../docs/getting-started.md).

## Jalankan

Dari direktori proyek, pada terminal terpisah:

```bash
# A — Gazebo, lalu klik Play
./work/tower2_world_plan/run-with-ky123.sh

# B — bridge dan TF tahap 1
./work/tower2_world_plan/ros_stage1/run-ros-stage1.sh

# C — SLAM
./work/tower2_world_plan/ros_stage2/run-slam.sh

# D — opsional, rekam input untuk membandingkan opsi A dan B
./work/tower2_world_plan/ros_stage2/record-inputs.sh

# E — kendali gerak sementara untuk menjelajah world
./work/tower2_world_plan/drive-keyboard.sh
```

Kendali terminal E mengirim perintah langsung ke Gazebo. Jangan jalankan
pengirim ROS `/cmd_vel` lain bersamaan. Gerakkan kursi perlahan ke area yang
ingin dipetakan. Peta hanya berisi area yang pernah terlihat LiDAR.

## Rute pemetaan awal

1. Mulai rekaman sebelum kursi bergerak. Pastikan `/scan`, `/odom`, dan
   `map → base_link` aktif; panah RViz mengikuti gerak di Gazebo.
2. Lalui lorong utama perlahan dari ujung ke ujung. Putar kursi pelan di
   persimpangan dan depan setiap bukaan agar LiDAR melihat kedua sisi dinding.
3. Masuki ruang yang benar-benar dapat dilalui model. Sapu setiap ruang dan
   cabang dari beberapa arah. Area abu-abu di luar bangunan tidak perlu diisi.
4. Kembali melewati bagian yang sama, lalu dekati titik awal. Lintasan ulang
   membantu memeriksa kecocokan dinding dan koreksi loop closure.
5. Periksa tiap ruang yang dikunjungi, bukaan pintu, sambungan koridor, serta
   dinding ganda atau terputus. Jika irisan kosong mengikuti arah kursi,
   periksa `/scan` mentah dan geometri LiDAR sebelum mengubah parameter SLAM.

Untuk membandingkan algoritma kelak, gunakan rekaman input yang sama. Catat
nama bag, versi world, parameter SLAM, dan lintasan. Nilai `scan_queue_size: 1`
di mode async mencegah antrean scan lama menumpuk; tetap periksa kualitas peta
karena scan yang terlewat saat CPU tertinggal dapat mengurangi detail.

## Periksa hasil

Pada terminal pemeriksaan:

```bash
set +u
source /opt/ros/lyrical/setup.bash
export ROS_LOG_DIR=/tmp/ky123_ros_logs
ros2 lifecycle get /slam_toolbox
ros2 topic echo /map --once --field info
ros2 run tf2_ros tf2_echo map base_link
./work/tower2_world_plan/run-rviz.sh
```

Yang diharapkan: lifecycle `active`, `/map` memiliki resolusi 0,05 m dan ukuran
bertambah setelah kursi bergerak, serta TF `map → base_link` tersedia. Konfigurasi
RViz khusus di atas mengaktifkan `Map /map`, `LaserScan /scan`, dan panah biru
`Posisi KY123 /odom`. Panah menunjukkan pose kursi menurut odometri ROS;
model 3D SDF hanya ditampilkan di Gazebo. RViz memakai Fixed Frame `map` dan
waktu simulasi. Koordinat `map`/`odom` tidak harus sama dengan koordinat world
Gazebo, tetapi perpindahan dan arah geraknya harus konsisten. Tidak ada tombol
Play di RViz;
Gazebo yang harus terus dalam keadaan Play. Gunakan scroll untuk memperbesar
peta bila peta terlihat kecil.

Jika RViz tetap kosong, cek di panel Displays apakah `Map /map` dan
`LaserScan /scan` berstatus OK. Data mentah dapat diperiksa dengan:

```bash
ros2 topic echo /scan --once --qos-reliability best_effort --field header
ros2 topic hz /scan --qos-reliability best_effort
ros2 topic echo /map --once --field info
```

Scan biasanya sekitar 5,5 Hz waktu simulasi selama Gazebo Play. `Ctrl+C` menghentikan
perintah `topic hz`. Jika `/map` ada tetapi `/scan` tidak mengalir, cek bridge
tahap 1 dan Play Gazebo. Jika keduanya ada tetapi RViz kosong, cek Fixed Frame,
status display, dan `use_sim_time` pada perintah RViz. Jika panah biru tidak
bergerak, bandingkan posisi `/odom` sebelum dan sesudah menggerakkan kursi:

```bash
ros2 topic echo /odom --once --field pose.pose.position
ros2 run tf2_ros tf2_echo map base_link
```

Perubahan `pose.pose.position` menunjukkan odometri bergerak. Jika odometri
bergerak tetapi panah tidak, periksa status display `Posisi KY123 /odom` dan TF.
Titik scan yang tampak hidup secara berkala merupakan pembaruan LiDAR 5,5 Hz;
konfigurasi RViz ini menahan titik selama 0,3 s agar lebih mudah dilihat.

Simpan hasil setelah lintasan cukup terjelajah, sebelum menutup SLAM:

```bash
./work/tower2_world_plan/ros_stage2/save-map.sh
```

Hasilnya ada di `outputs/tower2_world_v2/maps/`: pose graph untuk localization
SLAM Toolbox serta `.yaml` dan `.pgm` untuk melihat occupancy map. Nama default
memakai waktu agar hasil sebelumnya tidak tertimpa. Simpan semua berkas dengan
nama dasar yang sama; `.pgm/.yaml` saja tidak cukup untuk localization SLAM
Toolbox. Rekaman sensor ada di `outputs/tower2_world_v2/bags/` setelah skrip
`record-inputs.sh` dihentikan. Parameter SLAM ada di `slam_params.yaml`;
nilai jarak dan sudut pergerakan di sana merupakan titik awal simulasi yang
perlu dievaluasi dari kualitas peta, bukan ukuran akurasi sensor fisik.

## Localization dengan peta trial Encoder ON

Tutup sesi replay dan hentikan SLAM mapping yang masih berjalan. Mulai simulasi
baru agar KY123 kembali ke pose awal. Pada tiap terminal, masuk ke akar repo
`WheelChairLidar` dan jalankan satu langkah berikut.

1. Gazebo: `./work/tower2_world_plan/run-with-ky123.sh`, lalu klik **Play**.
2. Bridge dan odometri: `./work/tower2_world_plan/ros_stage1/run-ros-stage1.sh`.
3. Localization: `./work/tower2_world_plan/ros_stage2/run-localization.sh`.
4. RViz: `./work/tower2_world_plan/run-rviz.sh --localization`.
5. Setelah peta dan pose muncul, jalankan `./work/tower2_world_plan/drive-keyboard.sh`.

Launcher memakai pasangan `.posegraph` dan `.data` dari trial
`20261216_141104_241199_encoder_on`. Mode encoder dinyalakan lewat service
odometri sebelum SLAM Toolbox mulai. Pose awal default `(0, 0, 0)` adalah
pose awal trial dalam frame `map`. Jika mulai dari pose lain, beri argumen
`NAMA_TRIAL X Y YAW_RAD` atau gunakan **2D Pose Estimate** di RViz untuk
menunjuk posisi dan arah yang diketahui.

Di RViz, pastikan **Fixed Frame** adalah `map` dan periksa **Map /map**,
**LaserScan /scan**, serta **Pose SLAM /pose**. Saat diam, scan harus sejajar
dengan dinding dekat. Lalu maju perlahan dari awal, belok di persimpangan, dan
kembali. Pantau apakah scan tetap menempel pada dinding, posisi mengikuti
kursi, serta panah kembali dekat pose awal. Jika panah melompat atau scan
bergeser permanen, catat lokasi dan koreksi pose awal sebelum mengulang.
Gunakan percobaan ini untuk uji posisi sebelum menjalankan navigasi.
