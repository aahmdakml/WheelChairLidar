# Tahap 3 — monitor sensor dan fusion tiga IMU

Tiga sensor IMU simulasi dipasang sementara di bawah dudukan kursi. Masing-masing
terbit pada `/imu_1/raw`, `/imu_2/raw`, `/imu_3/raw` melalui bridge ROS. Mereka
memiliki noise independen. Posisi sementara dalam `base_link` adalah x = −0,07 m,
z = 0,34 m, dan y = −0,05/0/+0,05 m. Penempatan fisik final belum diukur.

Jalankan Gazebo dan `ros_stage1/run-ros-stage1.sh` terlebih dahulu, lalu di
terminal terpisah:

```bash
./work/tower2_world_plan/ros_stage3/run-imu-panel.sh
```

Buka <http://127.0.0.1:8765>. Setiap tombol ON/OFF langsung mengatur apakah
sensor itu boleh digunakan oleh fusion. Data mentah tetap direkam sekalipun
sensor dimatikan di panel, sehingga percobaan bisa dibandingkan ulang. Perubahan
mode dicatat pada `outputs/tower2_world_v2/experiments/imu_events.jsonl`.

Panel menampilkan:

- **LiDAR** dari `/scan` dalam koordinat sensor. Titik hijau adalah pantulan, dan tanda
  jingga pada lingkar luar menunjukkan arah tanpa pantulan valid. Di lorong panjang,
  mendekat atau scan dari sudut lain untuk mengamati area di luar jangkauan awal.
- **Encoder simulasi** dari `/wheel_states`. Sudut dan kecepatan tiap roda dibaca dari
  joint Gazebo. Data ini belum memodelkan pulsa atau galat encoder fisik.
- **Odometri dan IMU** menampilkan posisi, kecepatan, status fusion, dan grafik gyro Z.
  Grafik waktu menyimpan 30 detik terakhir selama halaman terbuka. Untuk rekaman
  percobaan yang bisa diputar ulang, jalankan [record-inputs.sh](../ros_stage2/record-inputs.sh)
  sebelum bergerak.

Mulai ulang Gazebo, bridge, dan panel setelah memperbarui kode. Mulai ulang SLAM
untuk membandingkan peta dari awal dengan profil LiDAR baru.

## Bandingkan encoder ON dan OFF

1. Jalankan Gazebo, bridge, SLAM, dan panel. Klik Play dan tunggu peta pertama.
2. Pilih mode encoder di panel. **ON** mengintegrasikan kecepatan kedua joint roda.
   **OFF** mengintegrasikan perintah gerak yang sampai ke Gazebo, tanpa koreksi
   encoder. Mode OFF adalah baseline open loop yang masih memakai LiDAR dalam
   SLAM. Odometri dan TF memakai estimasi yang sama.
3. Klik **Mulai rekam**, tunggu **Merekam**, lalu jalankan lintasan. Mode terkunci
   selama trial. Grafik roda tetap menampilkan pengukuran mentah untuk perbandingan.
4. Hentikan kursi dan tunggu peta stabil. Klik **Stop & simpan bag**, lalu buka
   **Isi rosbag** untuk memeriksa jumlah pesan tiap topik. Klik **Simpan peta**
   selagi SLAM masih berjalan untuk mengekspor PGM, YAML, dan pose graph.
5. Untuk trial berikutnya, mulai ulang simulasi dan SLAM dari pose awal yang sama,
   pilih mode sebaliknya, lalu ulangi lintasan, kecepatan, dan jeda sedekat mungkin.

Nama unik berakhiran `encoder_on` atau `encoder_off`. Bag ada di
`outputs/tower2_world_v2/bags/`, peta dan pose graph di
`outputs/tower2_world_v2/maps/`, dan log trial di
`outputs/tower2_world_v2/experiments/`. Bag menyimpan scan, estimasi odom aktif,
odometri DiffDrive Gazebo sebagai referensi simulasi, TF, mode encoder, perintah
gerak, joint roda, IMU, dan peta. Odometri DiffDrive bukan ground truth independen.

## Putar ulang trial

Dari akar repo, gunakan nama folder bag yang ditampilkan panel.

```bash
./work/tower2_world_plan/ros_stage2/replay-trial.sh NAMA_TRIAL --rviz
```

Buka <http://127.0.0.1:8766> dan tekan **Spasi** di terminal replay untuk mulai
atau jeda. Tekan **Ctrl+C** untuk keluar. Hilangkan `--rviz` jika hanya perlu
panel web. Replay membaca peta dan TF yang direkam, sehingga Gazebo dan SLAM
tidak perlu dijalankan. Panel replay menampilkan status IMU yang direkam.
Replay memakai domain ROS lokal terpisah, default 43, dan mengalihkan
`/cmd_vel` ke `/replay/cmd_vel`. Gunakan `KY123_REPLAY_DOMAIN_ID` atau
`KY123_REPLAY_PORT` jika domain atau port default sudah dipakai.

Jika RViz kosong saat status terminal masih `[P]`, fokuskan terminal replay,
tekan **Spasi**, dan pastikan status berubah ke `[R]` serta durasi bertambah.
RViz replay memakai profil khusus untuk menampilkan peta, scan, dan odometri
dari bag. Panel web menampilkan peta SLAM dan sapuan LiDAR berdampingan. Di bawahnya
ada grafik roda dan odometri, kecepatan yang diperintahkan, pose SLAM, serta
nilai gyro dan akselerasi XYZ dari tiap IMU dan hasil fusion. Buka judul bag
di atas dashboard untuk melihat semua topik dan jumlah pesan. Panah di peta
memakai pose SLAM dari bag. Nilai yang belum terbit atau tidak direkam
ditampilkan sebagai tanda garis. `/map` memuat peta yang
direkam selama trial dan `/scan` memuat pengukuran LiDAR mentah.

Untuk melihat jeda publikasi pose, bandingkan **Pose SLAM /pose** dengan
**Posisi KY123 /odom** serta **LaserScan /scan** di RViz. Gunakan angka
`Duration` pada terminal untuk waktu relatif rekaman. Mulai dari detik nol
supaya TF statis yang direkam di awal ikut diputar.

Lihat daftar topik dan jumlah pesan tanpa memutar bag:

```bash
./work/tower2_world_plan/ros_stage2/replay-trial.sh NAMA_TRIAL --info
```

Untuk membaca satu pesan mentah, buka terminal kedua saat replay berjalan:

```bash
set +u
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=43 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOG_DIR=/tmp/ky123_ros_logs
ros2 topic echo /scan --once --field ranges
ros2 topic echo /wheel_states --once
ros2 topic echo /imu_1/raw --once --qos-reliability best_effort
```

Sesuaikan `ROS_DOMAIN_ID` dengan domain yang dicetak launcher.

Laporan JSON di folder eksperimen memuat status penyimpanan dan jumlah pesan
tiap topik. Perintah gerak terisi jika ada input selama trial. Topik tambahan
SLAM dan diagnostik ikut direkam jika ada penerbit aktif.

Untuk celah LiDAR, arahkan kursi ke dinding dekat dan periksa jumlah pantulan
sektor ±5° di panel. Putar di tempat dan lihat apakah pantulan dekat ikut berputar
bersama kursi. Jika ya, periksa bodi atau dudukan yang memotong bidang scan.
Jika sektor mengarah ke bukaan atau dinding di luar jangkauan, tidak adanya
pantulan bisa konsisten dengan geometri ruangan.

Untuk cek dari terminal yang sudah `source /opt/ros/lyrical/setup.bash`:

```bash
ros2 topic echo /imu_1/raw --once --qos-reliability best_effort
ros2 topic echo /imu/data_fused --once
ros2 topic echo /imu/fusion_status --once
ros2 topic echo /imu/safe_action_required --once
```

`healthy` berarti sedikitnya dua sensor segar dan saling cocok. Jika tiga
sensor cocok, hasilnya rata-rata ketiganya; jika satu menyimpang atau hilang,
hasilnya rata-rata dua yang cocok. `degraded` berarti hanya satu sensor tersedia:
data tetap diterbitkan untuk percobaan dan `safe_action_required=true`.
`fault` berarti tidak ada sensor valid atau dua sensor yang tersisa bertentangan;
tidak diterbitkan pembacaan fusion baru dan safe action diminta. Ambang awal:
data dianggap stale setelah 0,5 s tanpa pesan, selisih antar gyro maksimum
0,30 rad/s, selisih akselerasi maksimum 2,0 m/s², dan perbedaan waktu sampel
maksimum 0,08 s. Ambang ini **hipotesis
awal**, perlu dituning dengan log sensor saat diam dan bergerak.

Fusion saat ini hanya menghasilkan gyro dan akselerasi. Orientasi yang dihitung
ideal oleh Gazebo sengaja tidak digunakan: MPU-6050 tidak mempunyai arah yaw
absolut. `orientation_covariance[0] = -1` menandakan orientasi tidak tersedia.
`/imu/data_fused` belum menjadi input estimator `/odom` atau SLAM. Topic
`/imu/safe_action_required` juga **belum** terhubung ke kendali motor atau rem;
ini diagnostik untuk supervisor kendali tahap berikutnya. Menekan OFF hanya
mematikan pemakaian data dalam fusion, tidak mematikan sensor Gazebo.

Untuk hardware Raspberry Pi, tiga MPU-6050 memerlukan pemisahan kanal I²C,
misalnya TCA9548A, karena pilihan alamat MPU-6050 hanya dua. Driver I²C
fisik, kalibrasi bias, keselarasan sumbu, dan uji fault hardware belum dibuat.

Sumber: [TDK MPU-6000/6050 datasheet](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Datasheet.pdf),
[TI TCA9548A datasheet](https://www.ti.com/lit/ds/symlink/tca9548a.pdf),
[ROS Imu message](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/Imu.html),
[Gazebo IMU sensor](https://gazebosim.org/docs/harmonic/sensors/).
