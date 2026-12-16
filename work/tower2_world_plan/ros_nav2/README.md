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
