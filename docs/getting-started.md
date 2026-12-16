# Getting started: Gazebo → ROS 2 → SLAM → peta

Panduan ini memakai terminal terpisah agar tiap proses dapat dihentikan, dibaca lognya, dan diuji sendiri. Jalankan semua perintah dari **akar repo**. Jangan membuka dua sesi Gazebo KY123 atau dua bridge/SLAM pada ROS domain yang sama.

## 1. Persiapan

Lingkungan yang digunakan saat pengembangan adalah Linux dengan **ROS 2 Lyrical**, Gazebo (`gz sim`), `ros_gz_bridge`, `tf2_ros`, `slam_toolbox`, `nav2_map_server`, RViz 2, `colcon`, serta dependensi Python/CMake untuk generator dan panel RViz. Ini adalah paket yang dipanggil skrip, bukan klaim bahwa repo menyediakan installer OS. Gunakan instalasi ROS/Gazebo yang cocok pada mesin Anda. Untuk RViz, gunakan paket dari ROS yang sama, bukan Snap RViz yang terpisah.

```bash
git clone https://github.com/aahmdakml/WheelChairLidar.git
cd WheelChairLidar
set +u
source /opt/ros/lyrical/setup.bash
ros2 --help >/dev/null
gz sim --help >/dev/null
ros2 pkg list | grep -E '^(ros_gz_bridge|tf2_ros|slam_toolbox|nav2_map_server|rviz2)$'
```

Kelima nama paket harus tersedia. `set +u` penting bila shell Anda memakai `set -u`, karena skrip setup ROS dapat membaca variabel yang belum didefinisikan. Setiap launcher di repo sudah menjalankan `set +u` sebelum sourcing. Jika ROS dipasang pada distro/path lain, skrip yang hardcode `/opt/ros/lyrical` perlu disesuaikan terlebih dahulu; kombinasi versi lain belum diuji di proyek ini.

Di GUI, jalankan Gazebo/RViz dalam sesi desktop yang mendukung OpenGL. Peringatan `libEGL`/`dri2` tidak otomatis berarti plugin gerak gagal. Periksa topic dan pose sebelum menyimpulkan penyebabnya.

## 2. Periksa aset dan bangun ulang world

File utama yang harus ada:

```bash
ls WheelChairSimul/wheelchair_simul/models/mysella_ky123/model.sdf
ls work/tower2_world_plan/layout_v2.py
ls outputs/tower2_world_v2/world_with_ky123.sdf
```

`run-with-ky123.sh` otomatis membangun ulang world dari `layout_v2.py`, menanam model terbaru, serta menghitung laporan massa/CoG. Untuk memeriksa build tanpa membuka GUI:

```bash
python3 work/tower2_world_plan/build_combined.py
python3 work/tower2_world_plan/verify_combined.py
```

Laporan ringkas di `outputs/tower2_world_v2/ky123_in_tower2.json`. Pengukuran world tidak sama dengan denah as-built; lihat [asumsi](model-world.md). Bila generator gagal karena paket Python, baca pesan import dan pasang dependensi pada environment yang sama dengan ROS; jangan mengedit SDF hasil generate secara manual tanpa mengubah sumbernya.

## 3. Jalankan berurutan di terminal terpisah

**Terminal A — Gazebo dan KY123**

```bash
cd /path/ke/WheelChairLidar
./work/tower2_world_plan/run-with-ky123.sh
```

Klik **Play** di Gazebo. Kursi spawn di koridor utama, dan model 3D serta penanda CoG terlihat. Biarkan terminal A terbuka. Bila service world dari sesi lama masih terdeteksi, tutup semua Gazebo/proses lama dahulu.

**Terminal B — bridge Gazebo/ROS dan TF dasar**

```bash
cd /path/ke/WheelChairLidar
./work/tower2_world_plan/ros_stage1/run-ros-stage1.sh
```

Tunggu pesan bahwa `/clock /scan /odom /cmd_vel`, tiga topic IMU mentah, serta TF aktif. Launcher ini menolak start bila world KY123 belum ada. Variabel `GZ_PARTITION` default sama, yaitu `tower2_ky123`. Jangan mengubahnya pada satu terminal saja.

**Terminal tambahan — fusion dan panel tiga IMU**

```bash
cd /path/ke/WheelChairLidar
./work/tower2_world_plan/ros_stage3/run-imu-panel.sh
```

Buka <http://127.0.0.1:8765> untuk mengaktifkan/menonaktifkan setiap IMU dan
melihat sensor yang dipakai dalam rata-rata. Panel ini dapat dijalankan tanpa
SLAM dan bisa dihentikan sendiri. Uji data dengan `ros2 topic echo
/imu/data_fused --once` dan `ros2 topic echo /imu/fusion_status --once`.
Penjelasan status dan batas keselamatan ada di [tahap 3](../work/tower2_world_plan/ros_stage3/README.md).

**Terminal C — SLAM Toolbox async**

```bash
cd /path/ke/WheelChairLidar
./work/tower2_world_plan/ros_stage2/run-slam.sh
```

SLAM memakai [parameter awal](../work/tower2_world_plan/ros_stage2/slam_params.yaml). Tunggu lifecycle `active` dan `/map`. Untuk membandingkan variasi, beri file YAML lain sebagai argumen, contohnya `./work/tower2_world_plan/ros_stage2/run-slam.sh /path/ke/variasi.yaml`.

**Terminal D — RViz**

```bash
cd /path/ke/WheelChairLidar
./work/tower2_world_plan/run-rviz.sh
```

Launcher memakai konfigurasi Fixed Frame `map`, `use_sim_time=true`, dan pengaturan Qt yang mengatasi flickering saat resize pada mesin pengembangan. Pertama kali dijalankan, panel **Mulai Ulang Peta** dibangun dengan `colcon`, jadi tunggu sampai selesai. Bila driver OpenGL bermasalah, coba `./work/tower2_world_plan/run-rviz.sh --software`. Di RViz, peta `/map`, LaserScan `/scan`, panah posisi `/odom`, dan TF dapat dilihat. Model 3D kursi memang hanya ada di Gazebo; panah biru mewakili posenya di RViz.

Jika kanvas RViz kosong tetapi **Global Status: OK**, periksa dahulu tombol **Play**
di Gazebo. Lalu buka panel **Views** di RViz dan atur TopDownOrtho ke `X=10`,
`Y=0`, `Scale=18` untuk kembali ke area peta. Konfigurasi bawaan repo sudah
memakai titik pandang ini. Tutup RViz tanpa menyimpan perubahan konfigurasi
jika sebelumnya kamera tidak sengaja tergeser jauh.

**Terminal E — kontrol manual sementara**

```bash
cd /path/ke/WheelChairLidar
./work/tower2_world_plan/drive-keyboard.sh
```

Fokuskan terminal E, tekan `i` maju, `,` mundur, `j/l` putar, `k` atau spasi berhenti. Kecepatan dasar maju 0,25 m/s, putar 0,50 rad/s. Jangan jalankan penerbit `/cmd_vel` ROS lain bersamaan. Ini kontrol pengujian Gazebo, belum joystick KY123 fisik.

**Terminal F — rekam input (opsional tetapi disarankan untuk uji algoritma)**

Jalankan sebelum mulai menggerakkan kursi:

```bash
cd /path/ke/WheelChairLidar
./work/tower2_world_plan/ros_stage2/record-inputs.sh percobaan_01
```

Hentikan dengan `Ctrl+C` setelah lintasan selesai. Bag ditaruh di `outputs/tower2_world_v2/bags/` dan sengaja diabaikan Git karena dapat besar. Bag dipakai untuk membandingkan konfigurasi/algoritma dengan input sama.

## Pemeriksaan hasil

Di terminal pemeriksaan baru, source ROS dengan `set +u`. Perintah `--once` harus mengembalikan data baru, bukan hanya nama topic. Gazebo harus Play.

```bash
set +u
source /opt/ros/lyrical/setup.bash
export ROS_LOG_DIR=/tmp/ky123_ros_logs
ros2 topic list
ros2 topic echo /clock --once
ros2 topic echo /scan --once --qos-reliability best_effort --field header
ros2 topic echo /odom --once --field child_frame_id
ros2 lifecycle get /slam_toolbox
ros2 topic echo /map --once --field info
ros2 run tf2_ros tf2_echo map base_link
```

Hasil yang diharapkan: `/scan` berframe `lidar_link`, `/odom` berchild `base_link`, lifecycle SLAM `active [3]`, resolusi `/map` sekitar **0,05 m**, dan TF `map → base_link` mempunyai x/y yang berubah saat kursi bergerak. Tekan `Ctrl+C` untuk menghentikan `tf2_echo`. Bandingkan pose sebelum/sesudah di dua terminal:

```bash
ros2 topic echo /odom --once --field pose.pose.position
```

Perubahan x/y menunjukkan odometri hidup. Di RViz, panah/TF kursi harus bergerak sejalan dengan Gazebo. `map` dan `odom` dapat memiliki origin berbeda, sehingga angka posisi mentahnya tidak wajib sama. Jika panah bergerak tetapi peta tidak, periksa lifecycle SLAM, status Map, dan `/scan`. Jika panah/peta berkedip saat resize, gunakan launcher RViz repo dan fallback `--software`.

## 4. Lakukan lintasan dan simpan peta

Gerakkan kursi perlahan sepanjang lorong utama, putar di pertemuan lorong, scan setiap bukaan dari beberapa sudut, lalu kembali melewati area yang sama untuk membantu loop closure. Masuk hanya ke ruang yang benar-benar dapat dilalui. LiDAR 2D tidak mengisi area yang tidak pernah terlihat. Jangan menilai celah scan jauh hanya dari occupancy map; cek batas `/scan` mentah dan orientasi sensor.

Sebelum menutup SLAM, di terminal baru:

```bash
cd /path/ke/WheelChairLidar
./work/tower2_world_plan/ros_stage2/save-map.sh percobaan_01
ls -lh outputs/tower2_world_v2/maps/percobaan_01*
```

Skrip menolak nama yang sudah ada agar hasil lama tidak tertimpa. Hasil yang diharapkan: pose graph serialisasi SLAM Toolbox dan occupancy map `.pgm` + `.yaml`. **Simpan ketiganya bersama.** PGM/YAML untuk melihat peta; pose graph diperlukan untuk mode localization SLAM Toolbox yang direncanakan. Peta hasil eksperimen lokal tidak ikut repo sampai dipilih, diperiksa, dan didokumentasikan.

Panel **Mulai Ulang Peta** di RViz memanggil `/slam_toolbox/reset` tanpa merestart Gazebo/bridge. Ini mulai peta baru dari posisi kursi saat itu; tombol Reset bawaan RViz hanya mereset tampilan. Simpan hasil yang ingin dipertahankan sebelum menekan panel tersebut.

## 5. Debug per komponen

| Gejala | Pemeriksaan pertama |
|---|---|
| Keyboard menulis perintah tetapi kursi diam | Gazebo Play? `GZ_PARTITION` sama? Hanya satu world aktif? Periksa pose dengan `GZ_PARTITION=tower2_ky123 gz model -m mysella_ky123 -p`. |
| `/scan` tidak mengalir | `gz topic -e -t /wheelchair/scan -n 1`; jika Gazebo ada data tetapi ROS tidak, cek terminal bridge dan `bridge.yaml`. |
| `/odom` berubah, RViz diam | Periksa Fixed Frame `map`, `use_sim_time`, `ros2 run tf2_ros tf2_echo map base_link`, dan status display panah/TF. |
| `/map` belum ada | Cek `/scan`, lifecycle `/slam_toolbox`, Gazebo Play, dan waktu simulasi. |
| RViz flickering/hilang saat resize | Pakai `run-rviz.sh`, lalu `run-rviz.sh --software` bila perlu; jangan menjalankan Snap RViz terpisah. |
| `No transform to map` | Start tahap 1 dan SLAM; tunggu SLAM aktif. Pastikan TF `odom → base_link` dan `base_link → lidar_link` tersedia. |
| Scan tampak membentuk irisan abu-abu jauh di depan | Bandingkan `/scan` mentah dan batas 12 m; scan dari sudut berbeda. Revisi RPLIDAR fisik belum diketahui. |

Untuk memulai sesi bersih, hentikan terminal E/F/D/C/B/A masing-masing dengan `Ctrl+C`, tutup Gazebo yang tersisa, lalu ulangi urutan dari A. Periksa proses lama bila service Gazebo sudah ada sebelum launcher dimulai. Perintah `run-stack.sh --dry-run` menampilkan rencana launcher gabungan; `--debug --no-rviz --no-keyboard` mengisolasi komponen inti. Launcher gabungan opsional dan tidak diperlukan untuk tutorial bertahap ini.

## 6. Hasil belajar yang perlu dicatat

Untuk tiap percobaan, catat versi commit, parameter SLAM, nama bag, rute, waktu simulasi, jumlah ruang yang dipindai, apakah loop closure terlihat, kualitas bukaan dan dinding, serta beban CPU/memori. Pada Raspberry Pi 4 8 GB, ulangi pengukuran; konfigurasi sekarang belum di-benchmark di perangkat itu. [Progres](progress.md) memuat batas validasi saat dokumentasi ini dibuat.

## Localization, Nav2, dan bahan proposal

- [Jalankan localization dari pose graph baseline](../work/tower2_world_plan/ros_stage2/README.md#localization-dengan-peta-trial-encoder-on).
- [Jalankan Nav2, rekam goal, dan analisis hasil](../work/tower2_world_plan/ros_nav2/README.md).
- [Baca metode, angka pengujian, dan gambar pendukung proposal](proposal-ky123.md).

Untuk klon baru, salin pasangan pose graph `.posegraph/.data` dan peta `.pgm/.yaml` dari trial baseline `20261216_141104_241199_encoder_on` ke `outputs/tower2_world_v2/maps/`. Berkas hasil runtime disimpan terpisah dari kode.
