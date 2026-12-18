# RF2O dan Nav2 di Tower 2

Pada uji goal lurus 1,50 m, Nav2 menghentikan kursi dengan pesan `Failed to make progress`. Saat itu Gazebo mencatat perpindahan aktual 2,42 m dan RF2O hanya mengestimasi 0,01 m. Setelah pantulan model KY123 dikecualikan dari GPU LiDAR, Nav2 mencapai goal pada dua percobaan dan ketiga sumber pose terekam lengkap.

![Perbandingan posisi X aktual Gazebo, estimasi RF2O, serta estimasi dalam frame map sebelum dan setelah menghilangkan pantulan bodi](assets/rf2o-nav2/before-after.png)

## Konfigurasi pengujian

| Parameter | Nilai |
| --- | --- |
| World dan model | Tower 2 lantai 2 v2, KY123 kosong |
| Pose spawn dalam world Gazebo | X 19,80 m, Y 9,00 m, Z 0,01 m, yaw 0 rad |
| Target dalam frame `map` | X 1,50 m, Y 0,00 m, yaw 0 rad |
| Seed dan paralelisme | Seed 11, satu varian pada satu waktu |
| Estimator lokal | RF2O dari `/scan`, tanpa fusi encoder atau IMU |
| Lokalisasi global | SLAM Toolbox memakai pose graph baseline `20261216_141104_241199_encoder_on` |
| Navigasi | NavFn, Regulated Pure Pursuit, satu goal `NavigateToPose` |
| Pemeriksa progress | Pose harus bergeser setidaknya 0,10 m dalam 12 s |
| Toleransi goal Nav2 | Posisi 0,15 m dan yaw 0,20 rad |

Encoder pada nama peta mengacu pada sesi pemetaan baseline. Pada uji ini encoder dan IMU tidak memberi masukan ke RF2O. Pose Gazebo dipakai sebagai referensi pengukuran.

```mermaid
flowchart LR
    G["Gazebo Tower 2"] -->|"/scan"| R["RF2O"]
    R -->|"/odom dan TF odom → base_link"| S["SLAM Toolbox"]
    G -->|"/scan"| S
    B["Pose graph dan peta baseline"] --> S
    B --> N["Nav2"]
    S -->|"TF map → odom"| N
    R --> N
    G -->|"Pose aktual"| C["Perbandingan pose"]
    R -->|"Pose odom"| C
    S -->|"Pose map → base_link"| C
    N -->|"/cmd_vel"| G
    C --> V["RViz · Web · CSV · rosbag"]
```

Tiap sampel menggunakan timestamp simulasi yang sama. Pose aktual Gazebo ditransformasikan relatif terhadap titik spawn. Pose mentah RF2O dibaca dari transform `odom → base_link`, yang dimulai di origin lokal. Pose Nav2 dibaca dari `map → base_link` dan mencakup koreksi localization. Galat XY adalah jarak Euclidean antara pose estimasi dan pose aktual. RMSE XY menggabungkan galat ini untuk semua pasangan sampel selama satu trial.

## Diagnosis dan perbaikan

Batch manual `nav_batch_20261218_220715_584814` memuat 2 goal sukses, 9 goal gagal, dan 3 kegagalan sebelum goal. Log menunjukkan dua jalur kegagalan berbeda.

1. **Odometri hampir berhenti walau kursi maju.** Dengan pantulan bodi aktif, scan berulang mencatat return tetap sekitar 0,33 m pada sudut sekitar −115°. Uji A/B dengan pose awal, target, peta, dan seed yang sama mereproduksi kegagalan hanya ketika visual bodi ikut dipindai. Pantulan tetap terhadap kursi menjadi konsisten dengan kegagalan estimasi maju. Nav2 kemudian mencapai batas waktu pemeriksa progress.
2. **Recorder terlambat menemukan topik utama.** Pada batch manual, RF2O baseline dan UKF tanpa encoder tidak merekam `/odom` atau target `/batch/goal`. Wheel baseline mengalami timeout saat mengaktifkan lifecycle Nav2. Kegagalan sebelum goal ini tidak bisa dipakai untuk menilai akurasi estimator.

Batch sekarang memberi visual KY123 dan GPU LiDAR bit visibilitas terpisah. Kamera Gazebo tetap melihat kursi, sementara GPU LiDAR mengukur world tanpa pantulan model KY123. Opsi `--show-self-returns` mengaktifkan kondisi pembanding. Ambang progress dan toleransi goal tidak dilonggarkan pada uji A/B.

Recorder mendaftarkan tipe topik inti melalui daftar statis, mengatur QoS scan dan target, menunggu langganan sebelum mengirim goal, lalu menghitung pesan dari metadata rosbag sebelum menyatakan rekaman lengkap. Startup SLAM Toolbox mengikuti transisi lifecycle aktual. Batch menyimpan ketiga lintasan sebagai `/batch/actual_path`, `/batch/rf2o_path`, dan `/batch/localized_path`, ditambah target `/batch/goal`. Topik inti mencakup `/clock`, `/scan`, `/odom`, dan `/gazebo/ky123_pose`.

## Hasil terukur

| Pengukuran | Pantulan aktif | Pantulan dikecualikan | Ulangan dengan GUI |
| --- | ---: | ---: | ---: |
| Nav2 | Gagal progress | Sukses | Sukses |
| Waktu simulasi (s) | 12,77 | 7,99 | 7,84 |
| Pose aktual akhir X (m) | 2,415 | 1,338 | 1,341 |
| Pose RF2O akhir X (m) | 0,010 | 1,333 | 1,334 |
| Pose Nav2 akhir X (m) | 0,010 | 1,396 | 1,365 |
| RMSE XY RF2O terhadap Gazebo (m) | 1,447 | 0,006 | 0,007 |
| RMSE XY pose Nav2 terhadap Gazebo (m) | 1,447 | 0,021 | 0,014 |
| RMSE yaw pose Nav2 terhadap Gazebo (°) | 0,347 | 0,047 | 0,080 |
| Galat akhir aktual terhadap goal (m) | 0,915 | 0,162 | 0,159 |
| Pasangan sampel pose | 64 | 40 | 39 |
| Rosbag lengkap | Ya | Ya | Ya |

Sukses Nav2 menggunakan pose estimasi dalam `map`. Pose aktual berhenti sekitar 16 cm dari goal pada kedua percobaan yang sukses. Selisih ini perlu dipertimbangkan bila evaluasi mensyaratkan toleransi posisi aktual yang lebih ketat. Hasil mencakup satu rute lurus dan satu seed. Pengaruh masker pada semua varian EKF/UKF dan pada lintasan berbelok masih perlu diukur.

Data pose untuk grafik dan tabel tersedia sebagai [pantulan aktif](assets/rf2o-nav2/self-returns-on.csv), [pantulan dikecualikan](assets/rf2o-nav2/self-returns-off.csv), dan [ulangan GUI](assets/rf2o-nav2/gui-repeat.csv). Run asli berada di `outputs/tower2_world_v2/experiments/` dengan ID `nav_batch_20261218_221503_007742`, `nav_batch_20261218_221443_137422`, dan `nav_batch_20261218_221540_508360`. Setiap subfolder `rf2o-baseline/` memuat `pose.csv`, `status.json`, log proses, dan `bag/metadata.yaml`. Git menyimpan CSV terpilih dan visual. Rosbag lengkap tetap berada di mesin simulasi.

## Ulangi eksperimen dan lihat hasil

Siapkan ROS 2 Lyrical dengan Gazebo, `ros_gz_bridge`, Nav2, SLAM Toolbox, dan rosbag2. Dari akar repo, [build overlay RF2O](../work/tower2_world_plan/ros_rf2o/README.md) menggunakan `./work/tower2_world_plan/ros_rf2o/build-rf2o.sh`. Launcher mengharapkan peta baseline `.yaml` dan `.pgm` serta pasangan pose graph `.posegraph` dan `.data` di `outputs/tower2_world_v2/maps/`. Pada clone baru, salin empat artefak baseline dari workspace eksperimen untuk mereproduksi pengujian ini.

**Terminal 1** menjalankan trial dan recorder. Buka [panel trial](http://127.0.0.1:8780), catat partisi Gazebo, domain ROS, dan direktori batch dari panel atau terminal. `--observe 45` memberi waktu sebelum pengiriman goal dan setelah hasil untuk membuka GUI. Gunakan port lain jika masih ada panel sebelumnya.

```bash
./work/tower2_world_plan/ros_nav2/run-batch.sh \
  --variants rf2o-baseline --jobs 1 --goal 1.5 0 0 --seed 11 --observe 45 --port 8780
```

**Terminal 2** membuka world yang sama di GUI Gazebo. Ganti nilai partisi dengan yang tampil pada panel. Jika Gazebo sedang jeda, klik **Play** agar waktu simulasi maju.

```bash
source /opt/ros/lyrical/setup.bash
GZ_PARTITION="<partisi dari panel>" gz sim -g
```

**Terminal 3** membuka RViz dalam domain yang sama. Warna oranye menandai Gazebo aktual, biru menandai RF2O mentah, dan hijau menandai pose Nav2. Konfigurasi dihasilkan otomatis untuk setiap batch.

```bash
source /opt/ros/lyrical/setup.bash
ROS_DOMAIN_ID="<domain dari panel>" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  QT_QPA_PLATFORM=xcb rviz2 -d "<direktori batch>/rf2o-nav.rviz" \
  --ros-args -p use_sim_time:=true
```

Periksa bahwa kursi maju di Gazebo, ketiga lintasan muncul di RViz, serta grafik posisi X mengikuti gerakan di web. Tunggu `Nav2 berhasil` dan `Bag lengkap` sebelum menutup launcher. Ulangi Terminal 1 dengan `--show-self-returns` untuk mereproduksi kontrol A. Gunakan domain dan port berbeda jika sesi sebelumnya masih berjalan.

Untuk membuka lagi tampilan web, jalankan `./work/tower2_world_plan/ros_nav2/run-batch.sh --view <direktori-batch>`. Gunakan `ros2 bag info <direktori-batch>/rf2o-baseline/bag` untuk memeriksa isi rekaman. Untuk replay di RViz, buka konfigurasi yang sama di domain kosong, lalu putar rosbag pada domain tersebut. Bag sudah membawa `/clock`. Jalankan Gazebo terpisah untuk pengujian fisika ulang.

## Batas penerapan

Masker visibilitas mengubah apa yang diterima LiDAR simulasi. Pada RPLIDAR fisik, ukur bidang scan dengan joystick, sandaran, dan dudukan terpasang, lalu verifikasi apakah penempatan sensor atau filter sektor diperlukan. Hasil saat ini mendukung pengujian lanjutan di lorong, area dengan dinding depan, dan rute belok. Untuk memilih estimator akhir, lakukan perbandingan ulang semua varian pada skenario yang sama dan evaluasi galat posisi aktual serta waktu komputasi Raspberry Pi.

Kode utama tersedia di [launcher dan pengukuran batch](../work/tower2_world_plan/ros_nav2/nav_batch.py), [parameter Nav2](../work/tower2_world_plan/ros_nav2/nav2_params.yaml), dan [panel sensor](../work/tower2_world_plan/ros_stage3/sensor_panel.html).
