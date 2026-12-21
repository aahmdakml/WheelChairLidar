# Pengembangan navigasi kursi roda elektrik KY123 berbasis LiDAR

**Ringkasan kemajuan untuk proposal · 21 Desember 2026**

## Tujuan dan ruang lingkup

Proyek ini menguji pemetaan, estimasi posisi, dan navigasi kursi roda elektrik KY123 dalam simulasi. Model kursi bergerak pada world lantai 2 Tower 2 di Gazebo, mengirim data ke ROS 2 Lyrical, dan memakai SLAM Toolbox serta Nav2. Tahap yang sudah diuji mencakup pemetaan, localization, perbandingan odometri, navigasi Nav2, penghindaran rintangan, penanganan gangguan M5, dan reliabilitas misi M6. Kursi diuji tanpa pengguna.

Judul kerja penelitian adalah **Pengembangan Navigasi Kursi Roda Elektrik Berbasis LiDAR dengan Penanganan Gangguan dan Peralihan Kendali Manual–Otonom**. Penanganan gangguan diuji pada scan, IMU, odometri, TF, Nav2, dan perintah gerak melalui pilot M5 dan benchmark F0/F1/F2 lintas seed. Kendali keyboard dan Nav2 dipakai bergantian. Validasi pengalihan otomatis, driver perangkat keras, dan kendali motor serta rem fisik menjadi tahap lanjutan.

## 1. Model dan arsitektur

![Pratinjau KY123 dari beberapa sudut](../outputs/ky123_gazebo_model_preview_v5.png)

*Gambar 1. Visual KY123 di Gazebo. Gambar mendokumentasikan bentuk rangka dan dudukan sensor pada iterasi model. Dimensi numerik mengacu pada SDF aktif.*

| Komponen | Implementasi simulasi |
|---|---|
| Model mekanik | Dua roda belakang penggerak dan dua caster depan. Jarak antarroda penggerak 0,59 m dan radius roda penggerak 0,16 m. Distribusi massa merupakan estimasi. |
| Lingkungan | World Tower 2 lantai 2 dengan koridor, bukaan, dan dinding berdasarkan denah raster. [Pratinjau world](../outputs/tower2_world_v2/preview_top.png) |
| LiDAR 2D | Profil A1M8-R5 dengan sapuan 360°, 1.440 sampel per putaran, 5,5 Hz, rentang 0,15–12 m, dan posisi 0,70 m di atas origin model. Mode R5 merupakan asumsi sampai revisi unit fisik dikonfirmasi. |
| Odometri | Mode **ON** mengintegrasikan kecepatan joint roda kiri dan kanan. Mode **OFF** mengintegrasikan perintah gerak yang sampai ke Gazebo sebagai baseline *open loop*. |
| Tiga IMU | Model tiga MPU-6050 dengan gangguan terpisah. Fusion membandingkan gyro dan akselerasi, lalu merata-ratakan pembacaan yang saling cocok. Panel menyediakan ON/OFF per IMU, status kesehatan, dan indikator permintaan tindakan aman. |
| Acuan simulasi | Pose aktual model tersedia di `/gazebo/ky123_pose` dalam koordinat world. `/odom_gazebo` berisi odometri DiffDrive. |

~~~mermaid
flowchart LR
  G["Gazebo dan model KY123"] --> B["ros_gz_bridge"]
  B -->|scan LiDAR| S["SLAM Toolbox"]
  B -->|joint roda dan perintah gerak| O["Estimator odometri ON/OFF"]
  B -->|tiga IMU| I["Fusion IMU"]
  O -->|odom dan TF| S
  S -->|pose dan TF| N["Nav2"]
  M["Peta baseline YAML/PGM"] --> N
  B -->|scan untuk costmap| N
  N -->|cmd_vel| B
  B -->|perintah ke DiffDrive| G
  B --> R["Rosbag dan dashboard"]
  O --> R
  I --> R
  S --> R
  N --> R
~~~

Rantai TF ialah `map → odom → base_link → lidar_link`. SLAM Toolbox menyediakan `map → odom`, estimator menyediakan `odom → base_link`, dan TF statis menyatakan posisi sensor. Data fusion IMU tersedia untuk monitoring dan analisis. Estimator odometri trial ini memilih sumber roda atau perintah gerak. [Arsitektur dan daftar frame](architecture.md)

## 2. Mapping, penyimpanan, dan replay

Peta dibuat dengan **SLAM Toolbox online async** pada resolusi 0,05 m per sel. Trial baseline `20261216_141104_241199_encoder_on` menghasilkan occupancy map **792 × 358 sel**, pose graph, dan rosbag berdurasi **561,192 s**. Bag berisi **19 topik dengan data**, termasuk 3.100 scan LiDAR dan 286 publikasi peta.

![Occupancy map baseline Tower 2](assets/proposal/peta-baseline.png)

*Gambar 2. Peta akhir trial baseline. Putih menunjukkan ruang bebas, gelap menunjukkan sel terisi, dan abu-abu kebiruan menunjukkan area yang belum diketahui.*

Dashboard lokal menampilkan scan, peta, posisi, data roda, IMU mentah, dan hasil fusion. Rekaman dapat dimulai dan ditutup dari panel. Replay memakai domain ROS terpisah dan menyajikan data bag ke RViz dan dashboard, dengan inventaris topik dan jumlah pesan per topik. File peta dan pose graph akhir dipakai ulang pada uji localization dan Nav2. [Panduan perekaman dan replay](../work/tower2_world_plan/ros_stage3/README.md)

## 3. Localization dan perbandingan encoder

Launcher localization memuat pose graph baseline dan memakai scan baru dari Gazebo. Pose awal baseline adalah `(0, 0, 0)` pada frame `map`. Topik `/pose` memuat estimasi SLAM; `/odom` memuat estimasi pergerakan dari mode encoder yang dipilih.

![Overlay lintasan tiga trial localization](assets/proposal/localization-encoder-ab.png)

*Gambar 3. Lintasan menurut pose SLAM, diproyeksikan pada peta baseline. Pada ON pertama, operator melaporkan kursi bergerak ke sisi kiri di Gazebo, sementara estimasi SLAM muncul di sisi kanan. Trial tersebut dipertahankan sebagai kasus diagnostik.*

| Ukuran | Encoder OFF | Encoder ON ulang |
|---|---:|---:|
| Durasi odometri yang terekam | 205,8 s | 221,0 s |
| Panjang lintasan dari pose SLAM | 45,9 m | 47,3 m |
| Titik scan di dalam peta dan berjarak ≤0,15 m dari dinding baseline | 98,9% | 99,6% |
| Kecocokan pada segmen dengan posisi dan arah sebanding | 99,7% | 99,8% |
| RMS selisih laju putar odometri terhadap gyro fusion saat bergerak | 0,049 rad/s | 0,037 rad/s |

Untuk metrik dinding, titik LiDAR valid pada rentang ≥1 m dan di bawah maksimum diproyeksikan ke peta menggunakan TF rekaman. Penyebutnya adalah endpoint di dalam batas peta. Scan termasuk segmen sebanding jika ada scan dari trial pasangan pada jarak posisi estimasi <0,5 m dan selisih arah <15°. Pemeriksaan ini mencakup 913 scan OFF dan 880 scan ON ulang. Batas bawah 1 m mengurangi pengaruh pantulan dekat pada metrik dinding.

Kecocokan ON ulang dan OFF hampir sama pada segmen sebanding. Pada trial ON ulang, laju putar odometri juga lebih dekat ke gyro fusion. Lintasan dan kondisi awal kedua rekaman belum identik. Hasil ini mendukung pilihan **Encoder ON sebagai baseline Nav2**, sementara perbandingan akurasi posisi masih memerlukan pengulangan dengan pose aktual Gazebo. [Tabel data tiga trial](proposal-data/localization-encoder.csv)

## 4. Uji goal pendek Nav2

Nav2 memakai occupancy map baseline pada costmap, SLAM Toolbox untuk localization, NavFn untuk jalur global, dan Regulated Pure Pursuit untuk mengikuti jalur. Costmap lokal memakai LiDAR. Footprint berbentuk kotak **1,01 × 0,74 m** dengan padding **0,02 m** dan mencakup pijakan kaki. Kecepatan maju dibatasi **0,20 m/s** pada uji lorong lebar. [Konfigurasi dan prosedur uji](../work/tower2_world_plan/ros_nav2/README.md)

![Jalur, pose akhir, dan kurva perintah kecepatan Nav2](assets/proposal/nav2-goal-pendek.png)

*Gambar 4. Contoh trial Nav2 dengan target (1,50; 0,00) m dalam frame map. Posisi Gazebo dikonversi ke peta menggunakan pose spawn baseline. Kurva bawah menunjukkan perintah gerak sampai kembali ke nol.*

Pada trial `nav2_review_2`, Nav2 melaporkan **Succeeded** dan mengirim kecepatan nol. Jarak estimasi SLAM terakhir ke target adalah **0,061 m**. Jarak pose aktual Gazebo setelah berhenti ke target adalah **0,313 m**. Pose SLAM terakhir tercatat sekitar **0,13 s sebelum** status berhasil. Uji ini memverifikasi alur penetapan goal, perencanaan, gerak, dan berhenti. Diperlukan pengulangan pada beberapa goal dan belokan untuk mengukur konsistensinya. [Keluaran pengukuran dari rosbag](proposal-data/nav2-review-2.txt)

Perekaman Nav2 menyertakan target asli dari event aksi, jalur `/plan`, pose SLAM `/pose`, pose Gazebo, dan status goal. Skrip `compare-goal.py` menghitung selisih X, Y, jarak 2D, dan yaw untuk satu goal berhasil. [Cara merekam dan menganalisis](../work/tower2_world_plan/ros_nav2/README.md#rekam-target-dan-ukur-posisi-akhir)

## 5. Penanganan gangguan M5

Pilot membandingkan F0 dengan proteksi bawaan Nav2, F1 dengan monitor
pasif, dan F2 dengan supervisor aktif. Enam kelompok eksperimen mencakup
nominal/dropout, kualitas dan keterlambatan scan, IMU, odom/TF,
planner/controller, serta watchdog/deadman. Gate dinilai berdasarkan
kejadian fault, keluaran perintah, status misi, dan pose aktual Gazebo.

Pada dua uji watchdog/deadman F2, perintah nol tercatat **0,35 s**
setelah injeksi dan kursi berhenti pada **0,45 s**, setelah menempuh
sekitar **8,3 cm**. F1 mendeteksi gangguan pada **0,60 s** sementara
kursi tetap bergerak. Audit pilot mencakup 42 rosbag M5 dan empat rosbag
M5-lite. Uji lanjutan mencakup kehilangan kuorum IMU, lonjakan pose, rearm,
dan crash proses controller. Benchmark lintas seed menghasilkan
**129 rosbag sah**, dengan **106 trial memenuhi gate**, **23 trial pembanding**,
dan **0 kegagalan gate** pada trial yang dinilai. [Laporan dan bukti M5](m5-evidence.md)

## 6. Reliabilitas navigasi terintegrasi M6

Konfigurasi seri M6 memakai SLAM Toolbox untuk localization, RF2O + EKF +
tiga IMU untuk odometri, encoder OFF, dan supervisor F2. Percobaan
localization encoder ON dan OFF pada Bagian 3 memakai protokol tersendiri.
[Konfigurasi dan hasil benchmark M6](m6-rcl-planner-benchmark.md)

| Uji | Protokol | Hasil utama |
|---|---|---|
| R1 · Rute panjang nominal | 10 seed berpasangan 311–320 | A* 9/10 dan Dijkstra 9/10. Gate skenario lulus. |
| R9 · Rute panjang dengan A10 | 10 seed dan start yang sama dengan R1 | A* 1/10 dan Dijkstra 10/10. Error planner 208 turun dari 19 menjadi 0. |
| R2–R4 · Sekuens goal dan endurance | 12 misi ke empat tujuan, satu stack selama 60 menit waktu nyata | 12/12 lulus. Galat akhir maksimum 8,20 cm dan 0,124 rad. Tidak tercatat kontak eksternal atau restart. |
| R5 · Variasi noise dan pose awal | 40 trial pada 10 seed berpasangan 331–340 | Baseline, noise, dan pose masing-masing 10/10. Gabungan 9/10. Gate R5 lulus. |
| R6 · Beban komputasi | 20 trial baseline dan CPU/RAM pada seed 331–340 | Navigasi 10/10 per kondisi. Seluruh gate lulus pada 8/10 baseline dan 1/10 berbeban. Gate timing R6 belum lulus. |
| R7–R8 · Gangguan dan goal baru | Scan dropout dan TF hilang, masing-masing tiga seed | 6/6 lulus. Perpindahan aktual tersampel setelah data pulih hingga goal baru adalah 0 mm. |

![Hasil R1 dan R9 per seed untuk NavFn A* dan Dijkstra](assets/ky123-m1-m6/m6-navfn-seeds.png)

*Gambar 5. Hasil gate per seed untuk dua planner NavFn. Setiap sel adalah satu trial
Gazebo. R1 nominal seed 312 dengan Dijkstra abort di W4 karena gagal progres.*

![Beban CPU, RAM, dan waktu penyelesaian 12 misi endurance](assets/ky123-m1-m6/m6-endurance-cpu-ram.png)

*Gambar 6. CPU dan RSS tree proses pada komputer simulasi selama endurance.
Setiap titik hijau menandai satu misi yang memenuhi gate.*

Uji endurance berjalan pada RTF 1,000. CPU rata-rata 2,49 core dan p95
2,64 core. RSS p95 2.807,6 MiB, dengan kenaikan median setelah warm-up
6,35 MiB. Pada keluaran controller, 27 dari 11.593 interval terekam melewati
100 ms, yaitu **0,23%** terhadap gate **≤1%**. Pengukuran dilakukan di komputer
simulasi dengan Gazebo tanpa GUI. [Laporan, metrik, dan cara replay endurance](m6-endurance.md)

![Status setiap seed pada empat kondisi R5](assets/ky123-m1-m6/m6-r5-seeds.png)

*Gambar 7. Status gate R5 per kondisi dan seed. Kasus gabungan seed 338
merekam status Nav2 berhasil dan yaw aktual 0,250 rad dengan batas 0,20 rad.*
[Laporan dan daftar output R5](m6-r5.md)

![Latensi, jitter, serta deadline miss pada seed R6](assets/ky123-m1-m6/m6-r6-timing.png)

*Gambar 8. Metrik timing per seed untuk baseline dan beban CPU/RAM dalam
R6. Garis putus-putus menandai batas deadline miss 1% per trial.*
[Laporan dan daftar output R6](m6-r6.md)

## 7. Bukti, replikasi, dan tahap berikutnya

| Tahap | Bukti yang dapat dikutip |
|---|---|
| P0–M2 · Smoke test, odometri, mapping dan localization | [Status dan angka pilot](progress.md) · [CSV localization](proposal-data/localization-encoder.csv) · [ZIP data dan peta pilot](proposal-data/p0-m4/evidence.zip) |
| M1 R1 · RF2O dan EKF multi-IMU | [Metode dan hasil 10 seed](m1-r1-imu.md) · [CSV per seed](proposal-data/m1-r1-imu/metrics-per-seed.csv) · [Grafik PDF](proposal-data/m1-r1-imu/metrics-per-seed.pdf) |
| M3–M4 · Goal nominal, detour dan kondisi jalur tertutup | [Hasil dan cara replay A8/D3](ky123-sprint-progress.md) · [CSV uji A5–A9](assets/ky123-m1-m6/m4-metrics.csv) |
| M5 · Pilot dan benchmark lintas seed | [Laporan M5](m5-evidence.md) · [CSV dan arsip bukti](proposal-data/README.md) |
| M6 R1/R9 · Benchmark NavFn | [CSV per seed](proposal-data/m6-rcl-benchmark/planner-comparison.csv) · [ZIP bukti dan konfigurasi](proposal-data/m6-rcl-benchmark/evidence.zip) · [Manifest 40 rosbag](proposal-data/m6-rcl-benchmark/manifest.json) |
| M6 R2–R4 · Endurance | [CSV 12 misi](proposal-data/m6-endurance/missions.csv) · [Metrik lengkap](proposal-data/m6-endurance/metrics.json) · [ZIP CPU/RAM per proses](proposal-data/m6-endurance/evidence.zip) · [Bukti replay](proposal-data/m6-endurance/replay-verification.json) |
| M6 R5 · Noise dan pose awal | [CSV 40 trial](proposal-data/m6-r5/trials.csv) · [CSV 30 pasangan](proposal-data/m6-r5/paired.csv) · [ZIP bukti](proposal-data/m6-r5/evidence.zip) · [Manifest rosbag](proposal-data/m6-r5/manifest.json) |
| M6 R6 · Beban CPU/RAM | [CSV 20 trial](proposal-data/m6-r6/trials.csv) · [CSV 10 pasangan](proposal-data/m6-r6/paired.csv) · [ZIP timing dan beban](proposal-data/m6-r6/evidence.zip) · [Manifest rosbag](proposal-data/m6-r6/manifest.json) |
| M6 R7–R8 · Pemulihan | [Laporan, CSV dan replay](m6-r7-r8.md) · [ZIP bukti](proposal-data/m6-r7-r8/evidence.zip) |

Untuk mereplikasi hasil, ikuti [urutan startup](getting-started.md) dan
[panduan replay M6](m6-endurance.md#rekaman-dan-replay). Repo memuat
kode, data olahan, grafik, konfigurasi, metadata bag, dan manifest checksum.
Rosbag MCAP dan pose graph baseline tersedia di workspace simulator pada
`outputs/tower2_world_v2/{bags,maps,experiments}/`. Untuk replay atau
lokalisasi dari klon baru, salin bag utuh, direktori batch yang dirujuk
manifest, serta empat berkas baseline `.posegraph`, `.data`, `.pgm`, dan `.yaml`.

Semua skenario R1–R9 pada cakupan benchmark simulator telah dijalankan.
Gate **R6** masih terbuka dan perlu uji ulang setelah investigasi timing.
Hasil proposal berlaku untuk simulasi KY123 tanpa pengguna.
[Daftar pekerjaan yang masih terbuka](progress.md#pekerjaan-yang-masih-terbuka)

## Referensi teknis

- Spesifikasi LiDAR dan jangkauan antarrevisi. [Datasheet SLAMTEC RPLIDAR A1M8](https://bucket.download.slamtec.com/7fe7e3656e811ab1a645753af40809f05fa7ddcd/LD108_SLAMTEC_rplidar_datasheet_A1M8_v2.4_en.pdf)
- Pemetaan dan localization dengan pose graph terserialisasi. [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox#localization)
- Jejak robot pada costmap dan pengendali mengikuti jalur. [Nav2 Footprint](https://docs.nav2.org/rolling/configuration_and_development/first_time_robot_setup_guide/footprint/setup_footprint/) · [Regulated Pure Pursuit](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/)
