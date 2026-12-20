# Pengembangan navigasi kursi roda elektrik KY123 berbasis LiDAR

**Ringkasan kemajuan untuk proposal · 20 Desember 2026**

## Tujuan dan ruang lingkup

Proyek ini menguji pemetaan, estimasi posisi, dan navigasi kursi roda elektrik KY123 dalam simulasi. Model kursi bergerak pada world lantai 2 Tower 2 di Gazebo, mengirim data ke ROS 2 Lyrical, dan memakai SLAM Toolbox serta Nav2. Tahap yang sudah diuji mencakup pemetaan, localization, perbandingan odometri, navigasi Nav2, penghindaran rintangan, dan pilot penanganan gangguan M5. Kursi diuji tanpa pengguna.

Judul kerja penelitian adalah **Pengembangan Navigasi Kursi Roda Elektrik Berbasis LiDAR dengan Penanganan Gangguan dan Peralihan Kendali Manual–Otonom**. Penanganan gangguan diuji pada scan, IMU, odometri, TF, Nav2, dan perintah gerak melalui 42 trial pilot M5. Kendali keyboard dan Nav2 dipakai bergantian. Validasi pengalihan otomatis, driver perangkat keras, dan kendali motor serta rem fisik menjadi tahap lanjutan.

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

## 5. Pilot penanganan gangguan M5

Pilot membandingkan F0 dengan proteksi bawaan Nav2, F1 dengan monitor
pasif, dan F2 dengan supervisor aktif. Enam kelompok eksperimen mencakup
nominal/dropout, kualitas dan keterlambatan scan, IMU, odom/TF,
planner/controller, serta watchdog/deadman. Gate dinilai berdasarkan
kejadian fault, keluaran perintah, status misi, dan pose aktual Gazebo.

Pada dua uji watchdog/deadman F2, perintah nol tercatat **0,35 s**
setelah injeksi dan kursi berhenti pada **0,45 s**, setelah menempuh
sekitar **8,3 cm**. F1 mendeteksi gangguan pada **0,60 s** sementara
kursi tetap bergerak. Audit paket proposal mencakup 42 rosbag pilot dan
empat rosbag M5-lite. Benchmark lintas seed dan validasi perangkat keras
masih terbuka. [Hasil per skenario, grafik, dan paket bukti M5](m5-evidence.md)

## 6. Bukti, replikasi, dan tahap lanjutan

| Kegiatan | Identitas data |
|---|---|
| Mapping baseline | `20261216_141104_241199_encoder_on` |
| Localization ON awal, kasus diagnostik | `20261216_155755_942946_encoder_on` |
| Localization OFF | `20261216_160703_530158_encoder_off` |
| Localization ON ulang | `20261216_161925_003936_encoder_on` |
| Nav2 satu goal | `nav2_review_2` |
| Penanganan gangguan M5 | [Inventaris pilot dan M5-lite](proposal-data/m5/trials-m5.csv) |

Kode, gambar, CSV ringkasan, dan keluaran pengukuran kecil dapat ikut repository. Rosbag mentah, peta runtime, dan log lokal berada di `outputs/tower2_world_v2/{bags,maps,experiments}/` dan dikecualikan oleh Git. Untuk menjalankan localization atau Nav2 dari klon baru, salin empat file baseline dengan nama dasar yang sama ke `outputs/tower2_world_v2/maps/`, yaitu **`.posegraph`, `.data`, `.pgm`, dan `.yaml`**. Simpan tiap folder bag utuh untuk replay. [Urutan startup dan pemeriksaan](getting-started.md)

1. Selesaikan cakupan M5, termasuk kehilangan kuorum IMU, lonjakan pose, dan goal baru setelah gangguan pulih.
2. Bekukan konfigurasi serta seed benchmark. Ukur konsistensi deteksi, false alarm, galat posisi, dan latensi. Lanjutkan uji rute panjang serta endurance pada M6.
3. Uji peralihan kendali pada prototipe Raspberry Pi, ESP32, MPU-6050, joystick, dan aktuator fisik. Perbandingan Cartographer dan benchmark Raspberry Pi masih terbuka.

## Referensi teknis

- Spesifikasi LiDAR dan jangkauan antarrevisi. [Datasheet SLAMTEC RPLIDAR A1M8](https://bucket.download.slamtec.com/7fe7e3656e811ab1a645753af40809f05fa7ddcd/LD108_SLAMTEC_rplidar_datasheet_A1M8_v2.4_en.pdf)
- Pemetaan dan localization dengan pose graph terserialisasi. [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox#localization)
- Jejak robot pada costmap dan pengendali mengikuti jalur. [Nav2 Footprint](https://docs.nav2.org/rolling/configuration_and_development/first_time_robot_setup_guide/footprint/setup_footprint/) · [Regulated Pure Pursuit](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/)
