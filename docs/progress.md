# Progres dan bukti simulasi

Diperbarui 21 Desember 2026. [Laporan sprint dan panduan replay](ky123-sprint-progress.md) · [Dokumentasi proposal](proposal-ky123.md)

## Status milestone simulasi

| Tahap | Status | Output utama |
|---|---|---|
| P0 | Lulus operasional | Smoke test sensor, TF, ground truth Gazebo, dan rosbag. |
| M1 · Odometri | Lulus operasional | Replay tanpa encoder. RMSE XY pilot 6,2 mm untuk RF2O dan 8,4 mm untuk RF2O + EKF + gyro 1 IMU. [Grafik](assets/ky123-m1-m6/m1-odometry.png) |
| M2 · Mapping dan localization | Lulus operasional | Peta pilot 5 cm, pose graph termuat ulang, dan RMSE XY localization sekitar 1,1 cm pada pilot. |
| M3 · Goal nominal | Lulus operasional | Goal 1,50 m dengan galat akhir aktual 3,0 cm dan 0,0095 rad. [Grafik](assets/ky123-m1-m6/m3-nominal.png) |
| M4 · Obstacle avoidance | Lulus operasional | A8 replan memutari obstacle, galat akhir 1,0 cm dan 0,107 rad dengan clearance 17,0 cm. A9 abort sesuai skenario jalur tertutup. [Grafik A8](assets/ky123-m1-m6/a8-replan-axle.png) |
| M5-lite · Scan dropout | Lulus operasional | Baseline 60 s tanpa warning/critical. D1–D3 berhenti dan tidak lanjut otomatis setelah scan pulih. [Timeline](assets/ky123-m1-m6/m5-scan-dropout.png) · [CSV](assets/ky123-m1-m6/m5-scan-dropout.csv) |
| M5 penuh · Failure awareness | Lulus gate benchmark simulator | 129/129 trial benchmark sah. [Hasil per mode dan skenario](m5-evidence.md#benchmark-m5-lintas-seed) |
| M6 · Reliabilitas terintegrasi | R7–R8 lulus · R1 lulus · R9 lulus dengan Dijkstra | [Perbandingan benchmark R1/R9](m6-rcl-planner-benchmark.md). Misi berulang dan endurance lulus, 12/12 tujuan dalam 60.0 menit. [Bukti R2–R4](m6-endurance.md). [Uji variasi noise dan pose R5](m6-r5.md) lulus. [Uji beban terkontrol R6](m6-r6.md) gagal. |

**Output terbaru.** Replay A8/D3 sudah tersedia di Gazebo, RViz, dan web. Dashboard memperlihatkan empat IMU mentah, keluaran fusion, LiDAR, roda, odometri, perintah gerak, hasil trial, koordinat absolut/relatif, pose awal, target, dan perubahan plan. Bag A8/D3 memakai IMU 1 untuk fusion. Replay D3 sudah ditinjau pengguna. [Detail replay dan lokasi bukti](ky123-sprint-progress.md#output-replay-terbaru)

Kelulusan di tabel berlaku untuk simulator. [Indeks paket bukti dan keterangan output](proposal-data/README.md)

## Pekerjaan yang masih terbuka

| Lingkup | Status dan pekerjaan tersisa |
|---|---|
| M1 · R1 multi-IMU | [Hasil parsial 8/10 seed](m1-r1-imu.md). Seed 359 perlu capture ulang hingga W8. Bag seed 360 siap direplay. |
| Gate M6 R6 | Seluruh 20 trial telah direkam. Seluruh gate dipenuhi pada 8/10 baseline dan 1/10 trial berbeban. Investigasi deadline controller, perbaiki bila diperlukan, dan ulangi benchmark berpasangan sebelum menutup gate M6. |
| Kasus diagnostik simulator | R1 seed 312 gagal progres di W4. R5 gabungan seed 338 gagal yaw di W8. Kedua gate skenario sudah lulus dan kedua kasus tersedia untuk pemeriksaan per trial. |
| Target komputasi dan sensor | Benchmark pada Raspberry Pi 4 8 GB, konfirmasi revisi RPLIDAR A1M8 fisik, kalibrasi beberapa MPU-6050, serta validasi encoder roda pada unit KY123. |
| Kendali fisik | Integrasi Raspberry Pi–ESP32 dengan joystick, controller, motor, serta rem. Verifikasi watchdog/deadman, hilang koneksi ESP32, dan peralihan kendali manual–otonom pada prototipe. |
| Evaluasi tambahan | Penilaian cakupan peta terhadap denah, perbandingan Cartographer 2D, KISS-ICP untuk scan planar, ESKF, dan profil SLAM Toolbox untuk odometri lokal. |

## Galeri bukti dan jejak iterasi

**Model KY123.** Tiga sudut visual untuk memeriksa rangka, caster, footrest, roda belakang, joystick, dan dudukan LiDAR. Gambar render adalah bukti bentuk, bukan pengukuran dimensi.

![Pratinjau model Gazebo KY123](../outputs/ky123_gazebo_model_preview_v5.png)

**Rancangan detail aksesori.** Menunjukkan konsep joystick dan LiDAR di atas bar. Angka pada gambar rancangan dapat berbeda dari SDF aktif; gunakan `model.sdf` dan tabel [geometri](model-world.md) untuk angka simulasi.

![Rancangan dudukan joystick dan LiDAR](../outputs/mysella_ky123_detail_joystick_lidar_v7.png)

**World hasil revisi.** Pratinjau top-down yang dihasilkan dari layout v2, termasuk batas dinding dan bukaan.

![World v2 dari atas](../outputs/tower2_world_v2/preview_top.png)

**Review terhadap denah.** Overlay ini dibuat pada salah satu iterasi, sehingga dipakai sebagai catatan proses, bukan klaim semua garis pada world terbaru sudah terverifikasi sempurna.

![Perbandingan denah bersih dan world saat review](../outputs/tower2_world_v2/denah_bersih_comparison_review.png)

**Riwayat world.** [Preview v1](../outputs/tower2_world_v1/preview_top.png) dan [preview v2](../outputs/tower2_world_v2/preview_top.png) dapat dibandingkan untuk melihat perubahan layout. [Audit akses kanan](../outputs/tower2_world_v2/audit_akses_wc_janitor_panel.png) mencatat pemeriksaan lokal area WC–Janitor–Panel.

## Tahap selanjutnya

Pilot kuorum IMU, pose jump, serta rearm dan goal baru telah selesai. Crash proses controller sudah diuji dalam tiga trial. F2 lulus dan berhenti setelah 0,45 s dengan jarak 8,3 cm. [Hasil benchmark berpasangan](m5-evidence.md#benchmark-m5-lintas-seed).
