# M6 R2–R4 · Misi berulang dan endurance

Satu stack Nav2 Dijkstra dengan supervisor F2 menjalankan 12 tujuan
dalam 60.000 menit waktu nyata dan 59.990 menit
waktu simulasi. RTF rata-rata 1.000. Gazebo menjalankan sensor di
server tanpa GUI selama pengukuran. Server melanjutkan simulasi selama jeda
antarmisi. Setiap goal memakai satu UUID Nav2 dan dicatat dalam satu rosbag
kontinu berisi 2 berkas MCAP.

| Pengukuran | Hasil |
|---|---:|
| Misi yang mencapai goal dalam toleransi | 12/12 |
| Galat akhir XY dan yaw maksimum pada misi lulus | 8.20 cm dan 0.124 rad |
| CPU tree proses, mean / p95 / max | 2.49 / 2.64 / 3.48 core |
| RSS tree proses, mean / p95 / max | 2795.6 / 2807.6 / 2808.3 MiB |
| Perubahan median RSS setelah warm-up | +6.3 MiB |
| Interval keluaran controller di atas 100 ms | 27/11593 |
| Pasangan kontak dinding atau obstacle | 0 |
| Gate sesi | lulus |

Sampel CPU dan RSS dicatat per PID setiap dua detik. Satu core berarti
100% CPU pada satu inti logis. Total RSS menjumlahkan RSS setiap proses,
termasuk halaman bersama yang dapat terhitung beberapa kali. Interval
controller memakai timestamp penerimaan rosbag dalam waktu simulasi,
dengan ambang 1,5 periode pada frekuensi 15 Hz.
`metrics.json` juga menyimpan jitter dan selisih timestamp penerimaan
rosbag dengan header untuk LiDAR dan odometri. Pengujian memakai satu
spawn seed 321 dan pengulangan tujuan pada lintasan yang
sama. Uji generalisasi R5 dan injeksi beban terkontrol R6 masih terbuka.

![CPU, RAM, dan urutan misi](assets/ky123-m1-m6/m6-endurance-cpu-ram.png)

[CSV per misi](proposal-data/m6-endurance/missions.csv) ·
[Metrik gate dan beban](proposal-data/m6-endurance/metrics.json) ·
[ZIP bukti](proposal-data/m6-endurance/evidence.zip) ·
[Manifest rosbag](proposal-data/m6-endurance/manifest.json) ·
[Verifikasi replay](proposal-data/m6-endurance/replay-verification.json)

## Rekaman dan replay

Suite lokal `outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-Endurance/run-20261220T220020_201407` memuat `missions.csv`,
`mission-events.json`, `metrics.json`, `resources.csv`,
`processes.csv`, `endurance.png`, dan `replay-check/verification.json`.
Rosbag kontinu ada di `outputs/tower2_world_v2/experiments/nav_batch_20261220_220020_394009_468309/ekf-rf2o-imu3-wheel-off/bag`.

Replay end-to-end 16× memverifikasi 36
event Nav2 dan 12 hasil misi di dashboard,
pemuatan peta di RViz, serta pose kursi di Gazebo.

Jalankan empat baris di terminal terpisah.

Jalankan dari akar repositori. Setiap perintah memilih suite arsip yang sama.

```bash
KY123_M6_ENDURANCE_SUITE="$(pwd)/outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-Endurance/run-20261220T220020_201407" ./work/tower2_world_plan/ros_nav2/replay-nav.sh M6-endurance panel
KY123_M6_ENDURANCE_SUITE="$(pwd)/outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-Endurance/run-20261220T220020_201407" ./work/tower2_world_plan/ros_nav2/replay-nav.sh M6-endurance gazebo
KY123_M6_ENDURANCE_SUITE="$(pwd)/outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-Endurance/run-20261220T220020_201407" KY123_RVIZ_SOFTWARE=1 ./work/tower2_world_plan/ros_nav2/replay-nav.sh M6-endurance rviz
KY123_M6_ENDURANCE_SUITE="$(pwd)/outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-Endurance/run-20261220T220020_201407" KY123_M6_ENDURANCE_REPLAY_RATE=10 ./work/tower2_world_plan/ros_nav2/replay-nav.sh M6-endurance play
```

Biarkan Gazebo dalam posisi **Pause**, lalu tekan **Spasi** di terminal
player. Dashboard replay tersedia di `http://127.0.0.1:8882`.

Untuk mengambil data endurance baru, jalankan `./work/tower2_world_plan/ros_nav2/run-m6-endurance.py`.
