# Paket bukti simulasi KY123

| Tahap | Status | Ringkasan | Arsip dan audit |
| --- | --- | --- | --- |
| M1 R1 · Jumlah IMU | Hasil parsial, 8/10 seed dengan replay berpasangan | [Metode dan grafik](../m1-r1-imu.md) · [Metrik per seed](m1-r1-imu/metrics-per-seed.csv) | [Audit capture](m1-r1-imu/capture-audit.csv) · [ZIP](m1-r1-imu/evidence.zip) · [Manifest 12 rosbag](m1-r1-imu/manifest.json) |
| M5-lite dan pilot M5 | 46 rosbag diaudit | [Laporan M5](../m5-evidence.md#bukti-dan-reproduksi) · [CSV trial](m5/trials-m5.csv) | [ZIP](m5/evidence-m5.zip) · [Manifest payload](m5/manifest-m5.json) |
| M5 lanjutan | 10 trial, termasuk kuorum IMU, pose jump, rearm, dan crash controller | [Hasil dan metode](../m5-evidence.md#hasil-numerik-lanjutan) · [CSV trial](m5-followups/trials.csv) | [ZIP](m5-followups/evidence.zip) · [Manifest payload](m5-followups/manifest.json) |
| M5 lintas seed | 129 bag sah, 106 gate lulus, 23 pembanding | [Ringkasan](m5-seeds/summary.csv) · [Selisih berpasangan](m5-seeds/paired-deltas.csv) · [CSV trial](m5-seeds/trials.csv) | [Protokol](m5-seeds/protocol.json) · [Audit](m5-seeds/audit.json) · [ZIP](m5-seeds/evidence.zip) · [Manifest payload](m5-seeds/manifest.json) |
| M6 R7–R8 | 6/6 trial lulus | [Hasil dan replay](../m6-r7-r8.md) · [CSV trial](m6-r7-r8/trials.csv) | [Clearance tersampel](m6-r7-r8/wall-clearance.csv) · [ZIP](m6-r7-r8/evidence.zip) · [Manifest payload](m6-r7-r8/manifest.json) |
| P0–M4 | Gate operasional lulus pada pilot | [Ringkasan milestone](../progress.md) · [Laporan sprint](../ky123-sprint-progress.md) | [Metrik odometri](p0-m4/odometry-pilot.json) · [Metrik obstacle avoidance](p0-m4/missions.csv) · [ZIP pilot dan peta koridor](p0-m4/evidence.zip) · [Manifest](p0-m4/manifest.json) |
| M6 R1/R9 · Pilot | Pilot seed 301 dan kasus recorder awal | [Status pilot](../m6-rcl-pilot.md) · [CSV pilot](m6-rcl-pilot/trials.csv) | [ZIP](m6-rcl-pilot/evidence.zip) · [Manifest](m6-rcl-pilot/manifest.json) |
| M6 R1/R9 · Benchmark | 40 rekaman A* dan Dijkstra. Dijkstra lulus 9/10 nominal dan 10/10 A10 | [Laporan](../m6-rcl-planner-benchmark.md) · [CSV per seed](m6-rcl-benchmark/planner-comparison.csv) | [Audit Dijkstra](m6-rcl-benchmark/audit.json) · [ZIP](m6-rcl-benchmark/evidence.zip) · [Manifest](m6-rcl-benchmark/manifest.json) |
| M6 R2–R4 · Endurance | Satu rosbag kontinu, 12/12 misi lulus, 60 menit waktu nyata | [Laporan](../m6-endurance.md) · [CSV per misi](m6-endurance/missions.csv) · [Metrik gate dan CPU/RAM](m6-endurance/metrics.json) | [Bukti replay](m6-endurance/replay-verification.json) · [ZIP](m6-endurance/evidence.zip) · [Manifest](m6-endurance/manifest.json) |
| M6 R5 · Noise dan pose awal | 40 rosbag sah, 39/40 trial lulus, gate skenario lulus | [Laporan dan replay](../m6-r5.md) · [Per trial](m6-r5/trials.csv) · [Per pasangan](m6-r5/paired.csv) | [Ringkasan](m6-r5/summary.json) · [Audit](m6-r5/audit.json) · [ZIP](m6-r5/evidence.zip) · [Manifest](m6-r5/manifest.json) |
| M6 R6 · Beban CPU/RAM | 20 rosbag sah, 20/20 navigasi lulus, gate timing belum lulus | [Laporan dan replay](../m6-r6.md) · [Per trial](m6-r6/trials.csv) · [Per pasangan](m6-r6/paired.csv) | [Ringkasan](m6-r6/summary.json) · [Audit](m6-r6/audit.json) · [ZIP](m6-r6/evidence.zip) · [Manifest](m6-r6/manifest.json) |

## Keterangan output R5 dan R6

| Berkas | Isi |
|---|---|
| `trials.csv` | Satu baris per trial. Identitas seed dan kondisi, metrik posisi, status, serta lokasi rosbag. R6 memisahkan `navigation_gate` dan `gate_result` yang mencakup timing. |
| `paired.csv` | Perbandingan terhadap baseline pada seed yang sama. R5 berisi tiga variasi per seed. R6 berisi satu selisih CPU/RAM terhadap baseline per seed. |
| `summary.json` | Hasil agregat dan gate tiap kondisi. R6 memiliki `navigation-only-summary.json` tersendiri. |
| `protocol.json`, `audit.json` | Profil eksperimen, konfigurasi dan hash sumber, audit tiap rekaman, serta statistik sensor R5 atau latensi, jitter, deadline, dan beban R6. |
| `evidence.zip` | Folder per trial dengan konfigurasi, metadata, pose, kontak, checkpoint, dan event Nav2. R6 juga berisi `run/timing.csv` dan `load.csv`. Keduanya menyertakan snapshot sumber serta bukti replay. |
| `replay-verification.json` | Daftar replay end-to-end yang diverifikasi di Gazebo, RViz, dan dashboard. Semua bag dalam manifest diperiksa terpisah. |
| `manifest.json` | Jalur lokal, ukuran, dan checksum SHA-256 untuk berkas mentah serta ZIP. |

Satuan pose memakai meter dan radian, kecuali kolom yang menyatakan satuan lain.
R6 melaporkan waktu dalam milidetik untuk latensi dan jitter. Kolom wall
mengacu pada waktu nyata, kolom sim pada waktu simulasi.

ZIP berisi bukti olahan, profil, konfigurasi, dan metadata per trial. Rosbag
mentah tersedia pada workspace simulator. Kolom `bag` pada CSV dan
`payload[].path` pada manifest memakai lokasi relatif dari akar repo.
`payload[].sha256` memuat checksum rosbag mentah. Untuk replay, gunakan
rosbag, direktori batch asal, dan peta baseline yang dirujuk profil.
