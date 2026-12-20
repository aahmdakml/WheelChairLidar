# Paket bukti simulasi KY123

| Tahap | Status | Ringkasan | Arsip dan audit |
| --- | --- | --- | --- |
| M5-lite dan pilot M5 | 46 rosbag diaudit | [Laporan M5](../m5-evidence.md#bukti-dan-reproduksi) · [CSV trial](m5/trials-m5.csv) | [ZIP](m5/evidence-m5.zip) · [Manifest payload](m5/manifest-m5.json) |
| M5 lanjutan | 10 trial, termasuk kuorum IMU, pose jump, rearm, dan crash controller | [Hasil dan metode](../m5-evidence.md#hasil-numerik-lanjutan) · [CSV trial](m5-followups/trials.csv) | [ZIP](m5-followups/evidence.zip) · [Manifest payload](m5-followups/manifest.json) |
| M5 lintas seed | 129 bag sah, 106 gate lulus, 23 pembanding | [Ringkasan](m5-seeds/summary.csv) · [Selisih berpasangan](m5-seeds/paired-deltas.csv) · [CSV trial](m5-seeds/trials.csv) | [Protokol](m5-seeds/protocol.json) · [Audit](m5-seeds/audit.json) · [ZIP](m5-seeds/evidence.zip) · [Manifest payload](m5-seeds/manifest.json) |
| M6 R7–R8 | 6/6 trial lulus | [Hasil dan replay](../m6-r7-r8.md) · [CSV trial](m6-r7-r8/trials.csv) | [Clearance tersampel](m6-r7-r8/wall-clearance.csv) · [ZIP](m6-r7-r8/evidence.zip) · [Manifest payload](m6-r7-r8/manifest.json) |
| P0–M4 | Gate operasional lulus | [Ringkasan milestone](../progress.md) · [Bukti grafik, angka, dan replay](../ky123-sprint-progress.md) | [Data localization](localization-encoder.csv) · [Metrik obstacle avoidance](../assets/ky123-m1-m6/m4-metrics.csv) |
| M6 R1/R9 · Pilot | Pilot seed 301 dan kasus recorder awal | [Status pilot](../m6-rcl-pilot.md) · [CSV pilot](m6-rcl-pilot/trials.csv) | [ZIP](m6-rcl-pilot/evidence.zip) · [Manifest](m6-rcl-pilot/manifest.json) |
| M6 R1/R9 · Benchmark | 40 rekaman A* dan Dijkstra. Dijkstra lulus 9/10 nominal dan 10/10 A10 | [Laporan](../m6-rcl-planner-benchmark.md) · [CSV per seed](m6-rcl-benchmark/planner-comparison.csv) | [Audit Dijkstra](m6-rcl-benchmark/audit.json) · [ZIP](m6-rcl-benchmark/evidence.zip) · [Manifest](m6-rcl-benchmark/manifest.json) |
| M6 R2–R4 · Endurance | Satu rosbag kontinu, 12/12 misi lulus, 60 menit waktu nyata | [Laporan](../m6-endurance.md) · [CSV per misi](m6-endurance/missions.csv) · [Metrik gate dan CPU/RAM](m6-endurance/metrics.json) | [Bukti replay](m6-endurance/replay-verification.json) · [ZIP](m6-endurance/evidence.zip) · [Manifest](m6-endurance/manifest.json) |

ZIP berisi bukti olahan, profil, konfigurasi, dan metadata per trial. Rosbag
mentah tersedia pada workspace simulator. Kolom `bag` pada CSV dan
`payload[].path` pada manifest memakai lokasi relatif dari akar repo.
`payload[].sha256` memuat checksum rosbag mentah. Untuk replay, gunakan
rosbag, direktori batch asal, dan peta baseline yang dirujuk profil.
