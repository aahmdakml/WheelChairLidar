# M6 R1/R9 · Perbandingan NavFn A* dan Dijkstra

Benchmark Dijkstra merekam 20 rosbag Gazebo untuk 10 pasangan seed 311–320.
Setiap trial dibandingkan dengan trial A* pada skenario dan seed yang sama.
Audit memverifikasi bahwa world SDF, rute, start, target, obstacle,
behavior tree, dan parameter Nav2 cocok setelah opsi propagasi
`use_astar` dikeluarkan dari perbandingan. Gate lama dipakai kembali.

| Skenario | A* | Dijkstra | Event planner 208 | Event controller 105 |
| --- | --- | --- | ---: | ---: |
| R1 nominal | 9/10 · lulus | 9/10 · lulus | 0 → 0 | 3 → 2 |
| R9 dengan A10 | 1/10 · gagal | 10/10 · lulus | 19 → 0 | 0 → 0 |

![Gate per seed pada R1 dan R9](assets/ky123-m1-m6/m6-navfn-seeds.png)

## Hasil per skenario

**R1 nominal.** Dijkstra lulus pada 9/10 trial. Clearance footprint
tersampel minimum 15,5 cm. Kontak dinding
dan obstacle yang tercatat berjumlah 0.
Pada trial Dijkstra yang lulus, median jarak 59,05 m
dan median durasi 323,98 detik. Galat akhir
maksimum 2,56 cm dan
0,126 rad.
Seed yang gagal dengan A* dan lulus dengan Dijkstra: 317.
Seed yang lulus dengan A* dan gagal dengan Dijkstra: 312.
Pada 8 seed yang lulus dengan kedua planner,
median selisih Dijkstra − A* adalah 0,04 m
dan 0,77 detik.

- Seed 312 berakhir pada W4. Gate yang gagal `nav2_success`, `waypoints_completed`, `unique_nav_goals`, `door_both_directions_in_opening`, `actual_endpoint`.

**R9 dengan A10.** Dijkstra lulus pada 10/10 trial. Clearance footprint
tersampel minimum 17,6 cm. Kontak dinding
dan obstacle yang tercatat berjumlah 0.
Pada trial Dijkstra yang lulus, median jarak 60,08 m
dan median durasi 328,79 detik. Galat akhir
maksimum 2,53 cm dan
0,118 rad.
Seed yang gagal dengan A* dan lulus dengan Dijkstra: 311, 312, 313, 314, 315, 316, 317, 318, 319.
Pada 1 seed yang lulus dengan kedua planner,
median selisih Dijkstra − A* adalah -0,12 m
dan -0,72 detik.

## Replay Gazebo, RViz, dan dashboard

Metadata serta topik replay diperiksa untuk seluruh 20 rosbag Dijkstra.
Replay end-to-end diverifikasi pada R1-311, R1-312, R9-311. Gunakan
ID yang sama di empat terminal. Contoh berikut memakai `R1-311`;
untuk A10 pilih `R9-311`.

Jalankan dari akar repositori. Setiap perintah memilih suite arsip yang sama.

```bash
# Terminal 1
KY123_RCL_SUITE="$(pwd)/outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-R1-R9/final-20261220T212138_539873" ./work/tower2_world_plan/ros_nav2/replay-nav.sh R1-311 panel
# Terminal 2
KY123_RCL_SUITE="$(pwd)/outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-R1-R9/final-20261220T212138_539873" ./work/tower2_world_plan/ros_nav2/replay-nav.sh R1-311 gazebo
# Terminal 3
KY123_RCL_SUITE="$(pwd)/outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-R1-R9/final-20261220T212138_539873" KY123_RVIZ_SOFTWARE=1 ./work/tower2_world_plan/ros_nav2/replay-nav.sh R1-311 rviz
# Terminal 4
KY123_RCL_SUITE="$(pwd)/outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-R1-R9/final-20261220T212138_539873" ./work/tower2_world_plan/ros_nav2/replay-nav.sh R1-311 play
```

Biarkan Gazebo **Pause** lalu tekan **Spasi** di terminal player.
Alamat dashboard dicetak saat startup. Untuk memutar hasil A* dari
benchmark sebelumnya, isi `KY123_RCL_SUITE` di tiap terminal dengan path
absolut suite A* yang tercantum di `planner-comparison.json`.

## Paket proposal

[CSV per seed](proposal-data/m6-rcl-benchmark/planner-comparison.csv) ·
[Ringkasan agregat](proposal-data/m6-rcl-benchmark/planner-comparison.json) ·
[ZIP bukti dan konfigurasi](proposal-data/m6-rcl-benchmark/evidence.zip) ·
[Manifest 40 rosbag](proposal-data/m6-rcl-benchmark/manifest.json)

## Bukti lokal

Suite Dijkstra `outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-R1-R9/final-20261220T212138_539873` memuat `summary.csv` (metrik per trial dan
lokasi rosbag), `paired.csv` (nominal–A10), `planner-comparison.csv`
(A*–Dijkstra pada kondisi dan seed sama), `planner-comparison.json`,
`audit.json`, profil, dan bukti replay. [Hasil awal A*](m6-rcl-results.md)
dan [uji debug Dijkstra](m6-r9-navfn-debug.md) tetap tersedia.
