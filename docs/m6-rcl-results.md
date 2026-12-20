# M6 R1/R9 · Benchmark R-CL dengan NavFn A*

Arsip benchmark A*. [Perbandingan akhir dengan Dijkstra](m6-rcl-planner-benchmark.md).

Dua file MCAP nominal lama memiliki payload 0 byte. Run pengganti seed 301
menghasilkan rosbag yang ditutup dan dibaca kembali. Run ini mencapai enam
goal Nav2 sejauh 59,18 m dengan galat akhir
1,58 cm. Recorder R-CL memakai MCAP zstd dan
pemisahan berkas berdasarkan ukuran. Kontak Gazebo dicatat sebagai ringkasan
kumulatif pasangan collider; kontak roda dengan lantai menjadi kontrol positif.

Benchmark memakai **10 pasangan seed 311–320**. Hanya penempatan tiga
obstacle statis A10 yang berbeda dalam tiap pasangan. Profil, start, peta
baseline, goal, supervisor F2, dan batas kecepatan 0,20 m/s sama.
Rute rujukan 58,5 m mencakup dua kali lintas pintu ganda dan enam goal Nav2.

| Skenario | Gate per trial | Gate skenario | Median jarak trial lulus (m) | Median durasi trial lulus (s) | Clearance minimum (cm) | Pasangan kontak dinding/obstacle |
| --- | ---: | --- | ---: | ---: | ---: | ---: |
| R1 · Nominal | 9/10 | Lulus | 59,15 | 323,12 | 20,8 | 0 |
| R9 · A10 | 1/10 | Gagal | 60,21 | 330,10 | 14,8 | 0 |

Gate meminta minimal 9/10 keberhasilan per skenario, endpoint aktual
≤10 cm dan yaw ≤0,20 rad, lintas pintu dua arah, berhenti di goal, clearance
tersampel ≥3 cm, dan nol kontak dinding atau obstacle. Seluruh **20 rosbag**
diaudit terhadap metadata, payload MCAP, dan topik replay.

Nominal seed 317 abort pada W4 setelah controller mendeteksi gagal progres
(kode 105). Seed 319 sempat mencatat kode yang sama dan akhirnya lulus.

A10 seed 311–319 abort saat menuju W2. NavFn mencatat
`Path extraction exhausted` setelah menemukan potensial jalur legal.
Seed 320 juga sempat mencatat pesan tersebut dan akhirnya mencapai W8.
Pada seed 320, satu-satunya pasangan yang keduanya lulus, jarak A10 bertambah
1,01 m dan durasi bertambah 6,98 detik.

[Debug dan uji ulang NavFn Dijkstra pada seed 311–312](m6-r9-navfn-debug.md).

[Benchmark Dijkstra pada 10 seed yang sama](m6-rcl-planner-benchmark.md).

## Replay

Replay fisik pose Gazebo, peta RViz, dan timeline dashboard diverifikasi
untuk R1-320, R9-311, R9-320. Contoh berikut memilih R1-320. Ganti
ID menjadi `R9-320` untuk kondisi A10. Rute dapat diputar pada 4× bawaan,
atau atur `KY123_RCL_REPLAY_RATE=1` pada terminal panel dan player.

Jalankan dari akar repositori. Setiap perintah memilih suite arsip yang sama.

```bash
# Terminal 1
KY123_RCL_SUITE="$(pwd)/outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-R1-R9/final-20261220T191643_743919" ./work/tower2_world_plan/ros_nav2/replay-nav.sh R1-320 panel

# Terminal 2
KY123_RCL_SUITE="$(pwd)/outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-R1-R9/final-20261220T191643_743919" ./work/tower2_world_plan/ros_nav2/replay-nav.sh R1-320 gazebo

# Terminal 3
KY123_RCL_SUITE="$(pwd)/outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-R1-R9/final-20261220T191643_743919" KY123_RVIZ_SOFTWARE=1 ./work/tower2_world_plan/ros_nav2/replay-nav.sh R1-320 rviz

# Terminal 4
KY123_RCL_SUITE="$(pwd)/outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-R1-R9/final-20261220T191643_743919" ./work/tower2_world_plan/ros_nav2/replay-nav.sh R1-320 play
```

Biarkan Gazebo **Pause**, lalu tekan **Spasi** di terminal player.
Dashboard mencetak alamatnya saat startup. RViz menampilkan peta, jejak
aktual, dan goal aktif. Dashboard menampilkan W0–W8, obstacle, dan hasil
setiap goal Nav2.

## Lokasi data

Suite `outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-R1-R9/final-20261220T191643_743919` memuat `summary.csv`, `paired.csv`, `protocol.json`,
`audit.json`, metrik per trial, lokasi rosbag, data ground truth, dan
log replay. Angka pada tabel memakai pose referensi aktual Gazebo.
