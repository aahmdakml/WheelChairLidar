# M6 R1/R9 · Pilot rute panjang R-CL

**Snapshot sebelum benchmark.** [Perbandingan benchmark A* dan Dijkstra](m6-rcl-planner-benchmark.md). Bukti di halaman ini berasal
dari pilot seed 301. R-CL mengikuti rute acuan 58,5 m dari koridor timur
melalui pintu ganda barat, berputar di lobi, lalu kembali ke koridor.
Pintu dilintasi dua arah. Enam goal Nav2 berada di luar ambang pintu.

| Pilot seed 301 | Status | Goal tercapai | Jarak aktual | Waktu sim | Galat akhir XY / yaw |
| --- | --- | ---: | ---: | ---: | ---: |
| Nominal awal | Gagal | 5/6 | 45,17 m | 250,38 s | — |
| A10 awal | Gagal | 2/6 | 30,30 m | 162,15 s | — |
| A10, posisi obstacle lobi direvisi | Lulus pilot | 6/6 | 60,27 m | 331,77 s | 1,43 cm / 0,109 rad |
| A10, posisi revisi dan timeout komunikasi Nav2 disesuaikan | Lulus pilot | 6/6 | 60,29 m | 330,33 s | 1,28 cm / 0,090 rad |

Pilot A10 awal berakhir saat Nav2 memprediksi tabrakan di belokan lobi.
Obstacle lobi dipindahkan ke segmen lurus sebelum belokan. Kedua pilot
A10 dengan posisi revisi mencatat nol pasangan kontak dengan dinding
atau obstacle dan clearance footprint tersampel minimal **16,1 cm**.
Pilot nominal awal gagal pada acknowledgement `FollowPath`. Pada percobaan
nominal setelah penyesuaian timeout, Nav2 mencapai W8, tetapi rosbag
gagal ditutup. Percobaan itu dikeluarkan dari hasil gate. Runner final
20 trial belum dimulai. Mode ringkasan kontak dan penyimpanan rosbag
terkompresi disiapkan untuk verifikasi pada saat pengujian dilanjutkan.

Angka lintas kondisi menunggu pasangan nominal–A10 yang lengkap serta
seed evaluasi terpisah. Dua pilot A10 menggunakan seed yang sama.
[CSV pilot](proposal-data/m6-rcl-pilot/trials.csv) ·
[ZIP bukti](proposal-data/m6-rcl-pilot/evidence.zip) ·
[Manifest rosbag](proposal-data/m6-rcl-pilot/manifest.json)
