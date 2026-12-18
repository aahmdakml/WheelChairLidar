# Trial RF2O dengan pose aktual Gazebo

Untuk membandingkan RF2O dan EKF dari manuver yang sama, buka [trial multi-IMU dan EKF](FUSION.md).

Trial memakai KY123 di Tower 2, domain ROS 54 dan partisi Gazebo
`tower2_ky123_rf2o`. Bridge khusus membawa waktu simulasi, scan, pose model
aktual, dan perintah gerak. RF2O mengestimasi pose dari scan dan TF statis
LiDAR. Pose aktual mengendalikan batas manuver di simulator serta menjadi
acuan evaluasi. Jalur estimator RF2O tetap memakai LiDAR saja.

## Mulai dari Gazebo baru

Jalankan tiap subperintah di terminal berbeda dari root repositori.

| Terminal | Subperintah `./work/tower2_world_plan/ros_rf2o/run-trial.sh` |
| --- | --- |
| 1 | `gazebo` |
| 2 | `ros` |
| 3 | `panel` |
| 4 | `rviz --software` |
| 5 | `start` |

Gazebo mulai dalam posisi Play. Sebelum `start`, buka panel
<http://127.0.0.1:8768> dan tunggu scan tampil. RViz menampilkan pose serta
lintasan RF2O (biru) dan aktual (jingga) dalam frame `rf2o_trial_start`.
Kedua jejak mulai muncul setelah perekaman menerima topik dan pose pertama
berhasil dipasangkan. Gunakan `gazebo -s --headless-rendering` jika hanya
memerlukan server Gazebo. Bila overlay RF2O belum tersedia, ikuti
[panduan build](README.md).

`start` membuka recorder, menunggu topik, lalu menjalankan diam 20 detik
simulasi, maju sekitar 2 m, putar kiri +90°, dan putar kanan −90° dari arah
setelah putaran pertama. Tersedia `start --turn left` dan
`start --turn right` untuk satu putaran. Gunakan Ctrl+C di terminal
`start` untuk mengirim stop dan menutup rekaman jika perlu. Jangan jalankan
pengendali keyboard lain pada partisi trial. Mulai Gazebo dan node RF2O
dari awal untuk mengulang trial dari spawn yang sama.

## Uji pembanding dengan dinding depan

Ganti perintah di Terminal 1 dengan `gazebo --front-wall`. Jalankan Terminal
2–5 seperti biasa setelah menutup sesi trial sebelumnya. Skenario ini memakai
salinan world yang menambah dinding melintang dengan muka sekitar 3,45 m dari
posisi awal base KY123. LiDAR mulai sekitar 3,06 m dari muka dinding dan masih
punya sekitar 1,06 m jarak ke dinding setelah kursi maju 2 m. Model, titik spawn,
konfigurasi RF2O, dan perintah manuver mengikuti trial standar.

## Baca hasil

Pada setiap timestamp RF2O, pose aktual diinterpolasi di antara dua pose
Gazebo yang mengapitnya. Selang interpolasi dibatasi 0,2 s dan tidak
diekstrapolasi. Kedua sumber dinyatakan relatif terhadap pose masing-masing
pada pasangan pertama. Web menampilkan X/Y, yaw, selisih posisi XY, dan
selisih yaw. Selisih yaw dihitung sebagai RF2O dikurangi Gazebo dan dibungkus
ke ±180°.

- `outputs/tower2_world_v2/bags/<nama-trial>` menyimpan rosbag, termasuk
  scan, pose mentah RF2O, pose model Gazebo, perintah, pose yang disejajarkan,
  status, dan kedua lintasan.
- `outputs/tower2_world_v2/experiments/<nama-trial>/poses.csv` berisi
  pasangan pose dan galat dengan timestamp dan fase.
- `summary.json` berisi status, capaian manuver aktual, jumlah pasangan,
  RMSE XY, dan galat maksimum. Periksa `result: completed` dan
  `bag_complete: true` sebelum membandingkan.
- `recorder.log` menunjukkan topik yang ditemukan recorder serta status
  akhir penyimpanan.

Untuk menonton ulang, hentikan proses trial live. Buka terminal terpisah
untuk `panel`, `rviz --software`, dan `review /path/ke/bag`. Tekan
Spasi di terminal `review`. Replay ini hanya menerbitkan topik visualisasi
dan sensor untuk monitor. Gunakan `KY123_TRIAL_DOMAIN_ID=55` pada ketiga
perintah bila live trial masih berjalan, dan
`KY123_TRIAL_PANEL_PORT=18768` khusus panel review agar kedua panel bisa
dibuka sekaligus.

## Catatan validasi awal

Trial `rf2o_20261217_233459_724101` menyimpan 263 pasangan pose. Gazebo
maju sekitar 2,00 m, lalu berputar +89,37° dan −89,35°. Tepat setelah maju,
Gazebo berada di X 1,998 m dan RF2O di X 0,011 m. Galat XY maksimum
2,042 m dan galat yaw maksimum 0,79°. Pada lintasan lurus di spawn Tower 2,
RF2O kehilangan sebagian besar translasi meski mampu mengikuti perubahan yaw.

### Perbandingan dinding depan

| Ukuran | Lorong standar | Dinding depan |
| --- | ---: | ---: |
| ID trial | `rf2o_20261217_234225_214613` | `rf2o_20261218_132237_225742` |
| Pasangan pose | 263 | 263 |
| Maju aktual setelah stabil | 1,996 m | 1,998 m |
| Maju menurut RF2O | 0,015 m | 1,704 m |
| Galat XY setelah maju | 1,982 m | 0,294 m |
| RMSE XY sepanjang trial | 1,294 m | 0,213 m |
| Galat yaw maksimum | 2,63° | 0,23° |
| Pantulan valid depan ±5° saat maju | 24,2% | 100% |

Dengan dinding depan, jarak median pantulan sektor ±5° turun dari 3,06 m ke
1,07 m. RF2O mengikuti mayoritas translasi, dengan sisa galat maju sekitar
0,29 m. Hasil dua trial mendukung pengaruh geometri yang teramati LiDAR,
dengan keterbatasan satu rekaman untuk skenario dinding depan.
