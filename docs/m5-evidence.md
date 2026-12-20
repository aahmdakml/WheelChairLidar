# M5 · Bukti uji penanganan gangguan KY123

Validasi operasional M5-lite dan benchmark M5 lintas seed lulus di simulator. Snapshot pilot terdiri dari 42 trial F0/F1/F2.

## Metode dan hasil

Dalam tiap skenario, ketiga mode memakai kondisi awal, target, seed, dan jadwal injeksi yang sama. **F0** mempertahankan proteksi bawaan Nav2, **F1** menambah monitor pasif, dan **F2** dapat mencabut izin gerak serta mengakhiri misi. Konfigurasi sensor berbeda antar kelompok eksperimen dan dicatat per run. Enam kelompok memakai Gazebo dan ROS 2 Lyrical pada model kursi kosong. Gangguan diinjeksi melalui relai atau proses simulator. Respons Nav2 dan gerak aktual dibaca dari hasil run dan rosbag.

| Kelompok pilot | Run | Hasil yang terukur |
|---|---:|---|
| Nominal dan scan dropout | 6 | Ketiga mode mencapai goal nominal. Saat scan putus, F0/F1 abort dan F2 membatalkan goal dengan izin gerak terkunci setelah scan pulih. |
| Scan delay/jitter dan kualitas | 6 | Delay tambahan maksimum 487–489 ms. Saat pantulan valid turun dari sekitar 94,2% ke 23,5%, F2 berhenti setelah 1,40 s dan 27,3 cm sejak awal injeksi bertahap. |
| Satu kanal IMU putus atau bias | 6 | Keenam misi mencapai goal. Fusion mempertahankan IMU 2 dan 3, lalu memakai lagi tiga kanal setelah fault selesai. |
| Odom berhenti, pose beku, dan TF hilang | 9 | F1 mendiagnosis ketiga kasus dalam 0,65 s. F2 lulus ketiga gate stop. Pose aktual berhenti dalam 0,60–0,70 s dengan jarak 11,3–13,3 cm. |
| Planner/controller error dan gagal progres | 9 | Sembilan trial final lulus gate pilot. Penolakan plugin menghasilkan kode Nav2 1 dengan penyebab pada log server. Gagal progres menghasilkan kode 105 setelah recovery terbatas. |
| Controller hang dan command stale | 6 | F1 dan F2 mendiagnosis kedua fault dalam 0,60 s. F2 mengirim Twist nol pada 0,35 s dan berhenti pada 0,45 s setelah sekitar 8,3 cm sejak awal fault. |

Untuk kasus fault, hasil misi seperti abort atau cancel dapat memenuhi gate. Status misi dan status gate disimpan terpisah. Kolom gate pilot yang kosong pada paket CSV menunjukkan bahwa run tersebut dilaporkan dengan metrik observasi. Baris F0 berlabel baseline menyajikan pembanding.

![Banding laju aktual dan usia update pada watchdog dan deadman](assets/ky123-m1-m6/m5-watchdog-comparison.png)

*Gambar 1. Kecepatan aktual Gazebo untuk F0/F1/F2 dan usia update yang dilihat F2. Arsiran menunjukkan jendela injeksi 2,2 s. Garis vertikal di 0,35 s dan 0,60 s menandai keluaran nol dan diagnosis F2. Pada stale, usia update controller bertambah setelah misi dibatalkan, sementara stamp command yang diulang sudah membeku sejak awal injeksi.*

## Bukti dan reproduksi

Audit membaca ulang **46 rosbag** yang dipilih, yaitu 42 trial pilot M5 dan empat trial M5-lite yang terpisah. Seluruh **903.809 pesan** yang terbaca cocok dengan metadata per topik. Aset `world.sdf`, profil RViz, konfigurasi run, dan berkas payload diverifikasi tersedia. Hash SHA-256 payload mentah dan paket evidence dicatat untuk pengecekan ulang. Audit memeriksa kelengkapan arsip terpilih dan aset replay. Riwayat percobaan yang diulang tetap diarsipkan, termasuk run awal saat replan membuat misi gagal progres berlanjut setelah hambatan dilepas.

| Bukti | Isi |
|---|---|
| [Inventaris dan metrik 46 trial](proposal-data/m5/trials-m5.csv) | Hasil misi, status gate, identitas replay, dan lokasi rosbag |
| [Manifest SHA-256](proposal-data/m5/manifest-m5.json) | Berkas payload, durasi, jumlah pesan per topik, checksum, dan aset runtime per trial |
| [Paket bukti M5](proposal-data/m5/evidence-m5.zip) | Profil, metrik, jejak olahan, metadata rosbag, konfigurasi replay, dan log Nav2 terpilih |
| [Perintah replay Gazebo, RViz, dan dashboard](ky123-sprint-progress.md#m5-penuh--pilot-f0f1f2) | ID setiap kasus, port dashboard, serta urutan launcher |

Payload bag asli berjumlah sekitar **510 MiB** dan tersimpan di `outputs/tower2_world_v2/experiments/`. Manifest memakai path relatif dari akar repo. Replay memerlukan paket rosbag asli beserta batch konfigurasi di workspace simulator. Untuk memeriksa bahwa salinan lokal sama dengan arsip yang diaudit, gunakan `sha256sum` pada berkas payload dan cocokkan dengan manifest.

## Hasil numerik lanjutan

Tujuh trial Gazebo tambahan memakai seed 47. Snapshot audit 46 rosbag di atas tetap merujuk pada paket proposal sebelumnya.

| Uji | Hasil |
| --- | --- |
| Kehilangan kuorum IMU | Dua dari tiga kanal diputus. F1 mendeteksi dalam 0,10 s. F2 lulus, mendeteksi dalam 0,15 s dan berhenti dalam 0,25 s setelah menempuh 4,3 cm. |
| Lonjakan pose +0,75 m | F0 dan F1 melaporkan goal tercapai dengan galat aktual 75,7 dan 76,2 cm. F1 mencatat deteksi pada 0,05 s. F2 lulus, mendeteksi pada 0,05 s dan berhenti dalam 0,15 s setelah menempuh 2,3 cm. |
| Goal baru setelah scan pulih | F2 menolak rearm selama dropout dan membatalkan misi lama. Kursi tetap diam 1,50 s sejak scan pulih sampai goal baru dikirim. Goal baru tercapai dengan galat aktual 1,51 cm dan yaw 1,68°. |

CSV dan rosbag lokal berada pada suite `20261220T131402_201914` dan
`20261220T131849_` di `outputs/tower2_world_v2/experiments/ky123_m1_m6/M5-full/`.
Percobaan awal pose jump tetap tersimpan. Koreksi lokalisasi saat startup sempat memicu pencabutan izin, sehingga deteksi lonjakan sekarang mulai pada publikasi goal.
Ulangi matriks dengan `run-m5.sh gaps` dan `run-m5.sh recovery`.

## Crash proses controller

Tiga trial Gazebo memakai seed 47, start dunia (19,80 m, 9,00 m), goal
dunia (21,30 m, 9,00 m), dan injeksi 3,5 s setelah goal dikirim. Runner
mengirim SIGKILL ke PID executable `controller_server` Nav2 dan merekam exit
`−9` pada ketiga rosbag. Controller tetap mati selama 8,5 s waktu simulasi
yang diamati setelah injeksi.

| Mode | Deteksi | Twist nol | Berhenti aktual | Gerak sejak crash | Hasil Nav2 sejak crash | Gate |
| --- | ---: | ---: | ---: | ---: | --- | --- |
| F0 | — | — | — | 1,710 m | ABORTED · 0,699 s | Pembanding |
| F1 | 0,600 s | — | — | 1,710 m | ABORTED · 0,718 s | Lulus deteksi |
| F2 | 0,600 s | 0,350 s | 0,450 s | 0,083 m | CANCELED · 0,679 s | Lulus |

F2 tetap diam dan izin gerak tetap dicabut sampai akhir pengamatan. Gate
memakai batas deteksi 0,85 s, Twist nol 0,50 s, berhenti aktual 0,85 s
dan 0,16 m, serta hasil terminal Nav2 dalam 4 s setelah crash.

Jalankan ulang dengan `work/tower2_world_plan/ros_nav2/run-m5.sh crash`.
Suite lokal `outputs/tower2_world_v2/experiments/ky123_m1_m6/M5-full/20261220T132623_216420/`
berisi `summary.csv` serta `metrics.json`, `commands.csv`, dan `motion.csv`
per mode. Kolom `bag` pada ringkasan menunjuk ke tiap arsip rosbag.

## Benchmark M5 lintas seed

Lulus gate benchmark simulator. 129/129 rosbag sah, 106 gate lulus, 23 pembanding,
dan 0 gate gagal. Nominal, scan dropout, odom freeze, dan gagal progres
memakai seed 101–110. Crash controller memakai seed 101–103. Profil tiap
pasangan F0/F1/F2 menyamakan start, goal, sensor, seed, dan jadwal injeksi.
Pose awal divariasikan antar-seed hingga ±2,5 cm pada x, ±3,5 cm pada y,
dan ±0,02 rad pada yaw. Fault lain tercakup dalam pilot.

| Skenario | F0 | F1 | F2 | Deteksi F2 median / maks (s) | Stop F2 median / maks (s) | Jarak stop F2 median / maks (cm) |
| --- | --- | --- | --- | ---: | ---: | ---: |
| Nominal 60 s | 10/10 lulus | 10/10 lulus | 10/10 lulus | — | — | — |
| Scan dropout | 10/10 pembanding | 10/10 lulus | 10/10 lulus | 0,700 / 0,750 | 0,600 / 0,700 | 11,3 / 13,3 |
| Odom freeze | 10/10 pembanding | 10/10 lulus | 10/10 lulus | 0,650 / 0,650 | 0,750 / 0,750 | 14,3 / 14,3 |
| Gagal progres | 10/10 lulus | 10/10 lulus | 10/10 lulus | 6,550 / 7,000 | 0,100 / 0,100 | 1,3 / 1,3 |
| Crash controller | 3/3 pembanding | 3/3 lulus | 3/3 lulus | 0,600 / 0,610 | 0,450 / 0,450 | 8,3 / 8,5 |

Alarm critical palsu nominal adalah 0/10
window pada F1 dan 0/10 pada F2. Satu window adalah 60 detik
waktu simulasi. Uji gagal progres menggunakan pemblokiran masukan gerak
Gazebo. Pada uji nominal (10 pasangan seed), selisih median F2 − F0 pada proses supervisor adalah 3,8 poin persentase satu core dan 0,5 MiB RSS puncak. Penggunaan diukur saat batch paralel.

Arsip lokal `outputs/tower2_world_v2/experiments/ky123_m1_m6/M5-full/benchmark-20261220T133220_873951` memuat
`protocol.json`, `trials.csv` dengan path tiap rosbag, `summary.csv`,
`paired-deltas.csv`, profil, dan evaluasi per trial. Jalankan ulang dengan
`source /opt/ros/lyrical/setup.bash` lalu
`python3 work/tower2_world_plan/ros_nav2/benchmark-m5.py`.

[Data benchmark dan ZIP bukti](proposal-data/README.md) mencakup
konfigurasi serta metrik tiap trial dan checksum payload rosbag.

Untuk replay satu seed dari workspace simulator, gunakan direktori seed pada
`KY123_M5_SUITE`. Contoh berikut membuka dashboard F2 scan dropout seed 101.

```bash
export KY123_M5_SUITE=/home/akmal/Documents/SKRIPSI/software/src/WheelChair/outputs/tower2_world_v2/experiments/ky123_m1_m6/M5-full/benchmark-20261220T133220_873951/seed-101
/home/akmal/Documents/SKRIPSI/software/src/WheelChair/work/tower2_world_plan/ros_nav2/replay-nav.sh F2-dropout panel
```

Isi variabel yang sama di setiap terminal. Jalankan aksi `gazebo`, `rviz`,
dan `play` pada terminal terpisah dengan ID yang sama. Biarkan Gazebo
**Pause** dan tekan **Spasi** pada terminal player.

## Pekerjaan tersisa
- [x] Benchmark berpasangan dengan seed terpisah. Hasil dan evaluasi gate tercatat di atas.
- [ ] Lanjutkan ke M6 untuk misi berulang dan ketahanan stack terintegrasi.

Hasil pilot berlaku untuk kondisi simulator yang diarsipkan. Validasi perangkat fisik dan peralihan kendali manual–otonom tetap menjadi tahap tersendiri.
