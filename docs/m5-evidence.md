# M5 · Bukti uji penanganan gangguan KY123

Snapshot proposal, 20 Desember 2026. Validasi operasional M5-lite sudah lulus. Pilot M5 penuh berisi 42 trial F0/F1/F2 dan masih berlanjut ke benchmark final.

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

## Pekerjaan tersisa

- [ ] Screening kehilangan kuorum IMU dan lonjakan pose.
- [ ] Uji pengiriman goal baru setelah gangguan pulih, dengan pemulihan izin eksplisit.
- [ ] Benchmark berpasangan dengan seed terpisah dan konfigurasi dibekukan. Laporkan false alarm, tingkat deteksi, latensi, CPU/RAM, dan variasi antar-run.
- [ ] Lanjutkan ke M6 untuk misi berulang dan ketahanan stack terintegrasi.

Hasil pilot berlaku untuk kondisi simulator yang diarsipkan. Validasi perangkat fisik dan peralihan kendali manual–otonom tetap menjadi tahap tersendiri.
