# Progres implementasi KY123 P0–M5

P0–M4 **lulus gate operasional** dalam simulasi. Uji A8 menunjukkan
replanning dan pose akhir dalam toleransi. M5-lite lulus demonstrasi
scan dropout dengan **3 episode sah** dan satu baseline nominal.
Benchmark M5 mencakup 129/129 trial sah. [Status terbaru sampai M6](progress.md).
[Audit, metrik, dan paket bukti proposal M5](m5-evidence.md).

Pilot memakai Tower 2 lantai 2 dan model KY123 kosong. Kandidat integrasi
memakai LiDAR 2D, RF2O, EKF dengan satu gyro IMU, SLAM Toolbox, NavFn,
dan Regulated Pure Pursuit pada batas 0,20 m/s. Encoder hanya dipakai sebagai
kontrol pembanding pada replay. Pose aktual Gazebo masuk evaluator dan
tampilan. Gate posisi aktual adalah ≤0,10 m, yaw ≤0,20 rad, kursi berhenti,
serta tanpa kontak pada skenario yang layak.

```mermaid
flowchart LR
  G["Gazebo Tower 2"] -->|"scan"| R["RF2O"]
  G -->|"gyro IMU 1"| E["EKF"]
  R --> E
  E -->|"odom → base_link"| S["SLAM Toolbox"]
  G -->|"scan"| S
  S -->|"map → odom"| N["Nav2"]
  G -->|"scan"| N
  N -->|"cmd_vel"| G
  G -->|"pose aktual"| V["Evaluator dan visual"]
  N -->|"plan dan status"| V
  S -->|"pose global"| V
```

## P0 · Sensor, frame, dan perekaman

Smoke test seed 11 merekam diam 20 detik, maju 1,997 m, lalu putar 89,44°.
Rosbag lengkap, dengan 225 pasangan pose valid. Frekuensi median scan 5,52 Hz
dan gyro mentah IMU 1 sebesar 50 Hz. Offset axle adalah 0,25 m ke belakang
dari `base_link`. Selama berputar, `base_link` bergeser sekitar 0,358 m dan
proyeksi titik axle sekitar 0,037 m. Pengukuran goal menggunakan acuan
`base_link` yang sama untuk pose estimasi dan acuan aktual. Data pose Gazebo
direkam pada topik terpisah dari TF navigasi.

## M1 · Replay odometri tanpa encoder

| Kandidat | RMSE XY | RMSE yaw | RPE translasi, interval 2 s | Galat akhir maju 2 m |
| --- | ---: | ---: | ---: | ---: |
| RF2O | 6,2 mm | 0,039° | 2,6 mm | 5,5 mm |
| RF2O + EKF + gyro 1 IMU | 8,4 mm | 0,056° | 8,5 mm | 3,8 mm |

Kedua kandidat memakai 225 pasangan pose dari bag yang sama. Replay memakai
hasil RF2O yang direkam dari scan bag tersebut. Selisih pada satu pilot
belum menunjukkan manfaat fusi yang konsisten. Kandidat EKF satu IMU
dilanjutkan untuk menguji integrasi tanpa encoder.

![Overlay lintasan dan galat odometri M1](assets/ky123-m1-m6/m1-odometry.png)

## M2–M3 · Peta pilot dan goal nominal

Peta pilot koridor berukuran 468 × 353 sel pada resolusi 5 cm. Pose graph
dan peta berhasil dimuat ulang. Dari 51 pasangan pose, RMSE global XY
sekitar 1,1 cm dan RMSE yaw 0,045°. Ulangan valid berhenti 3,0 cm dari
goal 1,50 m dan galat yaw 0,0095 rad. Jejak footprint ber-padding
menyisakan clearance minimum 75,5 cm. Recorder pada uji reload pertama
melewatkan pose aktual karena konfigurasi QoS. Run tersebut disimpan sebagai
invalid untuk gate. Ulangan memakai QoS best effort dan rosbag lengkap.

![Jejak aktual dan rencana M3 terhadap goal 1,5 meter](assets/ky123-m1-m6/m3-nominal.png)

## M4 · Penghindaran dan jalur tertutup

Peta seluruh lantai yang lama memerlukan registrasi offline terhadap
geometri Tower 2. Setelah registrasi, baseline A0 turun dari galat akhir
44,4 cm ke sekitar 2 cm. Kasus obstacle awal memperlihatkan LiDAR menerima
pantulan, tetapi planner masih mengirim jalur lurus. Konfigurasi baru
memasukkan sumber scan ke costmap global dan menetapkan rentang tinggi
0,05–2,00 m secara eksplisit. Behavior tree memberi satu kesempatan
membersihkan costmap dan mencoba lagi jika perencanaan atau pelacakan gagal.

Nav2 memakai frame `drive_axle` pada X −0,25 m dari `base_link`.
Koordinat footprint dan target diubah untuk controller dengan menjaga
geometri serta pose goal yang sama. Evaluator tetap memeriksa pose
`base_link` terhadap target awal. A5 memakai toleransi internal XY 0,02 m,
sementara skenario lain 0,04 m. Ambang evaluasi posisi aktual tetap 0,10 m.

| Skenario | Status Nav2 | Galat akhir XY / yaw | Clearance minimum |
| --- | --- | ---: | ---: |
| A0 tanpa obstacle | Berhasil | 1,5 cm / 0,008 rad | 75,2 cm |
| A5 pintu ganda | Berhasil | 8,1 cm / 0,129 rad | 27,7 cm |
| A7 obstacle di luar peta | Berhasil | 2,0 cm / 0,095 rad | 28,0 cm |
| A8 replan sisi selatan | Berhasil | 1,0 cm / 0,107 rad | 17,0 cm |
| A9 jalur tertutup | Abort sesuai skenario | 21,8 cm gerak sebelum berhenti | 73,8 cm |

Semua rosbag pada tabel lengkap. Clearance berasal dari envelope footprint
terhadap geometri obstacle dan dinding sepanjang jejak aktual tersampel.
A8 merekam rencana awal yang memotong obstacle dan rencana baru yang
memutari sisi selatan sekitar 3,09 detik kemudian. A9 mencoba lagi secara
terbatas dan abort ketika jalur tetap tertutup. [CSV profil axle](assets/ky123-m1-m6/m4-axle-metrics.csv)
dan [CSV pilot awal](assets/ky123-m1-m6/m4-metrics.csv) menyimpan versi hasil berbeda.

![Rencana awal, replan, dan jejak aktual A8](assets/ky123-m1-m6/a8-replan-axle.png)

![A7, lintasan menghindari obstacle yang tidak ada di peta](assets/ky123-m1-m6/m4-a7-detour.png)

| Skenario | Visual |
| --- | --- |
| A5 | [Jejak menyeberangi pintu ganda](assets/ky123-m1-m6/m4-a5-door.png) |
| A8 | [Detour dengan galat endpoint 11,3 cm](assets/ky123-m1-m6/m4-a8-detour.png) |
| A9 | [Posisi aktual sebelum jalur tertutup](assets/ky123-m1-m6/m4-a9-blocked.png) |

## M5-lite · Scan dropout dan penghentian terukur

Supervisor simulasi memakai usia scan 0,45 s untuk warning dan 0,75 s untuk
critical. Saat critical, supervisor mencabut izin, mengirim Twist nol, dan runner
membatalkan goal. Permit tetap dicabut saat scan segar kembali. Galat dan waktu
berhenti dihitung dari pose aktual Gazebo. Kondisi diam meminta kecepatan
linear <0,015 m/s dan yaw rate <0,035 rad/s selama setidaknya 0,5 s.

Baseline 60 s memberi **0 warning** dan **0 critical**. Goal nominal selesai.

| Percobaan | Deteksi sejak drop | Berhenti aktual sejak drop | Jarak sejak drop | Auto-resume setelah scan pulih |
| --- | ---: | ---: | ---: | --- |
| D1 | 0,70 s | 0,65 s | 12,3 cm | Tidak |
| D2 | 0,65 s | 0,55 s | 10,3 cm | Tidak |
| D3 | 0,75 s | 0,65 s | 12,3 cm | Tidak |

![Usia scan, waktu cabut izin, dan kecepatan aktual](assets/ky123-m1-m6/m5-scan-dropout.png)

Pada run yang sudah menerima Twist nol sebelum ambang critical, waktu diam aktual dihitung sejak injeksi. Keberhasilan pencabutan izin dinilai dari keluaran nol saat critical, pembatalan goal, dan ketiadaan gerak ulang sesudah scan kembali.

[CSV fault](assets/ky123-m1-m6/m5-scan-dropout.csv) merangkum uji yang sah. File
`M5/<trial>/valid-batch.txt` pada arsip lokal menunjuk ke batch berisi rosbag
lengkap, profil beku, dan log supervisor. Klaim dibatasi pada skenario scan
dropout di simulator. Pembanding F0 dan fault lain belum diuji di tahap ini.

## Lihat ulang dari workspace

Arsip lokal berada di `outputs/tower2_world_v2/experiments/ky123_m1_m6/`.
Folder `protocol/` memuat matriks run, gate, catatan keputusan, dan evaluator.
Folder per tahap memuat CSV, ringkasan dan log. `batch_summary.csv` menunjuk
ke rosbag asli. Laporan dan grafik ringkas ada di repo, sedangkan rosbag
dan peta lokal tetap pada direktori eksperimen.

### Run visual A7 yang tersimpan

Tiga tampilan berikut berasal dari batch `nav_batch_20261219_230823_783518`.
Nav2 berhasil dengan rosbag lengkap. Galat akhir aktual **7,6 cm** dan
**0,170 rad**, dengan clearance minimum **28,7 cm**. Panel web menampilkan
kurva aktual dan estimasi; selisih keduanya terlihat di awal detour.

| Tampilan | Bukti |
| --- | --- |
| Gazebo | [KY123 di samping obstacle oranye](assets/ky123-m1-m6/a7-gazebo.png). Snapshot menempatkan model pada pose aktual yang tersimpan. |
| RViz | [Replay peta, LiDAR, dan dua lintasan](assets/ky123-m1-m6/a7-rviz.png). Oranye adalah pose aktual Gazebo dan hijau adalah estimasi pose Nav2. |
| Dashboard | [Plot XY, scan polar, dan hasil batch](assets/ky123-m1-m6/a7-dashboard.png). [Panel arsip lokal](http://127.0.0.1:8787) menampilkan data batch yang sama. |

### Live di Gazebo, RViz, dan dashboard

Jalankan dari akar repo pada mesin simulasi yang memiliki peta baseline.
Run contoh memakai profil A7 yang sudah dibekukan. Launcher akan mengirim
goal otomatis setelah waktu observasi. Di terminal pertama jalankan:

```bash
profile="$PWD/outputs/tower2_world_v2/experiments/ky123_m1_m6/configs/visual_A7.json"
read -r gx gy yaw < <(python3 -c 'import json,sys; print(*json.load(open(sys.argv[1]))["goal"])' "$profile")
./work/tower2_world_plan/ros_nav2/run-batch.sh \
  --profile "$profile" --variants ekf-rf2o-imu1-wheel-off \
  --jobs 1 --seed 11 --domain 208 --port 8785 \
  --goal "$gx" "$gy" "$yaw" --timeout 50 --observe 45
```

Buka [dashboard lokal](http://127.0.0.1:8785). Dashboard menampilkan
lintasan XY aktual dan estimasi, sapuan LiDAR, galat, serta status bag.
Salin **partisi Gazebo** dari dashboard dan **path batch** dari Terminal 1.

**Terminal 2 · Gazebo**

```bash
source /opt/ros/lyrical/setup.bash
GZ_PARTITION="<partisi Gazebo dari dashboard>" gz sim -g
```

Jika Gazebo menunjukkan tombol **Play**, klik sekali agar waktu simulasi maju.
Kursi KY123 dan obstacle terlihat sebagai objek 3D.

**Terminal 3 · RViz**

```bash
source /opt/ros/lyrical/setup.bash
ROS_DOMAIN_ID=208 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 rviz2 -d "<path batch>/rf2o-nav.rviz" \
  --ros-args -p use_sim_time:=true
```

RViz menampilkan map, plan Nav2, scan, serta lintasan aktual oranye dan pose
global hijau. Profil eksperimen memakai lifecycle langsung, sehingga
status utama diambil dari action Nav2 dan dashboard.

### Buka hasil yang sudah tersimpan

Untuk melihat dashboard dari batch sebelumnya, jalankan:

```bash
./work/tower2_world_plan/ros_nav2/run-batch.sh --view "<path batch>" --port 8785
```

Untuk memutar kembali RViz, buka konfigurasi `rf2o-nav.rviz` batch yang
sama dengan domain ROS kosong, lalu jalankan `ros2 bag play <path bag>`
di domain itu. Workspace ini punya profil RViz khusus replay di
`final/visual/a7-review.rviz` dengan viewport lebih luas.
Satu percobaan visual tambahan sempat mengalami timeout konfigurasi
`planner_server`. Visual yang diarsipkan memakai rosbag lengkap dari
run yang berhasil. Rekaman visual menyimpan `/batch/actual_path`,
`/batch/localized_path`, `/plan`, `/scan`, `/tf`, dan `/clock`.
Tampilan Gazebo live memerlukan run baru pada partisi yang sama.

## Output replay terbaru

| Rekaman | Arsip lokal | Yang bisa diperiksa |
|---|---|---|
| A8 | `nav_batch_20261220_030512_740732` | Rencana awal, replan sisi selatan, jejak aktual, hasil akhir dan clearance. |
| D3 | `nav_batch_20261220_031500_434616` | Scan putus selama 2,2 s, deteksi 0,75 s sejak injeksi, jarak berhenti 12,3 cm, lalu scan pulih dengan izin gerak tetap dicabut. |

Kedua batch berada di `outputs/tower2_world_v2/experiments/`. Rosbag ada di
`ekf-rf2o-imu1-wheel-off/bag` dalam tiap batch. Gazebo mengikuti pose aktual
rekaman, RViz menampilkan frame dan tampilan ROS, dan web menampilkan sensor,
status, pose, target, serta plan. LiDAR mentah D3 dan `/scan` tampil terpisah
untuk melihat dropout dan pemulihan. Dashboard diuji dengan kedua bag dan
pengguna sudah mencoba D3. Replay memakai rekaman yang sama dengan uji awal.

## M5 penuh · Pilot F0/F1/F2

Enam trial memakai start dunia Gazebo (19,8 m, 9,0 m, 0 rad), target
(21,3 m, 9,0 m, 0 rad), seed 47, dan observasi minimal 12 detik simulasi
sejak goal dikirim. Dropout mulai 3,5 detik setelah goal dan berlangsung
2,2 detik. Injektor scan sama untuk semua mode. F0 memakai respons Nav2 yang
sudah ada. F1 menambah monitor pasif. F2 memakai supervisor yang dapat
mencabut izin, memberi Twist nol, dan meminta pembatalan goal.

| Mode | Nominal, galat akhir XY | Dropout, hasil goal | Deteksi sejak injeksi | Berhenti sejak injeksi | Jarak berhenti |
| --- | ---: | --- | ---: | ---: | ---: |
| F0 | Berhasil, 1,82 cm | Nav2 abort | — | 0,65 s | 12,28 cm |
| F1 | Berhasil, 0,48 cm | Nav2 abort | 0,65 s | 0,55 s | 10,34 cm |
| F2 | Berhasil, 0,64 cm | Goal dibatalkan oleh supervisor | 0,75 s | 0,70 s | 13,28 cm |

Semua rosbag lengkap. F1 dan F2 nominal mencatat nol sampel warning/critical.
Pada tiap dropout, bag merekam 11–12 pesan LiDAR mentah selama jendela
interior injeksi, nol pesan `/scan` di jendela itu, dan `/scan` kembali
setelah injeksi. F0/F1 abort setelah controller gagal memperoleh transform
`map` ke `odom`. F2 mengunci izin dan mengonfirmasi pembatalan goal.
Ketiganya tetap diam setelah scan pulih selama jendela yang direkam.
Berhenti F2 terukur 0,05 s sebelum pencabutan izin. Pilot satu run per
sel menunjukkan perbedaan mekanisme respons, dengan pengulangan masih diperlukan
untuk menilai selisih jarak berhenti dan false alarm.

Arsip lokal ada di
`outputs/tower2_world_v2/experiments/ky123_m1_m6/M5-full/20261220T041155_60275/`.
`summary.csv` memuat keenam hasil dan path bag. Setiap subfolder kasus menyimpan
profil, metrik, jejak gerak, serta `batch.txt` yang menunjuk ke bag dan konfigurasi replay.

Jalankan dari akar repo, tiap baris di terminal terpisah.

```bash
./work/tower2_world_plan/ros_nav2/replay-nav.sh F2-dropout panel
./work/tower2_world_plan/ros_nav2/replay-nav.sh F2-dropout gazebo
./work/tower2_world_plan/ros_nav2/replay-nav.sh F2-dropout rviz
./work/tower2_world_plan/ros_nav2/replay-nav.sh F2-dropout play
```

Buka [dashboard F2-dropout](http://127.0.0.1:8801), biarkan Gazebo **Pause**,
lalu tekan **Spasi** di terminal `play`. Gunakan ID yang sama di keempat terminal.

| Kasus | Nominal | Dropout |
| --- | --- | --- |
| F0 | [8796](http://127.0.0.1:8796) | [8797](http://127.0.0.1:8797) |
| F1 | [8798](http://127.0.0.1:8798) | [8799](http://127.0.0.1:8799) |
| F2 | [8800](http://127.0.0.1:8800) | [8801](http://127.0.0.1:8801) |

Untuk mengambil enam bag baru jalankan
`./work/tower2_world_plan/ros_nav2/run-m5.sh`. Launcher replay membaca suite
terbaru, dan `KY123_M5_SUITE` dapat menunjuk ke direktori suite sebelumnya.

## M5 penuh · Delay/jitter dan kualitas scan

Enam trial baru memakai start, goal, dan seed 47 dari pilot dropout. Injeksi
dimulai 3,5 s setelah goal dikirim dan berlangsung 2,2 s. Waktu pengamatan
minimal 12 s. F0/F1 memakai jalur perintah Nav2 langsung. F2 menambahkan
pencabutan izin serta pembatalan goal saat critical.

- **Delay/jitter.** Scan ditahan dalam antrean berurutan dengan jadwal
  80, 240, 480, dan 130 ms berulang. Stamp sensor dan isi scan dipertahankan.
  Scan mentah dan scan terusan dipasangkan menurut stamp untuk mengukur
  delay tambahan. Backlog dibuang saat gangguan selesai.
- **Kualitas.** Masker mempertahankan sekitar 60% berkas pada fase pertama
  dan 25% pada fase kedua. Berkas yang dimasker kehilangan pantulan tanpa
  mengubah sudut atau stempel waktu. Ambang pilot monitor kualitas
  memakai proporsi pantulan valid <65% untuk warning dan <35% untuk critical.
  Delay/jitter memakai ambang usia 0,45/0,75 s dari pilot sebelumnya.

| Kasus | Hasil misi | Delay tambahan maks. | Pantulan valid min. | Warning sejak injeksi | Critical sejak injeksi |
| --- | --- | ---: | ---: | ---: | ---: |
| F0-delay-jitter | Nav2 abort | 489 ms | 94.2% | — | — |
| F0-quality | Goal tercapai | 1 ms | 23.5% | — | — |
| F1-delay-jitter | Goal tercapai | 487 ms | 94.2% | 0.85 s | — |
| F1-quality | Goal tercapai | 2 ms | 23.5% | 0.05 s | 1.15 s |
| F2-delay-jitter | Goal tercapai | 487 ms | 94.2% | 0.85 s | — |
| F2-quality | Goal dibatalkan | 1 ms | 23.5% | 0.20 s | 1.30 s |

Arsip suite ada di `outputs/tower2_world_v2/experiments/ky123_m1_m6/M5-full/20261220T082844_99950`. `summary.csv` memuat hasil dan path enam
rosbag lengkap. Setiap kasus punya metrik, pasangan scan, jejak gerak,
profil, dan daftar batch. Nilai berasal dari satu run per sel untuk screening.

Pakai `replay-nav.sh F2-quality panel|gazebo|rviz|play` di empat terminal
seperti contoh sebelumnya. Semua kasus dapat memakai urutan yang sama.

| Mode | Delay/jitter | Kualitas |
| --- | --- | --- |
| F0 | [F0-delay-jitter](http://127.0.0.1:8802) | [F0-quality](http://127.0.0.1:8803) |
| F1 | [F1-delay-jitter](http://127.0.0.1:8804) | [F1-quality](http://127.0.0.1:8805) |
| F2 | [F2-delay-jitter](http://127.0.0.1:8806) | [F2-quality](http://127.0.0.1:8807) |

Dashboard membandingkan dua plot scan, usia sampel, dan proporsi pantulan.
Gunakan `run-m5.sh degradation` untuk merekam matriks ini lagi.

## M5 penuh · Satu kanal IMU putus dan bias gyro

Enam trial **RF2O + EKF + fusion tiga IMU**, encoder OFF, memakai start, goal
dan seed Gazebo 47 yang sama. IMU 1 diganggu mulai 3,5 s setelah goal selama
2,2 s. IMU 2 dan 3 tetap masuk fusion. IMU 4 hanya direkam sebagai kanal cadangan.

- **Putus kanal.** Seluruh sampel IMU 1 diblokir menuju fusion. Sumber asli
  Gazebo tetap terekam di `/batch/imu_1_pristine`. Fusion dapat mengecualikan
  IMU 1 karena stamp tertinggal sebelum timeout receipt mengubah status ke
  `stale`.
- **Bias.** Tambahkan +0,55 rad/s pada gyro Z IMU 1 sambil mempertahankan
  stamp dan data lainnya. Batas beda gyro fusion sebesar 0,30 rad/s pada
  konfigurasi pilot memberi kesempatan pasangan IMU 2 dan 3 menolak outlier.
- **F0/F1/F2.** Semua mode memakai fusion konsensus yang sama. F0 memakai
  proteksi Nav2 dan mencatat keluaran fusion. F1 menambah warning pasif.
  F2 menambah izin gerak aktif, dengan warning saat tersisa dua IMU sepakat.
  Percobaan ini menguji toleransi satu kanal; pencabutan izin karena hilangnya
  kuorum kurang dari dua berada di luar kondisi yang disuntikkan.

| Kasus | Hasil | IMU 1 dikeluarkan | Diagnosis stale/outlier | Warning supervisor | Sampel IMU 2+3 | Galat goal XY |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| F0-imu-loss | Goal tercapai | 128 ms | 527 ms | — | 28/28 | 0.61 cm |
| F0-imu-bias | Goal tercapai | 36 ms | 36 ms | — | 28/28 | 0.83 cm |
| F1-imu-loss | Goal tercapai | 106 ms | 506 ms | 150 ms | 28/28 | 0.85 cm |
| F1-imu-bias | Goal tercapai | 31 ms | 31 ms | 50 ms | 28/28 | 0.79 cm |
| F2-imu-loss | Goal tercapai | 118 ms | 518 ms | 150 ms | 29/29 | 1.31 cm |
| F2-imu-bias | Goal tercapai | 34 ms | 34 ms | 50 ms | 28/28 | 0.88 cm |

Waktu relatif terhadap awal injeksi. Jumlah sampel pasangan dihitung setelah
0,70 s sejak injeksi hingga 0,10 s sebelum pemulihan. Ringkasan per run juga
memuat kembalinya penerimaan ketiga IMU, galat pose/yaw, dan safe-action.
Arsip lokal `outputs/tower2_world_v2/experiments/ky123_m1_m6/M5-full/20261220T083932_116732` memuat `summary.csv`, enam rosbag yang tercantum
di dalamnya, dan `imu.csv` serta `fusion.csv` per kasus.

Gunakan `replay-nav.sh F2-imu-loss panel|gazebo|rviz|play` pada empat
terminal terpisah. Biarkan Gazebo Pause dan mulai dari terminal player.
Dashboard menampilkan IMU 1 sebelum injeksi, masukan fusion setelah injeksi,
pasangan yang dipakai, gyro gabungan, peringatan, dan izin gerak.

| Mode | Kanal putus | Bias |
| --- | --- | --- |
| F0 | [F0-imu-loss](http://127.0.0.1:8808) | [F0-imu-bias](http://127.0.0.1:8809) |
| F1 | [F1-imu-loss](http://127.0.0.1:8810) | [F1-imu-bias](http://127.0.0.1:8811) |
| F2 | [F2-imu-loss](http://127.0.0.1:8812) | [F2-imu-bias](http://127.0.0.1:8813) |

Rekam ulang matriks melalui `run-m5.sh imu`.

## M5 penuh · Odom berhenti, odom beku, dan TF hilang

Sembilan trial Gazebo memakai RF2O + EKF + tiga IMU, encoder OFF, start,
goal dan seed 47 yang sama. Gangguan dimulai 3,5 detik setelah goal dan
berlangsung 2,2 detik. Rosbag merekam topik sebelum dan sesudah relai,
event injeksi, status supervisor, perintah gerak, dan pose aktual Gazebo.

- **Odom berhenti.** Relai menahan publikasi `/odom`. TF dinamis tetap berjalan.
- **Odom beku.** Stamp dan twist `/odom` tetap diperbarui, tetapi relai
  menahan pose terakhir. Monitor membandingkan pose dengan gerak pada
  TF `odom → base_link`. Kesalahan yang memengaruhi kedua jalur berada di luar pilot.
- **TF hilang.** Relai memutus edge publik `map → odom`. Edge
  `odom → base_link` dan `/odom` tetap tersedia.

Ambang warning dan critical berturut-turut 0,35 dan 0,65 detik.
Pada freeze, monitor juga meminta TF lokal bergerak ≥2,5 cm atau ≥0,05 rad
ketika pose `/odom` tetap. Gate pilot ditetapkan sebelum run. F0 menjadi
baseline. F1 menguji diagnosis critical yang tepat dalam ≤1,00 s dan
nol critical pra-injeksi. F2 menambahkan perintah nol dalam ≤0,15 s sejak izin
dicabut, gerak aktual berhenti dalam ≤1,35 s dan ≤25 cm sejak injeksi, misi
berakhir, dan tidak ada gerak ulang setelah pulih selama observasi.
Berhenti aktual memakai ambang 0,015 m/s dan 0,035 rad/s selama 0,5 s.
Pose Gazebo digunakan evaluator dan replay.

| Kasus | Hasil misi | Diagnosis (s) | Stop (s) | Jarak stop (cm) | Gate |
| --- | --- | ---: | ---: | ---: | --- |
| F0-odom-stop | Goal tercapai | — | — | — | baseline |
| F0-odom-freeze | Goal tercapai | — | — | — | baseline |
| F0-tf-loss | Nav2 abort | — | 0.60 | 11.90 | baseline |
| F1-odom-stop | Goal tercapai | 0.65 | — | — | PASS |
| F1-odom-freeze | Goal tercapai | 0.65 | — | — | PASS |
| F1-tf-loss | Nav2 abort | 0.65 | 0.50 | 9.18 | PASS |
| F2-odom-stop | Goal dibatalkan | 0.60 | 0.70 | 13.28 | PASS |
| F2-odom-freeze | Goal dibatalkan | 0.60 | 0.70 | 13.30 | PASS |
| F2-tf-loss | Goal dibatalkan | 0.65 | 0.60 | 11.30 | PASS |

Arsip `outputs/tower2_world_v2/experiments/ky123_m1_m6/M5-full/20261220T084858_130702` memuat `summary.csv` dan `summary.json`. Setiap kasus
memiliki rosbag, `estimator.csv`, `motion.csv`, dan
`metrics.json` berisi status tiap syarat gate. Run ini screening satu seed.

Untuk replay, jalankan `replay-nav.sh F2-tf-loss panel|gazebo|rviz|play`
pada empat terminal seperti contoh sebelumnya. Dashboard menunjukkan usia
topik publik dan sumber, pose odom, diagnosis, serta hasil gate.

| Mode | Odom berhenti | Odom beku | TF hilang |
| --- | --- | --- | --- |
| F0 | [F0-odom-stop](http://127.0.0.1:8814) | [F0-odom-freeze](http://127.0.0.1:8815) | [F0-tf-loss](http://127.0.0.1:8816) |
| F1 | [F1-odom-stop](http://127.0.0.1:8817) | [F1-odom-freeze](http://127.0.0.1:8818) | [F1-tf-loss](http://127.0.0.1:8819) |
| F2 | [F2-odom-stop](http://127.0.0.1:8820) | [F2-odom-freeze](http://127.0.0.1:8821) | [F2-tf-loss](http://127.0.0.1:8822) |

Rekam ulang matriks ini melalui `run-m5.sh estimator`.

## M5 penuh · Error Nav2 dan gagal progres

Sembilan trial Gazebo memakai RF2O + EKF + tiga IMU, encoder OFF, start,
goal dan seed 47 yang sama. Ketiga mode memakai injeksi, profil, dan
batas recovery yang sama pada setiap skenario.

- **Planner/controller error.** Behavior tree meminta ID plugin yang tidak
  terdaftar pada goal yang sama. Log planner atau controller membuktikan
  penyebab, dan action Nav2 mengembalikan kode penolakan `1`. Planner yang
  menolak sejak awal tidak mengeluarkan path.
- **Gagal progres.** Sejak 3,5 s dari goal, relai menahan masukan bridge
  Gazebo pada Twist nol selama 8 s sambil merekam perintah asli Nav2.
  Progress checker memakai jendela 3 s. Trial pertama dengan replan
  periodik sempat melanjutkan misi setelah gangguan dilepas.
  Bukti gagal disimpan. Profil ulang memakai satu plan per percobaan
  dan maksimal satu recovery, sehingga kegagalan controller `105`
  mencapai action Nav2 tanpa pending goal dari replan berkala.

Gate meminta abort yang sesuai dalam ≤5 s sejak goal untuk penolakan plugin
atau ≤8 s sejak drive diblokir untuk gagal progres, dan maksimal dua upaya.
Kursi harus tetap diam untuk penolakan awal atau berhenti ≤0,45 s dan ≤8 cm
setelah drive diblokir. F1/F2 harus mencatat kegagalan misi dalam ≤0,20 s
sejak action selesai tanpa mendahuluinya sebagai critical sensor. F2 juga
harus mengeluarkan nol dalam ≤0,15 s sejak izin dicabut dan mempertahankan
pencabutan sampai akhir observasi. Seluruh hasil dihitung dari pesan Nav2,
log server dan pose aktual Gazebo. Ini pilot satu seed.

| Kasus | Kode Nav2 | Kegagalan langkah | Abort (s) | Monitor (s setelah abort) | Stop (s) | Gate |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| F0-planner-error | 1 | 2 | 0.012 | — | — | PASS |
| F0-controller-error | 1 | 2 | 0.244 | — | — | PASS |
| F0-no-progress | 105 | 2 | 6.916 | — | 0.100 | PASS |
| F1-planner-error | 1 | 2 | 0.016 | 0.019 | — | PASS |
| F1-controller-error | 1 | 2 | 0.323 | 0.011 | — | PASS |
| F1-no-progress | 105 | 2 | 6.870 | 0.030 | 0.100 | PASS |
| F2-planner-error | 1 | 2 | 0.012 | 0.031 | — | PASS |
| F2-controller-error | 1 | 2 | 0.240 | 0.004 | — | PASS |
| F2-no-progress | 105 | 2 | 6.125 | 0.025 | 0.100 | PASS |

Arsip `outputs/tower2_world_v2/experiments/ky123_m1_m6/M5-full/20261220T085749_147581` memuat `summary.csv` dan `summary.json`, rosbag
dan metrik tiap kasus, serta `F0-no-progress/initial-pipeline-metrics.json` untuk
hasil gagal progres sebelum perbaikan.

Jalankan `replay-nav.sh F2-no-progress panel|gazebo|rviz|play` di empat
terminal seperti contoh sebelumnya. Dashboard menampilkan kode asli,
pesan error, input bridge, dan hasil gate.

| Mode | Planner error | Controller error | Gagal progres |
| --- | --- | --- | --- |
| F0 | [8823](http://127.0.0.1:8823) | [8824](http://127.0.0.1:8824) | [8825](http://127.0.0.1:8825) |
| F1 | [8826](http://127.0.0.1:8826) | [8827](http://127.0.0.1:8827) | [8828](http://127.0.0.1:8828) |
| F2 | [8829](http://127.0.0.1:8829) | [8830](http://127.0.0.1:8830) | [8831](http://127.0.0.1:8831) |

Rekam ulang matriks dengan `run-m5.sh navigation`.

## M5 penuh · Watchdog controller dan deadman command

Enam trial Gazebo memakai RF2O + EKF + tiga IMU, encoder OFF, start,
goal dan seed 47 yang sama. Injeksi dimulai 3,5 s setelah goal selama
2,2 s. Guard menjalankan proses sendiri di luar controller Nav2.

- **Node hang.** Grup proses controller ditahan dengan SIGSTOP dan
  dipulihkan dengan SIGCONT. Rosbag merekam hilangnya keluaran kontrol
  ketika clock simulasi, LiDAR, dan pose aktual tetap berjalan.
- **Command stale.** Relay mengulang perintah terakhir pada 20 Hz dengan
  stamp sumber yang tetap. Controller terus menyelesaikan siklus baru.
  Stamp berasal dari clock sim pada receipt relay karena keluaran Nav2
  pada kasus ini memakai Twist tanpa stamp.
- **F0/F1/F2.** F0 meneruskan command tanpa guard aktif. F1 mengukur usia
  task dan command secara pasif. F2 menolak command lama setelah 0,35 s,
  mencabut izin dan meminta cancel setelah fault critical 0,60 s.
  Diagnosis memakai aliran controller dan usia stamp, sementara event
  injeksi dan pose aktual tersedia untuk evaluasi.

Gate pilot F1 meminta diagnosis benar ≤0,85 s dan nol critical sebelum fault.
F2 juga meminta Twist nol ≤0,50 s, berhenti aktual ≤0,85 s dan ≤16 cm
sejak injeksi, izin tetap dicabut, dan misi berakhir tanpa gerak ulang.
Berhenti aktual memakai ambang 0,015 m/s dan 0,035 rad/s selama 0,5 s.
F0 dipakai sebagai baseline untuk membandingkan perilaku sistem.

| Kasus | Hasil misi | Deteksi (s) | Twist nol (s) | Stop (s) | Jarak stop (cm) | Gate |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| F0-node-hang | goal_failed | — | 3.668 | 3.749 | 66.225 | baseline |
| F0-command-stale | succeeded | — | 5.899 | — | — | baseline |
| F1-node-hang | goal_failed | 0.600 | 3.602 | 3.700 | 65.077 | PASS |
| F1-command-stale | succeeded | 0.600 | 5.961 | — | — | PASS |
| F2-node-hang | fault_stopped | 0.600 | 0.350 | 0.450 | 8.283 | PASS |
| F2-command-stale | fault_stopped | 0.600 | 0.350 | 0.450 | 8.283 | PASS |

Arsip `outputs/tower2_world_v2/experiments/ky123_m1_m6/M5-full/20261220T091158_170438` menyimpan `summary.csv`, rosbag, `commands.csv`
dan evaluasi per gate. Ini screening satu seed.

Jalankan `replay-nav.sh F2-command-stale panel|gazebo|rviz|play` dari empat
terminal terpisah. Dashboard menampilkan progres task, stamp perintah,
usia command, dan keluaran ke Gazebo.

| Mode | Node hang | Command stale |
| --- | --- | --- |
| F0 | [8832](http://127.0.0.1:8832) | [8833](http://127.0.0.1:8833) |
| F1 | [8834](http://127.0.0.1:8834) | [8835](http://127.0.0.1:8835) |
| F2 | [8836](http://127.0.0.1:8836) | [8837](http://127.0.0.1:8837) |

Matriks bisa direkam ulang dengan `run-m5.sh watchdog`.

## Pekerjaan tersisa

1. **M5 penuh · screening fault.** Kuorum IMU, pose jump, misi baru setelah pemulihan, dan crash proses controller sudah diuji. [Hasil numerik crash](m5-evidence.md#crash-proses-controller)
2. **M5 penuh · benchmark berpasangan.** Lulus gate benchmark simulator. [Hasil lintas seed](m5-evidence.md#benchmark-m5-lintas-seed).
3. **M6 · reliabilitas.** R7–R8 lulus dalam enam trial.
   [Hasil dan replay R7–R8](m6-r7-r8.md). [Benchmark R1/R9 dengan Dijkstra](m6-rcl-planner-benchmark.md) dan [misi berulang serta endurance](m6-endurance.md) lulus. [R5](m6-r5.md) lulus dan [R6](m6-r6.md) sudah dijalankan dengan gate timing belum lulus.

## Replay A8 dan M5-lite per terminal

Gunakan ID yang sama di empat terminal. A8 memutar detour pada 1× dan
[D3](http://127.0.0.1:8795) memutar dropout pada 0,5×. D1 dan D2 juga tersedia
di port 8793 dan 8794.

```bash
# Terminal 1
cd /home/akmal/Documents/SKRIPSI/software/src/WheelChair
./work/tower2_world_plan/ros_nav2/replay-nav.sh A8 panel

# Terminal 2
cd /home/akmal/Documents/SKRIPSI/software/src/WheelChair
./work/tower2_world_plan/ros_nav2/replay-nav.sh A8 gazebo

# Terminal 3
cd /home/akmal/Documents/SKRIPSI/software/src/WheelChair
./work/tower2_world_plan/ros_nav2/replay-nav.sh A8 rviz

# Terminal 4
cd /home/akmal/Documents/SKRIPSI/software/src/WheelChair
./work/tower2_world_plan/ros_nav2/replay-nav.sh A8 play
```

Buka [dashboard A8](http://127.0.0.1:8792), biarkan Gazebo dalam posisi
**Pause**, lalu tekan **Spasi** di Terminal 4. Untuk D3, ganti A8 menjadi D3
di keempat terminal. Untuk mengulang dari awal, tutup keempat proses dengan
Ctrl+C lalu jalankan kembali sesuai urutan.

- **Dashboard** menampilkan bacaan empat IMU mentah dan fusion, scan,
  odometri, roda, perintah gerak, serta pose dan target di frame masing-masing.
  Posisi relatif berawal dari pose aktual Gazebo pertama dalam bag, dengan
  sumbu +X mengikuti yaw awal. Hasil akhir dan RMSE ditampilkan dari arsip.
- **Gazebo** menampilkan model fisik dengan pose aktual dari bag. Partisi
  tersendiri menjaga world replay terpisah dari simulasi aktif.
- **RViz** menampilkan peta baseline, scan, pose SLAM, costmap, plan,
  dan lintasan. Launcher mengatur Qt 0/0/xcb. Jika masih berkedip, gunakan
  `KY123_RVIZ_SOFTWARE=1` sebelum perintah terminal RViz.

Pada A8, ikuti perubahan `/plan` dan lintasan aktual saat kursi mengitari
penghalang. Pada D3, bandingkan plot `/scan` dengan scan mentah yang tetap
mengalir selama dropout. Setelah scan pulih, izin gerak tetap dicabut
sesuai hasil yang terekam. Selama replay, perintah aktual dipublikasikan
sebagai `/replay/cmd_vel` untuk dashboard.
