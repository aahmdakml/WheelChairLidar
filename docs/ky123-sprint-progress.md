# Progres implementasi KY123 P0–M5-lite

P0–M4 **lulus gate operasional** dalam simulasi. Uji A8 menunjukkan
replanning dan pose akhir dalam toleransi. M5-lite lulus demonstrasi
scan dropout dengan **3 episode sah** dan satu baseline nominal.
Benchmark final dan endurance M6 tetap menjadi pekerjaan lanjut.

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

## Pekerjaan tersisa

1. **M5 penuh · pembanding.** Mulai dengan nominal dan scan dropout berpasangan.
   F0 memakai proteksi bawaan Nav2, F1 menambah logging pasif, dan F2 memakai
   supervisor aktif. Pakai start, goal, onset, dan durasi yang sama.
2. **M5 penuh · cakupan fault.** Uji kualitas scan, kanal IMU, odometri/freeze,
   pose/TF, kegagalan planner/controller, node hang, command stale dan pemulihan.
   Ukur false alarm, deteksi, cabut izin, waktu/jarak berhenti, dan overhead.
   Simpan bag, log, konfigurasi, metrik, serta gate report.
3. **M6 dan benchmark final.** Bekukan konfigurasi dan seed evaluasi sebelum
   uji rute panjang, misi baru setelah pemulihan, uji berulang, dan endurance.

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
