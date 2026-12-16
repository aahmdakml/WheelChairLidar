# Tower 2 Floor 2 · Gazebo world v2

Panduan utama yang portabel ada di [`../../docs/getting-started.md`](../../docs/getting-started.md).
Untuk percobaan tiga IMU dan panel on/off per sensor, lihat
[`ros_stage3/README.md`](ros_stage3/README.md).

World dinding dan kolom berdasarkan sketsa yang telah disetujui dan koreksi
inti lift serta ruang pendukung pada denah raster. Versi lama tetap tersedia
di `outputs/tower2_world_v1/` untuk perbandingan.

## Menjalankan

### Satu perintah untuk Gazebo + ROS + SLAM + RViz + keyboard

```bash
cd /path/ke/WheelChairLidar
./work/tower2_world_plan/run-stack.sh
```

Launcher memulai Gazebo langsung dalam keadaan Play, lalu memeriksa world,
`/clock`, `/odom`, `/scan`, status SLAM, `/map`, dan TF `map → base_link`
sebelum membuka RViz dan kontrol keyboard. Menutup RViz tidak menghentikan
Gazebo, ROS bridge, atau SLAM. Tekan `Ctrl+C` atau keluar dari kontrol keyboard
untuk menghentikan seluruh sesi. Jika proses inti berhenti atau pemeriksaan
gagal, proses yang sudah dimulai ikut dihentikan.
Jangan jalankan launcher ketika world atau node ROS KY123 dari sesi sebelumnya
masih aktif.

Untuk percobaan dan debug:

```bash
# Lihat perintah tanpa memulai apa pun
./work/tower2_world_plan/run-stack.sh --dry-run

# Isolasi Gazebo/ROS/SLAM tanpa RViz atau keyboard
./work/tower2_world_plan/run-stack.sh --debug --no-rviz --no-keyboard

# Bandingkan konfigurasi SLAM tanpa mengedit konfigurasi baku
./work/tower2_world_plan/run-stack.sh --slam-params /path/ke/variasi_slam.yaml

# Coba renderer perangkat lunak hanya untuk RViz
./work/tower2_world_plan/run-stack.sh --software-rviz

# Jika RViz sudah ditutup, buka lagi tanpa mengulang seluruh stack
./work/tower2_world_plan/run-rviz.sh

# Buka RViz lagi dengan renderer perangkat lunak untuk uji flickering
./work/tower2_world_plan/run-rviz.sh --software
```

Panel **Mulai Ulang Peta** di RViz memanggil `/slam_toolbox/reset` untuk
memulai pemetaan baru dari posisi kursi saat itu. Gazebo dan ROS bridge tetap
berjalan. Panel dibangun otomatis saat `run-rviz.sh` pertama kali dijalankan;
setelah mengubah kode panel, jalankan `./work/tower2_world_plan/build-rviz-panel.sh`
sebelum membuka RViz lagi. Tombol Reset bawaan RViz hanya menyegarkan tampilan,
bukan menghapus peta SLAM.
`run-rviz.sh` juga memakai pengaturan Qt yang terbukti menghentikan flickering
saat jendela RViz diubah ukurannya pada komputer ini.

Setiap percobaan mempunyai folder `logs/<waktu>-<pid>/` berisi log Gazebo,
bridge/TF, SLAM, RViz, log ROS, dan `run.json` dengan hash model serta parameter
SLAM. Opsi lengkap tersedia lewat `--help`. `run-rviz.sh` dapat dijalankan
saat sesi launcher masih aktif; komponen inti lainnya jangan dijalankan dua kali.

Jika peta hasil SLAM ingin disimpan, jalankan `./work/tower2_world_plan/ros_stage2/save-map.sh`
di terminal lain **sebelum** keluar dari kontrol keyboard atau menghentikan launcher.
Skrip menyimpan pose graph untuk localization SLAM Toolbox dan peta `.pgm/.yaml`
untuk review. Jalankan `./work/tower2_world_plan/ros_stage2/record-inputs.sh`
sebelum kursi bergerak bila ingin menyimpan input yang sama untuk perbandingan
Cartographer nanti. Rute dan pemeriksaan kelengkapan peta ada di
`ros_stage2/README.md`.

### Menjalankan komponen secara manual

```bash
cd /path/ke/WheelChairLidar
./work/tower2_world_plan/run-world.sh
```

Skrip ini membangun ulang world dari `layout_v2.py`, memuat lingkungan ROS 2
Lyrical, lalu membuka Gazebo. Klik **Play** di Gazebo untuk menjalankan fisika.
Perintah di atas membuka world tanpa kursi roda.

Untuk membuka world **bersama KY123**, termasuk links, joints, LiDAR, motor,
aki, dan penanda CoG visual:

```bash
cd /path/ke/WheelChairLidar
./work/tower2_world_plan/run-with-ky123.sh
```

KY123 muncul di koridor utama pada `(19,8; 9,0; 0,01)` m dan menghadap `+X`.
Model diambil dari file KY123 terbaru saat skrip dijalankan. Penanda CoG hanya
visual; massa, collision, links, dan joints tetap sama. Setelah Gazebo aktif,
kontrol keyboard langsung ke Gazebo dapat dijalankan di terminal kedua:

```bash
./work/tower2_world_plan/drive-keyboard.sh
```

Kedua skrip memakai `GZ_PARTITION=tower2_ky123` agar kontrol terhubung ke
sesi world KY123 yang benar. Jika Gazebo sudah terbuka sebelum pembaruan
skrip ini, tutup lalu jalankan ulang kedua terminal. Untuk mengecek bahwa
model benar-benar bergerak setelah menekan `i`, jalankan di terminal ketiga:

```bash
set +u
source /opt/ros/lyrical/setup.bash
GZ_PARTITION=tower2_ky123 gz model -m mysella_ky123 -p
```

Nilai `Pose [ XYZ (m) ]` harus berubah selama kursi roda bergerak. Peringatan
`libEGL`/`dri2` dari renderer tidak sama dengan kegagalan DiffDrive.

Untuk membuka tanpa skrip:

```bash
source /opt/ros/lyrical/setup.bash
gz sim outputs/tower2_world_v2/world.sdf
```

File review: `outputs/tower2_world_v2/preview_top.png`. Data geometri:
`outputs/tower2_world_v2/layout.json`. Asumsi ukuran dan bagian yang masih
perlu pengukuran ada di `implementation_plan.md`.
