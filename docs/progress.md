# Progres dan bukti simulasi

Status dokumentasi: 15 Desember 2026. Catatan ini membedakan fitur yang ada di source, pengamatan sesi GUI, dan pengujian yang masih diperlukan.

| Tahap | Status | Bukti / batas |
|---|---|---|
| Model visual/dinamis KY123, links/joints/CoG | Ada dan pernah dijalankan di Gazebo | [SDF model](../WheelChairSimul/wheelchair_simul/models/mysella_ky123/model.sdf), [laporan gabungan](../outputs/tower2_world_v2/ky123_in_tower2.json), gambar di bawah |
| World Tower 2 v2 | Dibangun dan direview terhadap denah bersih | [SDF world](../outputs/tower2_world_v2/world.sdf), [preview](../outputs/tower2_world_v2/preview_top.png) |
| Koreksi akses lobi/WC–Janitor–Panel | Masuk ke world v2 | [review akses](../outputs/tower2_world_v2/audit_akses_wc_janitor_panel.png); uji gerak dinamis 0,70 m belum ada |
| Kontrol keyboard Gazebo | Pernah berfungsi di sesi pengguna | `drive-keyboard.sh`; ini hanya trigger gerak sementara |
| Bridge `/clock`, `/scan`, `/odom`; TF | Terimplementasi dan pernah diamati melalui ROS/RViz | [konfigurasi bridge](../work/tower2_world_plan/ros_stage1/bridge.yaml) |
| SLAM Toolbox async dan RViz | `/scan`, `/map`, panah/TF pernah teramati pada GUI pengguna | [parameter](../work/tower2_world_plan/ros_stage2/slam_params.yaml), [konfigurasi RViz](../work/tower2_world_plan/ros_stage2/ky123_mapping.rviz); peta tersimpan belum disertakan |
| Rekaman bag dan simpan pose graph/PGM | Skrip tersedia | Perlu uji lintasan penuh dan cek berkas hasil pada mesin target |
| Perbandingan Cartographer 2D | Belum | Paket, launch, hasil A/B belum ada |
| Localization dan navigasi otonom | Belum | Menunggu peta tervalidasi dan pengujian algoritma |
| ESP32–Raspberry Pi, joystick fisik, IMU/encoder, safety switching | Desain diskusi | Tidak ada implementasi elektronik di simulasi ini |

Pada uji headless terbatas, Gazebo menghasilkan topic scan dan odom serta bridge/SLAM dapat diluncurkan, tetapi penerimaan ROS end-to-end dan penyimpanan peta tidak terkonfirmasi di lingkungan uji itu. Sesi GUI pengguna sebelumnya menunjukkan `/scan`, `/map`, dan gerak kursi; ulangi [cek operasional](getting-started.md#pemeriksaan-hasil) sebelum menganggap suatu run valid.

## Galeri bukti dan jejak iterasi

**Model KY123.** Tiga sudut visual untuk memeriksa rangka, caster, footrest, roda belakang, joystick, dan dudukan LiDAR. Gambar render adalah bukti bentuk, bukan pengukuran dimensi.

![Pratinjau model Gazebo KY123](../outputs/ky123_gazebo_model_preview_v5.png)

**Rancangan detail aksesori.** Menunjukkan konsep joystick dan LiDAR di atas bar. Angka pada gambar rancangan dapat berbeda dari SDF aktif; gunakan `model.sdf` dan tabel [geometri](model-world.md) untuk angka simulasi.

![Rancangan dudukan joystick dan LiDAR](../outputs/mysella_ky123_detail_joystick_lidar_v7.png)

**World hasil revisi.** Pratinjau top-down yang dihasilkan dari layout v2, termasuk batas dinding dan bukaan.

![World v2 dari atas](../outputs/tower2_world_v2/preview_top.png)

**Review terhadap denah.** Overlay ini dibuat pada salah satu iterasi, sehingga dipakai sebagai catatan proses, bukan klaim semua garis pada world terbaru sudah terverifikasi sempurna.

![Perbandingan denah bersih dan world saat review](../outputs/tower2_world_v2/denah_bersih_comparison_review.png)

**Riwayat world.** [Preview v1](../outputs/tower2_world_v1/preview_top.png) dan [preview v2](../outputs/tower2_world_v2/preview_top.png) dapat dibandingkan untuk melihat perubahan layout. [Audit akses kanan](../outputs/tower2_world_v2/audit_akses_wc_janitor_panel.png) mencatat pemeriksaan lokal area WC–Janitor–Panel.

## Tahap selanjutnya

1. Jalankan lintasan pemetaan lengkap di world v2, rekam rosbag, cek konsistensi `/scan` dan `/odom`, lalu simpan pose graph dan occupancy map.
2. Audit geometri peta terhadap world: koridor, bukaan, ruang yang dilalui, dinding ganda, area tak terlihat, dan loop closure. Uji pintu tunggal secara dinamis.
3. Gunakan bag yang sama untuk variasi parameter SLAM Toolbox; benchmark beban CPU/memori pada Raspberry Pi 4 8 GB.
4. Jika Cartographer tersedia, jalankan profil 2D pada bag yang sama dan bandingkan kualitas, waktu, serta beban. Pilih pendekatan localization berdasarkan bukti.
5. Baru kemudian integrasikan navigasi, kendali manual–otonom, watchdog/deadman, dan hardware fisik dengan validasi terpisah.
