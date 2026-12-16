# Progres dan bukti simulasi

Status dokumentasi: 17 Desember 2026. Untuk naskah proposal, tabel hasil, dan gambar beranotasi, lihat [dokumentasi proposal KY123](proposal-ky123.md).

| Tahap | Status yang dibuktikan | Bukti |
|---|---|---|
| Model KY123 dan world Tower 2 v2 | Berjalan di Gazebo, termasuk kendali keyboard | [Model](../WheelChairSimul/wheelchair_simul/models/mysella_ky123/model.sdf) · [World](../outputs/tower2_world_v2/preview_top.png) |
| LiDAR, odometri ON/OFF, tiga IMU dan TF | Data ROS 2 dan dashboard diamati selama simulasi dan replay | [Bridge](../work/tower2_world_plan/ros_stage1/bridge.yaml) · [Panel](../work/tower2_world_plan/ros_stage3/README.md) |
| Mapping dan rosbag | Peta baseline dan pose graph tersimpan, replay diuji pada bag pengguna | [Occupancy map](assets/proposal/peta-baseline.png) |
| Localization | Uji encoder OFF dan ON ulang tersedia. ON pertama disimpan sebagai kasus diagnostik | [Overlay](assets/proposal/localization-encoder-ab.png) · [CSV](proposal-data/localization-encoder.csv) |
| Nav2 | Uji goal 1,5 m berstatus Succeeded. Pose akhir SLAM dan Gazebo dievaluasi terpisah | [Plot](assets/proposal/nav2-goal-pendek.png) · [Keluaran analisis](proposal-data/nav2-review-2.txt) |
| Cartographer 2D, Raspberry Pi/ESP32, safety switching fisik | Rancangan dan pengujian selanjutnya | [Batas dan rencana](proposal-ky123.md#5-bukti-replikasi-dan-tahap-lanjutan) |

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

1. Jalankan ulang ON dan OFF dari pose dan urutan perintah yang sama. Rekam pose aktual Gazebo untuk menghitung galat posisi dan yaw.
2. Perluas uji goal dari lorong lurus ke belokan, rintangan, dan bukaan dengan ruang bebas terukur.
3. Bandingkan algoritma dan beban pada perangkat target. Lanjutkan uji penanganan gangguan dan perpindahan kendali pada prototipe yang terpisah.
