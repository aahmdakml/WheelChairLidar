# WheelChairSimul

Ini adalah paket model dan world **legacy**. Untuk world Tower 2 terbaru, gunakan [panduan utama](../docs/getting-started.md). Perintah di bawah dijalankan dari akar repo.

Simulasi kursi roda elektrik Mysella KY123 di Gazebo, berdasarkan sketsa ukuran dan foto pengguna. Paket ROS 2 tetap bernama `wheelchair_simul`.

## Model

Model aktif berada di `wheelchair_simul/models/mysella_ky123/`. Model sebelumnya, `onemed_an45`, disimpan sebagai pembanding. Jalankan `python3 generate_mysella_ky123.py` untuk membangun ulang file SDF dari model dasar dan geometri visual parametrik. Model dasar `onemed_an45` hanya sumber geometri legacy, bukan kursi target.

Ukuran acuan: panjang sekitar 95 cm, lebar sekitar 65 cm, dudukan selebar 45 cm dengan permukaan pada 40 cm dari lantai, permukaan atas armrest 65 cm, dan bagian atas pegangan dorong 90 cm. Diameter roda belakang 32 cm dan diameter caster depan 20 cm. Pusat roda depan 50 cm di depan pusat roda belakang dan 6 cm lebih rendah. Rangka pipa keemasan, kain dudukan dan sandaran biru-hitam, rangka silang, dua pijakan kaki, roda, joystick sisi kanan pengguna, serta kompartemen daya dan motor belakang dimodelkan dari foto. Detail kecil dan posisi yang tidak terukur adalah perkiraan visual, bukan hasil scan 3D atau data teknik pabrikan.

Model memisahkan massa rangka, aki, dua motor, roda belakang, dan caster ke link tersendiri. Massa awal kursi kosong adalah 33,7 kg: rangka 17,7 kg, aki 8,0 kg, motor 2 × 2,5 kg, dan roda serta fork 3,0 kg. Nilai komponen adalah asumsi yang perlu dikalibrasi terhadap unit fisik. Titik berat model gabungan aktif menurut parameter SDF berada sekitar (-0,134, 0, 0,315) m relatif terhadap origin model.

Lidar aksesori 0,2 kg dipasang pada bracket lurus setinggi armrest dari sisi kanan menuju sumbu tengah kursi, dengan frame sensor di atas bar pada ketinggian 70 cm dari lantai; massa total dengan aksesori menjadi 33,9 kg. Mount dimodelkan kaku dalam konfigurasi terpasang. Topiknya `/wheelchair/scan`. Joystick, aki, dan motor memiliki geometri visual; input gerak memakai `/wheelchair/cmd_vel`. DiffDrive menerbitkan `/wheelchair/odom`.

## Menjalankan

Panel Terminator pertama:

```bash
./WheelChairSimul/run-gazebo.sh
```

Klik **Play** di Gazebo. Panel Terminator kedua:

```bash
./WheelChairSimul/drive-keyboard.sh
```

Klik panel kontrol, lalu tekan `i` maju, `,` mundur, `j`/`l` putar, dan `k` atau spasi berhenti. `Ctrl+C` keluar. Skrip kontrol menjalankan bridge ROS ke Gazebo secara otomatis. Sensor lidar dan odometri belum dijembatani ke ROS 2.

World yang dipakai adalah `wheelchair_simul/worlds/WheeChair_map.world.sdf`; posisi awal robot `(2.0, 0.8, 0)` sehingga roda menyentuh bidang lantai saat model muncul.
