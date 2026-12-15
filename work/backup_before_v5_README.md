# WheelChairSimul

Simulasi kursi roda elektrik Mysella KY123 di Gazebo, berdasarkan sketsa ukuran dan foto pengguna. Paket ROS 2 tetap bernama `wheelchair_simul`.

## Model

Model aktif berada di `wheelchair_simul/models/mysella_ky123/`. Model sebelumnya, `onemed_an45`, disimpan sebagai pembanding. Jalankan `python3 generate_mysella_ky123.py` untuk membangun ulang file SDF dari model dasar dan geometri visual parametrik.

Ukuran acuan: panjang sekitar 95 cm, lebar sekitar 65 cm, dudukan 45 cm, sandaran 40 cm, diameter roda belakang 32 cm, dan diameter caster depan 20 cm. Pusat roda depan 50 cm di depan pusat roda belakang dan 6 cm lebih rendah. Rangka pipa keemasan, kain dudukan dan sandaran biru-hitam, rangka silang, dua pijakan kaki, roda, joystick sisi kanan pengguna, serta kompartemen daya dan motor belakang dimodelkan dari foto. Detail kecil dan posisi yang tidak terukur adalah perkiraan visual, bukan hasil scan 3D atau data teknik pabrikan.

Model memisahkan massa rangka, aki, dua motor, roda belakang, dan caster ke link tersendiri. Massa awal kursi kosong adalah 33,7 kg: rangka 15,5 kg, aki 7,2 kg, motor 2 × 4,0 kg, dan roda serta fork 3,0 kg. Nilai komponen adalah asumsi yang perlu dikalibrasi terhadap unit fisik. Titik berat kursi kosong menurut parameter SDF berada sekitar (-0,150, 0, 0,321) m relatif terhadap origin model.

Lidar aksesori 0,2 kg dipasang pada bracket dari armrest kanan menuju sumbu tengah kursi, dengan frame sensor pada ketinggian 67,5 cm dari lantai; massa total dengan aksesori menjadi 33,9 kg. Mount dimodelkan kaku dalam konfigurasi terpasang. Topiknya `/wheelchair/scan`. Joystick, aki, dan motor memiliki geometri visual; input gerak memakai `/wheelchair/cmd_vel`. DiffDrive menerbitkan `/wheelchair/odom`.

## Menjalankan

Panel Terminator pertama:

```bash
~/ros2_ws/src/WheelChairSimul/run-gazebo.sh
```

Klik **Play** di Gazebo. Panel Terminator kedua:

```bash
~/ros2_ws/src/WheelChairSimul/drive-keyboard.sh
```

Klik panel kontrol, lalu tekan `i` maju, `,` mundur, `j`/`l` putar, dan `k` atau spasi berhenti. `Ctrl+C` keluar. Skrip kontrol menjalankan bridge ROS ke Gazebo secara otomatis. Sensor lidar dan odometri belum dijembatani ke ROS 2.

World yang dipakai adalah `wheelchair_simul/worlds/WheeChair_map.world.sdf`; posisi awal robot `(2.0, 0.8, 0.015)`.
