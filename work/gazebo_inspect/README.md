# Inspeksi link, joint, dan CoG di Gazebo

Jalankan:

```bash
bash /home/akmal/Documents/SKRIPSI/software/src/WheelChair/work/gazebo_inspect/run-inspection.sh
```

World inspeksi memakai geometri dan fisika KY123 aktif. Ia menambah tanda silang
**kuning-oranye** tepat di CoG total kursi kosong dengan LiDAR. Tanda hanya berupa
`visual`; tidak punya collision, massa, atau joint. World dan model simulasi utama
tidak diubah. Skrip membangun ulang varian inspeksi dari SDF aktif setiap dijalankan.

Di Gazebo:

1. Buka **Entity Tree**, perluas `mysella_ky123_inspect` untuk melihat nama semua
   link dan joint.
2. Klik kanan kursi, pilih **View → Transparent** agar penanda CoG di dalam rangka
   terlihat.
3. Klik kanan kursi lagi, pilih **View → Joints** untuk menampilkan sumbu dan
   posisi joint. Pilih **View → Center of Mass** untuk pusat massa tiap link.

Penanda kuning-oranye adalah **CoG gabungan**. Tampilan Center of Mass bawaan
Gazebo menunjukkan **CoM masing-masing link**, sehingga banyak titik akan tampak.
Koordinat CoG model kosong dengan LiDAR saat ini sekitar
`(-0.1342, 0, 0.3155) m` relatif terhadap origin model. Saat caster berbelok,
CoG sesungguhnya dapat bergeser sedikit; tanda ini adalah posisi nominal dari
pose SDF awal. Jangan gunakan varian inspeksi untuk keluaran sensor atau evaluasi
fisika akhir karena tanda diagnostik ikut dirender di scene.
