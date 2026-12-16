# Geometri KY123 dan world Tower 2

## Parameter KY123 yang dipakai

| Besaran | Nilai | Asal/status |
|---|---:|---|
| Panjang dan lebar keseluruhan | sekitar 0,95 × 0,65 m | sketsa/foto; estimasi |
| Tanah → area duduk | 0,40 m | koreksi pengguna |
| Tanah → armrest | 0,65 m | koreksi pengguna |
| Tanah → handle dorong | 0,90 m | koreksi pengguna |
| Diameter roda belakang / depan | 0,32 / 0,20 m | sketsa dan koreksi pengguna |
| Jarak horizontal sumbu putar roda | 0,50 m | koreksi pengguna |
| Beda tinggi sumbu putar | 0,06 m | koreksi pengguna; caster depan lebih rendah |
| Jarak garis lurus antar sumbu | √(0,50²+0,06²) ≈ 0,5036 m | turunan dari dua angka di atas |
| Lebar dudukan / sandaran | sekitar 0,45 / 0,40 m | sketsa; estimasi |
| LiDAR relatif ke `base_link` | (0,39; 0; 0,70) m | konfigurasi simulasi |
| Massa total model | 33,9 kg | baseline 33,7 kg termasuk aki + LiDAR 0,2 kg; estimasi |

Kursi foto oranye dipakai sebagai referensi struktur; kursi target berwarna biru dan memiliki joystick. Komponen yang tidak terlihat jelas dari foto dan sketsa dimodelkan secara sederhana. Posisi CoG di [arsitektur](architecture.md) dihitung dari inertia SDF, bukan dari pengujian timbang. Sebelum menyimpulkan kestabilan fisik, ukur massa tiap komponen, posisi aki/motor, dan geometri kursi sebenarnya.

![Sketsa dimensi hasil iterasi](../outputs/mysella_ky123_blueprint_dimensi_v2.png)

## World Tower 2

Acuan raster utama ada di [denah bersih](../references/Denah%20lt2%20bersih.png). World memodelkan **bagian dalam Tower 2 lantai 2 saja**. Deck, jembatan, lantai lain, furnitur, daun pintu, dan interaksi lift tidak dimasukkan. Semua lantai rata pada ketinggian yang sama. Batas denah sekitar **39,60 × 17,80 m**. Dinding luar nominal **0,20 m**, dinding normal **0,10 m**, tinggi dinding simulasi **3,0 m**. Kolom hitam dimodelkan sebagai blok dinding **1,00 × 1,30 m**. Bukaan tunggal **0,70 m**, dua pintu **1,35 m total**. Angka ini adalah keputusan penyederhanaan simulasi dan pembacaan raster, bukan gambar kerja struktur final.

[Layout v2](../work/tower2_world_plan/layout_v2.py) mencatat tiap dinding, kolom, dan bukaan; [generator](../work/tower2_world_plan/build_world.py) menghasilkan `world.sdf` dan `layout.json`; [penggabung](../work/tower2_world_plan/build_combined.py) menghasilkan `world_with_ky123.sdf`. Spawn kursi di `(19,8; 9,0; 0,01) m`. Review terakhir merapikan sisi dinding terhadap kolom, lobi kiri/kanan, WC pria/wanita, Janitor, dan Panel. Ringkasan iterasi lebih lama ada pada [implementation_plan.md](../work/tower2_world_plan/implementation_plan.md); bagian paling akhir dokumen itu memuat status terkini.

![Pratinjau geometri world v2](../outputs/tower2_world_v2/preview_top.png)

Pemeriksaan statis terakhir pada sumber asli melaporkan 101 pasangan visual/collision cocok, 29 bukaan bebas, dan 19 tujuan terjangkau pada perencanaan lintasan 2D dengan jejak 0,65 m. Itu **bukan** bukti kursi dinamis bisa melewati semua pintu: pintu tunggal 0,70 m memberi celah nominal sekitar **0,025 m per sisi** untuk lebar 0,65 m. Perlu uji gerak dan margin keselamatan sebelum dipakai sebagai jalur navigasi.
