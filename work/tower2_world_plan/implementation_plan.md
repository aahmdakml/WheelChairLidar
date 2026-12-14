# Rencana implementasi world Tower 2 — tinjauan v2

## Ruang lingkup yang sudah disepakati

- Hanya area dalam Tower 2. Deck beton di utara, area berarsir di barat, dan
  jembatan di timur tidak dimasukkan.
- Satu lantai datar (`z = 0`). Perbedaan elevasi pada denah diabaikan dalam
  versi pertama.
- Dinding luar, sekat ruang, dan blok kolom hitam dijadikan penghalang solid.
- Empat area Student Service/Pelayanan diberi dinding pembatas tersendiri,
  sesuai koreksi pengguna. Dua area berada di utara koridor dan dua di selatan.
- Di kiri dan kanan area pelayanan ada jalur masuk sempit dari koridor utama
  menuju ruang Kadep dan Sekdep. Posisinya merupakan interpretasi dari raster;
  lebar awal sekitar 1,8 m antargaris sketsa.
- Bukaan pintu tetap terbuka; tidak ada daun pintu.
- Belum ada furnitur, mekanisme lift, anak tangga, kursi roda, atau rute uji.

## Acuan koordinat dan dimensi

- Origin `(0, 0, 0)` pada perpotongan grid **A/3**. Sumbu `+X` menuju G
  (kanan denah), sumbu `+Y` menuju grid 1 (atas denah), dan `+Z` ke atas.
- Jarak grid A–G = **39,60 m**; grid 3–1 = **17,80 m**. Ini ukuran antargaris
  grid, **bukan** ukuran bersih antarmuka dinding. Kontur dinding dapat sedikit
  melewati garis grid.
- Gambar raster 1298 × 602 px. Perkiraan transformasi untuk penelusuran:
  `X ≈ (px − 292)/17,32`, `Y ≈ (562 − py)/17,32`. Presisi piksel tidak
  menyamai data CAD; nilai ini hanya untuk sketsa review.
- Parameter awal yang dapat diubah: tinggi dinding 3,0 m; tebal luar 0,20 m;
  tebal sekat 0,15 m; kolom hitam sebagai blok 0,70 × 0,70 m; bukaan tunggal
  0,90 m, ganda 1,60 m. Semua selain dimensi grid adalah **asumsi model**.

## Urutan pelaksanaan setelah sketsa disetujui

1. Simpan garis dinding, kolom, dan bukaan sebagai data geometri terstruktur
   (`start`, `end`, `thickness`, `height`, `confidence`, `opening`). Pisahkan
   fitur yang terbaca jelas dari fitur perkiraan.
2. Bentuk bidang lantai tunggal dan dinding sebagai model statis SDF. Setiap
   dinding memakai `visual` dan `collision` yang kongruen, supaya LiDAR dan
   fisika memakai batas yang sama.
3. Tutup akses di batas area yang dikecualikan (deck, barat, jembatan). Buat
   ruang lift dan tangga sebagai volume berpagar dinding saja, tanpa mekanisme.
4. Simpan world baru terpisah dari world lama, dengan nama dan skrip peluncur
   tersendiri. Model KY123 belum di-spawn sampai geometri world direview.
5. Verifikasi validitas SDF, dimensi antargaris grid, kontinuitas dinding,
   bukaan yang tidak terhalang kolom, dan tampilan atas di Gazebo. Sesudah itu
   baru tentukan titik spawn, rute, dan objek interior.

## Status implementasi v1

- **Selesai:** data geometri terstruktur di `outputs/tower2_world_v1/layout.json`;
  world terpisah di `outputs/tower2_world_v1/world.sdf`.
- **Selesai:** lantai, 52 segmen dinding, 21 kolom, dan 14 bukaan. Tiap
  dinding/kolom memiliki kotak visual dan collision dengan ukuran serta pose
  yang sama. Tidak ada model kursi roda pada world ini.
- **Selesai:** `gz sdf -k` menyatakan world valid; pemeriksaan geometri
  menunjukkan semua bukaan bebas collision. Uji keterjangkauan 2D dari koridor
  utama mencapai empat ruang pelayanan dan delapan ruang kantor dengan lebar
  lintasan 0,60 m.
- **Selesai:** `outputs/tower2_world_v1/preview_top.png` digambar dari kotak
  collision SDF, bukan menyalin ulang sketsa.
- **Selesai pada tahap gabungan:** `outputs/tower2_world_v1/world_with_ky123.sdf`
  memuat salinan model KY123 terbaru di koridor utama. Links, joints, inertial,
  collision, sensor, dan plugin kontrol sama dengan model sumber; hanya pose
  spawn dan penanda CoG visual yang ditambahkan. Skrip peluncurnya
  `work/tower2_world_plan/run-with-ky123.sh`.
- **Belum teruji di GUI Gazebo dari lingkungan kerja ini:** proses server
  memerlukan akses log di `~/.gz` dan antarmuka jaringan yang dibatasi sandbox.
  World dapat dibuka di komputer pengguna melalui `run-world.sh`.

## Yang masih perlu dikoreksi dari sketsa

- Posisi pasti partisi dan bukaan pada blok ruang kantor kiri dan kanan.
- Dinding depan area pelayanan dan bukaan masuknya merupakan penyesuaian
  model yang diminta pengguna. Pada raster, bagian ini tidak terbaca sebagai
  dinding tertutup secara tegas; bukaan 1,6 m dalam sketsa adalah asumsi.
- Detail ruang kecil di sisi kanan atas dan dalam inti lift/tangga.
- Lebar nyata kolom, tebal dinding, dan lebar setiap bukaan tidak terbaca
  pada raster. Estimasi awal di atas tidak boleh disebut sebagai data ukur.
- Garis tipis seperti meja di dalam area pelayanan tetap diabaikan sebagai
  furnitur. Hanya pembatas area dan pemisah antardua area pelayanan yang masuk
  ke world tahap pertama.

Sketsa v2 disetujui untuk implementasi awal. World v1 masih model simulasi
berdasarkan raster, bukan denah pelaksanaan konstruksi.

## Revisi world v2

- Dinding di depan lift/tangga kanan digeser dari `y = 7,30 m` ke
  `y = 5,95 m`, sehingga lobi kanan kembali terbuka.
- Inti lift kiri diberi bukaan dari lobi; bukaan ini tetap tanpa daun pintu.
- Ruang pendukung kanan atas dibagi menjadi sel WC, Janitor, dan Panel dengan
  jalur akses dan bukaan. Susunan ini adalah interpretasi raster, bukan ukuran
  as-built.
- Sekat Kadep/Sekdep semula digeser ke `y = 13,75 m` dan `y = 3,65 m`;
  keduanya dikoreksi lagi pada tahap 1 berdasarkan denah bersih di bawah.
- World v2 dan versi dengan KY123 tersedia pada `outputs/tower2_world_v2/`.
  Skrip `run-world.sh` dan `run-with-ky123.sh` sekarang membuka v2.
- Pemeriksaan 2D menunjukkan 28 bukaan tanpa collision dan 26 lokasi dapat
  dicapai dari koridor pada lebar lintasan 0,60 m. Model KY123 tidak diubah.
- Ukuran kolom 0,70 × 0,70 m dan dua bukaan inti dari koridor tetap asumsi
  karena dimensi itu tidak terbaca pada denah yang tersedia.

## Koreksi denah bersih — tahap 1

- Setelah perbandingan ulang dengan garis grid pada denah bersih, koreksi
  sementara `y = 14,70 m` dan `y = 3,00 m` dibatalkan. Sekat kantor utara
  kini pada `y = 13,80 m`, selatan pada `y = 3,75 m`. Sekat mencapai batas
  penuh blok kantor dan jalur akses: `x = 7,2–12,6 m` di barat serta
  `x = 27,2–32,4 m` di timur.
- Dinding depan lift barat berada pada `y = 11,80 m` dari `x = 1,8–7,2 m`.
  Area `x = 0–1,8 m` menjadi jalur sisi tangga yang terbuka ke lobi; dua
  ruang lift dipisah di `x = 4,5 m`. Pintu lift tetap hanya bukaan tanpa
  daun pintu atau peralatan lift.
- Ruang Kadep utara memakai seluruh lebar blok. Dinding sisi Sekdep utara
  hanya membentang dari koridor sampai sekat `y = 13,80 m`. Bukaan pada
  sekat dan dinding samping dibuat agar setiap ruang tetap terhubung.
  Lebar dan posisi bukaannya masih perkiraan dari raster.
- `world.sdf`, `world_with_ky123.sdf`, `layout.json`, dan `preview_top.png`
  pada `outputs/tower2_world_v2/` dibangun ulang. Geometri KY123 tidak diubah.
- Validasi setelah koreksi: 90 pasangan collision/visual cocok, 29 bukaan
  bebas collision, 26 tujuan dapat dicapai untuk lebar 0,60 m; kedua SDF valid.
- `denah_bersih_overlay_tahap1.png` menampilkan footprint collision hasil
  world di atas denah raster. Garis grid digunakan sebagai skala; pengukuran
  ini bukan ukuran konstruksi resmi.

## Koreksi denah bersih — R1 dan R2

- R1 kanan atas: tiga petak WC diganti menjadi dua WC, dengan pemisah di
  `x = 36,0 m`. Janitor ditempatkan di bawah WC kanan; Panel berada di
  tengah bawah, dengan jalur akses di sisi kiri dan kanan. Tepi selatan WC
  ada di `y = 14,75 m`; Panel memanjang sampai `y = 10,0 m`.
- R2 kanan bawah: dua lift bersebelahan dan jalur sisi timur. Sekat lift
  berada di `x = 35,1 m`; batas jalur sisi di `x = 37,9 m`. Dinding depan
  lift tetap `y = 5,95 m`, dengan dua bukaan tanpa daun pintu. Akses ke
  area tangga kanan tetap terbuka melalui jalur sisi.
- Koreksi ini mengikuti bentuk utama yang terbaca pada raster. Posisi
  persis bukaan WC, Janitor, Panel, dan lift adalah estimasi simulasi.
- Dua ruang kecil di tepi selatan (R3) sengaja tidak dimodelkan sesuai
  keputusan pengguna.
- Validasi setelah koreksi: 89 pasangan collision/visual cocok, 26 bukaan
  bebas collision, dan 25 tujuan tercapai dengan lebar lintasan 0,60 m;
  kedua SDF valid. Salinan KY123 tetap sama dengan model sumber.
- `denah_bersih_overlay_r1_r2.png` menunjukkan posisi collision R1/R2
  terhadap denah bersih untuk review visual.

### Penyempurnaan R1 setelah review pintu

- Ruang di sebelah barat Janitor kini dipisahkan dinding dan memiliki
  bukaan dari jalur kiri. Bukaan Janitor berada pada dinding timurnya,
  menghadap jalur kanan.
- Di bawah dua WC terdapat dua area masuk pendek dengan bukaan dari
  jalur samping. Batas atas Panel disesuaikan ke `y = 11,90 m` dari
  `y = 12,50 m`, dan bukaan Panel dipindah lebih ke selatan pada dinding
  timur (`y = 10,25–11,15 m`).
- Angka posisi pintu tetap interpretasi raster dan belum merupakan
  pengukuran lapangan. R2 dan KY123 tidak berubah pada penyempurnaan ini.
- Pemeriksaan akhir: 95 pasangan collision/visual cocok, 29 bukaan bebas
  collision, 26 tujuan terjangkau pada lebar 0,60 m, kedua SDF valid.

## Ukuran nominal terbaru — world v2

- Tebal dinding luar 0,20 m; seluruh dinding dalam 0,10 m.
- Kolom hitam berukuran 1,00 m sepanjang sumbu X dan 1,30 m sepanjang
  sumbu Y, dipusatkan pada titik grid yang sudah digunakan.
- Bukaan satu daun 0,70 m dan bukaan dua daun 1,35 m. Titik tengah bukaan
  mengikuti interpretasi denah raster; daun dan ayunan pintu belum dimodelkan.
- Jalur samping kantor kanan diperkirakan selebar 1,60 m dari raster.
- Lift dan tangga tetap digambar sebagai geometri denah tetapi tidak dipakai
  sebagai tujuan navigasi pada simulasi satu lantai.
- World dan world gabungan KY123 dibangun ulang. Pemeriksaan menghasilkan
  95 pasangan visual/collision identik, 29 bukaan tanpa penghalang, dan
  19 tujuan yang terjangkau oleh model lintasan 2D selebar 0,65 m.
  Validasi ini belum menggantikan uji gerak dinamis serta toleransi pintu
  di lapangan: bukaan 0,70 m hanya memberi ruang nominal 0,025 m per sisi
  untuk lebar roda belakang KY123 sekitar 0,65 m.

## Sambungan dinding dan kolom baris tengah

- Dinding depan ruang utara yang sebelumnya mengikuti pusat kolom pada
  `y = 10,80 m` dipindah ke pusat `y = 10,20 m`. Dengan tebal 0,10 m,
  sisi selatan collision dinding tepat pada sisi kolom `y = 10,15 m`.
  Perubahan mencakup dinding kantor utara kiri/kanan, batas area pelayanan
  utara, dan ujung bawah dinding tegak yang bertemu batas tersebut.
- Titik tengah serta lebar pintu pada batas pelayanan utara dipertahankan;
  bukaan ikut bergeser bersama dinding. Baris kolom, dinding selatan,
  dan geometri KY123 tidak dipindah.
- World v2 dan world gabungan dibangun ulang. Hasil pemeriksaan tetap
  95 pasangan visual/collision cocok, 29 bukaan terbuka, 19 tujuan terjangkau
  pada lebar 0,65 m, serta kedua SDF valid.

## Sambungan dinding vertikal dan variasi blok kolom

- Batas inti/lobi kiri di grid B dipindah dari pusat `x = 7,20 m` ke pusat
  dinding `x = 7,65 m`, sehingga sisi timur dinding rata dengan sisi timur
  kolom di `x = 7,70 m`. Batas inti kanan di grid F dipindah dari pusat
  `x = 32,40 m` ke `x = 31,95 m`, sehingga sisi barat dinding rata dengan
  sisi barat kolom di `x = 31,90 m`. Dinding yang bertemu kedua batas itu
  serta kedua bukaan koridor ikut digeser.
- Lebar semua blok tetap 1,00 m sesuai data pengguna. Kedalaman blok baris
  utara diperkirakan 1,00 m dari perbandingan raster; blok E tengah yang
  tampak lebih pendek dibuat 0,70 m dan ditempatkan dengan sisi selatan
  rata pada `y = 10,15 m`. Blok tengah lain tetap sedalam 1,30 m.
  Ukuran khusus ini adalah estimasi visual dari denah, belum ukuran lapangan.
- Verifikasi ulang: 95 pasangan visual/collision cocok, 29 bukaan terbuka,
  19 tujuan terjangkau pada pemeriksaan lintasan 2D selebar 0,65 m, dan
  kedua file SDF valid. Model KY123 tetap sama dengan sumbernya.

## Koreksi blok kolom dan lorong kiri

- Semua blok hitam dikembalikan menjadi 1,00 × 1,30 m dan berpusat pada
  titik grid. Pembacaan raster sebelumnya yang memendekkan blok E tengah
  dan seluruh baris utara tidak dipakai: bagian hitam yang tampak pendek
  tertutup garis pada denah, bukan ukuran kolom sebenarnya.
- Dinding batas lobi kiri dipindah ke sisi barat blok B. Pusat dinding
  `x = 6,75 m` dan sisi yang menghadap lorong `x = 6,70 m`, sama dengan
  sisi barat kolom B. Ujung dinding yang bertemu batas tersebut dan bukaan
  koridor ikut dipindah. Dua sambungan pendek pada sisi utara dan timur
  blok B menutup kelilingnya terhadap dinding barat dan selatan yang sudah
  tersambung. Kolom tidak lagi muncul sebagai blok terpisah yang menjorok
  ke lorong kiri.
- World dan versi gabungan KY123 dibangun ulang. Pemeriksaan tetap lulus:
  97 pasangan collision/visual cocok, 29 bukaan bebas hambatan,
  19 tujuan tercapai pada lintasan 2D selebar 0,65 m, kedua SDF valid.

## Koreksi identifikasi kolom B dan C pada baris tengah

- Koreksi sebelumnya mengelilingi kolom B, padahal yang dimaksud adalah
  kolom kedua dari kiri pada cuplikan baris tengah, yaitu kolom C.
- Batas dinding lobi kiri dikembalikan ke sisi timur kolom B. Kolom B kembali
  berada di luar dinding, seperti pada denah bersih; sambungan pendek di
  sisi utara dan timurnya dihapus.
- Kolom C tetap 1,00 × 1,30 m pada pusat grid (10,80; 10,80) m. Dinding
  kantor di sisi timurnya diratakan dengan tepi kolom; sambungan pendek
  ditambahkan di sisi utara dan barat. Dinding depan kantor yang sudah ada
  bertemu sisi selatannya.
- `world.sdf` dan `world_with_ky123.sdf` dibangun ulang bersama gambar
  denah dan perbandingan baris tengah. KY123 tetap menggunakan model semula.

## Koreksi akses lobi dan susunan WC kanan atas

- Pusat dua bukaan utama lobi kiri dan kanan digeser dari `y = 8,35 m` ke
  `y = 8,75 m`; masing-masing tetap selebar 1,35 m. Dinding dan kolom B/C
  tidak dipindahkan.
- Pembesaran denah menunjukkan bahwa masing-masing WC memiliki dua bukaan
  berurutan pada sisi selatan. Dengan demikian bukaan pada `y = 14,75 m`
  dan `y = 13,80 m` dipertahankan, lalu dipindah mendekati posisi pada
  denah: pusat WC pria `x = 32,85 m`, WC wanita `x = 39,10 m`. Lebar tiap
  bukaan tunggal tetap 0,70 m.
- WC pria dibatasi pada sisi luar kiri (`x = 32,4..34,2 m`) dan WC wanita
  pada sisi luar kanan (`x = 37,9..39,6 m`). Dinding vertikal sisi dalam
  ditambahkan pada `x = 34,2 m` dan `x = 37,9 m`; dinding pembagi tengah
  `x = 36,0 m` dipertahankan. Area di antara WC tidak lagi digabung ke
  dalam ruang WC yang terlalu lebar. Janitor dan Panel dipertahankan.
- World dan world gabungan KY123 dibangun ulang. Validasi statis terbaru:
  101 pasangan collision/visual cocok, 29 bukaan bebas, 19 tujuan tercapai
  untuk lintasan planar 0,65 m, model KY123 yang tertanam sama dengan
  sumbernya, dan kedua SDF valid. Uji mengemudi KY123 secara dinamis
  melalui pintu tunggal belum dilakukan.
