# R9 · Debug ekstraksi NavFn

Pada benchmark A10 dengan A*, seed 311 menerima kode planner 208 dua kali
saat menuju W2 dan misi berhenti setelah satu recovery. Seed 320 juga sempat
menerima kode 208 di W2. Retry-nya berhasil dan misi mencapai W8.
Gazebo tidak merekam kontak dengan dinding atau obstacle pada kedua trial.

## Probe costmap

Probe menggunakan library NavFn yang terpasang (1.5.2). Untuk setiap kejadian
yang dipilih, diambil tiga frame costmap terdekat dengan pose log dan dua
rekonstruksi batas biaya yang mungkin untuk tiap frame. OccupancyGrid
merepresentasikan biaya internal NavFn secara terkuantisasi. Angka di bawah
menggambarkan 24 rekonstruksi diagnostik, dengan frame yang berasal dari
dua trial.

| Mode propagasi | Batas ekstraksi | Jalur diperoleh |
| --- | ---: | ---: |
| A* | 3.168 | 15/24 |
| A* | 12.672 | 15/24 |
| Dijkstra | 3.168 | 24/24 |

Dalam rekonstruksi yang gagal, potensial W2 berhingga. Namun jejak A*
tetap bergerak di area sempit dekat W2: rentang 100 langkah terakhir
sekitar 5,8 cm pada batas awal dan 3,8 cm pada batas yang diperpanjang.
Pada contoh seed 311, A* memberi potensial berhingga pada 66 dari 289 sel
sekitar W2, sedangkan Dijkstra memberi potensial berhingga pada 154 sel
di costmap yang sama. Ekstraksi Dijkstra mencapai sel kursi.
[Implementasi NavFn](https://github.com/ros-navigation/navigation2/blob/main/nav2_navfn_planner/src/navfn_planner.cpp)

## Uji ulang Gazebo

Profil R-CL sekarang memakai NavFn Dijkstra secara default. A* masih
tersedia melalui `--planner astar`. Audit membandingkan konfigurasi Nav2
dan memastikan world SDF, rute, obstacle, start, controller, dan gate sama
dengan trial awal. Uji ulang memakai dua slot Gazebo.

| Seed A10 | Kode 208 sebelum → sesudah | Goal | Jarak (m) | Durasi (s) | Galat XY (cm) / yaw absolut (rad) | Clearance minimum (cm) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 311 | 2 → 0 | 6/6 | 60,24 | 330,48 | 2,50 / 0,112 | 18,8 |
| 312 | 2 → 0 | 6/6 | 60,28 | 328,56 | 2,36 / 0,095 | 18,7 |

Kedua trial lulus gate operasional, mencapai W8, dan memiliki rosbag lengkap.
Keduanya mencatat nol pasangan kontak dengan dinding atau obstacle.
Benchmark lintas seed tetap merujuk pada konfigurasi A* yang diarsipkan;
hasil Dijkstra di sini terbatas pada dua seed uji ulang.

Ulangi kedua trial A10 dengan:

```bash
source /opt/ros/lyrical/setup.bash
python3 /home/akmal/Documents/SKRIPSI/software/src/WheelChair/work/tower2_world_plan/ros_nav2/run-m6-rcl.py --planner dijkstra --debug-seed 311 --debug-seed 312 --jobs 2
```

Suite `outputs/tower2_world_v2/experiments/ky123_m1_m6/M6-R1-R9/debug-20261220T210352_222736` berisi `summary.csv`, konfigurasi setiap trial,
rosbag, dan folder `diagnostics/` dengan CSV probe, kode probe, grafik,
dan audit konfigurasi.
