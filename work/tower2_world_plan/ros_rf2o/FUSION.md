# Trial RF2O, multi-IMU, dan EKF di Gazebo

Untuk membandingkan empat varian dari rosbag yang sama, buka [benchmark encoder vx](BENCHMARK.md).

RF2O dan EKF berjalan bersamaan. EKF planar menerima pose X/Y/yaw RF2O dan
gyro Z hasil konsensus tiga IMU simulasi. Pose ground truth Gazebo masuk ke
pengendali manuver uji dan evaluasi. Encoder dan akselerometer tidak menjadi
input EKF. EKF menerbitkan `/odometry/filtered` dan menjadi penerbit
`odom → base_link` pada profil ini.

Adapter menambahkan kovarians awal pada salinan `/odom_rf2o/ekf_input` karena
RF2O upstream tidak mengisi kovarians. Simpangan baku pose yang dipakai
adalah 0,15 m di X/Y dan 5° di yaw. Gyro Z memakai kovarians yang dikirim
node fusion. Angka ini konfigurasi awal simulasi dan belum dikalibrasi.
Lihat [dokumentasi konfigurasi robot_localization](https://github.com/cra-ros-pkg/robot_localization/blob/rolling-devel/doc/configuring_robot_localization.rst).

## Urutan terminal

Jalankan setiap perintah berikut dari root repositori. Build RF2O bisa
diulang menggunakan [panduan RF2O](README.md).

| Terminal | Perintah |
| --- | --- |
| 1 | `./work/tower2_world_plan/ros_rf2o/run-trial.sh gazebo` |
| 2 | `./work/tower2_world_plan/ros_rf2o/run-trial.sh ros --fusion` |
| 3 | `./work/tower2_world_plan/ros_rf2o/run-trial.sh panel` |
| 4 | `./work/tower2_world_plan/ros_rf2o/run-trial.sh rviz --software --fusion` |
| 5 | `./work/tower2_world_plan/ros_rf2o/run-trial.sh start --fusion --scene corridor` |

Buka panel di <http://127.0.0.1:8768> dan tunggu scan sebelum memulai
terminal 5. Trial menunggu recorder dan pasangan pose, lalu diam 20 detik,
maju sekitar 2 m, dan berputar +90° lalu −90°. RViz menampilkan RF2O biru,
EKF hijau, dan Gazebo jingga. Panel menampilkan ketiganya, galat XY dan yaw
untuk masing-masing estimator, serta ID IMU yang diterima fusion.

Sebelum skenario kedua, tutup proses Gazebo, ROS, panel, dan RViz, lalu
jalankan kembali dengan `gazebo --front-wall` di Terminal 1 dan
`start --fusion --scene front-wall` di Terminal 5.

## File dan replay

- Terminal 5 mencetak path rosbag, CSV, dan JSON setelah menyimpan.
- CSV memasangkan ketiga pose pada timestamp RF2O. Gazebo dan EKF
  diinterpolasi dengan batas waktu 0,2 s. Setiap pose dinyatakan relatif
  terhadap pose pertama yang berhasil dipasangkan.
- Rosbag menyimpan scan, tiga IMU mentah, IMU hasil fusion, pose RF2O dan
  EKF, pose aktual, TF, perintah, dan data visualisasi. JSON meringkas
  galat masing-masing estimator terhadap pose aktual.
- Untuk melihat ulang, tutup sesi live. Jalankan `panel`,
  `rviz --software --fusion`, dan `review /path/ke/bag` melalui launcher
  yang sama. Tekan Spasi di terminal review.

## Hasil uji Gazebo

| Ukuran | Lorong RF2O | Lorong EKF | Dinding RF2O | Dinding EKF |
| --- | ---: | ---: | ---: | ---: |
| X setelah maju, aktual ≈ 1,997 m | 0,0112 m | 0,0112 m | 1,6745 m | 1,6741 m |
| RMSE posisi XY | 1,303 m | 1,304 m | 0,233 m | 0,234 m |
| RMSE yaw | 0,285° | 0,288° | 0,087° | 0,118° |
| Galat yaw maksimum | 0,793° | 0,799° | 0,211° | 0,511° |

Kedua rekaman lengkap, masing-masing memiliki 263 pasangan pose. Status
fusion pada kedua rosbag selalu menerima ketiga IMU. Jejak TF dinamis yang
terekam adalah `odom → base_link`. Kedua konfigurasi memiliki satu sumber
posisi translasi yang sama, yaitu RF2O. Gyro Z memberi informasi laju putar
dan tidak menambahkan pengukuran perpindahan. Pada dua manuver ini,
konfigurasi EKF awal tidak menurunkan RMSE posisi maupun yaw.

- Lorong standar `rf2o_ekf_20261218_140446_731650`.
- Dinding depan `rf2o_ekf_20261218_140506_204700`.
