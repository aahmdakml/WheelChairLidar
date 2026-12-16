# Tahap 3 — tiga IMU dan fusion awal

Tiga sensor IMU simulasi dipasang sementara di bawah dudukan kursi. Masing-masing
terbit pada `/imu_1/raw`, `/imu_2/raw`, `/imu_3/raw` melalui bridge ROS. Mereka
memiliki noise independen. Posisi sementara dalam `base_link` adalah x = −0,07 m,
z = 0,34 m, dan y = −0,05/0/+0,05 m. Penempatan fisik final belum diukur.

Jalankan Gazebo dan `ros_stage1/run-ros-stage1.sh` terlebih dahulu, lalu di
terminal terpisah:

```bash
./work/tower2_world_plan/ros_stage3/run-imu-panel.sh
```

Buka <http://127.0.0.1:8765>. Setiap tombol ON/OFF langsung mengatur apakah
sensor itu boleh digunakan oleh fusion. Data mentah tetap direkam sekalipun
sensor dimatikan di panel, sehingga percobaan bisa dibandingkan ulang. Perubahan
mode dicatat pada `outputs/tower2_world_v2/experiments/imu_events.jsonl`.

Untuk cek dari terminal yang sudah `source /opt/ros/lyrical/setup.bash`:

```bash
ros2 topic echo /imu_1/raw --once --qos-reliability best_effort
ros2 topic echo /imu/data_fused --once
ros2 topic echo /imu/fusion_status --once
ros2 topic echo /imu/safe_action_required --once
```

`healthy` berarti sedikitnya dua sensor segar dan saling cocok. Jika tiga
sensor cocok, hasilnya rata-rata ketiganya; jika satu menyimpang atau hilang,
hasilnya rata-rata dua yang cocok. `degraded` berarti hanya satu sensor tersedia:
data tetap diterbitkan untuk percobaan dan `safe_action_required=true`.
`fault` berarti tidak ada sensor valid atau dua sensor yang tersisa bertentangan;
tidak diterbitkan pembacaan fusion baru dan safe action diminta. Ambang awal:
data dianggap stale setelah 0,5 s tanpa pesan, selisih antar gyro maksimum
0,30 rad/s, selisih akselerasi maksimum 2,0 m/s², dan perbedaan waktu sampel
maksimum 0,08 s. Ambang ini **hipotesis
awal**, perlu dituning dengan log sensor saat diam dan bergerak.

Fusion saat ini hanya menghasilkan gyro dan akselerasi. Orientasi yang dihitung
ideal oleh Gazebo sengaja tidak digunakan: MPU-6050 tidak mempunyai arah yaw
absolut. `orientation_covariance[0] = -1` menandakan orientasi tidak tersedia.
`/imu/data_fused` belum menjadi input estimator `/odom` atau SLAM. Topic
`/imu/safe_action_required` juga **belum** terhubung ke kendali motor atau rem;
ini diagnostik untuk supervisor kendali tahap berikutnya. Menekan OFF hanya
mematikan pemakaian data dalam fusion, tidak mematikan sensor Gazebo.

Untuk hardware Raspberry Pi, tiga MPU-6050 memerlukan pemisahan kanal I²C,
misalnya TCA9548A, karena pilihan alamat MPU-6050 hanya dua. Driver I²C
fisik, kalibrasi bias, keselarasan sumbu, dan uji fault hardware belum dibuat.

Sumber: [TDK MPU-6000/6050 datasheet](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Datasheet.pdf),
[TI TCA9548A datasheet](https://www.ti.com/lit/ds/symlink/tca9548a.pdf),
[ROS Imu message](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/Imu.html),
[Gazebo IMU sensor](https://gazebosim.org/docs/harmonic/sensors/).
