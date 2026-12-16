# Tahap 1 — ROS 2 ↔ Gazebo KY123

Jalankan dari akar repo. Panduan lengkap ada di [`../../../docs/getting-started.md`](../../../docs/getting-started.md).

## Jalankan

Terminal A (Gazebo):

```bash
./work/tower2_world_plan/run-with-ky123.sh
```

Klik Play. Terminal B (bridge dan TF):

```bash
./work/tower2_world_plan/ros_stage1/run-ros-stage1.sh
```

Terminal C (pemeriksaan):

```bash
source /opt/ros/lyrical/setup.bash
export ROS_LOG_DIR=/tmp/ky123_ros_logs
ros2 topic list
ros2 topic echo /clock --once
ros2 topic echo /scan --once --qos-reliability best_effort --field header
ros2 topic echo /odom --once --field child_frame_id
ros2 topic echo /imu_1/raw --once --qos-reliability best_effort --field header
ros2 topic echo /imu_2/raw --once --qos-reliability best_effort --field header
ros2 topic echo /imu_3/raw --once --qos-reliability best_effort --field header
ros2 run tf2_ros tf2_echo odom lidar_link
```

Jika `ros2 topic echo` tidak menerima pesan, cek bahwa Gazebo dalam keadaan Play,
`GZ_PARTITION=tower2_ky123` pada kedua terminal, dan bahwa `gz topic -e -t
/wheelchair/scan -n 1` menghasilkan data. `ros2 topic list` hanya membuktikan
topic terdaftar, bukan bahwa datanya mengalir.

## Alur

| Gazebo | ROS 2 | Arah |
|---|---|---|
| `/clock` | `/clock` | Gazebo → ROS |
| `/wheelchair/scan` | `/scan` | Gazebo → ROS |
| `/wheelchair/odom` | `/odom_gazebo` | Gazebo → ROS |
| `/wheelchair/wheel_states` | `/wheel_states` (joint roda kiri dan kanan) | Gazebo → ROS |
| `/wheelchair/cmd_vel` | `/cmd_vel` | ROS → Gazebo |
| `/wheelchair/imu/1`, `/2`, `/3` | `/imu_1/raw`, `/imu_2/raw`, `/imu_3/raw` | Gazebo → ROS |

Konfigurasi ada di `bridge.yaml`. `frame_id: lidar_link` mengganti nama frame
scan Gazebo yang panjang (`mysella_ky123::lidar_link::front_lidar`).
`odom_tf.py` menerbitkan estimasi `/odom` dan TF dinamis `odom → base_link` dari joint roda (encoder ON) atau perintah gerak yang tiba di Gazebo (encoder OFF).
`run-ros-stage1.sh` menerbitkan TF statis `base_link → lidar_link` dengan posisi
LiDAR 0,39 m ke depan dan 0,70 m dari lantai/model frame.
Tiga IMU sementara berada di bawah dudukan: x = −0,07 m, y = −0,05/0/+0,05 m,
z = 0,34 m, masing-masing dengan TF `imu_1_link` sampai `imu_3_link`.
Penggabungan data dan panel on/off ada pada [tahap 3](../ros_stage3/README.md).

Kendali keyboard lama langsung memakai Gazebo Transport. Hindari menjalankannya
bersamaan dengan pengirim ROS `/cmd_vel`, karena keduanya mengendalikan joint
yang sama. Belum ada SLAM atau Nav2 pada tahap ini.
