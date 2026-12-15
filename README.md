# KY123 — Gazebo, ROS 2, dan SLAM

Folder ini adalah lokasi kerja utama project. World Tower 2, model KY123, konfigurasi
ROS 2, gambar acuan, dan hasil generator disimpan di sini.

## Struktur

- `work/tower2_world_plan/`: generator world, kontrol keyboard, bridge ROS, SLAM.
- `WheelChairSimul/`: sumber model SDF KY123 dan world kursi roda sebelumnya.
- `references/`: denah arsitektur yang dipakai untuk audit world.
- `outputs/`: world hasil generator, preview, gambar teknik, dan peta tersimpan.

Model yang dibaca `build_combined.py` adalah
`WheelChairSimul/wheelchair_simul/models/mysella_ky123/model.sdf` dalam folder ini.
Mengubah model di `work/wheelchair_simul/` tidak otomatis mengubah world gabungan.

## Jalankan simulasi dan SLAM

Buka terminal terpisah untuk tiap perintah. Klik **Play** di Gazebo.

```bash
cd /home/akmal/Documents/SKRIPSI/software/src/WheelChair
./work/tower2_world_plan/run-with-ky123.sh
```

```bash
cd /home/akmal/Documents/SKRIPSI/software/src/WheelChair
./work/tower2_world_plan/ros_stage1/run-ros-stage1.sh
```

```bash
cd /home/akmal/Documents/SKRIPSI/software/src/WheelChair
./work/tower2_world_plan/ros_stage2/run-slam.sh
```

```bash
cd /home/akmal/Documents/SKRIPSI/software/src/WheelChair
./work/tower2_world_plan/drive-keyboard.sh
```

RViz, di terminal berikutnya:

```bash
set +u
source /opt/ros/lyrical/setup.bash
export ROS_LOG_DIR=/tmp/ky123_ros_logs
/opt/ros/lyrical/bin/rviz2 \
  -d /home/akmal/Documents/SKRIPSI/software/src/WheelChair/work/tower2_world_plan/ros_stage2/ky123_mapping.rviz \
  --ros-args -p use_sim_time:=true
```

Simpan peta sebelum menghentikan SLAM:

```bash
cd /home/akmal/Documents/SKRIPSI/software/src/WheelChair
./work/tower2_world_plan/ros_stage2/save-map.sh
```

Petunjuk rinci: `work/tower2_world_plan/README.md`,
`work/tower2_world_plan/ros_stage1/README.md`, dan
`work/tower2_world_plan/ros_stage2/README.md`.

Jika Gazebo dari project lama masih aktif, tutup sesi tersebut sebelum
menjalankan world baru karena keduanya menggunakan partisi dan nama world yang sama.
