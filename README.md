# ROS 2 UAV Mission Control System

Dự án này phát triển Máy tính điều khiển trung tâm (UAV Central Computer) cho hệ thống máy bay không người lái (UAV), tích hợp với PX4 SITL, Gazebo Harmonic và Ground Control Station (GCS) thông qua cầu nối mạng kép uXRCE-DDS và eProsima DDS Router.

---

## 1. Khởi chạy Hệ thống mô phỏng (Docker Compose)

Chạy các lệnh sau tại thư mục gốc của dự án trên máy host để build và chạy toàn bộ stack:

```bash
# 1. Dọn dẹp các container cũ (nếu có)
docker compose down

# 2. Build lại toàn bộ service
docker compose build

# 3. Khởi chạy stack mô phỏng ở chế độ chạy ngầm
docker compose up -d
```

---

## 2. Kết nối Gazebo GUI trên máy Host

Mở Gazebo GUI từ máy host để theo dõi trực quan mô hình 3D của UAV (đã được đồng bộ với mạng bridge Docker):

```bash
# Đăng ký symbolic link cho file mesh (chỉ cần chạy một lần duy nhất)
sudo mkdir -p /workspace
sudo ln -s $(pwd)/components/px4 /workspace/px4

# Khởi chạy Gazebo GUI kết nối tới container qua gateway 172.28.10.1
GZ_IP=172.28.10.1 GZ_PARTITION=simulation gz sim -g
```

---

## 3. Các lệnh trực tiếp trên PX4 SITL Shell

Để tương tác trực tiếp với firmware điều khiển bay PX4 thông qua console:

```bash
# Truy cập vào terminal của PX4 SITL container
docker exec -it px4-sitl screen -r px4 # Hoặc dùng docker attach nếu container hỗ trợ tty
# Hoặc chạy lệnh PX4 trực tiếp:
docker exec -it px4-sitl /workspace/px4/build/px4_sitl_default/bin/px4-client

# Lệnh kiểm tra trạng thái bên trong PX4 Shell:
status                            # Kiểm tra trạng thái hệ thống, tải CPU, tác vụ
commander status                  # Xem trạng thái của commander (flight mode, arm state)
uxrce_dds_client status           # Kiểm tra kết nối DDS Agent
listener vehicle_local_position   # Lắng nghe dữ liệu vị trí cục bộ của UAV (từ EKF2)

# Lệnh điều khiển bay trực tiếp từ PX4 Shell (bỏ qua máy tính UAV):
commander arm                     # Arm động cơ
commander disarm                  # Disarm động cơ
commander takeoff                 # Cất cánh
commander land                    # Hạ cánh
```

---

## 4. Các lệnh tương tác trên UAV Computer (Domain 0)

Máy tính UAV kết nối trực tiếp với PX4 thông qua mạng `px4-net` (Domain 0). Để debug hoặc gửi lệnh trực tiếp từ UAV computer:

```bash
# Truy cập vào container uav-computer
docker exec -it uav-computer bash

# Source môi trường ROS 2
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash

# Lệnh kiểm tra danh sách topic hoạt động
ros2 topic list

# Theo dõi dữ liệu Telemetry trực tiếp từ PX4
ros2 topic echo /fmu/out/vehicle_local_position   # Vị trí cục bộ
ros2 topic echo /fmu/out/battery_status           # Trạng thái pin

# Gửi lệnh trực tiếp tới Mission Manager của UAV (Domain 0)
ros2 topic pub --once /request std_msgs/msg/String "{data: 'arm'}"
ros2 topic pub --once /request std_msgs/msg/String "{data: 'takeoff'}"
```

---

## 5. Các lệnh tương tác từ GCS (Domain 10)

Bộ điều khiển mặt đất GCS kết nối qua mạng `gcs-net` ở **Domain 10**. Các lệnh được chuyển tiếp tới UAV thông qua DDS Router:

```bash
# Truy cập vào container GCS Simulator
docker exec -it gcs-simulator bash

# Source môi trường ROS 2
source /opt/ros/jazzy/setup.bash

# Theo dõi trạng thái UAV gửi về GCS (Từ topic /drone/status được định tuyến)
ros2 topic echo /drone/status

# Gửi lệnh điều khiển UAV từ GCS (Topic /request trên Domain 10)
ros2 topic pub --once /request std_msgs/msg/String "{data: 'status'}"      # Kiểm tra trạng thái UAV
ros2 topic pub --once /request std_msgs/msg/String "{data: 'arm'}"         # Arm động cơ
ros2 topic pub --once /request std_msgs/msg/String "{data: 'takeoff'}"     # Cất cánh
ros2 topic pub --once /request std_msgs/msg/String "{data: 'goto 5 5 -2'}" # Bay tới vị trí (Bắc 5m, Đông 5m, Cao 2m)
ros2 topic pub --once /request std_msgs/msg/String "{data: 'move 2 0 0'}"  # Tiến tới trước 2m
ros2 topic pub --once /request std_msgs/msg/String "{data: 'land'}"        # Hạ cánh khẩn cấp
ros2 topic pub --once /request std_msgs/msg/String "{data: 'rtl'}"         # Trở về điểm xuất phát
ros2 topic pub --once /request std_msgs/msg/String "{data: 'hold'}"        # Giữ vị trí (loiter)
```


// Cách deploy lên real:
- Cài image lên PI
sudo apt update && sudo apt upgrade -y
curl -fsSL https://get.docker.com -o get-docker.sh
sudo sh get-docker.sh
sudo usermod -aG docker $USER
newgrp docker
sudo systemctl enable docker
sudo systemctl start docker
docker --version

---