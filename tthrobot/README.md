# tthrobot

Hệ thống phần mềm **ROS 2 Jazzy** cho robot di động tự hành **4WD** triển khai trên bo mạch nhúng **Radxa Rock 5C (RK3588)**, phát triển từ nền tảng [linorobot2](https://github.com/linorobot/linorobot2) và tùy chỉnh chuyên biệt cho phần cứng thực tế: **STM32** (UART nhị phân), **IMU BNO055**, **LiDAR 2D Slamtec RPLIDAR C1**, **camera RGB-D Orbbec Astra Pro** và mô-đun **AI phát hiện cháy (mức thử nghiệm)** dùng **YOLOv8n chạy trên NPU RK3588**.

> Xem báo cáo kiến trúc chi tiết từng gói, giao thức UART, cấu hình Nav2/STVL và lưu ý kỹ thuật tại [`.md`](.md).

---

## Phần Cứng & Tính Năng Chính

| Thành phần | Thông số / Cấu hình hiện tại |
| :--- | :--- |
| **Máy tính nhúng** | Radxa Rock 5C (ARM64, Rockchip RK3588 NPU 3 nhân `0_1_2`) |
| **Khung xe 4WD** | `250 × 160 × 65 mm`, bánh xe Ø `65 mm`, khoảng cách trục `150 × 150 mm` |
| **Vi điều khiển & IMU** | **STM32H562RGTx** (`../stm32h5/`, FreeRTOS) + 4 encoder + BNO055 qua UART `/dev/ttyS2` @ `115200` |
| **LiDAR 2D** | Slamtec **RPLIDAR C1** (`sllidar_ros2`, tự nhận `/dev/rplidar` → `CP210*` → `/dev/ttyUSB0`) |
| **Camera RGB-D** | **Orbbec Astra Pro** (`third_party/ros2_astra_camera`, 320×240 depth @ 30 FPS, color @ 15 FPS) |
| **Giám sát & Điều khiển** | **Foxglove Studio** qua `foxglove_bridge` (port `8765`) & bàn phím `teleop_wasd.py` |

### Tính năng tích hợp

- **Hợp nhất cảm biến EKF (`tthrobot_base`):** `robot_localization` chạy 50 Hz, kết hợp vận tốc bánh xe (`/odom/unfiltered`) và vận tốc góc IMU (`/imu/data`) theo cơ chế dự phòng **Option 3A** (tự động fallback sang `vyaw` encoder nếu IMU mất tín hiệu/NaN).
- **Cầu nối STM32 an toàn (`tthrobot_bringup/scripts/stm32_serial_bridge.py`):** Giao thức nhị phân có CRC-16 Modbus (`14 B` TX @ 50 Hz / `83 B` RX @ 200 Hz), khóa chuyển động khi mất UART RX quá `0.50 s`, lọc nhiễu bias gyro khi đứng yên và gửi lệnh dừng khẩn cấp khi tắt node. (Firmware tương ứng nằm ở thư mục ngang cấp [`../stm32h5/`](../stm32h5/).)
- **Lập bản đồ SLAM & Dẫn đường tự hành Nav2 (`tthrobot_navigation`):**
  - `slam_toolbox` độ phân giải cao `0.02 m/pixel`, tự tắt auto-stop của `collision_monitor` khi lái thủ công tạo bản đồ.
  - `Nav2` dùng `RotationShimController` + `RegulatedPurePursuitController`, Behavior Tree replan `2 Hz`, và lớp vật cản 3D **STVL (`SpatioTemporalVoxelLayer`)** từ point cloud Astra Pro (`/camera/depth/points`).
- **Tuần tra đa điểm (`patrol_manager.py`):** Tích hợp trực tiếp với Foxglove (`/clicked_point`, `/patrol/*` services & topics, lưu/tải `waypoints.json`, tự nhường quyền khi người dùng gửi `/goal_pose` thủ công).
- **Phát hiện cháy trên NPU — *Mức thử nghiệm* (`fire_detector.py` & `fire_rknn/`):** Mô-đun thử nghiệm chạy `fire_yolov8n_320_rk3588_fp16.rknn` qua wrapper `ctypes` thuần Python cho `librknnrt.so` (tương thích Python 3.12 / ROS 2 Jazzy), hỗ trợ xác nhận theo cửa sổ trượt, ước lượng khoảng cách và hiển thị marker 3D lên frame `map` (`/fire/markers`). Hiện chạy độc lập để kiểm chứng pipeline trên NPU và mặc định tắt tự động dừng tuần tra (`stop_patrol_on_fire:=false`).
- **Điều khiển bàn phím an toàn (`teleop_wasd.py`):** Phát lệnh vào `cmd_vel_smoothed` (đi qua `collision_monitor -> /cmd_vel`), hỗ trợ tự dừng nhả phím 2 giai đoạn (`0.65 s` / `0.20 s`).

---

## Cấu Trúc Thư Mục Dự Án

```text
tthrobot/
├── tthrobot_base/                 # Cấu hình hợp nhất cảm biến EKF (config/ekf.yaml)
├── tthrobot_bringup/              # Khởi chạy robot, cảm biến, STM32, tuần tra & phát hiện cháy (thử nghiệm)
│   ├── fire_rknn/                 # [Thử nghiệm] Runtime NPU RK3588 (librknnrt.so, model YOLOv8n .rknn, ctypes/postprocess)
│   ├── launch/                    # bringup, default_robot, sensors, lasers, fire_detector
│   ├── scripts/                   # stm32_serial_bridge.py, patrol_manager.py, fire_detector.py, teleop_wasd.py
│   └── test/                      # Unit/safety tests (test_fire_detector, test_patrol_manager, test_safety_fixes)
├── tthrobot_description/          # Mô hình URDF/Xacro 4WD (base, wheel, imu, laser, astra_camera)
├── tthrobot_navigation/           # SLAM Toolbox, Nav2 + STVL, BT 2 Hz và bản đồ (maps/map.yaml, map.png)
├── third_party/
│   └── ros2_astra_camera/         # Driver ROS 2 cho camera Orbbec Astra (astra_camera, astra_camera_msgs)
├── docker/                        # Dockerfile, docker-compose.yaml, .env, entrypoint.sh, build, dev
├── install.bash                   # Script cài đặt driver Slamtec sllidar_ros2 & udev rules
├── README.md                      # Tài liệu giới thiệu & hướng dẫn sử dụng nhanh
└── .md                            # Báo cáo kiến trúc & phân tích kỹ thuật chi tiết
```

---

## Hướng Dẫn Triển Khai Nhanh (Docker — Khuyến Nghị)

Cấu hình mặc định nằm tại [`docker/.env`](docker/.env):

```env
DOCKER_ROS_DISTRO=jazzy
BASE_IMAGE=hardware
ROBOT_BASE=4wd
LASER_SENSOR=c1
DEPTH_SENSOR=astra
BASE_SERIAL_PORT=/dev/ttyS2
ODOM_TOPIC=/odom
ROS_DOMAIN_ID=0
```

### 1. Cài luật udev trên máy chủ (chạy 1 lần) & Build Docker image

```bash
# Cài luật udev cho RPLIDAR C1 trên host (nếu cần)
bash install.bash --udev-only

# Build image tthrobot:hardware
cd docker
./build
```

### 2. Khởi chạy robot và trực quan hóa Foxglove

```bash
cd docker

# Terminal 1: Khởi chạy phần cứng robot (STM32 bridge, EKF, URDF, RPLIDAR C1, Astra Pro)
docker compose up bringup

# Terminal 2: Mở cầu nối Foxglove Studio (kết nối ws://<IP_ROBOT>:8765)
docker compose up foxglove
```

### 3. Tạo bản đồ (SLAM) & Lưu bản đồ

```bash
cd docker

# Khởi chạy SLAM Toolbox + Nav2 (collision_monitor auto-stop mặc định tắt khi SLAM)
docker compose up slam

# Điều khiển robot quét bản đồ (trong container dev hoặc bringup)
./dev
ros2 run tthrobot_bringup teleop_wasd.py

# Lưu bản đồ ra tthrobot_navigation/maps/map.png & map.yaml
docker compose run --rm save-map
```

### 4. Dẫn đường tự hành & Tuần tra đa điểm

```bash
cd docker

# Chạy Nav2 + AMCL + STVL + patrol_manager (mặc định dùng maps/map.yaml)
docker compose up navigate

# Hoặc chỉ định bản đồ khác (tên file không kèm .yaml trong tthrobot_navigation/maps/)
MAP=map docker compose up navigate
```

**Điều khiển tuần tra (`patrol_manager`):**

- Trên Foxglove: dùng công cụ **Publish Point** (`/clicked_point`) để chấm danh sách waypoint trên bản đồ.
- Gọi service `std_srvs/Trigger` hoặc gửi chuỗi vào topic `/patrol/command`:
  - `/patrol/start` (`start`) — chạy tuần tra 1 vòng
  - `/patrol/start_loop` (`loop` / `start_loop`) — chạy lặp vô hạn
  - `/patrol/stop` (`stop`) — dừng tuần tra
  - `/patrol/add_current_pose` (`add_here`) — thêm vị trí hiện tại của robot
  - `/patrol/undo` (`undo`) / `/patrol/clear` (`clear`) — xóa điểm cuối / xóa toàn bộ
  - `/patrol/save` (`save`) / `/patrol/load` (`load`) — lưu/nạp `tthrobot_navigation/maps/waypoints.json`
- Theo dõi trạng thái trên `/patrol/status`, `/patrol/markers`, `/patrol/path`.

### 5. Phát hiện cháy trên RK3588 NPU *(Mức thử nghiệm)*

> **Lưu ý:** Tính năng AI phát hiện cháy hiện mới dừng lại ở **mức thử nghiệm (experimental)** nhằm kiểm chứng pipeline suy luận RKNN trên NPU RK3588 và hiển thị cảnh báo lên Foxglove. Service này chạy tách biệt với `bringup`/`navigate`, mặc định không tự can thiệp điều khiển (`stop_patrol_on_fire:=false`), và cần tiếp tục tinh chỉnh tập dữ liệu/ngưỡng tin cậy trước khi dùng cho mục đích cảnh báo thực tế.

```bash
cd docker
docker compose up fire_detector
```

Hoặc chạy thủ công với tham số tùy chỉnh để thử nghiệm:

```bash
ros2 launch tthrobot_bringup fire_detector.launch.py \
  conf_thres:=0.12 confirm_window:=3 confirm_hits:=1 \
  core_mask:=0_1_2 stop_patrol_on_fire:=false
```

Các topic đầu ra cho Foxglove:
- `/fire/image_annotated/compressed` (ảnh JPEG có bounding box, khoảng cách & thanh HUD)
- `/fire/detected` (`std_msgs/Bool`)
- `/fire/alert` (`std_msgs/String`)
- `/fire/markers` (`visualization_msgs/MarkerArray` — vị trí 3D đám cháy trên frame `map`)

---

## Cài Đặt Trực Tiếp Trên Host (Không Dùng Docker)

Yêu cầu đã cài và source **ROS 2 Jazzy** (`/opt/ros/jazzy/setup.bash`) cùng các thư viện hệ thống cho Astra Pro và `ros-jazzy-spatio-temporal-voxel-layer` (xem danh sách gói `apt` trong [`docker/Dockerfile`](docker/Dockerfile)).

```bash
source /opt/ros/jazzy/setup.bash
bash install.bash --base 4wd --laser c1 --workspace ~/tthrobot_ws
```

Thiết lập biến môi trường trước khi chạy launch files:

```bash
export TTHROBOT_BASE=4wd
export TTHROBOT_LASER_SENSOR=c1
export TTHROBOT_DEPTH_SENSOR=astra
source ~/tthrobot_ws/install/setup.bash
```

---

## Chạy Kiểm Thử Tự Động

Các bài kiểm thử logic an toàn, tuần tra và pipeline phát hiện cháy nằm trong [`tthrobot_bringup/test/`](tthrobot_bringup/test/):

```bash
# Chạy trong container dev (hoặc môi trường đã source ROS 2 Jazzy)
pytest tthrobot_bringup/test/test_safety_fixes.py
python3 -m unittest tthrobot_bringup/test/test_patrol_manager.py
python3 -m unittest tthrobot_bringup/test/test_fire_detector.py
```

---

## Tham Khảo & Giấy Phép

- Báo cáo kỹ thuật chi tiết: [`.md`](.md)
- Driver camera Orbbec Astra: [`third_party/ros2_astra_camera/README.MD`](third_party/ros2_astra_camera/README.MD)
- Giấy phép mã nguồn: [`LICENSE`](LICENSE) (Apache 2.0)
