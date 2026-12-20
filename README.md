# TTHRobot — Hệ Thống Robot 4WD Tự Hành (ROS 2 Jazzy + STM32H5)

Repository tổng hợp toàn bộ mã nguồn của dự án robot di động tự hành **4WD (Skid-Steer)** gồm hai phần chính:

- **[`tthrobot/`](tthrobot/)**: Phần mềm **ROS 2 Jazzy** triển khai trên bo mạch nhúng **Radxa Rock 5C (RK3588)** (EKF, cầu nối UART STM32, SLAM Toolbox, Nav2 + STVL 3D, tuần tra đa điểm qua Foxglove, điều khiển bàn phím an toàn, và mô-đun AI phát hiện cháy trên NPU RK3588 ở *mức thử nghiệm*).
- **[`stm32h5/`](stm32h5/)**: Firmware nhúng **STM32CubeIDE + FreeRTOS** cho vi điều khiển **STM32H562RGTx** (điều khiển 4 động cơ PID 2-DOF + Feedforward, động học & odometry 4WD ICR, đọc IMU BNO055 9-DOF, Heading-Lock PID, máy trạng thái an toàn watchdog `300 ms` và giao tiếp UART4 DMA có CRC-16).

---

## Cấu Trúc Repository

```text
.
├── tthrobot/                          # Phần mềm ROS 2 Jazzy trên Radxa Rock 5C (RK3588)
│   ├── tthrobot_base/                 # Hợp nhất cảm biến EKF (robot_localization, Option 3A)
│   ├── tthrobot_bringup/              # Bringup, STM32 UART bridge, patrol_manager, teleop_wasd, fire_detector (thử nghiệm)
│   ├── tthrobot_description/          # Mô hình URDF/Xacro 4WD (base, 4 bánh, IMU, RPLIDAR C1, Astra Pro)
│   ├── tthrobot_navigation/           # SLAM Toolbox (0.02 m), Nav2 + STVL 3D, BT 2 Hz & bản đồ
│   ├── third_party/ros2_astra_camera/ # Driver ROS 2 cho camera RGB-D Orbbec Astra Pro
│   ├── docker/                        # Dockerfile, docker-compose.yaml, .env, build, dev
│   ├── install.bash                   # Cài driver Slamtec sllidar_ros2 & udev rules
│   ├── README.md                      # Hướng dẫn chi tiết triển khai phần mềm ROS 2
│   └── .md                            # Báo cáo kiến trúc & phân tích kỹ thuật chi tiết
├── stm32h5/                           # Firmware STM32H562RGTx (STM32CubeIDE + FreeRTOS)
│   ├── stm32h5.ioc                    # Cấu hình CubeMX (Timers, UART4 DMA, I2C BNO055, FDCAN1, FreeRTOS)
│   ├── Core/                          # Mã nguồn ứng dụng (app_freertos, pid_controller, kinematics_odometry, safety_fsm, uart_comm, bno055, can_comm)
│   ├── Drivers/                       # STM32H5xx HAL Driver & CMSIS
│   ├── Middlewares/                   # FreeRTOS (CMSIS-RTOS v2)
│   └── STM32H562RGTX_FLASH.ld         # Linker script Flash/RAM
├── LICENSE                            # Apache 2.0
└── README.md                          # Tài liệu tổng quan dự án (tệp này)
```

---

## Kiến Trúc Phần Cứng & Giao Tiếp Tổng Thể

| Thành phần | Thông số / Vai trò |
| :--- | :--- |
| **Máy tính nhúng (High-level)** | **Radxa Rock 5C** (ARM64, RK3588 NPU) chạy ROS 2 Jazzy trong Docker ([`tthrobot/docker/`](tthrobot/docker/)) |
| **Vi điều khiển (Low-level)** | **STM32H562RGTx** (ARM Cortex-M33, FreeRTOS) — điều khiển 4 động cơ L-Type 520 (`1:40.5`), đọc 4 encoder & IMU BNO055 ([`stm32h5/`](stm32h5/)) |
| **Giao tiếp Rock 5C ↔ STM32H5** | UART `/dev/ttyS2` ↔ `UART4` @ `115200 bps`, gói nhị phân + CRC-16 Modbus `0xA001` (`14 B` lệnh @ 50 Hz / `83 B` phản hồi @ 200 Hz) |
| **LiDAR 2D** | **Slamtec RPLIDAR C1** (`sllidar_ros2`) cho SLAM 2D, AMCL và `collision_monitor` |
| **Camera RGB-D** | **Orbbec Astra Pro** (`third_party/ros2_astra_camera`) cấp `PointCloud2` cho STVL 3D và ảnh RGB/Depth cho mô-đun phát hiện cháy thử nghiệm |
| **Giám sát & Điều khiển** | **Foxglove Studio** qua `foxglove_bridge` (`:8765`), tuần tra đa điểm (`patrol_manager.py`) & `teleop_wasd.py` |

---

## 1. Phần Mềm ROS 2 (`tthrobot/`)

Xem hướng dẫn đầy đủ tại [`tthrobot/README.md`](tthrobot/README.md) và báo cáo kiến trúc chi tiết tại [`tthrobot/.md`](tthrobot/.md).

### Chạy nhanh bằng Docker trên Radxa Rock 5C

```bash
# Cài luật udev cho RPLIDAR C1 trên host (1 lần)
bash tthrobot/install.bash --udev-only

# Build Docker image tthrobot:hardware
cd tthrobot/docker
./build

# Khởi chạy phần cứng robot (STM32 bridge, EKF, URDF, RPLIDAR C1, Astra Pro)
docker compose up bringup

# Mở Foxglove Bridge (ws://<IP_ROBOT>:8765)
docker compose up foxglove

# Lập bản đồ SLAM / Lưu bản đồ / Dẫn đường tự hành + Tuần tra
docker compose up slam
docker compose run --rm save-map
docker compose up navigate
```

### AI Phát Hiện Cháy Trên RK3588 NPU *(Mức thử nghiệm)*

Mô-đun [`tthrobot/tthrobot_bringup/scripts/fire_detector.py`](tthrobot/tthrobot_bringup/scripts/fire_detector.py) + [`tthrobot/tthrobot_bringup/fire_rknn/`](tthrobot/tthrobot_bringup/fire_rknn/) chạy mô hình YOLOv8n FP16 trên NPU RK3588 qua `ctypes` (`librknnrt.so`) hiện dừng lại ở **mức thử nghiệm (experimental)** để kiểm chứng pipeline suy luận và hiển thị cảnh báo/marker lên Foxglove. Service chạy độc lập và mặc định tắt tự động can thiệp tuần tra (`stop_patrol_on_fire:=false`):

```bash
cd tthrobot/docker
docker compose up fire_detector
```

---

## 2. Firmware Vi Điều Khiển (`stm32h5/`)

Dự án **STM32CubeIDE** cho vi điều khiển **STM32H562RGTx** sử dụng **FreeRTOS (CMSIS-RTOS v2)** với 4 task chính trong [`stm32h5/Core/Src/app_freertos.c`](stm32h5/Core/Src/app_freertos.c):

| Mô-đun | Tệp nguồn | Chức năng |
| :--- | :--- | :--- |
| **FreeRTOS Tasks** | [`stm32h5/Core/Src/app_freertos.c`](stm32h5/Core/Src/app_freertos.c) | Điều phối `ControlTask` (100 Hz), `SafetyTask`, `CommTask`, `ImuTask`; lọc EMA, làm mượt gia tốc, bù deadband PWM, kẹp gai encoder & Heading-Lock PID |
| **PID 2-DOF** | [`stm32h5/Core/Src/pid_controller.c`](stm32h5/Core/Src/pid_controller.c) | Điều khiển vận tốc 4 bánh có Feedforward `Kv` và anti-windup clamping |
| **Động học & Odometry** | [`stm32h5/Core/Src/kinematics_odometry.c`](stm32h5/Core/Src/kinematics_odometry.c) | Động học nghịch & odometry 4WD skid-steer mô hình ICR (`r = 0.0325 m`, `b_geo = 0.150 m`, `b_eff = 0.190 m`, `1782 ticks/vòng`) |
| **Giao tiếp UART4 DMA** | [`stm32h5/Core/Src/uart_comm.c`](stm32h5/Core/Src/uart_comm.c) | Nhận `14 B` / gửi `83 B` kèm CRC-16 Modbus (`0xA001`) đồng bộ với `stm32_serial_bridge.py` |
| **IMU BNO055** | [`stm32h5/Core/Src/bno055.c`](stm32h5/Core/Src/bno055.c), [`bno055_stm32.c`](stm32h5/Core/Src/bno055_stm32.c) | Đọc dữ liệu 9-DOF (Euler, Gyro, Accel) qua I2C và báo trạng thái `imu_status` |
| **An toàn (Safety FSM)** | [`stm32h5/Core/Src/safety_fsm.c`](stm32h5/Core/Src/safety_fsm.c) | Quản lý `INIT / READY / RUNNING / FAULT_STOP`, tự ngắt PWM khi mất lệnh quá `300 ms` |
| **FDCAN1 (dự phòng)** | [`stm32h5/Core/Src/can_comm.c`](stm32h5/Core/Src/can_comm.c) | Giao tiếp CAN-FD (`0x100` / `0x200`), hiện tạm tắt để ưu tiên 100% UART4 |

### Build & Nạp Firmware

1. Mở **STM32CubeIDE** → `File` → `Open Projects from File System...` → chọn thư mục [`stm32h5/`](stm32h5/).
2. Build cấu hình `Debug` hoặc `Release` và nạp xuống bo mạch **STM32H562RGTx** qua ST-LINK ([`stm32h5 Debug.launch`](stm32h5/stm32h5%20Debug.launch)).
3. Kết nối `UART4` trên STM32H5 với `/dev/ttyS2` trên Radxa Rock 5C (`115200 bps`, 8N1).

---

## Giấy Phép

Xem chi tiết tại [`LICENSE`](LICENSE) (Apache 2.0).
