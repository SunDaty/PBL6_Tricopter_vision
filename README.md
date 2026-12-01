# Tricopter Person Detection & Tracking

Hệ thống thị giác máy tính thời gian thực giúp **UAV Tricopter (ArduPilot / Pixhawk 6C)** tự động nhận diện và bám theo mục tiêu người, dùng chung một lõi mã nguồn cho cả **mô phỏng (Gazebo + SITL)** và **bay thực tế (Raspberry Pi 5 + Camera Module v3)**.

---

## Điểm nổi bật kỹ thuật

- **Suy luận tối ưu cho thiết bị nhúng:** Chạy **YOLOv8n NCNN (`FP16`, `lightmode`)** trực tiếp trên CPU Raspberry Pi 5, giới hạn luồng (`ncnn_threads: 2`, `cv2.setNumThreads(1)`) chống sụt áp (anti-brownout).
- **Tracking bền vững khi UAV quay:** Kết hợp **ByteTrack** (`conf: 0.20`, `act: 0.45`) với **bù chuyển động góc quay camera (*Ego-Motion Compensation*)** từ telemetry MAVLink `ATTITUDE` 50 Hz và cơ chế **tự bắt lại mục tiêu (*Re-Acquisition*)** dựa trên phương vị thế giới + histogram màu áo HSV.
- **Điều khiển bám mượt & an toàn:**
  - Máy trạng thái 4 chế độ: `IDLE → TRACK → COAST → SEARCH_HOLD`.
  - Bù độ trễ đường ống bằng telemetry yaw tức thời, vùng chết có độ trễ (*Hysteresis Deadband*: `±15 / ±26 px`) và giới hạn gia tốc (*Slew-Rate Limiter*).
  - Đọc `HEARTBEAT` từ mạch bay để giám sát trạng thái `ARMED / GUIDED` và dừng phanh an toàn khi thoát.
- **Tách biệt sạch Sim-to-Real:** Cấu hình phân tầng bằng YAML (`config/`), lazy-import thư viện phần cứng (`picamera2` / `gz.transport13`), hỗ trợ cả cửa sổ OpenCV (Laptop) và **Flask MJPEG Web Dashboard** (RPi 5 headless).
- **Đo đạc & kiểm thử tự động:** Chế độ `--debug` tự xuất `frames.csv`, `steps.csv`, `report.txt` (FPS, độ trễ E2E qua `TIMESYNC`, Yaw step response) kèm bộ 5 test hồi quy không cần phần cứng.

---

## Kiến trúc hệ thống

```mermaid
flowchart LR
    Cam["Camera<br/>(PiCameraV3 / Gazebo)"] --> Det["YOLOv8n NCNN<br/>+ Ego-Motion ByteTrack"]
    Det --> Trk["TargetTracker<br/>(FSM + Re-Acq + Yaw/Vx)"]
    Trk --> Mav["MAVLinkClient<br/>(Pixhawk 6C / SITL)"]
    Mav -. "ATTITUDE 50Hz & HEARTBEAT" .-> Ego["YawHistory<br/>& Safety Guard"]
    Ego -.-> Det
    Ego -.-> Trk
    Trk --> UI["OpenCV HUD /<br/>Flask Web Stream"]
```

---

## Cấu trúc dự án

```text
pbl6_tricopter_vision/
├── main.py                         # Điểm khởi chạy chính (--sim | --real | --debug)
├── config/
│   ├── common.yaml                 # Tham số nền dùng chung (detector, tracker, telemetry)
│   ├── simulation.yaml             # Cấu hình Gazebo + ArduPilot SITL (Laptop)
│   ├── raspberry_pi.yaml           # Cấu hình phần cứng RPi 5 + Pixhawk 6C
│   └── mock.yaml                   # Cấu hình chạy thử không cần phần cứng
├── models/
│   ├── yolov8n.pt                  # Trọng số gốc PyTorch
│   └── yolov8n_ncnn_model/         # Trọng số NCNN triển khai thực tế
├── src/
│   ├── sim_app.py                  # Trình khởi chạy chế độ mô phỏng
│   ├── real_app.py                 # Trình khởi chạy chế độ phần cứng thật
│   ├── main_tracker.py             # Vòng lặp điều phối chính (DroneTrackerApp)
│   ├── config_loader.py            # Nạp và gộp YAML phân tầng + CLI
│   ├── camera.py                   # PiCameraV3, GazeboCamera, MockCamera (lazy import)
│   ├── detector.py                 # YOLOv8n NCNN + ByteTrack bù ego-motion
│   ├── ego_motion.py               # YawHistory 50Hz & phép chiếu góc phương vị
│   ├── tracker.py                  # FSM bám mục tiêu, Re-Acquisition, điều khiển Yaw/Vx
│   ├── controller.py               # PID, HysteresisDeadband, SlewRateLimiter
│   ├── mavlink_client.py           # MAVLink (guided_vel, guided_nogps, rc_override)
│   ├── visualizer.py               # HUD (minimal / full / off)
│   ├── web_server.py               # Flask MJPEG stream + click chọn mục tiêu trên Web
│   └── metrics.py                  # Đo FPS, E2E latency, TIMESYNC, Yaw step response
├── tests/                          # 5 bộ test đơn vị & mô phỏng vòng kín
├── tools/
│   └── read_fc_yaw_params.py       # Đọc (read-only) tham số trục Yaw trên Pixhawk 6C
├── AGENT_SYNC.md                   # Ghi chú đồng bộ giữa môi trường RPi 5 & Laptop
└── requirements.txt
```

---

## Cài đặt & Sử dụng

### 1. Cài đặt thư viện
```bash
pip install -r requirements.txt
```
> Trên **Raspberry Pi 5**, cài thêm `picamera2` qua gói hệ thống: `sudo apt install -y python3-picamera2` (nếu dùng virtualenv, tạo với cờ `--system-site-packages`).

### 2. Khởi chạy hệ thống
```bash
# Chạy mô phỏng Gazebo + ArduPilot SITL (cửa sổ OpenCV GUI, HUD đầy đủ)
python3 main.py --sim
python3 main.py --sim --debug

# Chạy thực tế trên Raspberry Pi 5 + Pixhawk 6C (Headless + Flask Web port 5000)
python3 main.py --real
python3 main.py --real --debug

# Chạy thử nhanh không cần Gazebo hay phần cứng thật
python3 main.py --profile mock --gui --hud-mode full --dry-run-mavlink
```

### 3. Thao tác vận hành
- **Chọn mục tiêu:** Click chuột trái vào người trên cửa sổ OpenCV (mô phỏng) hoặc trên giao diện web `http://<IP_RPi>:5000` (thực tế).
- **Dừng an toàn:** Nhấn phím `q` (GUI) hoặc `Ctrl + C` 1 lần — hệ thống tự gửi lệnh dừng Hover và xuất báo cáo đầy đủ vào `logs/<timestamp>/` (khi bật `--debug`).

---

## Cấu hình nhanh (`config/`)

| Tệp cấu hình | Mục đích | Điểm khác biệt chính |
|---|---|---|
| `common.yaml` | Tham số nền dùng chung | `conf_thresh: 0.20`, `Hysteresis 15/26 px`, `max_yaw_rate: 20°/s`, `ATTITUDE 50 Hz` |
| `simulation.yaml` | Laptop (Gazebo + SITL) | `hfov: 80°`, `ncnn_threads: 4`, `target_fps: 30`, `hud_mode: full`, UDP `:14550` |
| `raspberry_pi.yaml` | RPi 5 + Pixhawk 6C | `hfov: 66°`, `ncnn_threads: 2`, `rotate_180: true`, `af_mode: manual (0.3D)`, `hud_mode: minimal`, UART `/dev/ttyAMA0 @ 921600`, Web `:5000` |
| `mock.yaml` | Chạy thử offline | `MockCamera` + `dry_run: true` |

> **Lưu ý an toàn:** Cả `common.yaml` và `raspberry_pi.yaml` mặc định đặt `min_vx: 0`, `max_vx: 0` để khóa chuyển động tiến/lùi khi kiểm thử trục Yaw. Chỉ mở `vx` trong `simulation.yaml` hoặc khi đã kiểm tra ổn định trên thực tế.

---

## Kiểm thử & Công cụ

Chạy toàn bộ bộ kiểm thử thuật toán và hồi quy (không cần phần cứng):
```bash
python3 tests/test_ego_motion.py
python3 tests/test_bytetrack_ego.py
python3 tests/test_tracker_states.py
python3 tests/sim_yaw_loop.py
python3 tests/test_sim_fixes.py
```

Đọc nhanh tham số trục Yaw trên Pixhawk 6C (chế độ chỉ đọc):
```bash
python3 tools/read_fc_yaw_params.py
```
