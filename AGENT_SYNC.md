# Ghi chú đồng bộ: Raspberry Pi 5 (Thực tế) ↔ Laptop (Mô phỏng)

Tài liệu ngắn gọn tóm tắt các ràng buộc kỹ thuật khi phát triển song song trên 2 môi trường để thay đổi ở máy này không làm ảnh hưởng máy kia.

---

## 1. So sánh 2 môi trường chạy

| Thành phần | Thực tế (`--real`) | Mô phỏng (`--sim`) |
|---|---|---|
| **Cấu hình** | `config/raspberry_pi.yaml` (`src/real_app.py`) | `config/simulation.yaml` (`src/sim_app.py`) |
| **Camera** | `PiCameraV3` (CSI, 640×480 @ 20 FPS, `hfov: 66°`, xoay 180°, khóa nét `0.3D`) | `GazeboCamera` (`/camera/image_raw`, 30 FPS, `hfov: 80°`) |
| **MAVLink** | Pixhawk 6C UART `/dev/ttyAMA0 @ 921600` | ArduPilot SITL UDP `udpin:0.0.0.0:14550` |
| **Hiển thị** | Headless + Flask Web (`:5000`, `hud_mode: minimal`) | Cửa sổ OpenCV GUI (`hud_mode: full`) |

---

## 2. Nguyên tắc bắt buộc khi sửa mã nguồn

1. **Giữ cấu hình chống sụt áp cho RPi 5:** Không thay đổi `cv2.setNumThreads(1)`, `ncnn_threads: 2`, `hud_mode: minimal`, và cơ chế chỉ nén JPEG khi có trình duyệt kết nối trong `web_server.py`. Tối ưu cho máy mạnh chỉ ghi đè trong `config/simulation.yaml`.
2. **Giữ lazy-import thư viện phần cứng:** `picamera2` chỉ import trong `PiCameraV3.start()`, `gz.transport13` chỉ import trong `GazeboCamera.start()` để Laptop và RPi 5 dùng chung repo không xung đột thư viện.
3. **An toàn trục tiến/lùi (`vx`):** Giữ `min_vx: 0`, `max_vx: 0` trong `common.yaml` và `raspberry_pi.yaml` khi chưa kiểm thử bay thật trục Pitch.
4. **Kiểm thử trước khi push:** Chạy pass đủ 5 tệp trong `tests/` (`test_ego_motion.py`, `test_bytetrack_ego.py`, `test_tracker_states.py`, `sim_yaw_loop.py`, `test_sim_fixes.py`).

---

## 3. Mốc đo nền RPi 5 & Việc tiếp theo

- **Mốc đo mặt đất trên RPi 5 (NCNN 640, 2 luồng):** `Infer ≈ 11.7 FPS` (`~85.8 ms`), `Capture→cmd ≈ 123.6 ms` (overhead điều khiển + MAVLink `0.21 ms`), `0` lần đổi ID, `5` lần `RE-ACQ`, `throttled=0x0`.
- **Cần đo bổ sung:**
  - Chạy kịch bản Step Test trên **Gazebo SITL** (`--sim --debug`) để ghi nhận `E2E`, `Rise time`, `Settling time`, `Overshoot`.
  - Bay thật Step Test trên **RPi 5 + Pixhawk 6C** (`--real --debug`, kết thúc bằng `Ctrl+C` trước khi ngắt pin) để đối chiếu thực tế với mô phỏng.
  - Chạy `tools/read_fc_yaw_params.py` trên Pixhawk 6C nếu cần tinh chỉnh thêm PID Yaw của mạch bay.
