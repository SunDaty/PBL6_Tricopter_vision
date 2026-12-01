# src/real_app.py
"""
Điểm chạy riêng cho phần cứng THỰC TẾ (Raspberry Pi 5 + Camera Module v3 + Pixhawk 6C).
Mọi cấu hình chống sụt áp và vận hành thực tế (PiCameraV3, HUD minimal, 2 luồng NCNN,
headless + Flask Web Stream, UART /dev/ttyAMA0 @ 921600) nằm tập trung tại:
    config/raspberry_pi.yaml
"""
from typing import Any, Optional

from config_loader import load_config
from main_tracker import DroneTrackerApp


def run_real(
    debug: bool = False,
    debug_dir: Optional[str] = None,
    overrides: Optional[dict[str, Any]] = None,
):
    """Khởi chạy hệ thống bám mục tiêu trên phần cứng thực tế Raspberry Pi 5 + Pixhawk 6C."""
    cfg = load_config(profile="raspberry_pi", overrides=overrides)
    app = DroneTrackerApp(config=cfg, debug=debug, debug_dir=debug_dir)
    app.run()


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Chạy riêng chế độ Thực tế (Raspberry Pi 5 + Pixhawk 6C)")
    parser.add_argument("--debug", action="store_true", help="Bật ghi log CSV và báo cáo vào logs/")
    args = parser.parse_args()
    run_real(debug=args.debug)
