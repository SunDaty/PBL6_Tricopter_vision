# src/sim_app.py
"""
Điểm chạy riêng cho môi trường MÔ PHỎNG (Laptop: Gazebo + ArduPilot SITL).
Mọi cấu hình dành riêng cho mô phỏng (HUD full có deadband, 4 luồng NCNN,
kênh tiến/lùi vx, topic camera Gazebo, cổng UDP SITL) nằm tập trung tại:
    config/simulation.yaml
"""
from typing import Any, Optional

from config_loader import load_config
from main_tracker import DroneTrackerApp


def run_simulation(
    debug: bool = False,
    debug_dir: Optional[str] = None,
    overrides: Optional[dict[str, Any]] = None,
):
    """Khởi chạy hệ thống bám mục tiêu với cấu hình mô phỏng Gazebo + SITL."""
    cfg = load_config(profile="simulation", overrides=overrides)
    app = DroneTrackerApp(config=cfg, debug=debug, debug_dir=debug_dir)
    app.run()


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Chạy riêng chế độ Mô phỏng (Gazebo + ArduPilot SITL)")
    parser.add_argument("--debug", action="store_true", help="Bật ghi log CSV và báo cáo vào logs/")
    args = parser.parse_args()
    run_simulation(debug=args.debug)
