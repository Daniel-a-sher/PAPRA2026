#!/usr/bin/env python3
"""
Warehouse Cube Picker - Main Entry Point

Usage:
  # Test without base (detection + arm only)
  python3 -m warehouse_robot.main --model v1.pt --picamera --no-base
  
  # Test without arm (detection only)
  python3 -m warehouse_robot.main --model v1.pt --picamera --no-arm
  
  # Test without any hardware (detection simulation)
  python3 -m warehouse_robot.main --model v1.pt --picamera --no-base --no-arm
  
  # Full operation
  python3 -m warehouse_robot.main --model v1.pt --picamera --use-base --base-port /dev/ttyUSB0
"""

import sys
import argparse
import traceback

from warehouse_robot.config import Config
from warehouse_robot.robot.state_machine import WarehouseRobot


def parse_resolution(res_str: str):
    """Parse WxH resolution string."""
    try:
        w, h = res_str.lower().split("x")
        return int(w), int(h)
    except:
        raise ValueError("Resolution must be WIDTHxHEIGHT, e.g. 640x480")


def main():
    parser = argparse.ArgumentParser(
        description="Warehouse Cube Picker Robot",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Test mode (no hardware required)
  python3 -m warehouse_robot.main --model v1.pt --picamera --no-base --no-arm
  
  # Detection + arm only
  python3 -m warehouse_robot.main --model v1.pt --picamera --no-base
  
  # Full robot
  python3 -m warehouse_robot.main --model v1.pt --picamera --use-base
        """
    )
    
    # Model
    parser.add_argument("--model", required=True, help="Path to YOLO model file, e.g. v1.pt")
    
    # Camera
    parser.add_argument("--camera-source", choices=["picamera", "usb"], default="picamera",
                       help="Camera type (default: picamera)")
    parser.add_argument("--camera-index", type=int, default=0, help="USB camera index")
    parser.add_argument("--resolution", default="640x480", help="Camera resolution WxH")
    
    # Detection
    parser.add_argument("--confidence", type=float, default=0.5, help="Detection confidence threshold")
    parser.add_argument("--frames", type=int, default=10, help="Frames to capture per scan")
    parser.add_argument("--retries", type=int, default=3, help="Max station validation retries")
    
    # Arm
    parser.add_argument("--arm-port", default="/dev/ttyACM0", help="Arm serial port")
    parser.add_argument("--arm-baud", type=int, default=1000000, help="Arm baud rate")
    parser.add_argument("--no-arm", action="store_true", help="Run without arm (detection only)")
    
    # Base
    parser.add_argument("--use-base", action="store_true", help="Enable mobile base")
    parser.add_argument("--no-base", action="store_true", help="Run without mobile base (default)")
    parser.add_argument("--base-port", default="/dev/ttyUSB0", help="Mobile base serial port")
    parser.add_argument("--base-baud", type=int, default=1000000, help="Base baud rate")
    parser.add_argument("--station-time", type=float, default=2.0, help="Seconds to move between stations")
    parser.add_argument("--return-time", type=float, default=6.0, help="Seconds to return home")
    
    args = parser.parse_args()
    
    # Determine base usage
    use_base = args.use_base and not args.no_base
    use_arm = not args.no_arm
    
    print("""
╔══════════════════════════════════════════════╗
║      WAREHOUSE CUBE PICKER ROBOT            ║
║        YOLO + MOBILE BASE + ARM             ║
║                                              ║
║      Press 'q' during operation to stop      ║
╚══════════════════════════════════════════════╝
""")
    
    # Build configuration
    config = Config(
        # Camera settings
        CAMERA_SOURCE=args.camera_source,
        CAMERA_INDEX=args.camera_index,
        CAMERA_RESOLUTION=parse_resolution(args.resolution),
        
        # Detection settings
        YOLO_MODEL_PATH=args.model,
        DETECTION_CONFIDENCE=args.confidence,
        DETECTION_FRAMES=args.frames,
        MAX_RETRIES=args.retries,
        
        # Arm settings
        ARM_PORT=args.arm_port,
        ARM_BAUD=args.arm_baud,
        USE_ARM=use_arm,
        
        # Base settings
        BASE_PORT=args.base_port,
        BASE_BAUD=args.base_baud,
        USE_MOBILE_BASE=use_base,
        BASE_STATION_TRAVEL_TIME_S=args.station_time,
        BASE_RETURN_HOME_TIME_S=args.return_time,
    )
    
    print(f"\nConfiguration:")
    print(f"  Camera: {config.CAMERA_SOURCE} ({config.CAMERA_RESOLUTION[0]}x{config.CAMERA_RESOLUTION[1]})")
    print(f"  Model: {config.YOLO_MODEL_PATH}")
    print(f"  Confidence: {config.DETECTION_CONFIDENCE}")
    print(f"  Frames per scan: {config.DETECTION_FRAMES}")
    print(f"  Arm: {'Enabled' if config.USE_ARM else 'DISABLED'} ({config.ARM_PORT})")
    print(f"  Mobile Base: {'Enabled' if config.USE_MOBILE_BASE else 'DISABLED'} ({config.BASE_PORT})")
    
    if not config.USE_ARM and not config.USE_MOBILE_BASE:
        print(f"\n  [TEST MODE] No hardware required - detection only")
    elif not config.USE_MOBILE_BASE:
        print(f"\n  [SEMI-TEST MODE] Arm only - no mobile base")
    
    # Create and run robot
    robot = WarehouseRobot(config)
    
    try:
        robot.run()
    except KeyboardInterrupt:
        print("\n\n[!] Interrupted by user")
        try:
            if config.USE_MOBILE_BASE:
                robot.base.emergency_stop()
        except:
            pass
        robot._cleanup()
    except Exception as e:
        print(f"\n[FATAL ERROR] {e}")
        traceback.print_exc()
        try:
            if config.USE_MOBILE_BASE and hasattr(robot, 'base'):
                robot.base.emergency_stop()
        except:
            pass
        try:
            robot._cleanup()
        except:
            pass
        sys.exit(1)


if __name__ == "__main__":
    main()