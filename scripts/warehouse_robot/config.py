from dataclasses import dataclass, field
from typing import List, Tuple


@dataclass
class Config:
    # Mobile base (3-wheel omnidrive with STS3215 servos, no IMU)
    BASE_PORT: str = "/dev/ttyUSB0"
    BASE_BAUD: int = 1000000  # STS3215 baud rate
    
    # Base servo IDs (3 wheels for omnidirectional movement)
    BASE_MOTOR_LEFT_ID: int = 1      # Left wheel servo
    BASE_MOTOR_RIGHT_ID: int = 2     # Right wheel servo  
    BASE_MOTOR_REAR_ID: int = 3      # Rear wheel servo
    
    # Base movement timing (time-based, no position feedback)
    BASE_STATION_TRAVEL_TIME_S: float = 2.0
    BASE_RETURN_HOME_TIME_S: float = 6.0
    
    # Base motor speeds (servo pulse width range: 0-4095, center=2048)
    BASE_SPEED_STOP: int = 2048
    BASE_SPEED_SLOW: int = 2300
    BASE_SPEED_NORMAL: int = 2600
    BASE_SPEED_FAST: int = 2900
    
    # Camera
    CAMERA_INDEX: int = 0
    CAMERA_SOURCE: str = "picamera"   # "picamera" or "usb"
    CAMERA_RESOLUTION: Tuple[int, int] = (640, 480)
    
    # YOLO Detection
    YOLO_MODEL_PATH: str = "v1.pt"
    DETECTION_CONFIDENCE: float = 0.5
    DETECTION_FRAMES: int = 10
    MAX_RETRIES: int = 3
    RETRY_DELAY: float = 1.0
    
    # Arm (SO-100 arm with STS3215 servos)
    ARM_PORT: str = "/dev/ttyACM0"
    ARM_BAUD: int = 1000000
    
    # Cube grab ratios
    GRAB_RATIOS: dict = field(default_factory=lambda: {
        0: [],
        1: [1],
        2: [0.5, 1],
        3: [0, 0.5, 1],
    })
    GRAB_PRIORITY: str = "back_first"
    
    # Feature flags
    USE_MOBILE_BASE: bool = False  # Set to True when base is connected
    USE_ARM: bool = True  # Set to False to test without arm