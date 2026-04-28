from dataclasses import dataclass
from enum import Enum, auto
from typing import Dict, Optional


class ItemType(Enum):
    RED_CUBE = "red"
    GREEN_CUBE = "green"
    BLUE_CUBE = "blue"


class RobotState(Enum):
    USER_INPUT = auto()
    CONFIRMATION = auto()
    INITIALIZING = auto()
    MOVING_TO_STATION = auto()
    DETECTING_ITEMS = auto()
    PICKING_ITEMS = auto()
    RETURNING_HOME = auto()
    COMPLETE = auto()
    ERROR = auto()
    EMERGENCY_STOP = auto()


@dataclass
class DetectionResult:
    """Result from a station scan."""
    is_valid: bool
    station_color: Optional[str] = None
    cube_count: int = 0
    color_counts: Dict[str, int] = None
    all_same_color: bool = False
    raw_detections: list = None
    
    def __post_init__(self):
        if self.color_counts is None:
            self.color_counts = {}
        if self.raw_detections is None:
            self.raw_detections = []


@dataclass
class PickResult:
    """Result from a picking operation."""
    success: bool
    picked: int = 0
    requested: int = 0
    available: int = 0
    color: str = ""
    ratios_used: list = None
    error: str = ""
    
    def __post_init__(self):
        if self.ratios_used is None:
            self.ratios_used = []