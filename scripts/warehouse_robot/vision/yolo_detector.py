"""
YOLO-based cube detector for station validation.
"""

import time
from typing import Optional, Tuple, Dict

from warehouse_robot.models import DetectionResult
from warehouse_robot.vision.camera_cv import Camera


class YOLOStationDetector:
    """Detects colored cubes at stations using YOLO."""
    
    VALID_CLASSES = {"red", "green", "blue"}
    
    def __init__(self, model_path: str, camera: Camera, 
                 conf_threshold: float = 0.5):
        import os
        if not os.path.exists(model_path):
            raise FileNotFoundError(f"Model not found: {model_path}")
        
        from ultralytics import YOLO
        print(f"[DETECTOR] Loading YOLO model from {model_path}...")
        self.model = YOLO(model_path, task='detect')
        self.labels = self.model.names
        print(f"[DETECTOR] Labels: {self.labels}")
        
        self.camera = camera
        self.conf_threshold = conf_threshold
    
    def detect_frame(self, frame=None) -> Dict[str, int]:
        """Detect cubes in a single frame. Returns {color: count}."""
        if frame is None:
            frame = self.camera.capture_frame()
            if frame is None:
                return {}
        
        results = self.model(frame, verbose=False)
        detections = results[0].boxes
        
        counts = {}
        
        for i in range(len(detections)):
            conf = float(detections[i].conf.item())
            if conf < self.conf_threshold:
                continue
            
            class_idx = int(detections[i].cls.item())
            class_name = self.labels[class_idx]
            
            # Normalize color name
            color = class_name.replace(" cube", "").replace("cube", "").strip().lower()
            
            if color in self.VALID_CLASSES:
                counts[color] = counts.get(color, 0) + 1
        
        return counts
    
    def scan_station(self, num_frames: int = 10, delay: float = 0.05) -> Dict[str, int]:
        """Scan multiple frames and return aggregate counts."""
        aggregate = {}
        
        for _ in range(num_frames):
            counts = self.detect_frame()
            for color, count in counts.items():
                aggregate[color] = aggregate.get(color, 0) + count
            time.sleep(delay)
        
        return aggregate
    
    def validate_station(self, expected_color: Optional[str] = None,
                         max_retries: int = 3, retry_delay: float = 1.0,
                         num_frames: int = 10) -> DetectionResult:
        """
        Validate that a station has only one color of cube.
        Retries if multiple colors or too many cubes detected.
        
        Args:
            expected_color: If set, also validate color matches
            max_retries: Max validation attempts
            retry_delay: Delay between retries
            num_frames: Frames to capture per attempt
            
        Returns:
            DetectionResult with validation status
        """
        for attempt in range(max_retries):
            print(f"\n  📸 Station scan (attempt {attempt + 1}/{max_retries})...")
            
            aggregate = self.scan_station(num_frames)
            
            # Find the dominant color (most detections)
            if not aggregate:
                print("  ⚠ No cubes detected")
                if attempt < max_retries - 1:
                    time.sleep(retry_delay)
                    continue
                return DetectionResult(is_valid=False)
            
            # Check for multiple colors
            colors_present = list(aggregate.keys())
            if len(colors_present) > 1:
                print(f"  ⚠ Multiple colors detected: {colors_present}")
                print("  🔄 Retrying...")
                if attempt < max_retries - 1:
                    time.sleep(retry_delay)
                    continue
                return DetectionResult(
                    is_valid=False,
                    color_counts=aggregate,
                    all_same_color=False
                )
            
            # Single color found
            station_color = colors_present[0]
            total_detections = aggregate[station_color]
            avg_per_frame = total_detections / num_frames
            
            # Estimate cube count (round to nearest integer, max 3)
            estimated_count = min(3, max(1, round(avg_per_frame)))
            
            # Check if too many cubes
            if estimated_count > 3:
                print(f"  ⚠ Detected >3 cubes ({estimated_count}), retrying...")
                if attempt < max_retries - 1:
                    time.sleep(retry_delay)
                    continue
                return DetectionResult(
                    is_valid=False,
                    station_color=station_color,
                    cube_count=estimated_count,
                    color_counts=aggregate,
                    all_same_color=True
                )
            
            # Check expected color
            if expected_color and station_color != expected_color.lower():
                print(f"  ⚠ Expected {expected_color} but found {station_color}")
                if attempt < max_retries - 1:
                    time.sleep(retry_delay)
                    continue
                return DetectionResult(
                    is_valid=False,
                    station_color=station_color,
                    cube_count=estimated_count,
                    color_counts=aggregate,
                    all_same_color=True
                )
            
            print(f"  ✅ Station validated: {estimated_count} {station_color} cube(s)")
            print(f"     Aggregate detections: {aggregate}")
            
            return DetectionResult(
                is_valid=True,
                station_color=station_color,
                cube_count=estimated_count,
                color_counts=aggregate,
                all_same_color=True
            )
        
        return DetectionResult(is_valid=False)
