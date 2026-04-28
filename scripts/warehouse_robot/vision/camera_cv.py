"""
Camera handler supporting both PiCamera and USB cameras.
"""

import time
import cv2
import numpy as np
from typing import Optional, Tuple


class Camera:
    """Camera interface for PiCamera or USB camera."""
    
    def __init__(self, source: str = "picamera", index: int = 0, 
                 resolution: Tuple[int, int] = (640, 480)):
        self.source = source
        self.index = index
        self.resolution = resolution
        self.picam = None
        self.initialized = False
    
    def initialize(self) -> bool:
        """Initialize the camera."""
        if self.source == "picamera":
            return self._init_picamera()
        else:
            return self._init_usb()
    
    def _init_picamera(self) -> bool:
        try:
            from picamera2 import Picamera2
            print("[CAMERA] Initializing PiCamera...")
            self.picam = Picamera2()
            
            config = self.picam.create_still_configuration(
                main={"size": self.resolution, "format": "RGB888"},
                lores={"size": (320, 240), "format": "YUV420"},
                display="lores"
            )
            self.picam.configure(config)
            self.picam.start()
            time.sleep(1.0)
            
            self.initialized = True
            print(f"[CAMERA] PiCamera ready ({self.resolution[0]}x{self.resolution[1]})")
            return True
        except ImportError:
            print("[CAMERA] picamera2 not installed, trying USB...")
            return self._init_usb()
        except Exception as e:
            print(f"[CAMERA ERROR] {e}")
            return False
    
    def _init_usb(self) -> bool:
        try:
            cap = cv2.VideoCapture(self.index, cv2.CAP_V4L2)
            if not cap.isOpened():
                cap.release()
                cap = cv2.VideoCapture(self.index)
            
            if not cap.isOpened():
                print(f"[CAMERA ERROR] Cannot open USB camera {self.index}")
                return False
            
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.resolution[0])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.resolution[1])
            cap.release()
            
            self.initialized = True
            print(f"[CAMERA] USB camera {self.index} ready")
            return True
        except Exception as e:
            print(f"[CAMERA ERROR] {e}")
            return False
    
    def capture_frame(self) -> Optional[np.ndarray]:
        """Capture a single frame."""
        if not self.initialized:
            print("[CAMERA ERROR] Not initialized")
            return None
        
        if self.source == "picamera" and self.picam is not None:
            return self._capture_picamera()
        else:
            return self._capture_usb()
    
    def _capture_picamera(self) -> Optional[np.ndarray]:
        try:
            frame = self.picam.capture_array()
            if frame is None:
                return None
            # Convert RGB to BGR for OpenCV
            return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        except Exception as e:
            print(f"[CAMERA ERROR] PiCamera capture failed: {e}")
            return None
    
    def _capture_usb(self) -> Optional[np.ndarray]:
        try:
            cap = cv2.VideoCapture(self.index, cv2.CAP_V4L2)
            if not cap.isOpened():
                cap = cv2.VideoCapture(self.index)
            
            time.sleep(0.3)
            
            frame = None
            for _ in range(5):
                ret, f = cap.read()
                if ret and f is not None:
                    frame = f
            
            cap.release()
            return frame
        except Exception as e:
            print(f"[CAMERA ERROR] USB capture failed: {e}")
            return None
    
    def disconnect(self):
        if self.picam is not None:
            try:
                self.picam.stop()
            except:
                pass
        self.initialized = False
        print("[CAMERA] Disconnected")