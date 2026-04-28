#!/usr/bin/env python3
"""
cube_picker.py - Detects cubes and picks them from single-color stations.
Each station has only one color of cube, arranged at ratios 0, 0.5, 1.
Program validates station has only one color, retries if mixed colors detected.
"""

import os
import sys
import time
import argparse
import serial
import cv2
import numpy as np
from ultralytics import YOLO

# ===== ARM CONFIGURATION =====
PORT = "/dev/ttyACM0"
BAUD = 1000000

# Servo IDs
ID_BASE     = 1
ID_SHOULDER = 2
ID_ELBOW    = 3
ID_WRIST    = 4
ID_ROTATE   = 5
ID_GRIPPER  = 6

# Positions
CURLED = {
    ID_SHOULDER: 1280,
    ID_ELBOW:    2760,
    ID_WRIST:    3219,
}

CLOSE = {
    ID_SHOULDER: 2692,
    ID_ELBOW:    2443,
    ID_WRIST:    1182,
}

STRETCHED = {
    ID_SHOULDER: 3055,
    ID_ELBOW:    1443,
    ID_WRIST:    1850,
}

# Gripper positions
GRIP_OPEN  = 2200
GRIP_CLOSE = 1680
GRIP_HOME  = 1500

# Speeds
SPEED_SLOW   = 400
SPEED_NORMAL = 800
SPEED_FAST = 1200

# Motion parameters
MOTION_TOLERANCE = 10
MOTION_TIMEOUT   = 3.0
MOTION_POLL_INTERVAL = 0.05

# STS3215 Registers
REG_TORQUE_ENABLE = 40
REG_GOAL_POSITION = 42
REG_GOAL_SPEED    = 46
REG_PRESENT_POSITION = 56

# Detection settings
DEFAULT_MAX_RETRIES = 3
DEFAULT_RETRY_DELAY = 1.0

# Cube grab ratios
ALL_CUBES_GRAB_RATIOS = {
    0: [],
    1: [0.5],
    2: [0.5, 1],
    3: [0, 0.5, 1],
}

GRAB_PRIORITY = "back_first"


# ===== ARM CONTROL FUNCTIONS =====

def checksum(data):
    return (~sum(data)) & 0xFF

def write_byte(ser, sid, addr, val):
    pkt = [0xFF, 0xFF, sid, 4, 0x03, addr, val]
    pkt.append(checksum(pkt[2:]))
    ser.write(bytes(pkt))
    ser.flush()
    time.sleep(0.001)

def write_word(ser, sid, addr, val):
    lo = val & 0xFF
    hi = (val >> 8) & 0xFF
    pkt = [0xFF, 0xFF, sid, 5, 0x03, addr, lo, hi]
    pkt.append(checksum(pkt[2:]))
    ser.write(bytes(pkt))
    ser.flush()
    time.sleep(0.001)

def read_raw_position(ser, servo_id):
    pkt = [0xFF, 0xFF, servo_id, 4, 0x02, REG_PRESENT_POSITION, 2]
    pkt.append(checksum(pkt[2:]))
    ser.write(bytes(pkt))
    time.sleep(0.003)
    resp = ser.read(8)
    if len(resp) >= 7:
        return resp[5] + (resp[6] << 8)
    return None

def enable_torque(ser, sid):
    write_byte(ser, sid, REG_TORQUE_ENABLE, 1)

def disable_torque(ser, sid):
    write_byte(ser, sid, REG_TORQUE_ENABLE, 0)

def move_servo(ser, sid, pos, speed=SPEED_NORMAL):
    pos = max(0, min(4095, int(pos)))
    write_word(ser, sid, REG_GOAL_SPEED, speed)
    write_word(ser, sid, REG_GOAL_POSITION, pos)

def wait_for_servo(ser, sid, target, tolerance=MOTION_TOLERANCE, timeout=MOTION_TIMEOUT):
    start_time = time.time()
    while time.time() - start_time < timeout:
        current = read_raw_position(ser, sid)
        if current is not None:
            if abs(current - target) <= tolerance:
                return True
        else:
            time.sleep(0.5)
            return True
        time.sleep(MOTION_POLL_INTERVAL)
    return False

def wait_for_servos(ser, targets, tolerance=MOTION_TOLERANCE, timeout=MOTION_TIMEOUT):
    print("  ⏳ Waiting for servos...", end='', flush=True)
    start_time = time.time()
    arrived = {sid: False for sid in targets.keys()}

    while time.time() - start_time < timeout:
        all_arrived = True
        for sid, target in targets.items():
            if not arrived[sid]:
                current = read_raw_position(ser, sid)
                if current is not None:
                    if abs(current - target) <= tolerance:
                        arrived[sid] = True
                    else:
                        all_arrived = False
                else:
                    arrived[sid] = True

        if all_arrived:
            print(" ✓ Done!")
            return True
        time.sleep(MOTION_POLL_INTERVAL)

    print(" ⚠ Timeout")
    return False


def forward_reach(distance_ratio):
    """Interpolate between CLOSE and STRETCHED positions."""
    t = max(0.0, min(1.0, distance_ratio))
    s = int(CLOSE[ID_SHOULDER] + t * (STRETCHED[ID_SHOULDER] - CLOSE[ID_SHOULDER]))
    e = int(CLOSE[ID_ELBOW]    + t * (STRETCHED[ID_ELBOW]    - CLOSE[ID_ELBOW]))
    w = int(CLOSE[ID_WRIST]    + t * (STRETCHED[ID_WRIST]    - CLOSE[ID_WRIST]))
    return s, e, w


def go_to_curled(ser):
    """Move arm to CURLED position safely."""
    print(f"\n  🦾 Moving to CURLED position...")

    move_servo(ser, ID_WRIST, 950, SPEED_FAST)
    wait_for_servo(ser, ID_WRIST, 950)
    time.sleep(0.1)

    move_servo(ser, ID_SHOULDER, CURLED[ID_SHOULDER], SPEED_NORMAL)
    time.sleep(2)
    move_servo(ser, ID_ELBOW, CURLED[ID_ELBOW], SPEED_NORMAL)
    wait_for_servos(ser, {
        ID_SHOULDER: CURLED[ID_SHOULDER],
        ID_ELBOW: CURLED[ID_ELBOW]
    })
    time.sleep(0.1)

    move_servo(ser, ID_WRIST, CURLED[ID_WRIST], SPEED_NORMAL)
    wait_for_servo(ser, ID_WRIST, CURLED[ID_WRIST])

    print(f"  ✓ Curled position reached!")


def reach_from_curled(ser, distance_ratio, hold=0):
    """Move from CURLED to reach position."""
    s_target, e_target, w_target = forward_reach(distance_ratio)

    print(f"  🎯 Reaching to ratio {distance_ratio:.2f}")

    move_servo(ser, ID_WRIST, w_target, SPEED_FAST)
    time.sleep(0.1)

    move_servo(ser, ID_ELBOW, e_target, SPEED_NORMAL)
    time.sleep(0.1)

    move_servo(ser, ID_SHOULDER, s_target, SPEED_NORMAL)
    wait_for_servo(ser, ID_SHOULDER, s_target)
    time.sleep(0.1)

    if hold > 0:
        time.sleep(hold)

    print(f"  ✓ Reached!")


def return_to_curled(ser):
    """Return to curled position from reach."""
    SHOULDER_SAFE = 2200

    print(f"  🔙 Returning to curled...")

    move_servo(ser, ID_SHOULDER, SHOULDER_SAFE, SPEED_NORMAL)
    wait_for_servo(ser, ID_SHOULDER, SHOULDER_SAFE)

    move_servo(ser, ID_SHOULDER, CURLED[ID_SHOULDER], SPEED_NORMAL)
    move_servo(ser, ID_ELBOW, CURLED[ID_ELBOW], SPEED_NORMAL)
    move_servo(ser, ID_WRIST, CURLED[ID_WRIST], SPEED_NORMAL)

    wait_for_servos(ser, {
        ID_SHOULDER: CURLED[ID_SHOULDER],
        ID_ELBOW: CURLED[ID_ELBOW],
        ID_WRIST: CURLED[ID_WRIST]
    })

    print(f"  ✓ Returned to curled!")


def open_gripper(ser):
    print("  ✋ Opening gripper...")
    move_servo(ser, ID_GRIPPER, GRIP_OPEN, SPEED_NORMAL)
    wait_for_servo(ser, ID_GRIPPER, GRIP_OPEN)
    time.sleep(0.2)

def close_gripper(ser):
    print("  ✊ Closing gripper...")
    move_servo(ser, ID_GRIPPER, GRIP_CLOSE, SPEED_NORMAL)
    wait_for_servo(ser, ID_GRIPPER, GRIP_CLOSE)
    time.sleep(0.2)

def gripper_home(ser):
    move_servo(ser, ID_GRIPPER, GRIP_HOME, SPEED_NORMAL)
    wait_for_servo(ser, ID_GRIPPER, GRIP_HOME)
    time.sleep(0.2)


def grab_one_cube(ser, distance_ratio):
    """Grab a single cube at the specified ratio."""
    print(f"\n  📦 Grabbing cube at ratio {distance_ratio:.2f}...")

    open_gripper(ser)
    time.sleep(0.3)

    reach_from_curled(ser, distance_ratio, hold=0.5)

    close_gripper(ser)
    time.sleep(0.3)

    return_to_curled(ser)

    open_gripper(ser)
    gripper_home(ser)

    print(f"  ✅ Cube grabbed from ratio {distance_ratio:.2f}")


# ===== OBJECT DETECTION =====

class CubeDetector:
    """Detects colored cubes using YOLO model with PiCamera support."""

    def __init__(self, model_path, camera_index=0, resolution="640x480", use_picamera=True):
        if not os.path.exists(model_path):
            raise FileNotFoundError(f"Model not found: {model_path}")

        print(f"  Loading YOLO model from {model_path}...")
        self.model = YOLO(model_path, task='detect')
        self.labels = self.model.names
        print(f"  ✓ Model loaded. Labels: {self.labels}")

        self.camera_index = camera_index
        self.resolution = resolution
        self.use_picamera = use_picamera
        self.picam = None

        # Initialize PiCamera if available
        if self.use_picamera:
            self._init_picamera()

    def _init_picamera(self):
        """Initialize PiCamera."""
        try:
            from picamera2 import Picamera2
            print("  📷 Initializing PiCamera...")
            self.picam = Picamera2()

            # Parse resolution
            resW, resH = int(self.resolution.split('x')[0]), int(self.resolution.split('x')[1])

            # Configure camera
            config = self.picam.create_still_configuration(
                main={"size": (resW, resH), "format": "RGB888"},
                lores={"size": (320, 240), "format": "YUV420"},
                display="lores"
            )
            self.picam.configure(config)
            self.picam.start()
            time.sleep(1.0)  # Let camera warm up
            print(f"  ✓ PiCamera initialized ({resW}x{resH})")
            return True
        except ImportError:
            print("  ⚠ picamera2 not installed, falling back to USB camera")
            print("  Install with: pip install picamera2")
            self.use_picamera = False
            return False
        except Exception as e:
            print(f"  ⚠ Failed to initialize PiCamera: {e}")
            print("  Falling back to USB camera")
            self.use_picamera = False
            return False

    def capture_frame(self):
        """Capture a single frame from the camera."""
        if self.use_picamera and self.picam is not None:
            return self._capture_picamera()
        else:
            return self._capture_usb()

    def _capture_picamera(self):
        """Capture frame from PiCamera."""
        try:
            # Capture array from PiCamera
            frame = self.picam.capture_array()

            if frame is None:
                raise RuntimeError("PiCamera returned None frame")

            # PiCamera returns RGB, convert to BGR for OpenCV
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

            return frame

        except Exception as e:
            raise RuntimeError(f"Failed to capture from PiCamera: {e}")

    def _capture_usb(self):
        """Capture frame from USB camera."""
        backends = [
            (cv2.CAP_V4L2, "V4L2"),
            (cv2.CAP_ANY, "Default"),
        ]

        frame = None
        last_error = None

        for backend, backend_name in backends:
            try:
                cap = cv2.VideoCapture(self.camera_index, backend)

                if not cap.isOpened():
                    cap.release()
                    continue

                if self.resolution:
                    resW, resH = int(self.resolution.split('x')[0]), int(self.resolution.split('x')[1])
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, resW)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, resH)

                time.sleep(0.5)

                for _ in range(3):
                    ret, test_frame = cap.read()
                    if ret and test_frame is not None:
                        frame = test_frame

                cap.release()

                if frame is not None:
                    return frame

            except Exception as e:
                last_error = e
                try:
                    cap.release()
                except:
                    pass
                continue

        error_msg = f"Failed to capture frame from camera {self.camera_index}"
        if last_error:
            error_msg += f": {last_error}"
        raise RuntimeError(error_msg)

    def detect_cubes(self, frame=None, min_thresh=0.5):
        """Detect cubes in a frame."""
        if frame is None:
            frame = self.capture_frame()

        results = self.model(frame, verbose=False)
        detections = results[0].boxes

        detected_cubes = []

        for i in range(len(detections)):
            xyxy_tensor = detections[i].xyxy.cpu()
            xyxy = xyxy_tensor.numpy().squeeze()
            xmin, ymin, xmax, ymax = xyxy.astype(int)

            classidx = int(detections[i].cls.item())
            classname = self.labels[classidx]
            conf = detections[i].conf.item()

            if conf > min_thresh:
                # Handle both "red cube" and "redcube" formats
                color = classname.replace(" cube", "").replace("cube", "").strip()

                detected_cubes.append({
                    'color': color,
                    'class': classname,
                    'confidence': conf,
                    'bbox': [xmin, ymin, xmax, ymax],
                    'center': ((xmin + xmax) // 2, (ymin + ymax) // 2)
                })

        # Count by color
        color_counts = {}
        for cube in detected_cubes:
            color = cube['color']
            color_counts[color] = color_counts.get(color, 0) + 1

        detected_colors = set(color_counts.keys())

        return {
            'total_cubes': len(detected_cubes),
            'detected_colors': detected_colors,
            'color_counts': color_counts,
            'detections': detected_cubes,
            'is_single_color': len(detected_colors) <= 1,
            'dominant_color': list(detected_colors)[0] if len(detected_colors) == 1 else None,
            'frame': frame
        }

    def validate_station(self, expected_color=None, max_retries=DEFAULT_MAX_RETRIES, retry_delay=DEFAULT_RETRY_DELAY):
        """Validate that the station has only one color of cube."""
        for attempt in range(max_retries):
            print(f"\n  📸 Capturing frame (attempt {attempt + 1}/{max_retries})...")

            frame = self.capture_frame()
            result = self.detect_cubes(frame)

            detected_colors = result['detected_colors']
            total_cubes = result['total_cubes']

            print(f"  📊 Detected: {total_cubes} total cube(s)")
            if result['color_counts']:
                for color, count in result['color_counts'].items():
                    print(f"     - {color}: {count}")
            else:
                print(f"     - No cubes detected")

            if total_cubes == 0:
                print(f"  ⚠ No cubes detected at station")
                return False, None, 0, result

            if len(detected_colors) > 1:
                print(f"  ⚠ WARNING: Multiple colors detected: {detected_colors}")
                print(f"  🔄 Retrying...")
                if attempt < max_retries - 1:
                    time.sleep(retry_delay)
                continue

            station_color = list(detected_colors)[0]
            cube_count = result['color_counts'][station_color]

            if expected_color and station_color != expected_color:
                print(f"  ⚠ Expected {expected_color} but found {station_color}")
                print(f"  🔄 Retrying...")
                if attempt < max_retries - 1:
                    time.sleep(retry_delay)
                continue

            print(f"  ✅ Station validated: {cube_count} {station_color} cube(s)")
            return True, station_color, cube_count, result

        print(f"  ❌ Station validation failed after {max_retries} attempts")
        return False, None, 0, result

    def cleanup(self):
        """Clean up camera resources."""
        if self.picam is not None:
            try:
                self.picam.stop()
                print("  PiCamera stopped")
            except:
                pass


# ===== PICKING STRATEGY =====

def determine_grab_ratios(available_count, needed_count):
    """Determine which grab ratios to use."""
    if needed_count <= 0 or available_count <= 0:
        return []

    if needed_count >= available_count:
        ratios = ALL_CUBES_GRAB_RATIOS.get(available_count, [])
        print(f"  📋 Strategy: Grab ALL {available_count} cubes at ratios {ratios}")
        return ratios

    if available_count == 2:
        available_positions = [0.5, 1]
    else:
        available_positions = [0, 0.5, 1]

    if GRAB_PRIORITY == "back_first":
        if needed_count == 1:
            ratios = [0.5]
        elif needed_count == 2:
            if available_count == 3:
                ratios = [0, 0.5]
            else:
                ratios = available_positions[:needed_count]
        else:
            ratios = available_positions[:needed_count]
    else:
        if needed_count == 1:
            ratios = [0.5]
        elif needed_count == 2:
            if available_count == 3:
                ratios = [1, 0.5]
            else:
                ratios = available_positions[-needed_count:]
                ratios.reverse()
        else:
            ratios = available_positions[-needed_count:]
            ratios.reverse()

    print(f"  📋 Strategy: Need {needed_count}, Have {available_count}")
    print(f"  📋 Grabbing {len(ratios)} cubes at ratios {ratios}")
    return ratios


# ===== MAIN PICKING LOGIC =====

def pick_cubes_from_station(detector, ser, needed_count, expected_color=None, max_retries=DEFAULT_MAX_RETRIES):
    """Main function to pick cubes from a single-color station."""
    print(f"\n{'='*55}")
    print(f"  📦 PICKING FROM STATION")
    print(f"  Needed: {needed_count} cube(s)")
    if expected_color:
        print(f"  Expected color: {expected_color}")
    print(f"{'='*55}")

    print(f"\n  🔍 STEP 1: Validating station...")
    is_valid, station_color, available_count, detection_result = detector.validate_station(
        expected_color, max_retries=max_retries
    )

    if not is_valid:
        if available_count == 0:
            print(f"  ❌ Station is empty!")
        else:
            print(f"  ❌ Station validation failed!")
        return {
            'success': False,
            'error': 'Station validation failed',
            'picked': 0,
            'requested': needed_count,
            'available': available_count
        }

    print(f"\n  🧮 STEP 2: Calculating grab strategy...")
    print(f"  Station has {available_count} {station_color} cube(s)")
    print(f"  We need {needed_count} cube(s)")

    grab_ratios = determine_grab_ratios(available_count, needed_count)

    if not grab_ratios:
        print(f"  ⚠ No cubes to grab!")
        return {
            'success': True,
            'picked': 0,
            'requested': needed_count,
            'available': available_count,
            'color': station_color
        }

    print(f"\n  🤖 STEP 3: Executing grab sequence...")
    print(f"  Grabbing {len(grab_ratios)} cube(s) from {station_color} station")

    go_to_curled(ser)
    time.sleep(0.5)

    for i, ratio in enumerate(grab_ratios):
        print(f"\n  --- Cube {i+1}/{len(grab_ratios)} at ratio {ratio} ---")
        grab_one_cube(ser, ratio)
        time.sleep(0.5)

    go_to_curled(ser)

    print(f"\n{'='*55}")
    print(f"  ✅ PICKING COMPLETE")
    print(f"  Picked {len(grab_ratios)} {station_color} cube(s)")
    if needed_count > available_count:
        print(f"  ⚠ Note: Requested {needed_count} but only {available_count} were available")
    print(f"{'='*55}")

    return {
        'success': True,
        'picked': len(grab_ratios),
        'requested': needed_count,
        'available': available_count,
        'color': station_color,
        'ratios_used': grab_ratios,
        'detection': detection_result
    }


def process_pick_list(detector, ser, pick_list, max_retries=DEFAULT_MAX_RETRIES):
    """Process a pick list visiting multiple stations."""
    print("\n" + "="*55)
    print("  🤖 CUBE PICKER - PROCESSING PICK LIST")
    print("="*55)

    print(f"\n  📋 Pick list:")
    for i, item in enumerate(pick_list):
        print(f"     Station {i+1}: {item['count']}x {item['color']} cubes")

    all_results = []

    for i, item in enumerate(pick_list):
        color = item['color']
        needed = item['count']

        print(f"\n{'#'*55}")
        print(f"  STATION {i+1}/{len(pick_list)}: {color.upper()}")
        print(f"{'#'*55}")

        result = pick_cubes_from_station(detector, ser, needed, expected_color=color, max_retries=max_retries)
        all_results.append(result)

        if i < len(pick_list) - 1:
            print(f"\n  ⏸ Pausing before next station...")
            time.sleep(2)

    print_summary(all_results, pick_list)
    return all_results


def print_summary(results, pick_list):
    """Print comprehensive summary of all stations."""
    print("\n" + "="*55)
    print("  📊 PICK RESULTS SUMMARY")
    print("="*55)

    total_requested = sum(item['count'] for item in pick_list)
    total_picked = sum(r.get('picked', 0) for r in results)

    for i, result in enumerate(results):
        station_info = pick_list[i]
        requested = station_info['count']
        picked = result.get('picked', 0)
        available = result.get('available', 0)
        color = result.get('color', station_info['color'])

        if result['success']:
            if picked == requested:
                status = "✅"
            elif picked > 0:
                status = "⚠️"
            else:
                status = "❌"
        else:
            status = "❌"

        print(f"  {status} Station {i+1} ({color}): Picked {picked}/{requested} ({available} available)")

    print(f"\n  📈 Total: {total_picked}/{total_requested} cubes picked")

    if total_picked == total_requested:
        print("  🎉 All requested cubes successfully picked!")
    elif total_picked > 0:
        print(f"  ⚠ Partial success: {total_requested - total_picked} cube(s) could not be picked")
    else:
        print("  ❌ No cubes were picked")


def list_cameras():
    """List all available cameras including PiCamera."""
    import glob
    print("\n  📷 Scanning for cameras...")

    # Check for PiCamera
    try:
        from picamera2 import Picamera2
        print("  ✅ PiCamera detected! Use with --picamera flag")
        print("     Run: python cube_pick.py --model v1.pt --picamera")
    except ImportError:
        print("  ⚠ picamera2 not installed")
        print("     Install: pip install picamera2")

    # Check USB cameras
    video_devices = glob.glob('/dev/video*')
    if video_devices:
        print(f"\n  USB video devices: {len(video_devices)} found")

    available = []
    for i in range(5):
        try:
            cap = cv2.VideoCapture(i)
            if cap.isOpened():
                ret, frame = cap.read()
                if ret and frame is not None:
                    height, width = frame.shape[:2]
                    available.append((i, width, height))
                    print(f"  ✅ USB Camera {i}: {width}x{height}")
            cap.release()
        except:
            pass

    if not available:
        print("  ❌ No USB cameras found!")
        print("  If using PiCamera, use --picamera flag")

    return available


def interactive_mode(detector, ser, max_retries=DEFAULT_MAX_RETRIES):
    """Interactive mode for testing."""
    print("\n" + "="*55)
    print("  🎮 INTERACTIVE MODE")
    print("="*55)
    print("""
Commands:
  cameras            - List available cameras
  scan               - Scan station and report what's detected
  validate [color]   - Validate station has single color
  pick <count> [color] - Pick N cubes from current station
  list               - Process a predefined pick list
  station <color> <count> - Add station to manual list
  run                - Execute manual station list
  clear              - Clear manual station list
  curl               - Move arm to curled position
  grab <ratio>       - Grab at specific ratio (0, 0.5, 1)
  open               - Open gripper
  close              - Close gripper
  home               - Home gripper
  q                  - Quit
""")

    manual_list = []

    while True:
        try:
            cmd = input("\n> ").strip().lower()

            if cmd == 'q':
                break

            elif cmd == 'cameras':
                list_cameras()

            elif cmd == 'scan':
                print("  Scanning station...")
                try:
                    result = detector.detect_cubes()
                    print(f"\n  📊 Scan Results:")
                    print(f"  Total cubes: {result['total_cubes']}")
                    print(f"  Colors detected: {result['detected_colors']}")
                    print(f"  Single color station: {result['is_single_color']}")
                    if result['color_counts']:
                        for color, count in result['color_counts'].items():
                            print(f"    - {color}: {count}")
                    else:
                        print(f"    - No cubes found")
                except Exception as e:
                    print(f"  ❌ Scan failed: {e}")
                    print("  Try 'cameras' command to check available cameras")

            elif cmd.startswith('validate'):
                parts = cmd.split()
                expected = parts[1] if len(parts) > 1 else None
                is_valid, color, count, result = detector.validate_station(expected, max_retries=max_retries)
                if is_valid:
                    print(f"  ✅ Valid station: {count} {color} cubes")
                else:
                    print(f"  ❌ Invalid station")

            elif cmd.startswith('pick '):
                parts = cmd.split()
                count = int(parts[1])
                color = parts[2] if len(parts) > 2 else None

                if not ser:
                    print("  Cannot pick: No arm connection")
                    continue

                result = pick_cubes_from_station(detector, ser, count, color, max_retries=max_retries)

            elif cmd == 'curl':
                if ser:
                    go_to_curled(ser)

            elif cmd == 'open':
                if ser:
                    open_gripper(ser)

            elif cmd == 'close':
                if ser:
                    close_gripper(ser)

            elif cmd == 'home':
                if ser:
                    gripper_home(ser)

            elif cmd.startswith('grab '):
                ratio = float(cmd.split()[1])
                if ser:
                    go_to_curled(ser)
                    time.sleep(0.5)
                    grab_one_cube(ser, ratio)

            elif cmd.startswith('station '):
                parts = cmd.split()
                if len(parts) >= 3:
                    color = parts[1]
                    count = int(parts[2])
                    manual_list.append({'color': color, 'count': count})
                    print(f"  Added station: {count}x {color}")
                    print(f"  Current list: {manual_list}")

            elif cmd == 'run':
                if not manual_list:
                    print("  No stations in list! Use 'station' command to add stations.")
                elif not ser:
                    print("  Cannot run: No arm connection")
                else:
                    process_pick_list(detector, ser, manual_list, max_retries=max_retries)
                    manual_list = []

            elif cmd == 'clear':
                manual_list = []
                print("  Station list cleared")

            elif cmd == 'list':
                print("  Predefined pick lists:")
                print("  1) 2 red + 1 blue")
                print("  2) 1 red + 1 green + 1 blue")
                print("  3) 3 red")
                print("  4) 1 red + 2 blue")
                choice = input("  Select list (1-4): ").strip()

                if choice == '1':
                    pick_list = [{'color': 'red', 'count': 2}, {'color': 'blue', 'count': 1}]
                elif choice == '2':
                    pick_list = [{'color': 'red', 'count': 1}, {'color': 'green', 'count': 1}, {'color': 'blue', 'count': 1}]
                elif choice == '3':
                    pick_list = [{'color': 'red', 'count': 3}]
                elif choice == '4':
                    pick_list = [{'color': 'red', 'count': 1}, {'color': 'blue', 'count': 2}]
                else:
                    print("  Invalid choice")
                    continue

                if ser:
                    process_pick_list(detector, ser, pick_list, max_retries=max_retries)
                else:
                    print("  Cannot execute: No arm connection")
                    for item in pick_list:
                        is_valid, color, count, _ = detector.validate_station(item['color'], max_retries=max_retries)
                        print(f"  {item['color']}: {count} available (need {item['count']})")

            else:
                print("  Unknown command")

        except KeyboardInterrupt:
            break
        except Exception as e:
            print(f"  Error: {e}")
            import traceback
            traceback.print_exc()


# ===== MAIN =====

def main():
    parser = argparse.ArgumentParser(description="Cube Picker Robot - Single Color Stations")
    parser.add_argument('--model', type=str, required=True,
                       help='Path to YOLO model file')
    parser.add_argument('--port', type=str, default=PORT,
                       help=f'Serial port for arm (default: {PORT})')
    parser.add_argument('--camera', type=int, default=0,
                       help=f'Camera index for USB camera (default: 0)')
    parser.add_argument('--picamera', action='store_true',
                       help='Use PiCamera instead of USB camera')
    parser.add_argument('--resolution', type=str, default="640x480",
                       help='Camera resolution WxH (default: 640x480)')
    parser.add_argument('--retries', type=int, default=DEFAULT_MAX_RETRIES,
                       help=f'Max retries for station validation (default: {DEFAULT_MAX_RETRIES})')
    parser.add_argument('command', nargs='?', default='interactive',
                       choices=['interactive', 'scan', 'pick', 'demo'],
                       help='Operation mode')
    parser.add_argument('--color', type=str, help='Expected color (for pick/scan modes)')
    parser.add_argument('--count', type=int, help='Number of cubes needed (for pick mode)')
    parser.add_argument('--no-arm', action='store_true', help='Run without arm connection (detection only)')

    args = parser.parse_args()

    max_retries = args.retries

    print("\n" + "="*55)
    print("  🤖 CUBE PICKER ROBOT")
    print("  Single-Color Station Mode")
    print("="*55)
    print(f"  Max retries: {max_retries}")
    if args.picamera:
        print("  Camera: PiCamera")
    else:
        print(f"  Camera: USB camera {args.camera}")

    # Initialize detector with PiCamera support
    try:
        detector = CubeDetector(
            args.model,
            args.camera,
            args.resolution,
            use_picamera=args.picamera
        )
        print("✓ Detector initialized")
    except Exception as e:
        print(f"✗ Failed to initialize detector: {e}")
        sys.exit(1)

    # Connect to arm
    ser = None
    if not args.no_arm:
        print(f"\n  Connecting to arm on {args.port}...")
        try:
            ser = serial.Serial(args.port, BAUD, timeout=0.05)
            time.sleep(1)
            print("✓ Connected to arm!")

            print("  Enabling torque...")
            for sid in [ID_BASE, ID_SHOULDER, ID_ELBOW, ID_WRIST, ID_ROTATE, ID_GRIPPER]:
                enable_torque(ser, sid)
            time.sleep(0.3)

            move_servo(ser, ID_BASE, 2048, SPEED_NORMAL)
            move_servo(ser, ID_ROTATE, 2048, SPEED_NORMAL)
            go_to_curled(ser)
            gripper_home(ser)
            print("✓ Arm initialized")

        except Exception as e:
            print(f"✗ Failed to connect to arm: {e}")
            print("  Continuing in detection-only mode...")
            ser = None

    try:
        if args.command == 'interactive':
            interactive_mode(detector, ser, max_retries=max_retries)

        elif args.command == 'scan':
            if args.color:
                is_valid, color, count, result = detector.validate_station(args.color, max_retries=max_retries)
                if is_valid:
                    print(f"\n✅ Valid station: {count} {color} cube(s)")
                else:
                    print(f"\n❌ Invalid station or no {args.color} cubes found")
            else:
                result = detector.detect_cubes()
                print(f"\n📊 Detection Results:")
                print(f"  Total cubes: {result['total_cubes']}")
                print(f"  Colors: {result['detected_colors']}")
                if result['color_counts']:
                    for color, count in result['color_counts'].items():
                        print(f"  - {color}: {count}")

        elif args.command == 'pick':
            if not args.color or not args.count:
                print("  Error: --color and --count required for pick mode")
                print("  Example: python cube_pick.py --model v1.pt --picamera pick --color green --count 2")
                sys.exit(1)

            if not ser:
                print("  Error: Arm connection required for pick mode")
                sys.exit(1)

            result = pick_cubes_from_station(detector, ser, args.count, args.color, max_retries=max_retries)

            if result['success']:
                print(f"\n✅ Successfully picked {result['picked']} {result['color']} cube(s)")
            else:
                print(f"\n❌ Failed to pick cubes")

        elif args.command == 'demo':
            demo_list = [
                {'color': 'red', 'count': 2},
                {'color': 'blue', 'count': 1}
            ]

            if ser:
                process_pick_list(detector, ser, demo_list, max_retries=max_retries)
            else:
                print("  Running demo in detection-only mode...")
                for item in demo_list:
                    is_valid, color, count, _ = detector.validate_station(item['color'], max_retries=max_retries)
                    if is_valid:
                        print(f"  ✅ {color}: {count} available (need {item['count']})")
                    else:
                        print(f"  ❌ {color}: Not available")

    except KeyboardInterrupt:
        print("\n\n⚠ Interrupted by user!")

    except Exception as e:
        print(f"\n  ❌ Error: {e}")
        import traceback
        traceback.print_exc()

    finally:
        # Cleanup detector (stops PiCamera if used)
        detector.cleanup()

        if ser:
            print("\n  Shutting down arm...")
            try:
                go_to_curled(ser)
                time.sleep(1)
                for sid in [ID_BASE, ID_SHOULDER, ID_ELBOW, ID_WRIST, ID_ROTATE, ID_GRIPPER]:
                    disable_torque(ser, sid)
                ser.close()
            except Exception as e:
                print(f"  Warning during shutdown: {e}")
            print("✓ Arm shutdown complete")

        print("✓ Program finished")


if __name__ == "__main__":
    main()
