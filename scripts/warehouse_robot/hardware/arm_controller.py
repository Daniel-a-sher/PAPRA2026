"""
SO-100 Arm Controller

Controls the 6-DOF arm with STS3215 servos for cube picking.
"""

import os
import time
from typing import Dict, Optional, Tuple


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

# Gripper
GRIP_OPEN  = 2200
GRIP_CLOSE = 1680
GRIP_HOME  = 1500

# Speeds
SPEED_SLOW   = 400
SPEED_NORMAL = 800
SPEED_FAST = 2000

# Motion
MOTION_TOLERANCE = 10
MOTION_TIMEOUT   = 3.0
MOTION_POLL = 0.05

# Registers
REG_TORQUE_ENABLE = 40
REG_GOAL_POSITION = 42
REG_GOAL_SPEED    = 46
REG_PRESENT_POSITION = 56


class ArmController:
    """Controls the SO-100 robotic arm for cube picking."""
    
    def __init__(self, port: str = "/dev/ttyACM0", baud: int = 1000000):
        self.port = port
        self.baud = baud
        self.ser = None
        self.connected = False
        self.calibrated = False
    
    # ===== Serial Communication =====
    
    def _checksum(self, data):
        return (~sum(data)) & 0xFF
    
    def _write_byte(self, sid, addr, val):
        pkt = [0xFF, 0xFF, sid, 4, 0x03, addr, val]
        pkt.append(self._checksum(pkt[2:]))
        self.ser.write(bytes(pkt))
        self.ser.flush()
        time.sleep(0.001)
    
    def _write_word(self, sid, addr, val):
        lo = val & 0xFF
        hi = (val >> 8) & 0xFF
        pkt = [0xFF, 0xFF, sid, 5, 0x03, addr, lo, hi]
        pkt.append(self._checksum(pkt[2:]))
        self.ser.write(bytes(pkt))
        self.ser.flush()
        time.sleep(0.001)
    
    def _read_position(self, sid):
        pkt = [0xFF, 0xFF, sid, 4, 0x02, REG_PRESENT_POSITION, 2]
        pkt.append(self._checksum(pkt[2:]))
        self.ser.write(bytes(pkt))
        time.sleep(0.003)
        resp = self.ser.read(8)
        if len(resp) >= 7:
            return resp[5] + (resp[6] << 8)
        return None
    
    def _enable_torque(self, sid):
        self._write_byte(sid, REG_TORQUE_ENABLE, 1)
    
    def _disable_torque(self, sid):
        self._write_byte(sid, REG_TORQUE_ENABLE, 0)
    
    def _move_servo(self, sid, pos, speed=SPEED_NORMAL):
        pos = max(0, min(4095, int(pos)))
        self._write_word(sid, REG_GOAL_SPEED, speed)
        self._write_word(sid, REG_GOAL_POSITION, pos)
    
    def _wait_servo(self, sid, target, tolerance=MOTION_TOLERANCE, timeout=MOTION_TIMEOUT):
        start = time.time()
        while time.time() - start < timeout:
            current = self._read_position(sid)
            if current is not None:
                if abs(current - target) <= tolerance:
                    return True
            else:
                time.sleep(0.5)
                return True
            time.sleep(MOTION_POLL)
        return False
    
    def _wait_servos(self, targets: Dict[int, int]):
        print("  ⏳ Waiting for servos...", end='', flush=True)
        start = time.time()
        arrived = {sid: False for sid in targets}
        
        while time.time() - start < MOTION_TIMEOUT:
            all_done = True
            for sid, target in targets.items():
                if not arrived[sid]:
                    current = self._read_position(sid)
                    if current is not None:
                        if abs(current - target) <= MOTION_TOLERANCE:
                            arrived[sid] = True
                        else:
                            all_done = False
                    else:
                        arrived[sid] = True
            if all_done:
                print(" ✓")
                return True
            time.sleep(MOTION_POLL)
        
        print(" ⚠ Timeout")
        return False
    
    # ===== Connection =====
    
    def connect(self) -> bool:
        print(f"[ARM] Connecting to arm on {self.port}...")
        try:
            import serial
            self.ser = serial.Serial(self.port, self.baud, timeout=0.05)
            time.sleep(1)
            
            # Enable torque on all servos
            for sid in [ID_BASE, ID_SHOULDER, ID_ELBOW, ID_WRIST, ID_ROTATE, ID_GRIPPER]:
                self._enable_torque(sid)
            time.sleep(0.3)
            
            self.connected = True
            print("[ARM] Connected")
            return True
        except Exception as e:
            print(f"[ARM ERROR] {e}")
            return False
    
    def disconnect(self):
        if self.ser:
            try:
                for sid in [ID_BASE, ID_SHOULDER, ID_ELBOW, ID_WRIST, ID_ROTATE, ID_GRIPPER]:
                    self._disable_torque(sid)
                self.ser.close()
            except:
                pass
        self.connected = False
        self.calibrated = False
        print("[ARM] Disconnected")
    
    def calibrate(self) -> bool:
        if not self.connected:
            print("[ARM ERROR] Not connected")
            return False
        
        print("[ARM] Calibrating...")
        self._move_servo(ID_BASE, 2048, SPEED_NORMAL)
        self._move_servo(ID_ROTATE, 2048, SPEED_NORMAL)
        self.go_to_curled()
        self.home_gripper()
        
        self.calibrated = True
        print("[ARM] Calibrated")
        return True
    
    # ===== Position Commands =====
    
    def _forward_reach(self, ratio: float) -> Tuple[int, int, int]:
        t = max(0.0, min(1.0, ratio))
        s = int(CLOSE[ID_SHOULDER] + t * (STRETCHED[ID_SHOULDER] - CLOSE[ID_SHOULDER]))
        e = int(CLOSE[ID_ELBOW]    + t * (STRETCHED[ID_ELBOW]    - CLOSE[ID_ELBOW]))
        w = int(CLOSE[ID_WRIST]    + t * (STRETCHED[ID_WRIST]    - CLOSE[ID_WRIST]))
        return s, e, w
    
    def go_to_curled(self):
        print("  🦾 Moving to curled position...")
        
        self._move_servo(ID_WRIST, 950, SPEED_FAST)
        self._wait_servo(ID_WRIST, 950)
        time.sleep(0.1)
        
        self._move_servo(ID_SHOULDER, CURLED[ID_SHOULDER], SPEED_NORMAL)
        time.sleep(2)
        self._move_servo(ID_ELBOW, CURLED[ID_ELBOW], SPEED_NORMAL)
        self._wait_servos({
            ID_SHOULDER: CURLED[ID_SHOULDER],
            ID_ELBOW: CURLED[ID_ELBOW]
        })
        time.sleep(0.1)
        
        self._move_servo(ID_WRIST, CURLED[ID_WRIST], SPEED_NORMAL)
        self._wait_servo(ID_WRIST, CURLED[ID_WRIST])
        print("  ✓ Curled")
    
    def reach_to(self, ratio: float):
        s, e, w = self._forward_reach(ratio)
        print(f"  🎯 Reaching to ratio {ratio:.2f}")
        
        self._move_servo(ID_WRIST, w, SPEED_NORMAL)
        time.sleep(1)
        
        self._move_servo(ID_ELBOW, e, SPEED_NORMAL)
        time.sleep(0.1)
        
        self._move_servo(ID_SHOULDER, s, SPEED_NORMAL)
        self._wait_servo(ID_SHOULDER, s)
        time.sleep(0.1)
        
        print("  ✓ Reached")
    
    def return_to_curled(self):
        SHOULDER_SAFE = 2200
        print("  🔙 Returning to curled...")
        
        
        self._move_servo(ID_SHOULDER, SHOULDER_SAFE, SPEED_NORMAL)
        self._wait_servo(ID_SHOULDER, SHOULDER_SAFE)
        
        self._move_servo(ID_SHOULDER, CURLED[ID_SHOULDER], SPEED_NORMAL)
        self._move_servo(ID_ELBOW, CURLED[ID_ELBOW], SPEED_NORMAL)
        self._move_servo(ID_WRIST, CURLED[ID_WRIST], SPEED_NORMAL)
        
        self._wait_servos({
            ID_SHOULDER: CURLED[ID_SHOULDER],
            ID_ELBOW: CURLED[ID_ELBOW],
            ID_WRIST: CURLED[ID_WRIST]
        })
        print("  ✓ Curled")
    
    # ===== Gripper =====
    
    def open_gripper(self):
        self._move_servo(ID_GRIPPER, GRIP_OPEN, SPEED_NORMAL)
        self._wait_servo(ID_GRIPPER, GRIP_OPEN)
        time.sleep(0.2)
    
    def close_gripper(self):
        self._move_servo(ID_GRIPPER, GRIP_CLOSE, SPEED_NORMAL)
        self._wait_servo(ID_GRIPPER, GRIP_CLOSE)
        time.sleep(0.2)
    
    def home_gripper(self):
        self._move_servo(ID_GRIPPER, GRIP_HOME, SPEED_NORMAL)
        self._wait_servo(ID_GRIPPER, GRIP_HOME)
        time.sleep(0.2)
    
    # ===== Pick Sequence =====
    
    def grab_one_cube(self, ratio: float) -> bool:
        """
        Execute a complete grab sequence at the given reach ratio.
        
        Args:
            ratio: 0 (closest), 0.5 (middle), or 1 (farthest)
        
        Returns:
            True on success
        """
        try:
            print(f"\n  📦 Grabbing cube at ratio {ratio:.2f}...")
            
            self.open_gripper()
            time.sleep(0.3)
            
            self.reach_to(ratio)
            time.sleep(0.5)
            
            self.close_gripper()
            time.sleep(0.3)
            
            self.return_to_curled()
            
            self.open_gripper()
            self.home_gripper()
            
            print(f"  ✅ Cube grabbed from ratio {ratio:.2f}")
            return True
        except Exception as e:
            print(f"  ❌ Grab failed: {e}")
            return False