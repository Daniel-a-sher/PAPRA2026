#!/usr/bin/env python3
"""
so101_arm_sts3215.py
SO-101 arm control using STS3215 direct protocol.
Includes 5-second hold at target positions.
"""

import os, sys, math, time, signal, argparse
from typing import Optional, Tuple

# ===== CONFIGURATION =====
PORT = "/dev/ttyACM0"
BAUD = 1000000

# Servo IDs
ID_BASE     = 1
ID_SHOULDER = 2
ID_ELBOW    = 3
ID_WRIST    = 4
ID_ROTATE   = 5
ID_GRIPPER  = 6

# Arm geometry
L1 = 135.0
L2 = 120.0

# Center position
CENTER = 2048
STEPS_PER_DEG = 4096 / 360.0

# Recorded positions
POS_CLOSE = {
    ID_SHOULDER: 2761,
    ID_ELBOW:    2555,
    ID_WRIST:    941,
}

POS_STRETCHED = {
    ID_SHOULDER: 3179,
    ID_ELBOW:    1313,
    ID_WRIST:    1825,
}

# Gripper
GRIP_OPEN_RAW  = 800
GRIP_CLOSE_RAW = 2800
GRIP_HOME_RAW  = 1500

# Speeds
SPEED_SLOW   = 400
SPEED_NORMAL = 800
SPEED_FAST   = 1200

# Motion
CART_STEPS_DEFAULT = 40
CART_DWELL_S       = 0.02
HOLD_TIME_S        = 5.0   # <-- HOLD DURATION

# STS3215 Registers
REG_TORQUE_ENABLE = 40
REG_GOAL_POSITION = 42
REG_GOAL_SPEED    = 46


# ===== LOW-LEVEL PROTOCOL =====

def checksum(data):
    return (~sum(data)) & 0xFF

def write_byte(ser, sid, addr, val):
    pkt = [0xFF, 0xFF, sid, 4, 0x03, addr, val]
    pkt.append(checksum(pkt[2:]))
    ser.write(bytes(pkt))
    time.sleep(0.001)

def write_word(ser, sid, addr, val):
    lo = val & 0xFF
    hi = (val >> 8) & 0xFF
    pkt = [0xFF, 0xFF, sid, 5, 0x03, addr, lo, hi]
    pkt.append(checksum(pkt[2:]))
    ser.write(bytes(pkt))
    time.sleep(0.001)

def enable_torque(ser, sid):
    write_byte(ser, sid, REG_TORQUE_ENABLE, 1)

def disable_torque(ser, sid):
    write_byte(ser, sid, REG_TORQUE_ENABLE, 0)

def move_servo(ser, sid, pos, speed=SPEED_NORMAL):
    """Move servo to raw position (0-4095)."""
    pos = max(0, min(4095, int(pos)))
    write_word(ser, sid, REG_GOAL_SPEED, speed)
    write_word(ser, sid, REG_GOAL_POSITION, pos)


# ===== ARM CONTROLLER =====

class SO101Arm:
    """SO-101 arm using STS3215 direct protocol."""
    
    def __init__(self, ser):
        self.ser = ser
        self.s_deg = 0.0
        self.e_deg = 90.0
        self.w_deg = 0.0
    
    def enable_all(self):
        for sid in [ID_BASE, ID_SHOULDER, ID_ELBOW, ID_WRIST, ID_ROTATE, ID_GRIPPER]:
            enable_torque(self.ser, sid)
        time.sleep(0.2)
    
    def disable_all(self):
        for sid in [ID_BASE, ID_SHOULDER, ID_ELBOW, ID_WRIST, ID_ROTATE, ID_GRIPPER]:
            disable_torque(self.ser, sid)
    
    def deg_to_raw(self, deg, center_offset=0):
        """Convert degrees to raw position."""
        return int(CENTER + center_offset + deg * STEPS_PER_DEG)
    
    # ===== INVERSE KINEMATICS =====
    def ik(self, x, z):
        """Solve IK for shoulder, elbow, wrist."""
        r2 = x*x + z*z
        r = math.sqrt(r2)
        
        if r > (L1 + L2) or r < abs(L1 - L2):
            return None
        
        cos_e = (r2 - L1*L1 - L2*L2) / (2 * L1 * L2)
        cos_e = max(-1.0, min(1.0, cos_e))
        e = math.degrees(math.acos(cos_e))
        
        alpha = math.atan2(z, x)
        beta = math.atan2(L2 * math.sin(math.radians(e)),
                          L1 + L2 * math.cos(math.radians(e)))
        s = math.degrees(alpha - beta)
        w = -(s + e)
        
        return s, e, w
    
    # ===== MOVEMENT WITH HOLD =====
    def move_to(self, x, z, steps=CART_STEPS_DEFAULT, dwell=CART_DWELL_S, hold=HOLD_TIME_S):
        """
        Cartesian move using IK.
        
        Args:
            x, z:    Target position in mm
            steps:   Number of interpolation steps
            dwell:   Time between steps
            hold:    Time to hold at final position (seconds)
        """
        sol = self.ik(x, z)
        if sol is None:
            raise ValueError(f"Out of reach: ({x:.1f}, {z:.1f})")
        
        s2, e2, w2 = sol
        s1, e1, w1 = self.s_deg, self.e_deg, self.w_deg
        
        print(f"  Moving to x={x:.0f}mm, z={z:.0f}mm")
        print(f"    Shoulder: {s2:.1f}°  Elbow: {e2:.1f}°  Wrist: {w2:.1f}°")
        
        # Interpolate movement
        for i in range(1, steps + 1):
            a = i / steps
            self.s_deg = s1 + a * (s2 - s1)
            self.e_deg = e1 + a * (e2 - e1)
            self.w_deg = w1 + a * (w2 - w1)
            
            s_pos = self.deg_to_raw(self.s_deg)
            e_pos = self.deg_to_raw(self.e_deg, 90 * STEPS_PER_DEG)
            w_pos = self.deg_to_raw(self.w_deg)
            
            move_servo(self.ser, ID_SHOULDER, s_pos, SPEED_NORMAL)
            move_servo(self.ser, ID_ELBOW, e_pos, SPEED_NORMAL)
            move_servo(self.ser, ID_WRIST, w_pos, SPEED_NORMAL)
            
            time.sleep(dwell)
        
        # ===== HOLD AT TARGET =====
        if hold > 0:
            print(f"    Holding for {hold:.1f} seconds...")
            self._hold_until(hold)
            print(f"    Hold complete")
    
    def _hold_until(self, seconds):
        """
        Hold position for specified seconds.
        Displays countdown in terminal.
        """
        remaining = seconds
        while remaining > 0:
            # Re-send current positions to keep servos engaged
            s_pos = self.deg_to_raw(self.s_deg)
            e_pos = self.deg_to_raw(self.e_deg, 90 * STEPS_PER_DEG)
            w_pos = self.deg_to_raw(self.w_deg)
            
            move_servo(self.ser, ID_SHOULDER, s_pos, SPEED_NORMAL)
            move_servo(self.ser, ID_ELBOW, e_pos, SPEED_NORMAL)
            move_servo(self.ser, ID_WRIST, w_pos, SPEED_NORMAL)
            
            mins = int(remaining // 60)
            secs = int(remaining % 60)
            print(f"    ⏱ {mins:02d}:{secs:02d} remaining", end='\r')
            
            time.sleep(min(1.0, remaining))
            remaining -= 1.0
        
        print(" " * 40, end='\r')  # Clear the countdown line
    
    def move_line(self, x1, z1, x2, z2, steps=40, dwell=0.02, hold=HOLD_TIME_S):
        """Straight line with hold at the end."""
        for i in range(1, steps + 1):
            a = i / steps
            xi = x1 + a*(x2-x1)
            zi = z1 + a*(z2-z1)
            # Only hold on the LAST step
            h = hold if i == steps else 0
            self.move_to(xi, zi, steps=1, dwell=dwell, hold=h)
    
    # ===== RECORDED POSITIONS =====
    def go_to_close(self, hold=HOLD_TIME_S):
        """Move to recorded 'close' position with hold."""
        print("→ Moving to CLOSE position...")
        for sid, pos in POS_CLOSE.items():
            move_servo(self.ser, sid, pos, SPEED_NORMAL)
        time.sleep(1.5)
        print(f"  Holding for {hold:.1f}s...")
        time.sleep(hold)
        print("  ✓ Close position")
    
    def go_to_stretched(self, hold=HOLD_TIME_S):
        """Move to recorded 'stretched' position with hold."""
        print("→ Moving to STRETCHED position...")
        for sid, pos in POS_STRETCHED.items():
            move_servo(self.ser, sid, pos, SPEED_NORMAL)
        time.sleep(1.5)
        print(f"  Holding for {hold:.1f}s...")
        time.sleep(hold)
        print("  ✓ Stretched position")
    
    def move_straight_line(self, start, end, steps=50, dwell=0.03, hold=HOLD_TIME_S):
        """Interpolate between two raw position sets, with hold at end."""
        ids = [ID_SHOULDER, ID_ELBOW, ID_WRIST]
        
        for i in range(steps + 1):
            t = i / steps
            for sid in ids:
                pos = int(start[sid] + (end[sid] - start[sid]) * t)
                move_servo(self.ser, sid, pos, SPEED_NORMAL)
            time.sleep(dwell)
        
        # Hold at final position
        if hold > 0:
            print(f"  Holding for {hold:.1f}s...")
            time.sleep(hold)
    
    # ===== GRIPPER =====
    def open_gripper(self):
        print("  Opening gripper...")
        move_servo(self.ser, ID_GRIPPER, GRIP_OPEN_RAW, SPEED_SLOW)
        time.sleep(0.5)
    
    def close_gripper(self):
        print("  Closing gripper...")
        move_servo(self.ser, ID_GRIPPER, GRIP_CLOSE_RAW, SPEED_SLOW)
        time.sleep(0.5)
    
    def gripper_home(self):
        move_servo(self.ser, ID_GRIPPER, GRIP_HOME_RAW, SPEED_SLOW)
        time.sleep(0.3)
    
    # ===== HOME =====
    def home(self):
        """Move to center position."""
        print("Moving to home...")
        move_servo(self.ser, ID_BASE,     CENTER, SPEED_NORMAL)
        move_servo(self.ser, ID_SHOULDER, CENTER, SPEED_NORMAL)
        move_servo(self.ser, ID_ELBOW,    CENTER, SPEED_NORMAL)
        move_servo(self.ser, ID_WRIST,    CENTER, SPEED_NORMAL)
        move_servo(self.ser, ID_ROTATE,   CENTER, SPEED_NORMAL)
        move_servo(self.ser, ID_GRIPPER,  GRIP_HOME_RAW, SPEED_SLOW)
        self.s_deg, self.e_deg, self.w_deg = 0.0, 90.0, 0.0
        time.sleep(1.5)
        print("  ✓ Home")


# ===== COMMANDS =====

def pick_sequence(arm):
    """Simple pick sequence with holds."""
    print("\n" + "=" * 50)
    print("PICK SEQUENCE")
    print("=" * 50)
    
    arm.open_gripper()
    time.sleep(0.5)
    
    arm.go_to_stretched(hold=2.0)   # Hold 2s before grab
    time.sleep(0.5)
    
    arm.close_gripper()
    time.sleep(0.5)
    
    arm.go_to_close(hold=3.0)       # Hold 3s after grab
    time.sleep(0.5)
    
    arm.open_gripper()
    time.sleep(0.5)
    arm.gripper_home()
    
    print("✓ Pick sequence complete!")


# ===== MAIN =====

def main():
    print("SO-101 Arm Control (STS3215 Protocol)")
    print("=" * 50)
    
    port = PORT
    for i, arg in enumerate(sys.argv):
        if arg == '--port' and i + 1 < len(sys.argv):
            port = sys.argv[i + 1]
    
    print(f"Connecting to {port}...")
    try:
        import serial
        ser = serial.Serial(port, BAUD, timeout=0.05)
        time.sleep(1)
        print("✓ Connected!")
    except Exception as e:
        print(f"✗ Failed: {e}")
        sys.exit(1)
    
    arm = SO101Arm(ser)
    
    try:
        arm.enable_all()
        
        if len(sys.argv) >= 2:
            cmd = sys.argv[1].lower()
            
            if cmd == 'pick':
                pick_sequence(arm)
            elif cmd == 'close':
                arm.go_to_close()
            elif cmd == 'stretched':
                arm.go_to_stretched()
            elif cmd == 'line':
                arm.go_to_close(hold=0)
                time.sleep(0.5)
                arm.move_straight_line(POS_CLOSE, POS_STRETCHED, steps=60, hold=5.0)
                time.sleep(0.5)
                arm.move_straight_line(POS_STRETCHED, POS_CLOSE, steps=60, hold=5.0)
            elif cmd == 'open':
                arm.open_gripper()
            elif cmd == 'close_grip':
                arm.close_gripper()
            elif cmd == 'home':
                arm.home()
            elif cmd == 'goto':
                if len(sys.argv) >= 4:
                    x = float(sys.argv[2])
                    z = float(sys.argv[3])
                    arm.move_to(x, z, hold=5.0)
            else:
                print(f"Unknown: {cmd}")
                print("Commands: pick, close, stretched, line, open, close_grip, home, goto x z")
        else:
            # Default demo with holds
            arm.go_to_close(hold=0)
            time.sleep(0.5)
            arm.move_straight_line(POS_CLOSE, POS_STRETCHED, steps=50, hold=5.0)
            time.sleep(0.5)
            arm.move_straight_line(POS_STRETCHED, POS_CLOSE, steps=50, hold=5.0)
            arm.home()
    
    except KeyboardInterrupt:
        print("\n⚠ Interrupted!")
    except Exception as e:
        print(f"\n✗ Error: {e}")
        import traceback
        traceback.print_exc()
    finally:
        print("\nShutting down...")
        arm.home()
        time.sleep(1.5)
        arm.disable_all()
        ser.close()
        print("✓ Done!")


if __name__ == "__main__":
    main()
