#!/usr/bin/env python3
"""
so101_monitor.py
Continuously reads and displays all servo positions and approximate joint angles.
Press Ctrl+C to exit.
"""

import serial
import time
import sys
import os

# ===== CONFIGURATION =====
PORT = "/dev/ttyACM0"
BAUD = 1000000

# Servo IDs
SERVOS = {
    1: "Base      ",
    2: "Shoulder  ",
    3: "Elbow     ",
    4: "Wrist     ",
    5: "Rotate    ",
    6: "Gripper   ",
}

# Direction configuration (same as your arm code)
DIRECTION = {
    1: -1,
    2: -1,
    3: -1,
    4: -1,
    5: -1,
    6: -1,
}

# STS3215 Registers
REG_PRESENT_POS = 56

# For displaying approximate angles
CENTER = 2048
STEPS_PER_DEG = 4096 / 360.0


def checksum(data):
    return (~sum(data)) & 0xFF

def read_raw_position(ser, servo_id):
    """Read raw position from a servo."""
    pkt = [0xFF, 0xFF, servo_id, 4, 0x02, REG_PRESENT_POS, 2]
    pkt.append(checksum(pkt[2:]))
    ser.write(bytes(pkt))
    time.sleep(0.003)
    resp = ser.read(8)
    if len(resp) >= 7:
        return resp[5] + (resp[6] << 8)
    return None

def raw_to_angle(raw_pos, servo_id):
    """Convert raw position to approximate angle, accounting for direction."""
    direction = DIRECTION.get(servo_id, 1)
    if direction == -1:
        raw_pos = 4095 - raw_pos
    
    # Angle relative to center
    delta = raw_pos - CENTER
    angle = delta / STEPS_PER_DEG
    return angle

def clear_screen():
    """Clear terminal screen."""
    os.system('clear' if os.name == 'posix' else 'cls')

def main():
    print("SO-101 Servo Monitor")
    print("=" * 70)
    print(f"Port: {PORT}")
    print("Press Ctrl+C to exit\n")
    
    # Open serial
    try:
        ser = serial.Serial(PORT, BAUD, timeout=0.05)
        time.sleep(1)
        print("✓ Connected!\n")
    except Exception as e:
        print(f"✗ Failed to open {PORT}: {e}")
        sys.exit(1)
    
    print("Reading servo positions...")
    print("(Close gripper/open gripper to see gripper changes)\n")
    time.sleep(1)
    
    try:
        while True:
            clear_screen()
            
            # Header
            print("=" * 70)
            print("  SO-101 SERVO MONITOR")
            print("=" * 70)
            print(f"  {'ID':<4} {'Name':<12} {'Raw Pos':<10} {'Flipped':<10} {'~Angle°':<10} {'Bar'}")
            print("-" * 70)
            
            total_ok = 0
            
            for sid in sorted(SERVOS.keys()):
                name = SERVOS[sid]
                raw = read_raw_position(ser, sid)
                
                if raw is not None:
                    total_ok += 1
                    
                    # Apply direction flip for display
                    direction = DIRECTION.get(sid, 1)
                    if direction == -1:
                        flipped = 4095 - raw
                    else:
                        flipped = raw
                    
                    # Approximate angle
                    angle = (flipped - CENTER) / STEPS_PER_DEG
                    
                    # Bar graph (simple ASCII)
                    bar_len = 30
                    pos_norm = flipped / 4095.0
                    filled = int(pos_norm * bar_len)
                    bar = "█" * filled + "░" * (bar_len - filled)
                    
                    print(f"  {sid:<4} {name:<12} {raw:<10} {flipped:<10} {angle:>+7.1f}°  {bar}")
                else:
                    print(f"  {sid:<4} {name:<12} {'NO RESPONSE':<10}")
            
            print("-" * 70)
            print(f"  Responding: {total_ok}/{len(SERVOS)}  |  Press Ctrl+C to exit")
            print("=" * 70)
            
            time.sleep(0.5)
            
    except KeyboardInterrupt:
        print("\n\nExiting...")
    finally:
        ser.close()
        print("✓ Done!")


if __name__ == "__main__":
    main()
