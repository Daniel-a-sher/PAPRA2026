#!/usr/bin/env python3
"""
so101_direct_test.py
Direct serial control for SO-101 via Waveshare adapter.
Bypasses library API issues using raw STS3215 protocol.
"""

import serial
import time
import sys

# ===== CONFIGURATION =====
PORT = "/dev/ttyACM0"
BAUD = 1000000

SERVO_IDS = [1, 2, 3, 4, 5, 6]

# STS3215 register addresses
EEPROM_TORQUE_ENABLE = 40
SRAM_GOAL_POSITION = 42
SRAM_GOAL_SPEED = 46
SRAM_PRESENT_POSITION = 56

def checksum(data):
    """Calculate STS3215 checksum"""
    return (~sum(data)) & 0xFF

def write_byte(ser, servo_id, address, value):
    """Write a single byte to a servo register"""
    packet = [0xFF, 0xFF, servo_id, 4, 0x03, address, value]
    packet.append(checksum(packet[2:]))
    ser.write(bytes(packet))
    time.sleep(0.001)

def write_word(ser, servo_id, address, value):
    """Write a 2-byte word to a servo register"""
    lo = value & 0xFF
    hi = (value >> 8) & 0xFF
    packet = [0xFF, 0xFF, servo_id, 5, 0x03, address, lo, hi]
    packet.append(checksum(packet[2:]))
    ser.write(bytes(packet))
    time.sleep(0.001)

def read_word(ser, servo_id, address):
    """Read a 2-byte word from a servo register"""
    packet = [0xFF, 0xFF, servo_id, 4, 0x02, address, 2]
    packet.append(checksum(packet[2:]))
    ser.write(bytes(packet))
    time.sleep(0.005)
    
    # Read response (expect 8 bytes)
    response = ser.read(8)
    if len(response) >= 7:
        return response[5] + (response[6] << 8)
    return None

def enable_torque(ser, servo_id):
    """Enable torque on a servo"""
    write_byte(ser, servo_id, EEPROM_TORQUE_ENABLE, 1)
    print(f"   ✓ Servo {servo_id} torque enabled")

def disable_torque(ser, servo_id):
    """Disable torque on a servo"""
    write_byte(ser, servo_id, EEPROM_TORQUE_ENABLE, 0)

def move_servo(ser, servo_id, position, speed=1000):
    """Move servo to position with speed"""
    write_word(ser, servo_id, SRAM_GOAL_SPEED, speed)
    write_word(ser, servo_id, SRAM_GOAL_POSITION, position)

def read_position(ser, servo_id):
    """Read current servo position"""
    return read_word(ser, servo_id, SRAM_PRESENT_POSITION)


def main():
    print("SO-101 Direct Serial Test")
    print("=" * 45)
    
    # Open serial port
    print(f"\n1. Connecting to {PORT}...")
    try:
        ser = serial.Serial(PORT, BAUD, timeout=0.05)
        time.sleep(1)
        print("   ✓ Connected!")
    except Exception as e:
        print(f"   ✗ Failed: {e}")
        sys.exit(1)
    
    # Read current positions
    print("\n2. Reading current positions...")
    positions = {}
    for sid in SERVO_IDS:
        pos = read_position(ser, sid)
        positions[sid] = pos
        if pos is not None:
            print(f"   Servo {sid}: {pos}")
        else:
            print(f"   Servo {sid}: no response")
    
    # Enable torque
    print("\n3. Enabling torque...")
    for sid in SERVO_IDS:
        enable_torque(ser, sid)
    time.sleep(0.3)
    
    # Move to center
    CENTER = 2048
    print(f"\n4. Moving all servos to center ({CENTER})...")
    for sid in SERVO_IDS:
        move_servo(ser, sid, CENTER, speed=800)
        print(f"   Servo {sid} -> {CENTER}")
    time.sleep(2)
    print("   ✓ Movement complete")
    
    # Test gripper (servo 6)
    print("\n5. Testing gripper...")
    print("   Opening...")
    move_servo(ser, 6, 1000, speed=500)
    time.sleep(1)
    print("   Closing...")
    move_servo(ser, 6, 2800, speed=500)
    time.sleep(1)
    print("   Centering...")
    move_servo(ser, 6, CENTER, speed=500)
    time.sleep(1)
    print("   ✓ Gripper test complete")
    
    # Read final positions
    print("\n6. Final positions:")
    for sid in SERVO_IDS:
        pos = read_position(ser, sid)
        print(f"   Servo {sid}: {pos}")
    
    # Disable torque
    print("\n7. Disabling torque...")
    for sid in SERVO_IDS:
        disable_torque(ser, sid)
    
    ser.close()
    print("\n   ✓ Done!")
    print("\n" + "=" * 45)
    print("If servos moved, your hardware setup works!")
    print("If not, check external 12V power supply.")


if __name__ == "__main__":
    main()
