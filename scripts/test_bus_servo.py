#!/usr/bin/env python3
"""Test Waveshare Bus Servo Adapter with ID-configured servos"""
import serial
import time
import sys

def feetech_cmd(ser, servo_id, cmd, params=None):
    """Send Feetech protocol command and return response"""
    if params is None:
        params = []
    
    length = len(params) + 2
    packet = bytes([0xFF, 0xFF, servo_id, length, cmd] + params)
    checksum = ~(sum(packet[2:]) & 0xFF) & 0xFF
    packet += bytes([checksum])
    
    ser.write(packet)
    time.sleep(0.1)  # Give more time for response
    
    # Read response
    if ser.in_waiting:
        resp = ser.read(ser.in_waiting)
        # Skip status/echo bytes at start - look for servo response (FF FF ID)
        for i in range(len(resp) - 1):
            if resp[i:i+2] == bytes([0xFF, 0xFF]):
                return resp[i:]  # Return from FF FF onwards
        return resp
    return None

def set_position(ser, servo_id, position, move_time=500):
    """Set servo position (0-4095) with speed"""
    pos_low = position & 0xFF
    pos_high = (position >> 8) & 0xFF
    time_low = move_time & 0xFF
    time_high = (move_time >> 8) & 0xFF
    return feetech_cmd(ser, servo_id, 0x1E, [pos_low, pos_high, time_low, time_high])

def read_position(ser, servo_id):
    """Read current position (CMD 0x1C)"""
    return feetech_cmd(ser, servo_id, 0x1C)

def set_led(ser, servo_id, state):
    """Turn LED on/off (0=off, 1=on) for identification"""
    return feetech_cmd(ser, servo_id, 0x0A, [state])

# Connect to bus servo adapter
PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM0'
BAUD = 1000000

print(f"Connecting to {PORT} at {BAUD} baud...")
try:
    ser = serial.Serial(PORT, BAUD, timeout=0.5)
    print("✓ Connected!")
except Exception as e:
    print(f"✗ Failed to connect: {e}")
    sys.exit(1)

# Test each servo ID
found_servos = []
print("\n=== Scanning for servos (IDs 1-6) ===")
for servo_id in range(1, 7):
    print(f"\nServo ID {servo_id}:")
    
    # Ping
    resp = feetech_cmd(ser, servo_id, 0x01)
    
    if resp and len(resp) >= 6:
        # Valid response: FF FF ID LEN ERR [PARAMS] CHK
        error = resp[4]
        if error == 0:
            print(f"  ✓ Servo found! (No error)")
            found_servos.append(servo_id)
            
            # Try to read position
            time.sleep(0.05)
            pos_resp = read_position(ser, servo_id)
            if pos_resp and len(pos_resp) > 6:
                pos_low = pos_resp[5]
                pos_high = pos_resp[6]
                position = pos_low | (pos_high << 8)
                print(f"  Current position: {position}/4095")
            
            # Blink LED to identify
            set_led(ser, servo_id, 1)
            time.sleep(0.2)
            set_led(ser, servo_id, 0)
        else:
            print(f"  ⚠ Error code: {error}")
    else:
        print(f"  ✗ No response or invalid response: {resp.hex() if resp else 'None'}")

print(f"\n=== Found {len(found_servos)} servo(s): {found_servos} ===")

# Test movement if servos found
if found_servos:
    print("\n=== Testing Movement ===")
    
    # Move each servo to mid position slowly
    for servo_id in found_servos:
        print(f"\nMoving Servo {servo_id} to mid position (2048)...")
        set_position(ser, servo_id, 2048, move_time=1000)  # Slow movement
        time.sleep(1.5)
    
    # Move to low position
    for servo_id in found_servos:
        print(f"Moving Servo {servo_id} to low position (512)...")
        set_position(ser, servo_id, 512, move_time=1000)
        time.sleep(1.5)
    
    # Back to mid
    for servo_id in found_servos:
        print(f"Moving Servo {servo_id} to mid position (2048)...")
        set_position(ser, servo_id, 2048, move_time=1000)
        time.sleep(1.5)

# Print mapping suggestion
if found_servos:
    print("\n=== Suggested Channel Mapping for so101_arm.py ===")
    print("Based on typical SO-101 arm configuration:")
    arm_parts = ['Shoulder', 'Elbow', 'Wrist', 'Gripper']
    for i, part in enumerate(arm_parts[:len(found_servos)]):
        print(f"  CH_{part.upper()} = {i}  # Servo ID {found_servos[i]}")
    
    print("\nAdd this to your so101_arm.py:")
    print(f"SERVO_IDS = {found_servos}  # Found servo IDs in order")

ser.close()
print("\n✓ Test complete!")
