#!/usr/bin/env python3
"""
so101_safe_reach.py
Forward reach with safe motion sequence:
  1. Move shoulder FIRST to clear the table
  2. Then move elbow and wrist
  3. Finally adjust shoulder to final position
"""

import serial
import time
import sys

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

# Your calibrated positions
CLOSE = {
    ID_SHOULDER: 2761,
    ID_ELBOW:    2555,
    ID_WRIST:    941,
}

STRETCHED = {
    ID_SHOULDER: 3179,
    ID_ELBOW:    1313,
    ID_WRIST:    1825,
}

# Midpoint shoulder value (between close and stretched)
SHOULDER_MID = (CLOSE[ID_SHOULDER] + STRETCHED[ID_SHOULDER]) // 2  # 2970

# Gripper
GRIP_OPEN  = 800
GRIP_CLOSE = 2800
GRIP_HOME  = 1500

# Speeds
SPEED_SLOW   = 400
SPEED_NORMAL = 800

REG_TORQUE_ENABLE = 40
REG_GOAL_POSITION = 42
REG_GOAL_SPEED    = 46


# ===== LOW-LEVEL =====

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
    pos = max(0, min(4095, int(pos)))
    write_word(ser, sid, REG_GOAL_SPEED, speed)
    write_word(ser, sid, REG_GOAL_POSITION, pos)
    time.sleep(0.01)  # Small gap between commands


# ===== FORWARD REACH MODEL =====

def interpolate_positions(distance_mm, stretch_distance_mm):
    """Interpolate between CLOSE and STRETCHED."""
    t = distance_mm / stretch_distance_mm
    t = max(0.0, min(1.0, t))
    
    s = int(CLOSE[ID_SHOULDER] + t * (STRETCHED[ID_SHOULDER] - CLOSE[ID_SHOULDER]))
    e = int(CLOSE[ID_ELBOW]    + t * (STRETCHED[ID_ELBOW]    - CLOSE[ID_ELBOW]))
    w = int(CLOSE[ID_WRIST]    + t * (STRETCHED[ID_WRIST]    - CLOSE[ID_WRIST]))
    
    return s, e, w


# ===== SAFE MOTION SEQUENCES =====

def safe_reach_to(ser, target_shoulder, target_elbow, target_wrist, 
                  speed=SPEED_NORMAL, hold=0):
    """
    SAFE motion sequence to avoid hitting the table:
    
    1. Move SHOULDER FIRST toward midpoint (lifts arm up)
    2. Move ELBOW and WRIST to target positions
    3. Move SHOULDER to final target position
    
    This ensures the arm never dips below the table.
    """
    print(f"  Target: S={target_shoulder}, E={target_elbow}, W={target_wrist}")
    
    # Phase 1: Move shoulder to midpoint (between current and target)
    # This lifts/retracts the arm to safe height
    safe_shoulder = SHOULDER_MID
    print(f"  [1/3] Moving shoulder to safe midpoint ({safe_shoulder})...")
    move_servo(ser, ID_SHOULDER, safe_shoulder, speed)
    time.sleep(1.0)  # Wait for shoulder to reach midpoint
    
    # Phase 2: Move elbow and wrist to targets
    # With shoulder at safe height, these won't hit the table
    print(f"  [2/3] Moving elbow ({target_elbow}) and wrist ({target_wrist})...")
    move_servo(ser, ID_ELBOW, target_elbow, speed)
    move_servo(ser, ID_WRIST, target_wrist, speed)
    time.sleep(1.5)  # Wait for elbow/wrist to settle
    
    # Phase 3: Move shoulder to final target
    # Now the arm is configured, just rotate shoulder into place
    print(f"  [3/3] Moving shoulder to final position ({target_shoulder})...")
    move_servo(ser, ID_SHOULDER, target_shoulder, speed)
    time.sleep(1.0)
    
    if hold > 0:
        print(f"  Holding for {hold:.1f}s...")
        time.sleep(hold)
    
    print("  ✓ Safe move complete")


def safe_return_to(ser, target_shoulder, target_elbow, target_wrist,
                   speed=SPEED_NORMAL, hold=0):
    """
    SAFE return sequence (reverse of reach):
    
    1. Move SHOULDER FIRST back toward midpoint (lifts arm up)
    2. Move ELBOW and WRIST back to targets
    3. Move SHOULDER to final target
    
    This prevents the arm from dragging through the table on return.
    """
    print(f"  Target: S={target_shoulder}, E={target_elbow}, W={target_wrist}")
    
    # Phase 1: Lift shoulder to safe position first
    safe_shoulder = SHOULDER_MID
    print(f"  [1/3] Lifting shoulder to safe midpoint ({safe_shoulder})...")
    move_servo(ser, ID_SHOULDER, safe_shoulder, speed)
    time.sleep(1.0)
    
    # Phase 2: Move elbow and wrist (arm is safely lifted)
    print(f"  [2/3] Moving elbow ({target_elbow}) and wrist ({target_wrist})...")
    move_servo(ser, ID_ELBOW, target_elbow, speed)
    move_servo(ser, ID_WRIST, target_wrist, speed)
    time.sleep(1.5)
    
    # Phase 3: Move shoulder to final position
    print(f"  [3/3] Moving shoulder to final position ({target_shoulder})...")
    move_servo(ser, ID_SHOULDER, target_shoulder, speed)
    time.sleep(1.0)
    
    if hold > 0:
        print(f"  Holding for {hold:.1f}s...")
        time.sleep(hold)
    
    print("  ✓ Safe return complete")


def safe_reach_distance(ser, distance_mm, stretch_distance_mm, hold=0):
    """Reach forward to a distance using safe motion."""
    target_s, target_e, target_w = interpolate_positions(distance_mm, stretch_distance_mm)
    print(f"\n→ SAFE REACH to {distance_mm:.0f}mm (t={distance_mm/stretch_distance_mm:.2f})")
    safe_reach_to(ser, target_s, target_e, target_w, hold=hold)
    return target_s, target_e, target_w


def safe_return_distance(ser, distance_mm, stretch_distance_mm, hold=0):
    """Return to a distance using safe motion."""
    target_s, target_e, target_w = interpolate_positions(distance_mm, stretch_distance_mm)
    print(f"\n→ SAFE RETURN to {distance_mm:.0f}mm (t={distance_mm/stretch_distance_mm:.2f})")
    safe_return_to(ser, target_s, target_e, target_w, hold=hold)
    return target_s, target_e, target_w


# ===== HIGH-LEVEL SEQUENCES =====

def go_home(ser):
    """Safe home: lift shoulder first, then move everything to center."""
    print("\n→ GOING HOME (safe)...")
    
    # Lift shoulder to safe position
    print("  Lifting shoulder to safe position...")
    move_servo(ser, ID_SHOULDER, SHOULDER_MID, SPEED_NORMAL)
    time.sleep(1.0)
    
    # Move everything to center
    print("  Moving all joints to center...")
    move_servo(ser, ID_BASE,     2048, SPEED_NORMAL)
    move_servo(ser, ID_SHOULDER, 2048, SPEED_NORMAL)
    move_servo(ser, ID_ELBOW,    2048, SPEED_NORMAL)
    move_servo(ser, ID_WRIST,    2048, SPEED_NORMAL)
    move_servo(ser, ID_ROTATE,   2048, SPEED_NORMAL)
    move_servo(ser, ID_GRIPPER,  GRIP_HOME, SPEED_SLOW)
    time.sleep(1.5)
    print("  ✓ Home")


def grab_sequence(ser, grab_distance_mm, stretch_distance_mm):
    """
    Safe grab sequence:
    1. Open gripper
    2. Safe reach to grab position
    3. Close gripper
    4. Safe return to close position
    5. Open gripper
    """
    print("\n" + "=" * 55)
    print(f"  SAFE GRAB: {grab_distance_mm:.0f}mm")
    print("=" * 55)
    
    # Open gripper
    print("\n[1/5] Opening gripper...")
    move_servo(ser, ID_GRIPPER, GRIP_OPEN, SPEED_SLOW)
    time.sleep(0.5)
    
    # Safe reach
    print(f"\n[2/5] Safe reach to {grab_distance_mm:.0f}mm...")
    safe_reach_distance(ser, grab_distance_mm, stretch_distance_mm, hold=1.0)
    
    # Grab
    print("\n[3/5] Closing gripper...")
    move_servo(ser, ID_GRIPPER, GRIP_CLOSE, SPEED_SLOW)
    time.sleep(0.5)
    
    # Safe return
    print("\n[4/5] Safe return to close position...")
    safe_return_distance(ser, 0, stretch_distance_mm, hold=1.0)
    
    # Release
    print("\n[5/5] Opening gripper...")
    move_servo(ser, ID_GRIPPER, GRIP_OPEN, SPEED_SLOW)
    time.sleep(0.5)
    move_servo(ser, ID_GRIPPER, GRIP_HOME, SPEED_SLOW)
    
    print("\n✓ Safe grab complete!")


def demo(ser, stretch_distance_mm):
    """Demo the safe motion."""
    print("\n" + "=" * 55)
    print("  SAFE MOTION DEMO")
    print("=" * 55)
    
    # Start from close
    print("\n--- Moving to CLOSE position ---")
    safe_return_distance(ser, 0, stretch_distance_mm)
    time.sleep(1)
    
    # Reach to 50%
    print("\n--- Reaching to 50% ---")
    safe_reach_distance(ser, stretch_distance_mm * 0.5, stretch_distance_mm, hold=2.0)
    time.sleep(0.5)
    
    # Reach to 100%
    print("\n--- Reaching to 100% ---")
    safe_reach_distance(ser, stretch_distance_mm, stretch_distance_mm, hold=2.0)
    time.sleep(0.5)
    
    # Return to close
    print("\n--- Returning to CLOSE ---")
    safe_return_distance(ser, 0, stretch_distance_mm)
    
    print("\n✓ Demo complete!")


# ===== INTERACTIVE =====

def interactive(ser, stretch_distance_mm):
    """Interactive control with safe motions."""
    print("\n" + "=" * 55)
    print("  SAFE INTERACTIVE CONTROL")
    print("=" * 55)
    print(f"""
Commands:
  r <mm>     - Safe reach to distance
  b <mm>     - Safe return to distance  
  g <mm>     - Safe grab at distance
  o          - Open gripper
  c          - Close gripper
  h          - Go home (safe)
  d          - Run demo
  q          - Quit

Stretch distance: {stretch_distance_mm:.0f}mm
Close values:     S={CLOSE[ID_SHOULDER]}, E={CLOSE[ID_ELBOW]}, W={CLOSE[ID_WRIST]}
Stretched values: S={STRETCHED[ID_SHOULDER]}, E={STRETCHED[ID_ELBOW]}, W={STRETCHED[ID_WRIST]}
""")
    
    while True:
        try:
            cmd = input("> ").strip().lower()
            
            if cmd == 'q':
                break
            elif cmd == 'o':
                print("Opening gripper...")
                move_servo(ser, ID_GRIPPER, GRIP_OPEN, SPEED_SLOW)
                time.sleep(0.3)
            elif cmd == 'c':
                print("Closing gripper...")
                move_servo(ser, ID_GRIPPER, GRIP_CLOSE, SPEED_SLOW)
                time.sleep(0.3)
            elif cmd == 'h':
                go_home(ser)
            elif cmd == 'd':
                demo(ser, stretch_distance_mm)
            elif cmd.startswith('r '):
                dist = float(cmd.split()[1])
                safe_reach_distance(ser, dist, stretch_distance_mm, hold=3.0)
            elif cmd.startswith('b '):
                dist = float(cmd.split()[1])
                safe_return_distance(ser, dist, stretch_distance_mm, hold=3.0)
            elif cmd.startswith('g '):
                dist = float(cmd.split()[1])
                grab_sequence(ser, dist, stretch_distance_mm)
            else:
                print("  Unknown command. Try: r, b, g, o, c, h, d, q")
                
        except KeyboardInterrupt:
            break
        except Exception as e:
            print(f"  Error: {e}")


# ===== MAIN =====

def main():
    print("SO-101 Safe Forward Reach")
    print("=" * 55)
    
    port = PORT
    stretch_distance_mm = 200  # Default
    
    # Parse args
    args = sys.argv[1:]
    i = 0
    while i < len(args):
        if args[i] == '--port' and i + 1 < len(args):
            port = args[i + 1]
            i += 2
        elif args[i] == '--max-dist' and i + 1 < len(args):
            stretch_distance_mm = float(args[i + 1])
            i += 2
        else:
            i += 1
    
    print(f"\nStretch distance: {stretch_distance_mm:.0f}mm")
    print(f"Safe shoulder midpoint: {SHOULDER_MID}")
    
    # Connect
    print(f"\nConnecting to {port}...")
    try:
        ser = serial.Serial(port, BAUD, timeout=0.05)
        time.sleep(1)
        print("✓ Connected!")
    except Exception as e:
        print(f"✗ Failed: {e}")
        sys.exit(1)
    
    # Enable torque
    for sid in [ID_BASE, ID_SHOULDER, ID_ELBOW, ID_WRIST, ID_ROTATE, ID_GRIPPER]:
        enable_torque(ser, sid)
    time.sleep(0.3)
    
    try:
        # Parse command
        cmd = sys.argv[1].lower() if len(sys.argv) >= 2 and not sys.argv[1].startswith('--') else 'interactive'
        
        if cmd == 'interactive' or cmd == 'i':
            interactive(ser, stretch_distance_mm)
        elif cmd == 'demo':
            demo(ser, stretch_distance_mm)
        elif cmd == 'grab':
            dist = float(sys.argv[2]) if len(sys.argv) >= 3 and not sys.argv[2].startswith('--') else stretch_distance_mm * 0.7
            grab_sequence(ser, dist, stretch_distance_mm)
        elif cmd == 'reach':
            dist = float(sys.argv[2]) if len(sys.argv) >= 3 else stretch_distance_mm * 0.5
            safe_reach_distance(ser, dist, stretch_distance_mm, hold=3.0)
        elif cmd == 'home':
            go_home(ser)
        else:
            try:
                dist = float(cmd)
                safe_reach_distance(ser, dist, stretch_distance_mm, hold=3.0)
            except ValueError:
                interactive(ser, stretch_distance_mm)
    
    except KeyboardInterrupt:
        print("\n\n⚠ Interrupted!")
    finally:
        print("\nShutting down...")
        try:
            go_home(ser)
        except:
            pass
        time.sleep(1.5)
        for sid in [ID_BASE, ID_SHOULDER, ID_ELBOW, ID_WRIST, ID_ROTATE, ID_GRIPPER]:
            disable_torque(ser, sid)
        ser.close()
        print("✓ Done!")


if __name__ == "__main__":
    main()
