"""
Mobile Base Controller - Simple Time-Based 3-Wheel Omnidrive

Uses STS3215 servos in continuous rotation mode for movement.
No IMU - movement is controlled by timed commands.
"""

import time
from typing import Optional


class MobileBase:
    """
    Simple time-based mobile base with 3 omnidirectional wheels.
    
    Uses STS3215 servos in continuous rotation mode:
    - Speed is controlled by pulse width (0-4095)
    - Center (2048) = stopped
    - > 2048 = one direction, < 2048 = opposite direction
    - For omnidirectional drive, all 3 wheels work together
    
    Movement is time-based since there's no position feedback.
    """
    
    # STS3215 Registers
    REG_TORQUE_ENABLE = 40
    REG_GOAL_POSITION = 42
    REG_GOAL_SPEED = 46
    REG_PRESENT_POSITION = 56
    
    def __init__(self, port: str = "/dev/ttyUSB0", baud: int = 1000000,
                 left_id: int = 1, right_id: int = 2, rear_id: int = 3):
        self.port = port
        self.baud = baud
        
        # Motor servo IDs
        self.left_id = left_id
        self.right_id = right_id
        self.rear_id = rear_id
        
        # Serial connection
        self.ser = None
        self.connected = False
        
        # Speed settings (pulse width)
        self.speed_stop = 2048
        self.speed_slow = 2300
        self.speed_normal = 2600
        self.speed_fast = 2900
        
        # Movement timing
        self.station_travel_time = 2.0  # Seconds between stations
        self.return_home_time = 6.0     # Seconds to return home
        
        # Current state
        self.is_moving_flag = False
    
    # ===== Serial Protocol (STS3215) =====
    
    def _checksum(self, data):
        """Calculate checksum for STS3215 packet."""
        return (~sum(data)) & 0xFF
    
    def _write_byte(self, servo_id: int, addr: int, val: int):
        """Write a single byte to a servo register."""
        pkt = [0xFF, 0xFF, servo_id, 4, 0x03, addr, val]
        pkt.append(self._checksum(pkt[2:]))
        self.ser.write(bytes(pkt))
        self.ser.flush()
        time.sleep(0.001)
    
    def _write_word(self, servo_id: int, addr: int, val: int):
        """Write a 2-byte word to a servo register."""
        lo = val & 0xFF
        hi = (val >> 8) & 0xFF
        pkt = [0xFF, 0xFF, servo_id, 5, 0x03, addr, lo, hi]
        pkt.append(self._checksum(pkt[2:]))
        self.ser.write(bytes(pkt))
        self.ser.flush()
        time.sleep(0.001)
    
    def _enable_torque(self, servo_id: int):
        """Enable torque on a servo."""
        self._write_byte(servo_id, self.REG_TORQUE_ENABLE, 1)
    
    def _disable_torque(self, servo_id: int):
        """Disable torque on a servo."""
        self._write_byte(servo_id, self.REG_TORQUE_ENABLE, 0)
    
    def _set_speed(self, servo_id: int, speed: int):
        """
        Set a servo to continuous rotation at given speed.
        Speed is a pulse width value (0-4095, center=2048).
        """
        speed = max(0, min(4095, int(speed)))
        self._write_word(servo_id, self.REG_GOAL_SPEED, 100)  # Max speed mode
        self._write_word(servo_id, self.REG_GOAL_POSITION, speed)
    
    # ===== Connection =====
    
    def connect(self) -> bool:
        """Connect to the mobile base hardware."""
        print(f"[BASE] Connecting to mobile base on {self.port}...")
        
        try:
            import serial
            self.ser = serial.Serial(self.port, self.baud, timeout=0.05)
            time.sleep(1)
            
            # Enable torque on all motors
            for motor_id in [self.left_id, self.right_id, self.rear_id]:
                self._enable_torque(motor_id)
            time.sleep(0.3)
            
            # Make sure all motors are stopped
            self.stop()
            
            self.connected = True
            print(f"[BASE] Connected (3-wheel omnidrive, time-based)")
            return True
            
        except Exception as e:
            print(f"[BASE ERROR] {e}")
            return False
    
    def disconnect(self):
        """Disconnect from the mobile base."""
        if self.ser:
            try:
                self.stop()
                time.sleep(0.1)
                for motor_id in [self.left_id, self.right_id, self.rear_id]:
                    self._disable_torque(motor_id)
                self.ser.close()
            except:
                pass
        
        self.connected = False
        print("[BASE] Disconnected")
    
    # ===== Speed Calculations =====
    
    def _speed_for_direction(self, base_speed: int, direction: str) -> int:
        """
        Convert a base speed to the correct direction.
        
        base_speed: speed value > 2048 (e.g., 2300, 2600, 2900)
        direction: "right" or "left"
        
        Right = speed value > 2048
        Left = 2048 - (speed - 2048)
        """
        if direction == "right":
            return base_speed
        else:  # left
            offset = base_speed - self.speed_stop
            return self.speed_stop - offset
    
    # ===== Basic Movement =====
    
    def stop(self):
        """Stop all motors immediately."""
        if not self.connected:
            return
        
        for motor_id in [self.left_id, self.right_id, self.rear_id]:
            self._set_speed(motor_id, self.speed_stop)
        
        self.is_moving_flag = False
        print("[BASE] Stopped")
    
    def move_right(self, duration_s: float, speed: str = "normal") -> bool:
        """
        Move the base to the right for a specified duration.
        
        Args:
            duration_s: Time to move in seconds
            speed: "slow", "normal", or "fast"
        """
        return self._move_timed("right", duration_s, speed)
    
    def move_left(self, duration_s: float, speed: str = "normal") -> bool:
        """
        Move the base to the left for a specified duration.
        
        Args:
            duration_s: Time to move in seconds
            speed: "slow", "normal", or "fast"
        """
        return self._move_timed("left", duration_s, speed)
    
    def _move_timed(self, direction: str, duration_s: float, speed_mode: str = "normal") -> bool:
        """
        Execute a timed movement in the specified direction.
        
        For omnidirectional sideways movement (right/left), all 3 wheels
        work together. The exact wheel configuration depends on your
        omnidirectional wheel setup.
        
        Common omnidirectional sideways movement:
        - Left wheel: rotates one way
        - Right wheel: rotates opposite way  
        - Rear wheel: rotates perpendicular or is angled
        
        This simplified version assumes all wheels rotate together
        for lateral movement. Adjust wheel directions based on your
        specific wheel arrangement.
        """
        if not self.connected:
            print("[BASE ERROR] Not connected")
            return False
        
        # Select speed value
        speed_values = {
            "slow": self.speed_slow,
            "normal": self.speed_normal,
            "fast": self.speed_fast,
        }
        base_speed = speed_values.get(speed_mode, self.speed_normal)
        
        # Calculate directional speeds
        right_speed = self._speed_for_direction(base_speed, direction)
        
        print(f"[BASE] Moving {direction.upper()} for {duration_s:.1f}s at {speed_mode} speed")
        
        try:
            # Set all motors for omnidirectional lateral movement
            # Adjust these based on your specific wheel configuration!
            self._set_speed(self.left_id, right_speed)
            self._set_speed(self.right_id, self._speed_for_direction(base_speed, 
                            "left" if direction == "right" else "right"))
            self._set_speed(self.rear_id, right_speed)
            
            self.is_moving_flag = True
            
            # Wait for the specified duration
            time.sleep(duration_s)
            
            # Stop
            self.stop()
            
            return True
            
        except Exception as e:
            print(f"[BASE ERROR] Movement failed: {e}")
            self.stop()
            return False
    
    def move_to_station(self, station_number: int) -> bool:
        """
        Move to a specific station.
        
        Assumes stations are equally spaced to the right.
        Movement time is based on station_travel_time.
        
        Args:
            station_number: Station number (1-based)
            
        Returns:
            True if movement started successfully
        """
        travel_time = self.station_travel_time * station_number
        print(f"[BASE] Moving to station {station_number}...")
        return self.move_right(travel_time, "normal")
    
    def move_to_next_station(self) -> bool:
        """
        Move to the next station (one station to the right).
        """
        print("[BASE] Moving to next station...")
        return self.move_right(self.station_travel_time, "normal")
    
    def return_home(self) -> bool:
        """
        Return to home position (move left for return_home_time).
        """
        print(f"[BASE] Returning home...")
        return self.move_left(self.return_home_time, "normal")
    
    # ===== Status =====
    
    def is_moving(self) -> bool:
        """Check if the base is currently moving."""
        return self.is_moving_flag
    
    def emergency_stop(self):
        """Immediately stop all movement."""
        print("[BASE] EMERGENCY STOP!")
        self.stop()
    
    def set_timing(self, station_time: float = None, home_time: float = None):
        """
        Adjust movement timing parameters.
        
        Args:
            station_time: Seconds to move between stations
            home_time: Seconds to return home from last station
        """
        if station_time is not None:
            self.station_travel_time = station_time
        if home_time is not None:
            self.return_home_time = home_time
            
        print(f"[BASE] Timing updated: station={self.station_travel_time}s, home={self.return_home_time}s")
    
    def status(self) -> str:
        """Return status string."""
        if not self.connected:
            return "Disconnected"
        elif self.is_moving_flag:
            return "Moving"
        else:
            return "Idle"