"""
Main state machine for the warehouse robot.

Flow:
  USER_INPUT -> CONFIRMATION -> INITIALIZING -> MOVING_TO_STATION
  -> DETECTING_ITEMS -> PICKING_ITEMS -> MOVING_TO_STATION (loop)
  -> RETURNING_HOME -> COMPLETE
"""

import sys
import time
import select
from typing import Dict, List, Optional

from warehouse_robot.config import Config
from warehouse_robot.models import ItemType, RobotState, DetectionResult, PickResult
from warehouse_robot.hardware.mobile_base import MobileBase
from warehouse_robot.hardware.arm_controller import ArmController
from warehouse_robot.vision.camera_cv import Camera
from warehouse_robot.vision.yolo_detector import YOLOStationDetector


class WarehouseRobot:
    """Main robot controller with state machine."""
    
    def __init__(self, config: Config):
        self.config = config
        self.state = RobotState.USER_INPUT
        self.previous_state = None
        
        # Initialize hardware
        self.base = MobileBase(config.BASE_PORT, config.BASE_BAUD)
        self.arm = ArmController(config.ARM_PORT, config.ARM_BAUD)
        self.camera = Camera(config.CAMERA_SOURCE, config.CAMERA_INDEX, config.CAMERA_RESOLUTION)
        self.detector = None  # Initialized after camera
        
        # Shopping list
        self.shopping_list: Dict[ItemType, int] = {
            ItemType.RED_CUBE: 0,
            ItemType.GREEN_CUBE: 0,
            ItemType.BLUE_CUBE: 0,
        }
        self.original_list: Dict[ItemType, int] = {}
        self.total_stations = 3
        
    
    # ===== Main Loop =====
    
    def run(self):
        print("\n" + "=" * 60)
        print("       WAREHOUSE CUBE PICKER - STATE MACHINE")
        print("=" * 60 + "\n")
        
        terminal_states = [RobotState.COMPLETE, RobotState.ERROR, RobotState.EMERGENCY_STOP]
        
        while self.state not in terminal_states:
            self._check_emergency_stop()
            self._run_current_state()
        
        self._handle_terminal_state()
    
    def _check_emergency_stop(self):
        """Check for 'q' key to emergency stop."""
        try:
            if not sys.stdin.isatty():
                return
            if sys.stdin in select.select([sys.stdin], [], [], 0)[0]:
                key = sys.stdin.read(1)
                if key.lower() == 'q':
                    print("\n[!] Emergency stop (q pressed)!")
                    self.state = RobotState.EMERGENCY_STOP
        except:
            pass
    
    def _run_current_state(self):
        print(f"\n[STATE] {self.state.name}")
        print("-" * 40)
        
        handlers = {
            RobotState.USER_INPUT: self._handle_user_input,
            RobotState.CONFIRMATION: self._handle_confirmation,
            RobotState.INITIALIZING: self._handle_initializing,
            RobotState.MOVING_TO_STATION: self._handle_moving_to_station,
            RobotState.DETECTING_ITEMS: self._handle_detecting_items,
            RobotState.PICKING_ITEMS: self._handle_picking_items,
            RobotState.RETURNING_HOME: self._handle_returning_home,
        }
        
        handler = handlers.get(self.state)
        if handler:
            handler()
        else:
            self.error_message = f"No handler for state {self.state}"
            self._transition_to(RobotState.ERROR)
    
    def _transition_to(self, new_state: RobotState):
        self.previous_state = self.state
        self.state = new_state
        print(f"[TRANSITION] {self.previous_state.name} -> {new_state.name}")
    
    # ===== State Handlers =====
    
    def _handle_user_input(self):
        """Get shopping list from user."""
        print("\n=== SHOPPING LIST INPUT ===\n")
        print("Enter quantity for each cube color (0-3):\n")
        
        for item_type in ItemType:
            while True:
                try:
                    qty = input(f"  How many {item_type.value.upper()} cubes? ").strip()
                    qty = int(qty)
                    if qty < 0 or qty > 3:
                        print("    Please enter 0-3")
                        continue
                    self.shopping_list[item_type] = qty
                    break
                except ValueError:
                    print("    Please enter a valid number")
        
        total = sum(self.shopping_list.values())
        if total == 0:
            print("\n[WARNING] Shopping list is empty!")
            retry = input("Enter items again? (y/n): ").strip().lower()
            if retry == 'y':
                return
            self._transition_to(RobotState.COMPLETE)
            return
        
        self._transition_to(RobotState.CONFIRMATION)
    
    def _handle_confirmation(self):
        """Confirm shopping list before starting."""
        print("\n=== CONFIRM SHOPPING LIST ===\n")
        total = 0
        for item_type, qty in self.shopping_list.items():
            if qty > 0:
                print(f"  {item_type.value.upper()} CUBES: {qty}")
                total += qty
        
        print(f"\n  Total items: {total}")
        print(f"\n  Stations to visit: {self.total_stations}")
        print("\nOptions:")
        print("  [Enter] - Confirm and start")
        print("  [r]     - Revise list")
        print("  [q]     - Quit")
        
        choice = input("\nYour choice: ").strip().lower()
        
        if choice == 'r':
            self._transition_to(RobotState.USER_INPUT)
        elif choice == 'q':
            self._transition_to(RobotState.EMERGENCY_STOP)
        else:
            self.original_list = self.shopping_list.copy()
            self._transition_to(RobotState.INITIALIZING)
    
    def _handle_initializing(self):
        """Initialize all hardware."""
        print("\n=== INITIALIZING HARDWARE ===\n")
        
        # Initialize camera
        if not self.camera.initialize():
            self.error_message = "Camera initialization failed"
            self._transition_to(RobotState.ERROR)
            return
        
        # Initialize detector
        self.detector = YOLOStationDetector(
            self.config.YOLO_MODEL_PATH,
            self.camera,
            self.config.DETECTION_CONFIDENCE
        )
        
        # Initialize mobile base (if enabled)
        if self.config.USE_MOBILE_BASE:
            if not self.base.connect():
                self.error_message = "Mobile base connection failed"
                self._transition_to(RobotState.ERROR)
                return
            
            # Configure base timing
            self.base.station_travel_time = self.config.BASE_STATION_TRAVEL_TIME_S
            self.base.return_home_time = self.config.BASE_RETURN_HOME_TIME_S
        else:
            print("[INFO] Mobile base disabled - skipping base initialization")
        
        # Initialize arm (if enabled)
        if self.config.USE_ARM:
            if not self.arm.connect():
                self.error_message = "Arm connection failed"
                self._transition_to(RobotState.ERROR)
                return
            
            if not self.arm.calibrate():
                self.error_message = "Arm calibration failed"
                self._transition_to(RobotState.ERROR)
                return
        else:
            print("[INFO] Arm disabled - skipping arm initialization")
        
        print("\n[SUCCESS] All systems ready!")
        self.current_station_index = 0
        self._transition_to(RobotState.MOVING_TO_STATION)
    
    def _handle_moving_to_station(self):
        """Move to the next station."""
        # Check if we've visited all stations or collected everything
        if self.current_station_index >= self.total_stations:
            print("[INFO] All stations visited")
            self._transition_to(RobotState.RETURNING_HOME)
            return
        
        if self._all_items_collected():
            print("[INFO] All items collected!")
            self._transition_to(RobotState.RETURNING_HOME)
            return
        
        station_num = self.current_station_index + 1
        
        print(f"\n=== MOVING TO STATION {station_num}/{self.total_stations} ===")
        
        if self.config.USE_MOBILE_BASE:
            print(f"  Movement time: {self.base.station_travel_time}s per station")
            
            if station_num == 1:
                self.base.move_right(self.base.station_travel_time, "normal")
            else:
                self.base.move_right(self.base.station_travel_time, "normal")
            
            time.sleep(self.base.station_travel_time)
        else:
            print(f"  [SIMULATED] Moving to station {station_num}...")
            if station_num == 1:
                input(f"  Press Enter when robot is at station {station_num} (or type 'skip'): ")
            else:
                print(f"  [SIMULATED] Moved to station {station_num}")
        
        self._check_emergency_stop()
        if self.state == RobotState.EMERGENCY_STOP:
            return
        
        print(f"[INFO] Arrived at station {station_num}")
        self._transition_to(RobotState.DETECTING_ITEMS)
    
    def _handle_detecting_items(self):
        """Detect cubes at the current station."""
        station_num = self.current_station_index + 1
        print(f"\n=== DETECTING AT STATION {station_num} ===\n")
        
        if self.detector is None:
            self.error_message = "Detector not initialized"
            self._transition_to(RobotState.ERROR)
            return
        
        # Scan station - no expected color (auto-detect)
        result = self.detector.validate_station(
            expected_color=None,
            max_retries=self.config.MAX_RETRIES,
            retry_delay=self.config.RETRY_DELAY,
            num_frames=self.config.DETECTION_FRAMES
        )
        
        if not result.is_valid or result.station_color is None:
            print("[INFO] No valid items detected - skipping station")
            self.current_station_index += 1
            self._transition_to(RobotState.MOVING_TO_STATION)
            return
        
        # Map color string to ItemType
        color_map = {
            "red": ItemType.RED_CUBE,
            "green": ItemType.GREEN_CUBE,
            "blue": ItemType.BLUE_CUBE,
        }
        
        station_color = result.station_color.lower()
        detected_item_type = color_map.get(station_color)
        
        if detected_item_type is None:
            print(f"[WARNING] Unknown color: {station_color} - skipping")
            self.current_station_index += 1
            self._transition_to(RobotState.MOVING_TO_STATION)
            return
        
        needed = self.shopping_list.get(detected_item_type, 0)
        
        print(f"\n[DETECTION RESULT]")
        print(f"  Color: {station_color.upper()}")
        print(f"  Available cubes: ~{result.cube_count}")
        print(f"  Needed: {needed}")
        
        if needed <= 0:
            print(f"[SKIP] No need for {station_color} cubes - skipping station")
            self.current_station_index += 1
            self._transition_to(RobotState.MOVING_TO_STATION)
            return
        
        # Store detection for picking phase
        self._current_detection = result
        self._current_item_type = detected_item_type
        self._transition_to(RobotState.PICKING_ITEMS)
    
    def _handle_picking_items(self):
        """Pick cubes based on detection results."""
        if not hasattr(self, '_current_detection'):
            self.error_message = "No detection data available"
            self._transition_to(RobotState.ERROR)
            return
        
        result = self._current_detection
        item_type = self._current_item_type
        
        available = result.cube_count
        needed = self.shopping_list[item_type]
        grab_count = min(needed, available)
        
        print(f"\n=== PICKING {item_type.value.upper()} CUBES ===")
        print(f"  Available: {available}")
        print(f"  Needed: {needed}")
        print(f"  Will pick: {grab_count}")
        
        # Determine grab ratios
        grab_ratios = self._determine_grab_ratios(available, grab_count)
        print(f"  Grab ratios: {grab_ratios}")
        
        if not grab_ratios:
            print("[SKIP] No cubes to pick")
            self.current_station_index += 1
            self._transition_to(RobotState.MOVING_TO_STATION)
            return
        
        # Start from curled position
        
        picked = 0
        for i, ratio in enumerate(grab_ratios):
            self._check_emergency_stop()
            if self.state == RobotState.EMERGENCY_STOP:
                return
            
            print(f"\n  --- Cube {i+1}/{len(grab_ratios)} at ratio {ratio} ---")
            if self.arm.grab_one_cube(ratio):
                picked += 1
            else:
                print(f"  [ERROR] Failed to grab cube at ratio {ratio}")
                break
        
        # Update shopping list
        self.shopping_list[item_type] -= picked
        
        print(f"\n[PICKING COMPLETE]")
        print(f"  Picked: {picked} {item_type.value.upper()} cube(s)")
        print(f"  Remaining needed: {self.shopping_list[item_type]}")
        
        # Clean up temp attributes
        delattr(self, '_current_detection')
        delattr(self, '_current_item_type')
        
        self.current_station_index += 1
        self._transition_to(RobotState.MOVING_TO_STATION)
    
    def _handle_returning_home(self):
        """Return to home position."""
        print("\n=== RETURNING HOME ===\n")
        
        stations_visited = self.current_station_index
        if stations_visited == 0:
            print("[INFO] Already at home")
            self._transition_to(RobotState.COMPLETE)
            return
        
        if self.config.USE_MOBILE_BASE:
            return_time = self.base.return_home_time
            print(f"  Returning left for {return_time:.1f}s...")
            
            self.base.move_left(return_time, "normal")
            time.sleep(return_time)
            
            self._check_emergency_stop()
            if self.state == RobotState.EMERGENCY_STOP:
                return
            
            self.base.stop()
        else:
            print(f"  [SIMULATED] Returning home...")
            time.sleep(2)
        
        if self.config.USE_ARM:
            self.arm.go_to_curled()
            self.arm.home_gripper()
        else:
            print("  [SIMULATED] Arm parked")
        
        print("[INFO] Home position reached")
        self._transition_to(RobotState.COMPLETE)
            
    # ===== Helpers =====
    
    def _determine_grab_ratios(self, available: int, needed: int) -> List[float]:
        """
        Determine which grab ratios to use.
        
        Cubes are always aligned to the back (ratio 1):
        - 1 cube: [1] (back)
        - 2 cubes: [0.5, 1] (middle, back)
        - 3 cubes: [0, 0.5, 1] (front, middle, back)
        
        When needing fewer than available, grab from the front first:
        - 3 available, need 1: grab from 0 (front)
        - 3 available, need 2: grab from 0, 0.5 (front, middle)
        - 2 available, need 1: grab from 0.5 (middle)
        """
        if needed <= 0 or available <= 0:
            return []
        
        # Get all positions for the available cubes
        all_positions = self.config.GRAB_RATIOS.get(available, [])
        
        # If we need all or more than available, grab all positions
        if needed >= available:
            return all_positions
        
        # Need fewer than available - grab from the front positions
        # Front positions are at the beginning of the list (0, then 0.5, then 1)
        return all_positions[:needed]
    
    def _all_items_collected(self) -> bool:
        return sum(self.shopping_list.values()) == 0
    
    def _handle_terminal_state(self):
        print("\n" + "=" * 60)
        
        if self.state == RobotState.COMPLETE:
            print("              MISSION COMPLETE!")
            self._print_summary()
        elif self.state == RobotState.ERROR:
            print(f"              ERROR: {self.error_message}")
            self.base.emergency_stop()
        elif self.state == RobotState.EMERGENCY_STOP:
            print("         EMERGENCY STOP - Mission aborted")
            self.base.emergency_stop()
        
        print("=" * 60)
        self._cleanup()
    
    def _print_summary(self):
        print("\n=== MISSION SUMMARY ===\n")
        print("Requested:")
        for item_type, qty in self.original_list.items():
            if qty > 0:
                print(f"  {item_type.value.upper()} CUBES: {qty}")
        
        print("\nCollected all requested:" if self._all_items_collected() else "\nRemaining:")
        if not self._all_items_collected():
            remaining = False
            for item_type, qty in self.shopping_list.items():
                if qty > 0:
                    print(f"  {item_type.value.upper()} CUBES: {qty}")
                    remaining = True
            if not remaining:
                print("  None")
    
    def _cleanup(self):
        print("\n[CLEANUP] Disconnecting hardware...")
        
        try:
            self.camera.disconnect()
        except:
            pass
        
        if self.config.USE_ARM:
            try:
                self.arm.disconnect()
            except:
                pass
        else:
            print("[CLEANUP] Arm cleanup skipped (disabled)")
        
        if self.config.USE_MOBILE_BASE:
            try:
                self.base.disconnect()
            except:
                pass
        else:
            print("[CLEANUP] Base cleanup skipped (disabled)")
        
        print("[CLEANUP] Done")
