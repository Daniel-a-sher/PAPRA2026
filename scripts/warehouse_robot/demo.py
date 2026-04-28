#!/usr/bin/env python3
"""
Demo Mode - No Vision Required
Assumes stations have 3 cubes each in order: GREEN, BLUE, RED
"""

import sys
import time
import argparse
from typing import Dict, List

from warehouse_robot.config import Config
from warehouse_robot.models import ItemType, RobotState
from warehouse_robot.hardware.arm_controller import ArmController
from warehouse_robot.hardware.mobile_base import MobileBase


class DemoRobot:
    """Simple demo robot that picks without vision."""
    
    # Station order and colors
    STATIONS = [
        {"color": "green", "item_type": ItemType.GREEN_CUBE, "position": 1},
        {"color": "blue", "item_type": ItemType.BLUE_CUBE, "position": 2},
        {"color": "red", "item_type": ItemType.RED_CUBE, "position": 3},
    ]
    
    # Grab ratios for each cube position (cubes aligned to back)
    # 1 cube: [1], 2 cubes: [0.5, 1], 3 cubes: [0, 0.5, 1]
    CUBE_POSITIONS = {
        3: [0, 0.5, 1],    # All 3 positions
        2: [0.5, 1],       # Middle and back
        1: [1],             # Back only
    }
    
    def __init__(self, config: Config):
        self.config = config
        self.arm = ArmController(config.ARM_PORT, config.ARM_BAUD)
        self.base = None
        
        if config.USE_MOBILE_BASE:
            self.base = MobileBase(
                config.BASE_PORT, 
                config.BASE_BAUD,
                config.BASE_MOTOR_LEFT_ID,
                config.BASE_MOTOR_RIGHT_ID,
                config.BASE_MOTOR_REAR_ID
            )
        
        # Shopping list
        self.shopping_list: Dict[ItemType, int] = {
            ItemType.RED_CUBE: 0,
            ItemType.GREEN_CUBE: 0,
            ItemType.BLUE_CUBE: 0,
        }
        
        self.current_station = 0
        self.running = False
    
    def get_user_input(self):
        """Get shopping list from user."""
        print("\n" + "=" * 55)
        print("  DEMO MODE - Enter Shopping List")
        print("=" * 55)
        print("\n  Stations: GREEN (1) → BLUE (2) → RED (3)")
        print("  Each station has 3 cubes (max)")
        print("\n  Enter quantity for each color (0-3):\n")
        
        for item_type in [ItemType.GREEN_CUBE, ItemType.BLUE_CUBE, ItemType.RED_CUBE]:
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
        
        # Show summary
        total = sum(self.shopping_list.values())
        print(f"\n  📋 Shopping List Summary:")
        for item_type, qty in self.shopping_list.items():
            if qty > 0:
                print(f"    {item_type.value.upper()}: {qty}")
        print(f"  Total items: {total}")
        
        return total > 0
    
    def initialize(self):
        """Initialize hardware."""
        print("\n" + "=" * 55)
        print("  INITIALIZING HARDWARE")
        print("=" * 55)
        
        # Initialize arm
        if self.config.USE_ARM:
            print("\n  Connecting to arm...")
            if not self.arm.connect():
                print("  ❌ Arm connection failed!")
                return False
            if not self.arm.calibrate():
                print("  ❌ Arm calibration failed!")
                return False
            print("  ✓ Arm ready")
        else:
            print("\n  ⚠ Arm disabled - simulation mode")
        
        # Initialize base
        if self.config.USE_MOBILE_BASE and self.base:
            print("\n  Connecting to mobile base...")
            if not self.base.connect():
                print("  ❌ Base connection failed!")
                return False
            print("  ✓ Base ready")
        else:
            print("\n  ⚠ Mobile base disabled - manual movement")
        
        print("\n  ✅ Initialization complete!")
        return True
    
    def move_to_station(self, station_num: int):
        """Move to a station."""
        station = self.STATIONS[station_num]
        color = station["color"]
        
        print(f"\n  🚗 Moving to Station {station_num + 1} ({color.upper()})...")
        
        if self.config.USE_MOBILE_BASE and self.base:
            # Calculate number of stations to move
            stations_to_move = station_num + 1 - self.current_station
            if stations_to_move > 0:
                travel_time = self.config.BASE_STATION_TRAVEL_TIME_S * stations_to_move
                self.base.move_right(travel_time, "normal")
                time.sleep(travel_time)
            elif stations_to_move < 0:
                # Need to move left
                travel_time = self.config.BASE_STATION_TRAVEL_TIME_S * abs(stations_to_move)
                self.base.move_left(travel_time, "normal")
                time.sleep(travel_time)
        else:
            input(f"  Press Enter when at {color.upper()} station (station {station_num + 1})...")
        
        self.current_station = station_num + 1
        print(f"  ✅ Arrived at {color.upper()} station")
    
    def pick_cubes(self, station_num: int, needed_count: int):
        """Pick cubes from current station."""
        station = self.STATIONS[station_num]
        color = station["color"]
        
        print(f"\n  📦 PICKING {color.upper()} CUBES")
        print(f"  Needed: {needed_count}")
        print(f"  Available: 3 (assumed full station)")
        
        # Determine how many to grab
        grab_count = min(needed_count, 3)
        
        # Always grab from the front first (ratio 0, then 0.5, then 1)
        # All possible positions (front to back): [0, 0.5, 1]
        all_positions = [0, 0.5, 1]
        grab_ratios = all_positions[:grab_count] if grab_count > 0 else []
        
        print(f"  Will grab: {grab_count} cube(s)")
        print(f"  Grab positions: {grab_ratios}")
        
        if not grab_ratios:
            print("  ⚠ Nothing to grab!")
            return 0
        
        if self.config.USE_ARM:
            # Move arm to curled position
            time.sleep(0.5)
            
            # Grab each cube
            picked = 0
            for i, ratio in enumerate(grab_ratios):
                print(f"\n  --- Cube {i+1}/{len(grab_ratios)} at ratio {ratio} ---")
                if self.arm.grab_one_cube(ratio):
                    picked += 1
                else:
                    print(f"  ❌ Failed to grab cube at ratio {ratio}")
                    break
                time.sleep(0.3)
            
            print(f"\n  ✅ Picked {picked} {color.upper()} cube(s)")
            return picked
        else:
            # Simulation mode
            print(f"\n  [SIMULATION] Would grab {grab_count} {color} cube(s) at ratios {grab_ratios}")
            time.sleep(1)
            return grab_count
    
    def return_home(self):
        """Return to home position."""
        print(f"\n  🏠 Returning home...")
        
        if self.config.USE_MOBILE_BASE and self.base:
            return_time = self.config.BASE_RETURN_HOME_TIME_S
            self.base.move_left(return_time, "normal")
            time.sleep(return_time)
            self.base.stop()
        else:
            input("  Press Enter when robot is back at home...")
        
        if self.config.USE_ARM:
            self.arm.go_to_curled()
            self.arm.home_gripper()
        
        print("  ✅ Home!")
    
    def run(self):
        """Main demo loop."""
        print("\n" + "=" * 55)
        print("  🤖 WAREHOUSE ROBOT - DEMO MODE")
        print("  No vision - assumes full stations")
        print("=" * 55)
        print("\n  Station order: GREEN → BLUE → RED")
        print("  Each station has 3 cubes (assumed)")
        
        # Get shopping list
        if not self.get_user_input():
            print("\n  Empty shopping list. Exiting.")
            return
        
        # Confirm
        print("\n" + "-" * 40)
        confirm = input("  Start picking? (Enter/n to cancel): ").strip().lower()
        if confirm == 'n':
            print("  Cancelled.")
            return
        
        # Initialize hardware
        if not self.initialize():
            print("\n  ❌ Initialization failed!")
            return
        
        self.running = True
        picked_total = 0
        
        try:
            # Visit each station in order
            for station_num, station in enumerate(self.STATIONS):
                if not self.running:
                    break
                
                item_type = station["item_type"]
                needed = self.shopping_list.get(item_type, 0)
                
                if needed <= 0:
                    print(f"\n  ⏭ Skipping {station['color'].upper()} station (not needed)")
                    continue
                
                # Move to station
                self.move_to_station(station_num)
                
                # Pick cubes
                picked = self.pick_cubes(station_num, needed)
                picked_total += picked
                
                # Update shopping list
                self.shopping_list[item_type] -= picked
                
                # Check if all done
                if sum(self.shopping_list.values()) == 0:
                    print(f"\n  🎉 All items collected!")
                    break
            
            # Return home
            self.return_home()
            
            # Summary
            print("\n" + "=" * 55)
            print("  MISSION COMPLETE!")
            print(f"  Total cubes picked: {picked_total}")
            print("=" * 55)
            
        except KeyboardInterrupt:
            print("\n\n  ⚠ Interrupted!")
            
        finally:
            self.cleanup()
    
    def cleanup(self):
        """Clean up hardware."""
        print("\n  Cleaning up...")
        
        if self.config.USE_ARM:
            try:
                self.arm.go_to_curled()
                time.sleep(0.5)
                self.arm.disconnect()
            except:
                pass
        
        if self.config.USE_MOBILE_BASE and self.base:
            try:
                self.base.stop()
                self.base.disconnect()
            except:
                pass
        
        print("  Done!")


def main():
    parser = argparse.ArgumentParser(description="Warehouse Robot - Demo Mode (No Vision)")
    parser.add_argument("--arm-port", default="/dev/ttyACM0", help="Arm serial port")
    parser.add_argument("--arm-baud", type=int, default=1000000, help="Arm baud rate")
    parser.add_argument("--no-arm", action="store_true", help="Run without arm (simulation)")
    parser.add_argument("--use-base", action="store_true", help="Enable mobile base")
    parser.add_argument("--base-port", default="/dev/ttyUSB0", help="Base serial port")
    
    args = parser.parse_args()
    
    config = Config(
        ARM_PORT=args.arm_port,
        ARM_BAUD=args.arm_baud,
        USE_ARM=not args.no_arm,
        BASE_PORT=args.base_port,
        USE_MOBILE_BASE=args.use_base,
    )
    
    print("\n  Demo Mode Configuration:")
    print(f"  Arm: {'Enabled' if config.USE_ARM else 'DISABLED'}")
    print(f"  Base: {'Enabled' if config.USE_MOBILE_BASE else 'DISABLED'}")
    print(f"  Vision: DISABLED (assumes full stations)")
    
    robot = DemoRobot(config)
    robot.run()


if __name__ == "__main__":
    main()