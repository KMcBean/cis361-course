"""
CIS 361 Starter Controller: Lab 1 (Mission Toolkit)

Everyone starts from this controller. It is a cleaned-up CIS 261 final:
  - Drone class: the Webots devices, steering, and motors
  - FlightState: TAKEOFF, FLY, RETURN_HOME, LAND
  - Safety checks every loop: battery, range limit, mission timeout
    (the rules live in flight_tools.py, in this same folder)
  - Gain-and-damping steering from CIS 261 (provided)

Lab 1, Part 1: load the flight plan from a JSON mission file instead of
writing it in the code, check the plan before takeoff, fly it, and commit
your work with Git. Only change the lines marked TODO.

Click Reset (Ctrl+Shift+T) before every run.

TODO Task 1: Update information
author: Your Name
date:   Today's Date
course: CIS 361
lab:    1, Part 1

"""

import json
import math
from enum import Enum
from controller import Robot

from flight_tools import safety_problem, distance_3d, MAX_ALTITUDE, MAX_DISTANCE_FROM_HOME

MISSION_FILE = "farm_survey.json"   # the mission plan, in this same folder

X_AXIS = 0
Y_AXIS = 1
Z_AXIS = 2
MAX_MOVE = 1.5            # largest combined pitch/roll input while steering
K_POSITION_P = 1.0        # steering gain: push per meter of distance
K_POSITION_D = 1.0        # steering damping: brake per m/s of speed
K_VERTICAL_THRUST = 68.5
K_VERTICAL_P = 3.0
K_VERTICAL_OFFSET = 0.6
K_ROLL_P = 50.0
K_PITCH_P = 30.0
MOTOR_SIGN = [1, -1, -1, 1]
BATTERY_DRAIN = 0.25      # percent per second (simulated battery)


def load_mission(filename):
    """Read a JSON mission file and return it as a dictionary."""
    # ======================================================
    # TODO Task 3: The controller crashes because mission is None.
    #   Open filename and load it with json.load() (see Exercise 1)
    # ======================================================
    mission = None
    return mission


def preflight_check(mission):
    """Return the first problem with the plan, or None if it is safe to fly."""
    # ======================================================
    # TODO Task 4: Return a message (a string) if the plan's altitude is
    #   above MAX_ALTITUDE, or if any waypoint is farther than
    #   MAX_DISTANCE_FROM_HOME from the launch pad at (0, 0)
    # ======================================================
    return None


class FlightState(Enum):
    TAKEOFF = "TAKEOFF"
    FLY = "FLY"
    RETURN_HOME = "RETURN_HOME"
    LAND = "LAND"


class Drone:
    """One drone: its devices, its steering, and its motors."""

    def __init__(self):
        self.robot = Robot()
        self.timestep = int(self.robot.getBasicTimeStep())

        # Sensors
        self.gps = self.robot.getDevice("gps")
        self.gps.enable(self.timestep)
        self.imu = self.robot.getDevice("inertial unit")
        self.imu.enable(self.timestep)
        self.gyro = self.robot.getDevice("gyro")
        self.gyro.enable(self.timestep)

        # Motors
        names = ["front left propeller", "front right propeller",
                 "rear left propeller", "rear right propeller"]
        self.motors = []
        for name in names:
            motor = self.robot.getDevice(name)
            motor.setPosition(float("inf"))
            motor.setVelocity(0.0)
            self.motors.append(motor)

    def steer(self, position, speed, yaw, target_x, target_y):
        """Return (pitch_move, roll_move) that fly the drone toward the
        target's X and Y, whichever way the drone faces (provided)."""
        error_x = target_x - position[X_AXIS]
        error_y = target_y - position[Y_AXIS]
        forward_error = error_x * math.cos(yaw) + error_y * math.sin(yaw)
        left_error = -error_x * math.sin(yaw) + error_y * math.cos(yaw)
        forward_speed = speed[X_AXIS] * math.cos(yaw) + speed[Y_AXIS] * math.sin(yaw)
        left_speed = -speed[X_AXIS] * math.sin(yaw) + speed[Y_AXIS] * math.cos(yaw)
        forward_push = K_POSITION_P * forward_error - K_POSITION_D * forward_speed
        left_push = K_POSITION_P * left_error - K_POSITION_D * left_speed
        size = math.sqrt(forward_push ** 2 + left_push ** 2)
        if size > MAX_MOVE:
            forward_push = forward_push * MAX_MOVE / size
            left_push = left_push * MAX_MOVE / size
        return -forward_push, left_push

    def set_motor_speeds(self, target_alt, altitude, roll, pitch, roll_rate, pitch_rate,
                         pitch_move, roll_move):
        """Calculate and send the four motor speeds (provided)."""
        roll_input = K_ROLL_P * max(-1.0, min(1.0, roll)) + roll_rate + roll_move
        pitch_input = K_PITCH_P * max(-1.0, min(1.0, pitch)) + pitch_rate + pitch_move
        # Clamp the altitude error to [-1, 1] so a big climb (like 5 m) is
        # a steady rise instead of a sudden jolt of thrust
        altitude_error = max(-1.0, min(1.0, target_alt - altitude + K_VERTICAL_OFFSET))
        vertical_input = K_VERTICAL_P * altitude_error ** 3
        base = K_VERTICAL_THRUST + vertical_input
        speeds = [base - roll_input + pitch_input,
                  base + roll_input + pitch_input,
                  base - roll_input - pitch_input,
                  base + roll_input - pitch_input]
        for i in range(len(self.motors)):
            self.motors[i].setVelocity(MOTOR_SIGN[i] * speeds[i])

    def disarm(self):
        """Stop all four motors (provided)."""
        for motor in self.motors:
            motor.setVelocity(0.0)

    def fly_mission(self, mission):
        """Take off, fly every waypoint in order, return home, and land."""
        waypoints = mission["waypoints"]
        cruise_alt = mission["altitude"]
        arrival_radius = mission["arrival_radius"]
        state = FlightState.TAKEOFF
        home = []                 # [X, Y] where the drone took off
        index = 0                 # which waypoint we're flying to
        override_reason = "none"  # which safety check fired, if any
        last_report_second = 0
        time = 0.0
        battery_percent = 100.0

        while self.robot.step(self.timestep) != -1:
            time = self.robot.getTime()

            # --- SENSE ---
            position = self.gps.getValues()
            altitude = position[Z_AXIS]
            roll, pitch, yaw = self.imu.getRollPitchYaw()
            roll_rate, pitch_rate, _yaw_rate = self.gyro.getValues()
            speed = self.gps.getSpeedVector()
            if len(home) == 0:
                home = [position[X_AXIS], position[Y_AXIS]]

            # --- SAFETY CHECKS: every loop, before the state machine ---
            battery_percent = 100 - time * BATTERY_DRAIN
            distance_from_home = math.dist([position[X_AXIS], position[Y_AXIS]], home)
            problem = safety_problem(battery_percent, distance_from_home, time)
            on_mission = state == FlightState.TAKEOFF or state == FlightState.FLY
            if problem is not None and on_mission:
                print(f"[{time:.1f}s] SAFETY OVERRIDE: {problem}. Returning home...")
                override_reason = problem
                state = FlightState.RETURN_HOME

            # --- THINK: state machine ---
            if state == FlightState.TAKEOFF:
                target_x, target_y, target_alt = home[X_AXIS], home[Y_AXIS], cruise_alt
                if altitude > cruise_alt - 0.1:
                    state = FlightState.FLY
                    print(f"[{time:.1f}s] Reached {cruise_alt} m. Heading to waypoint {waypoints[0]['label']}")

            elif state == FlightState.FLY:
                waypoint = waypoints[index]
                target_x, target_y, target_alt = waypoint["x"], waypoint["y"], cruise_alt
                distance = distance_3d(position[X_AXIS], position[Y_AXIS], altitude,
                                       target_x, target_y, target_alt)
                if distance < arrival_radius:
                    print(f"[{time:.1f}s] Waypoint {waypoint['label']} reached ({distance:.2f} m away)")
                    index += 1
                    if index == len(waypoints):
                        state = FlightState.RETURN_HOME
                        print(f"[{time:.1f}s] Mission complete. Returning home...")
                    else:
                        print(f"[{time:.1f}s] Heading to waypoint {waypoints[index]['label']}")

            elif state == FlightState.RETURN_HOME:
                target_x, target_y, target_alt = home[X_AXIS], home[Y_AXIS], cruise_alt
                distance = distance_3d(position[X_AXIS], position[Y_AXIS], altitude,
                                       target_x, target_y, target_alt)
                if distance < arrival_radius:
                    state = FlightState.LAND
                    print(f"[{time:.1f}s] Home reached. Landing...")

            else:                     # LAND: hold over home and descend
                target_x, target_y, target_alt = home[X_AXIS], home[Y_AXIS], 0.0
                if altitude < 0.09:
                    print(f"[{time:.1f}s] Landed at X={position[X_AXIS]:.2f}, Y={position[Y_AXIS]:.2f}. Disarming motors.")
                    self.disarm()
                    break

            # --- ACT ---
            pitch_move, roll_move = self.steer(position, speed, yaw, target_x, target_y)
            self.set_motor_speeds(target_alt, altitude, roll, pitch, roll_rate, pitch_rate,
                                  pitch_move, roll_move)

            # Heartbeat: every 5 seconds
            if int(time) - last_report_second >= 5:
                last_report_second = int(time)
                print(f"[{time:.1f}s] state={state.value:<11} X={position[X_AXIS]:5.2f} "
                      f"Y={position[Y_AXIS]:5.2f} Z={altitude:4.2f} battery={max(battery_percent, 0):3.0f}%")

        # --- FLIGHT SUMMARY (provided) ---
        print("\n===== Flight Summary =====")
        print(f"Mission:      {mission['name']}")
        print(f"Waypoints:    {index} of {len(waypoints)} reached")
        print(f"Flight time:  {time:.1f} s")
        print(f"Battery left: {max(battery_percent, 0):.0f}%")
        print(f"Safety override used: {override_reason}")


if __name__ == "__main__":
    drone = Drone()
    mission = load_mission(MISSION_FILE)
    print(f"Mission: {mission['name']} ({len(mission['waypoints'])} waypoints at {mission['altitude']} m)")
    problem = preflight_check(mission)
    if problem is None:
        print("Pre-flight check: OK")
        drone.fly_mission(mission)
    else:
        print(f"PRE-FLIGHT REJECTED: {problem}. Staying on the ground.")
