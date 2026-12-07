"""
CIS 361 First Flight: Lab 1 (Toolkit Setup)

A simple controller that already flies: take off, fly a square, land.
Your job this week:
  1. Fly it as-is: open worlds/first_flight.wbt in Webots and click Reset.
  2. Change ONE flight setting below, save (Ctrl+S), Reset, watch the
     difference, and commit your change with Git.
  3. Set LAPS = 2. The drone should fly the square twice and land, but it
     doesn't. Commit first, then use Copilot Chat to find and fix the bug.
     Fly it to prove the fix works, commit again, and fill in AI use below.

Save in VS Code, then Reset in Webots (Ctrl+Shift+T).
Don't press Run in VS Code: controllers run inside Webots.

AI use:
List AI here. Include what you asked, what the AI tool suggested, and the
fix in your own words. If you did not use AI, write "None".
"""

import math
from controller import Robot

# ==========================================================
# FLIGHT SETTINGS: change ONE of these for Lab 1
# ==========================================================
CRUISE_ALTITUDE = 3.0    # meters: how high to fly (1.0 to 8.0)
SQUARE_SIZE = 5.0        # meters: length of each side of the square (2.0 to 10.0)
HOVER_TIME = 1.0         # seconds: pause at each corner (0.0 to 5.0)
# ==========================================================
LAPS = 1                 # how many times to fly the square (1 to 3)

ARRIVAL_RADIUS = 0.5     # meters: how close counts as "reached a corner"
MAX_ALTITUDE = 10.0      # safety limits: the drone won't take off past these
MAX_SQUARE_SIZE = 12.0

# Flight-control constants (from CIS 261; leave these alone)
X_AXIS, Y_AXIS, Z_AXIS = 0, 1, 2
MAX_MOVE = 1.5
K_POSITION_P = 1.0
K_POSITION_D = 1.0
K_VERTICAL_THRUST = 68.5
K_VERTICAL_P = 3.0
K_VERTICAL_OFFSET = 0.6
K_ROLL_P = 50.0
K_PITCH_P = 30.0
MOTOR_SIGN = [1, -1, -1, 1]


def steer(position, speed, yaw, target_x, target_y):
    """Return (pitch_move, roll_move) that fly toward the target's X and Y."""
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


def motor_speeds(target_alt, altitude, roll, pitch, roll_rate, pitch_rate, pitch_move, roll_move):
    """Return the four motor speeds."""
    roll_input = K_ROLL_P * max(-1.0, min(1.0, roll)) + roll_rate + roll_move
    pitch_input = K_PITCH_P * max(-1.0, min(1.0, pitch)) + pitch_rate + pitch_move
    altitude_error = max(-1.0, min(1.0, target_alt - altitude + K_VERTICAL_OFFSET))
    base = K_VERTICAL_THRUST + K_VERTICAL_P * altitude_error ** 3
    return [base - roll_input + pitch_input,
            base + roll_input + pitch_input,
            base - roll_input - pitch_input,
            base + roll_input - pitch_input]


def main():
    robot = Robot()
    timestep = int(robot.getBasicTimeStep())
    gps = robot.getDevice("gps")
    gps.enable(timestep)
    imu = robot.getDevice("inertial unit")
    imu.enable(timestep)
    gyro = robot.getDevice("gyro")
    gyro.enable(timestep)
    motors = []
    for name in ["front left propeller", "front right propeller",
                 "rear left propeller", "rear right propeller"]:
        motor = robot.getDevice(name)
        motor.setPosition(float("inf"))
        motor.setVelocity(0.0)
        motors.append(motor)

    print(f"First flight: {LAPS} lap(s) of a {SQUARE_SIZE} m square at {CRUISE_ALTITUDE} m, "
          f"hovering {HOVER_TIME} s at each corner")
    if CRUISE_ALTITUDE > MAX_ALTITUDE or SQUARE_SIZE > MAX_SQUARE_SIZE:
        print(f"Settings are past the safety limits (altitude {MAX_ALTITUDE} m, "
              f"square {MAX_SQUARE_SIZE} m). Staying on the ground.")
        return

    corners = [(SQUARE_SIZE, 0.0), (SQUARE_SIZE, SQUARE_SIZE), (0.0, SQUARE_SIZE), (0.0, 0.0)]
    state = "TAKEOFF"
    index = 0
    laps_done = 0
    corners_reached = 0
    hover_start = 0.0
    home = None
    last_xy = None
    distance_flown = 0.0
    time = 0.0

    while robot.step(timestep) != -1:
        time = robot.getTime()
        position = gps.getValues()
        altitude = position[Z_AXIS]
        roll, pitch, yaw = imu.getRollPitchYaw()
        roll_rate, pitch_rate, _ = gyro.getValues()
        speed = gps.getSpeedVector()
        if home is None:
            home = (position[X_AXIS], position[Y_AXIS])
            last_xy = home
        xy = (position[X_AXIS], position[Y_AXIS])
        distance_flown += math.dist(xy, last_xy)
        last_xy = xy

        if state == "TAKEOFF":
            target_x, target_y, target_alt = home[0], home[1], CRUISE_ALTITUDE
            if altitude > CRUISE_ALTITUDE - 0.1:
                print(f"[{time:.1f}s] Reached {CRUISE_ALTITUDE} m. Flying the square...")
                state = "FLY"
        elif state == "FLY":
            target_x = home[0] + corners[index][0]
            target_y = home[1] + corners[index][1]
            target_alt = CRUISE_ALTITUDE
            if math.dist(xy, (target_x, target_y)) < ARRIVAL_RADIUS:
                corners_reached += 1
                print(f"[{time:.1f}s] Corner {index + 1} of 4 reached")
                state = "HOVER"
                hover_start = time
        elif state == "HOVER":
            target_x = home[0] + corners[index][0]
            target_y = home[1] + corners[index][1]
            target_alt = CRUISE_ALTITUDE
            if time - hover_start >= HOVER_TIME:
                index += 1
                if index == len(corners):
                    laps_done = 1
                    print(f"[{time:.1f}s] Lap {laps_done} of {LAPS} complete")
                    if laps_done == LAPS:
                        print(f"[{time:.1f}s] All laps complete. Landing...")
                        state = "LAND"
                    else:
                        index = 0
                        state = "FLY"
                else:
                    state = "FLY"
        else:  # LAND
            target_x, target_y, target_alt = home[0], home[1], 0.0
            if altitude < 0.09:
                for motor in motors:
                    motor.setVelocity(0.0)
                print(f"[{time:.1f}s] Landed. Motors off.")
                break

        pitch_move, roll_move = steer(position, speed, yaw, target_x, target_y)
        speeds = motor_speeds(target_alt, altitude, roll, pitch, roll_rate, pitch_rate,
                              pitch_move, roll_move)
        for i in range(4):
            motors[i].setVelocity(MOTOR_SIGN[i] * speeds[i])

    print("\n===== First Flight Summary =====")
    print(f"Settings:        altitude {CRUISE_ALTITUDE} m, square {SQUARE_SIZE} m, "
          f"hover {HOVER_TIME} s, laps {LAPS}")
    print(f"Laps completed:  {laps_done} of {LAPS}")
    print(f"Corners reached: {corners_reached} of {4 * LAPS}")
    print(f"Distance flown:  {distance_flown:.1f} m")
    print(f"Flight time:     {time:.1f} s")


main()
