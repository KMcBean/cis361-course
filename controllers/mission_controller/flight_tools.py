"""
flight_tools.py: the safety rules toolbox for the CIS 361 starter controller

mission_controller.py imports from this file, so keep both files in the
same folder: controllers/mission_controller/.
Run this file by itself (in VS Code) to test the safety rules without
opening Webots.
"""

import math

LOW_BATTERY_PERCENT = 20         # percent: come home below this
MAX_DISTANCE_FROM_HOME = 15.0    # meters: the range limit (geofence)
MAX_MISSION_TIME = 180.0         # seconds: the mission timeout
MAX_ALTITUDE = 10.0              # meters: the highest altitude a plan may use


def safety_problem(battery_percent, distance_from_home, mission_time):
    """Return the first safety problem found, or None if all is well.
    The checks run in priority order: the first return wins."""
    if battery_percent < LOW_BATTERY_PERCENT:
        return "battery low"
    if distance_from_home > MAX_DISTANCE_FROM_HOME:
        return "outside the range limit"
    if mission_time > MAX_MISSION_TIME:
        return "mission timeout"
    return None


def distance_3d(x1, y1, z1, x2, y2, z2):
    """Straight-line distance between two points in the air."""
    return math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2 + (z2 - z1) ** 2)


# ---------- Test without flying ----------
# This code runs only when you run flight_tools.py by itself, not when
# mission_controller.py imports it.
if __name__ == "__main__":
    print("Testing safety_problem():")
    print("  all fine:        ", safety_problem(80, 2.0, 30.0))
    print("  battery 10%:     ", safety_problem(10, 2.0, 30.0))
    print("  20 m from home:  ", safety_problem(80, 20.0, 30.0))
    print("  200 s of flight: ", safety_problem(80, 2.0, 200.0))
