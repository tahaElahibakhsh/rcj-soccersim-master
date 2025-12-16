import math
import utils
from rcj_soccer_robot import RCJSoccerRobot, TIME_STEP


def moveTo(robot, goal_x, goal_y):
    gps = robot.get_gps_coordinates()
    heading = math.degrees(robot.get_compass_heading())

    xr, yr = gps[0], gps[1]

    a = math.degrees(math.atan2((xr - goal_x), -(yr - goal_y)))
    e = heading - a

    # نرمال‌سازی زاویه
    if e > 180:
        e -= 360
    elif e < -180:
        e += 360

    # شرط رسیدن
    if abs(xr - goal_x) < 0.01 and abs(yr - goal_y) < 0.01:
        robot.left_motor.setVelocity(0)
        robot.right_motor.setVelocity(0)
        return True

    base_speed = 8     # کمتر از maxVelocity
    k = 0.1

    left = base_speed - e * k
    right = base_speed + e * k

    # --- CLAMP قطعی ---
    if left > 10:
        left = 10
    elif left < -10:
        left = -10

    if right > 10:
        right = 10
    elif right < -10:
        right = -10

    robot.left_motor.setVelocity(left)
    robot.right_motor.setVelocity(right)

    return False
