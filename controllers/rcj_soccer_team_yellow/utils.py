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


def stop(robot):
    robot.right_motor.setVelocity(0)
    robot.right_motor.setVelocity(0)


def moveToBall(robot):
    if robot.is_new_ball_data():
        state = 1
        gps = robot.get_gps_coordinates()
        heading = math.degrees(robot.get_compass_heading())
        xr, yr = gps[0], gps[1]

        ball_data = robot.get_new_ball_data()
        ball_angle = math.degrees(math.atan2(ball_data["direction"][1], ball_data["direction"][0]))
        ball_distance = abs(0.01666666/(abs(ball_data["direction"][2])/math.sqrt(1 - ball_data["direction"][2]**2)))
        xb = -math.sin(math.radians(ball_angle + heading)) * ball_distance + xr
        yb = math.cos(math.radians(ball_angle + heading)) * ball_distance + yr
        if state == 1:
            moveTo(robot, xb, yb - 0.07)
            if abs(xb - xr)<0.01 and abs((yb-0.15)-yr)<0.01:
                state == 2
        elif state == 2:
            moveTo(robot, xb, yb)
            if abs(xb - xr)>0.15 or abs(yb - yr)>0.15:
                state == 1
    else:
        moveTo(robot,0,0)


def goalkeeping(robot):
    if robot.is_new_ball_data():
        gps = robot.get_gps_coordinates()
        heading = math.degrees(robot.get_compass_heading())
        xr, yr = gps[0], gps[1]

        ball_data = robot.get_new_ball_data()
        ball_angle = math.degrees(math.atan2(ball_data["direction"][1], ball_data["direction"][0]))
        ball_distance = abs(0.01666666/(abs(ball_data["direction"][2])/math.sqrt(1 - ball_data["direction"][2]**2)))
        xb = -math.sin(math.radians(ball_angle + heading)) * ball_distance + xr
        yb = math.cos(math.radians(ball_angle + heading)) * ball_distance + yr

        moveTo(robot, xb, -0.7)