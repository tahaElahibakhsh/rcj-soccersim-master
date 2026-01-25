import math
import time

# Neutral spots: positions on the field where robots can move when the ball is not nearby
NEUTRAL_SPOTS = [
    [0, 0, 0, -0.1],
    [-0.3, -0.3, -0.4, -0.4],
    [0, -0.2, 0, -0.4],
    [0.3, -0.3, 0.4, -0.4],
    [0.3, 0.3, 0.4, 0.3],
    [0, 0.2, 0, 0],
    [-0.3, 0.3, -0.4, 0.2],
]

def initialize_robot(robot):
    """
    Initialize all robot variables for communication and tracking.
    """
    robot.heading = 0          # Robot's compass heading in degrees
    robot.xr = 0               # Robot's x-coordinate
    robot.yr = 0               # Robot's y-coordinate
    robot.xb = 0               # Ball x-coordinate
    robot.yb = 0               # Ball y-coordinate
    robot.is_ball = False      # Whether the ball is detected
    robot.lxb = 0              # Last ball x-coordinate (for velocity check)
    robot.lyb = 0              # Last ball y-coordinate (for velocity check)
    robot.ball_stop_time = 0   # How long the ball has been stationary
    robot.last_time = time.time()
    robot.nearest_ns = [0, 0, 0, 0]  # Nearest neutral spot
    robot.ball_distance = 0    # Distance from the ball
    robot.robot_poses = [[0, 0, 0], [0, 0, 0], [0, 0, 0]]  # Positions of teammates
    robot.nearest_to_ball = False    # Whether this robot is closest to the ball

def move_to(robot, target_x, target_y, stop_at_target=False):
    """
    Move robot toward a target (x, y) position.

    Args:
        robot: RCJSoccerRobot instance
        target_x: x-coordinate of target
        target_y: y-coordinate of target
        stop_at_target: if True, robot stops when it reaches the target
    """
    # Get current heading
    heading = math.degrees(robot.get_compass_heading())

    # Angle difference between robot's heading and target
    angle_to_target = math.degrees(math.atan2(robot.xr - target_x, robot.yr - target_y))
    rotation_needed = heading + angle_to_target

    # Normalize rotation to [-180, 180]
    if rotation_needed > 180:
        rotation_needed -= 360
    if rotation_needed < -180:
        rotation_needed += 360

    # Simple proportional controller for wheel speeds
    if -90 < rotation_needed < 90:
        right_speed = 10 + rotation_needed * 0.3
        left_speed = 10 - rotation_needed * 0.3
    else:
        rotation_needed = rotation_needed - 180 if rotation_needed > 0 else rotation_needed + 180
        right_speed = -10 + rotation_needed * 0.3
        left_speed = -10 - rotation_needed * 0.3

    # Clamp speed to [-10, 10]
    right_speed = max(min(right_speed, 10), -10)
    left_speed = max(min(left_speed, 10), -10)

    # Stop if reached target
    if stop_at_target and abs(robot.xr - target_x) < 0.01 and abs(robot.yr - target_y) < 0.01:
        stop(robot)
    else:
        robot.right_motor.setVelocity(right_speed)
        robot.left_motor.setVelocity(left_speed)

def stop(robot):
    """Stop the robot wheels."""
    robot.right_motor.setVelocity(0)
    robot.left_motor.setVelocity(0)

def read_data(robot):
    """
    Read sensor and team data, compute ball position, distance, and
    update robot state.
    """
    # Get robot position from GPS
    gps_coords = robot.get_gps_coordinates()
    robot.heading = math.degrees(robot.get_compass_heading())
    robot.xr, robot.yr = gps_coords

    # Reverse coordinates for yellow team to keep field consistent
    if robot.team == "Y":
        robot.xr *= -1
        robot.yr *= -1

    # Ball detection
    if robot.is_new_ball_data():
        ball_data = robot.get_new_ball_data()
        ball_angle = math.degrees(math.atan2(ball_data["direction"][1], ball_data["direction"][0]))
        # Approximate ball distance using IR signal strength
        robot.ball_distance = abs(0.01666666 / (abs(ball_data["direction"][2]) / math.sqrt(1 - ball_data["direction"][2]**2)))
        # Convert to world coordinates
        robot.xb = math.sin(math.radians(ball_angle + robot.heading)) * robot.ball_distance + robot.xr
        robot.yb = -math.cos(math.radians(ball_angle + robot.heading)) * robot.ball_distance + robot.yr
        robot.is_ball = True
    else:
        robot.is_ball = False

    # Send state to teammates
    robot.send_data_to_team({
        'is_ball': robot.is_ball,
        'xr': robot.xr,
        'yr': robot.yr,
        'xb': robot.xb,
        'yb': robot.yb,
        'ball_dis': robot.ball_distance,
        'id': robot.player_id
    })

    # Read teammate data and update own knowledge
    while robot.is_new_team_data():
        team_data = robot.get_new_team_data()['robot_id']
        # Update ball info if not already detected
        if not robot.is_ball and team_data["is_ball"]:
            robot.is_ball = True
            robot.xb = team_data["xb"]
            robot.yb = team_data["yb"]
            robot.ball_distance = math.sqrt((robot.xb - robot.xr)**2 + (robot.yb - robot.yr)**2)
        # Update teammate positions
        robot.robot_poses[team_data["id"] - 1] = [team_data["xr"], team_data["yr"], team_data["ball_dis"]]
    # Update own position in poses
    robot.robot_poses[robot.player_id - 1] = [robot.xr, robot.yr, robot.ball_distance]

    # Determine nearest robot to the ball
    min_distance = robot.robot_poses[0][2]
    index = 0
    for i in range(3):
        if robot.robot_poses[i][2] < min_distance:
            min_distance = robot.robot_poses[i][2]
            index = i
    robot.nearest_to_ball = (robot.player_id == index + 1)

    # Track if the ball is stationary
    if time.time() - robot.last_time > 1:
        velocity = math.sqrt((robot.xb - robot.lxb)**2 + (robot.yb - robot.lyb)**2)
        if velocity < 0.1:
            robot.ball_stop_time += 1
        else:
            robot.ball_stop_time = 0
        robot.last_time = time.time()
        robot.lxb, robot.lyb = robot.xb, robot.yb

    # Find nearest neutral spot
    nearest_dist = math.sqrt((NEUTRAL_SPOTS[0][0] - robot.xb)**2 + (NEUTRAL_SPOTS[0][1] - robot.yb)**2)
    robot.nearest_ns = NEUTRAL_SPOTS[0]
    for spot in NEUTRAL_SPOTS:
        dist = math.sqrt((spot[0] - robot.xb)**2 + (spot[1] - robot.yb)**2)
        if dist < nearest_dist:
            nearest_dist = dist
            robot.nearest_ns = spot
