import math
import utils
from rcj_soccer_robot import RCJSoccerRobot, TIME_STEP

class MyRobot2(RCJSoccerRobot):
    def run(self):
        reached_goal = False
        aligned = False
        wiggle_counter = 0

        while self.robot.step(TIME_STEP) != -1:
            if not self.is_new_data():
                continue

            gps = self.get_gps_coordinates()
            heading = math.degrees(self.get_compass_heading())

            xr = gps[0]
            yr = gps[1]

            goal_x = -0.22
            goal_y = -0.5

            # ---------- PHASE 1 ----------
            # رفتن به دروازه
            if not reached_goal:
                a = math.degrees(math.atan2((xr - goal_x), -(yr - goal_y)))
                e = heading - a

                if abs(xr - goal_x) < 0.01 and abs(yr - goal_y) < 0.01:
                    reached_goal = True
                    self.left_motor.setVelocity(0)
                    self.right_motor.setVelocity(0)
                else:
                    self.left_motor.setVelocity(9 - e * 0.1)
                    self.right_motor.setVelocity(9 + e * 0.1)

            # ---------- PHASE 2 ----------
            # صاف شدن موازی محور X
            elif not aligned:
                if heading >= 0:
                    target_angle = 90
                else:
                    target_angle = -90

                angle_error = heading - target_angle

                if angle_error > 180:
                    angle_error -= 360
                elif angle_error < -180:
                    angle_error += 360

                if abs(angle_error) > 2:
                    turn = angle_error * 0.1
                    self.left_motor.setVelocity(-turn)
                    self.right_motor.setVelocity(turn)
                else:
                    aligned = True
                    self.left_motor.setVelocity(0)
                    self.right_motor.setVelocity(0)

            # ---------- PHASE 3 ----------
            # جلو–عقب شدن (دروازه‌بان)
            else:
                if 'initial_back_done' not in locals():
                    initial_back_done = False
                    back_counter = 0
                    wiggle_counter = 0

                # مرحله اول: عقب رفتن یک بار
                if not initial_back_done:
                    self.left_motor.setVelocity(-9)
                    self.right_motor.setVelocity(-9)
                    back_counter += 1
                    if back_counter >= 20:   # تعداد step عقب رفتن اولیه
                        initial_back_done = True
                        wiggle_counter = 0  # شروع شمارنده عقب–جلو بعدی
                # مرحله دوم: عقب–جلو شدن دائمی
                else:
                    if (wiggle_counter // 45) % 2 == 0:
                        self.left_motor.setVelocity(9)
                        self.right_motor.setVelocity(9)
                    else:
                        self.left_motor.setVelocity(-9)
                        self.right_motor.setVelocity(-9)
                    wiggle_counter += 1

