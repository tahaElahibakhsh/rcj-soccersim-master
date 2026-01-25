import math
from rcj_soccer_robot import RCJSoccerRobot, TIME_STEP
import utils

class MyRobot1(RCJSoccerRobot):
    def run(self):
        utils.initialize_robot(self)
        while self.robot.step(TIME_STEP) != -1:
            if self.is_new_data():
                utils.read_data(self)

                if self.is_ball:
                    # Limit x position for B1 to avoid going out of field
                    x_target = max(min(self.xb, 0.4), -0.4)
                    # Move toward ball, slightly ahead if near goal
                    y_target = max(self.yb, 0.55) if self.yb < 0.4 else self.yb + 0.07
                    utils.move_to(self, x_target, y_target)
                else:
                    # Stay near the opponent goal waiting for ball
                    utils.move_to(self, 0, 0.55, stop_at_target=True)
