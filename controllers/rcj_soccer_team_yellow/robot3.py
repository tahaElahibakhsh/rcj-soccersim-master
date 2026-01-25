import math
from rcj_soccer_robot import RCJSoccerRobot, TIME_STEP
import utils

class MyRobot3(RCJSoccerRobot):
    def run(self):
        state = 1
        utils.initialize_robot(self)
        while self.robot.step(TIME_STEP) != -1:
            if self.is_new_data():
                utils.read_data(self)

                if self.is_ball:
                    if self.ball_stop_time > 3 and not self.nearest_to_ball:
                        # Go to nearest neutral spot if ball is stopped
                        utils.move_to(self, self.nearest_ns[2], self.nearest_ns[3], stop_at_target=True)
                        state = 2
                    elif state == 1:
                        # Approach the ball slightly ahead
                        utils.move_to(self, self.xb, self.yb + 0.15)
                        if abs(self.xb - self.xr) < 0.01 and abs((self.yb + 0.15) - self.yr) < 0.05:
                            state = 2
                    elif state == 2:
                        utils.move_to(self, self.xb, self.yb)
                else:
                    # Go to default defensive position
                    utils.move_to(self, -0.3, 0.2, stop_at_target=True)
