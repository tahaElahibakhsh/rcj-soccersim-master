import math
import utils
from rcj_soccer_robot import RCJSoccerRobot, TIME_STEP

class MyRobot2(RCJSoccerRobot):
    def run(self):
        reached_goal = False
        aligned = False
        wiggle_counter = 0

        while self.robot.step(TIME_STEP) != -1:
            if self.is_new_data():
                if self.is_new_data():
                    utils.moveToBall(self)
                else:
                    utils.stop(self)