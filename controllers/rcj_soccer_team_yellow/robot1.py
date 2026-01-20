# rcj_soccer_player controller - ROBOT B1

import math
import utils
from rcj_soccer_robot import RCJSoccerRobot, TIME_STEP


class MyRobot1(RCJSoccerRobot):
    def run (self) :
        utils.definitions(self)
        while self.robot.step(TIME_STEP) != -1:
            if self.is_new_data():
                utils.readData(self)
                if self.is_ball:
                    x = self.xb
                    if x > 0.3 : x = 0.4
                    if x < -0.3 : x = -0.4
                   
                    if self.yb < 0.4:
                        utils.move_to(self,x,max(self.yb,0.55))
                    else:
                        utils.move_to(self,self.xb,self.yb+0.07)

                else:
                    utils.move_to(self,0,0.55,s=True)