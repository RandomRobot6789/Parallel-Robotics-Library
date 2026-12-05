import numpy as np
import parallel_lib.stewart_platform as stew
robot = stew.StewartPlatform(2, np.pi / 12, 1, np.pi / 12, np.eye(3), 2)
poss = [2.2, 2.3, 2.1, 2.4, 2, 2.5]
T = robot.forward_kinematics(poss)
print(T)
print(robot.inverse_kinematics(T))