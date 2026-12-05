import numpy as np
import parallel_lib.stewart_platform as stew
robot = stew.StewartPlatform(2, np.pi / 12, 1, np.pi / 12, np.eye(3), 2)
poss = np.array([2, 2.5, 2.1, 2.5, 2, 2.5])
robot.forward_kinematics(poss)