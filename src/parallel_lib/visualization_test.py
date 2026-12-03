import parallel_lib.stewart_platform as stew
import parallel_lib.utilities
import parallel_lib.visualization as viz
import numpy as np


robot = stew.StewartPlatform(2, np.pi / 12, 1, np.pi / 12, np.eye(3), 2)


T = parallel_lib.utilities.se3(parallel_lib.utilities.roty(np.pi / 12), np.array([1, 0, 2]))
T2 = parallel_lib.utilities.se3(parallel_lib.utilities.roty(-np.pi / 12), np.array([1, 0, 2]))

print(robot.dynamics(T))
print(robot.get_jacobian(T))
visualization = viz.Visualization(robot, T)
while True:
    visualization.pl.update()
# n=0
# while visualization.pl.render_window is not None:
#     T = parallel_lib.utilities.se3(parallel_lib.utilities.rotz(0.01 * n), np.array([1, 0, 2]))
#     visualization.reposition(T)
#     n+=1


