import parallel_lib.stewart_platform as stew
import parallel_lib.utilities
import parallel_lib.visualization as viz
import parallel_lib.workspace_analysis as work
import numpy as np


robot = work.StPl_with_Joint_Limits(
    [
        [1, 2],
        [1, 2],
        [1, 2],
        [1, 2],
        [1, 2],
        [1, 2]
    ],
    2, np.pi / 12, 1, np.pi / 12, np.eye(3), 2)


workspace = robot.workspace_zero_orientation(
    [
        (-2, 2),
        (-2, 2),
        (-2, 2)
    ],
    npoints = 100
)

T = parallel_lib.utilities.se3(p = np.array([0, 0, 1]))
visualization = viz.Visualization(robot, T)
visualization.add_points(workspace)
while True:
    visualization.pl.update()
# n=0
# while visualization.pl.render_window is not None:
#     T = parallel_lib.utilities.se3(parallel_lib.utilities.rotz(0.01 * n), np.array([1, 0, 2]))
#     visualization.reposition(T)
#     n+=1


