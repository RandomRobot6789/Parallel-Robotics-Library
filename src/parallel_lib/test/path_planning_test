from parallel_lib import stewart_platform as stew
import parallel_lib.visualization as viz
import parallel_lib.utilities as util
import numpy as np

robot = stew.StewartPlatform(2, np.pi / 12, 1, np.pi / 12, np.eye(3), 2)


T1 = util.se3(util.roty(np.pi / 12), np.array([1, 0, 1]))
T2 = util.se3(util.rotx(np.pi / 8) @ util.rotz(-np.pi / 12), np.array([-1, -1, 2]))
T3 = util.se3(util.roty(1.3), np.array([0, 0.5, 2]))
path12 = robot.path_plan(T1, T2, (0, 20))
path23 = robot.path_plan(T2, T3, (20, 40))
path31 = robot.path_plan(T3, T1, (40, 60))
path = lambda t: ((path12(t) if (t<20) else path23(t)) if (t<40) else path31(t))

visualization = viz.Visualization(robot, T1)
t=0
while visualization.pl.render_window is not None:
    T = path(t)
    visualization.reposition(T)
    t+=0.1
    t%=60
