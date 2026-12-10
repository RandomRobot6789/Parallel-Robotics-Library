import parallel_lib.stewart_platform as stew
import parallel_lib.utilities
import parallel_lib.visualization as viz
import numpy as np
from numpy.typing import NDArray

class StPl_with_Joint_Limits(stew.StewartPlatform):
    def __init__(self, joint_limits: list[list[float]], rbase: float, thetabase: float, rend: float, thetaend: float, I: NDArray, m: float):
        super().__init__(rbase, thetabase, rend, thetaend, I, m)
        self.joint_limits = joint_limits

    def workspace_fixed_orientation(self, envelope: list[tuple[float, float]], npoints = 100, R = np.eye(3)) -> NDArray:
        x, y, z = envelope
        workspace = []
        for ix in np.linspace(x[0], x[1], npoints):
            for iy in np.linspace(y[0], y[1], npoints):
                for iz in np.linspace(z[0], z[1], npoints):
                    T = parallel_lib.utilities.se3(R=R, p = np.array([ix, iy, iz]))
                    joint_positions = self.inverse_kinematics(T)
                    is_in_workspace = True
                    for joint_no in range(self.n):
                        if (self.joint_limits[joint_no][0] < joint_positions[joint_no]) and (joint_positions[joint_no] < self.joint_limits[joint_no][1]):
                            pass
                        else:
                            is_in_workspace = False
                    if is_in_workspace:
                        workspace.append(np.array([ix, iy, iz]))
        return np.array(workspace)