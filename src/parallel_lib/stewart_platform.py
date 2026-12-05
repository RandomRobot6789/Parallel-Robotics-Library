import numpy as np
from numpy.typing import NDArray
from parallel_lib import utilities as util
from parallel_lib import parallel_robot as prl

def distribute_angles(theta):
    onetwentydegrees = 2 * np.pi / 3
    angles = [
        theta,
        onetwentydegrees - theta,
        onetwentydegrees + theta,
        2 * onetwentydegrees - theta,
        2 * onetwentydegrees + theta,
        3 * onetwentydegrees - theta,
    ]
    return angles

class StewartPlatform(prl.ParallelRobot):
    def __init__(self, rbase: float, thetabase: float, rend: float, thetaend: float, I: NDArray, m: float):
        '''
        This code creates a circle to represent the base and then use different angles to get
        the 3D coordinates for the 6 points we will use for the joints. This works for both
        the base and the end effector. Thetabase and thetaend are both in radians.
        '''
        base_angles = distribute_angles(thetabase)
        end_angles = distribute_angles(np.pi / 3 - thetaend)
        joints = []
        for joint_no in range(6):
            joints.append((
                [rbase * np.cos(base_angles[joint_no]), rbase * np.sin(base_angles[joint_no]), 0, 1], 
                [rend * np.cos(end_angles[joint_no]), rend * np.sin(end_angles[joint_no]), 0, 1],
            ))
        self.I, self.m = I, m
        super().__init__(joints)

    def dynamics(self, pose, applied_wrench = np.zeros(6), acceleration = np.zeros(3), angular_velocity = np.zeros(3), angular_acceleration = np.zeros(3), gravity = np.array([0, 0, -9.81])):
        """Returns the forces in each of the actuators"""
        #Applied wrench is applied by the end effector, not to it
        #All inputs are in the base frame
        Jinv = np.linalg.inv(self.get_jacobian(pose))
        acceleration_force = self.m * (acceleration - gravity)
        angular_moment = pose[:3, :3] @ self.I @ pose[:3, :3].T @ angular_acceleration + np.cross(angular_velocity, self.I @ angular_velocity)
        wrench = applied_wrench + np.concat((acceleration_force, angular_moment))
        forces = -Jinv.T @ wrench
        return forces
