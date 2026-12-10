import numpy as np
from numpy.typing import NDArray
from typing import Callable, Iterable
import parallel_lib.utilities as ut

class ParallelRobot:
    def __init__(self, actuators: list[list[list[float]]], I: NDArray, m: float):
        """
        bot = ParallelRobot(cables)

        Creates an instance of a parallel robot. Assumes prismatic joints, not rotary ones.

        :param list[list[float]] cables: n length list where each entry is a tuple of two 3-vectors in homogenous representation.
        The first vector is the actuator mounting point in the base frame, while the second is the actuator mounting point
        in the manipulator frame
        """
        self.n = len(actuators)
        self.actuators = actuators
        self.I, self.m = I, m


    def inverse_kinematics(self, T: NDArray) -> list[float]:
        """
        length_list = bot.inverse_kinematics(T)

        Returns the actuator lengths given the transform from the base to end frames.
        :param NDArray T: SO(3) transformation to the end frame.

        :return list[float] lengths: list of floats which represent the actuator lengths.
        """
        lengths = []
        def length(vector: NDArray):
            return np.sqrt(vector[0]**2 + vector[1]**2 + vector[2]**2)
        for joint_no in range(self.n):
            base_vector = self.actuators[joint_no][0]
            end_vector = T @ self.actuators[joint_no][1]
            lengths.append(length(end_vector - base_vector))
        return lengths

    def get_jacobian(self, T: NDArray) -> NDArray:
        """Returns the jacobian at the given pose. This jacobian is the inverse of the jacobian from serial robotics."""
        lengths = self.inverse_kinematics(T)
        jacobian = np.zeros((self.n, self.n))
        R = T[0:3,0:3]
        t_i = T[:3,3]
        for i in range(self.n):
            b_i = self.actuators[i][0][:3]
            p_i = self.actuators[i][1][:3]
            a_i = t_i+R @ p_i
            l_i = a_i-b_i
            f_xi = l_i / lengths[i]
            jacobian[i,:3] = f_xi
            jacobian[i,3:] = np.cross(R @ p_i, f_xi)
            
        return jacobian
    
    def forward_kinematics(self, lengths: list[float], allowable_error: float = 0.01, initial_pose_estimate = np.array([0, 0, 1, 0, 0, 0])) -> NDArray:
        """
        T_end = bot.forward_kinematics(lengths)

        Returns the transform from the base frame to the end frame given a set of
        actuator lengths.

        :param list[float] lengths: list or iterable of floats which represent the actuator lengths.
        :param initial_pose_estimate: list of coordinates and euler angles defining the initial pose estimate

        :return T: the 4 x 4 homogeneous transform between the specified frames.
        """
        len_des = lengths
        iterations = 0
        error = 1
        x_guess = initial_pose_estimate
        fx = np.zeros(6)
        T_cur = np.eye(4)
        len_cur = np.zeros(6,)
        while error > allowable_error and iterations < 1000:
            t = np.array([x_guess[0],x_guess[1],x_guess[2]])
            R = ut.rotx(x_guess[3]) @ ut.roty(x_guess[4]) @ ut.rotz(x_guess[5])
            T_cur[0:3,0:3] = R
            T_cur[:3,3] = t
            for i in range(self.n):
                b_i = self.actuators[i][0][:3]
                p_i = self.actuators[i][1][:3]
                l_i = t+ R@p_i - b_i
                l_T = l_i.T
                len_cur[i] = np.sqrt(l_T @ l_i)
                fx[i] = l_T @ l_i - len_des[i]**2
            jacobian = self.get_jacobian(T_cur)
            print(x_guess)
            J_inv = np.linalg.inv(jacobian)
            delta_x = J_inv @ fx
            x_guess = x_guess - 0.1 * delta_x
            error = np.linalg.norm(len_des-len_cur)
            iterations+= 1
        return T_cur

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

    def path_plan(self, start_T: NDArray, end_T: NDArray, t_range: tuple[float, float]) -> Callable[[float], NDArray]:
        """
        Creates a smooth path between two poses by interpolating in orientation space.
        Because the joint velocities can be calculated by multiplying the twist by the jacobian,
        we have a reasonable lower bound on the joint velocities even if the jacobian becomes poorly conditioned.
        The forces in the actuators might get large, but we won't encounter the instabilities we would
        in serial robotics if we do a simple interpolation and slerp in orientation space.

        Does not take accelerations or forces into account, so either may be very large.
        To start from rest and smoothly accelerate, you'll need a more complicated algorithm.
        """

        start_R = start_T[:3, :3]
        end_R = end_T[:3, :3]
        start_q = ut.R2quat(start_R)
        end_q = ut.R2quat(end_R)
        start_t = start_T[:3, 3]
        end_t = end_T[:3, 3]
        def interpolate(time: float):
            start, end = t_range
            time_fraction = (time - start) / (end - start)
            intermediate_q = ut.slerp(start_q, end_q, time_fraction)
            intermediate_R = ut.quat2R(intermediate_q)
            intermediate_t = start_t + (end_t - start_t) * time_fraction
            return ut.se3(R=intermediate_R, p=intermediate_t)
        return interpolate

    