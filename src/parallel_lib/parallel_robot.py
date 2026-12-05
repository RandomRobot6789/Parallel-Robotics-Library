import numpy as np
from numpy.typing import NDArray
from typing import Callable, Iterable
import parallel_lib.utilities as ut

class ParallelRobot:
    def __init__(self, actuators: list[list[list[float]]]):
        """
        bot = ParallelRobot(cables)

        Creates an instance of a parallel robot. Assumes prismatic joints, not rotary ones.

        :param list[list[float]] cables: n length list where each entry is a tuple of two 3-vectors in homogenous representation.
        The first vector is the actuator mounting point in the base frame, while the second is the actuator mounting point
        in the manipulator frame
        """
        self.n = len(actuators)
        self.actuators = actuators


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
    def forward_kinematics(self,lengths: list[float]) -> NDArray:
        len_des = lengths
        error = 0.01
        k = 0
        a = 1
        x_guess = np.zeros(6,)
<<<<<<< HEAD
        x_guess[2] = 1
        fx = []
=======
        fx = np.zeros(6)
>>>>>>> 5b5f9355a5a94b3806bbb4cf0bd1d831c6e9a06e
        T_cur = np.eye(4)
        len_cur = np.zeros(6,)
        while a > error and k < 1000:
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
            print(jacobian)
            J_inv = np.linalg.inv(jacobian)
            delta_x = J_inv @ fx
            x_guess = x_guess - delta_x
            a = np.linalg.norm(len_des-len_cur)
            k+= 1
        return T_cur

        
        """
        T_end = bot.forward_kinematics(lengths)

        Returns the transform from the base frame to the end frame given a set of
        actuator lengths.

        :param list[float] lengths: list or iterable of floats which represent the actuator lengths.

        :return T: the 4 x 4 homogeneous transform between the specified frames.
        """

        return
    