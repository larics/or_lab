#!/usr/bin/env python3

from math import pi, floor
from math import sin, cos
from math import sqrt
from math import atan2, asin, acos
import numpy as np

class LV2627_priprema():

    def __init__(self):
        # Definiraj varijable
        return

    def get_dk(self, q):
        # Implement here direct kinematics
        # INPUT: q as a vector 4x1
        # OUTPUT: w as a vector 6x1

        # TODO:


        # OUTPUT:
        w = np.zeros(6)
        #w[0] = ...
        #w[1] = ...
        #w[2] = ...
        #w[3] = ...
        #w[4] = ...
        #w[5] = ...

        return w

    def get_ik(self, w):
        # Implement here inverse kinematics
        # INPUT (1): w 6x1 as a tool configuration vector, w = [x, y, z, wx, wy, wz]
        # OUTPUT: q_all 4xN as all inverse solutions

        # TODO

        # Output
        q_all = []
        return q_all

    def get_closest_ik(self, q_all, q0):
        # Find closest IK solution to robot pose q0
        # INPUT (1): q_all all IK solutions, 6xN
        # INPUT (2): q0 current joint state configuration
        # OUTPUT: q 6x1

        # TODO:

        # Output
        q = np.zeros(6)
        #q[0] = ..
        #q[1] = ..
        #q[2] = ..
        #q[3] = ..
        #q[4] = ..
        #q[5] = ..
        return q
    
    def wrap2PI(self, x):
        return (x-2*pi*floor(x/(2*pi)+0.5))
    
    def taylor_path(self, w_1 , w_2 , q_0 , tol=0.01):
        # Function implements the Taylor procedure.
        # INPUT (1): w_1 cartesian start pose, 6x1 numpy vector
        # INPUT (2): w_2 cartesian goal pose, 6x1 numpy vector
        # INPUT (3): q_0 robot joint start state, 4x1 numpy vector
        # INPUT (4): tol tolerance parameter, Float64

        # OUTPUT: q_traj joint state path 4xN numpy vector,
        #                each entry is a joint state (N entries)

        # TODO:

        q_traj = []
        return q_traj
    
    def interpolate_q(self, Q, T_param):
        # Polynomial interpolation using a unique joint space polynome.
        # Each of the 4 rows of the input matrix Q represents
        # a vector of joint values the manipulator must achieve.
        # Function outputs are polynome values sampled at 10 Hz.
        # INPUT (1): Q joint space path waypoints, Nx4 numpy matrix
        # INPUT (2): T_param parametric segment time, Nx1 numpy vector
        # OUTPUT: Q_interp joint space trajectory matrix of the polynome
        #                  sampled at 10 Hz, Mx4 numpy matrix

        # TODO:

        Q_interp = []
        return Q_interp

    def ho_cook(self, Q, v_max_lim, a_max_lim, f_s=250):
        # Function implements the Ho-Cook method of robot arm trajectory planning
        # with respect to the given velocity limit (v_max_lim)
        # and the given acceleration limit (a_max_lim).
        # INPUT (1): Q joint space path waypoints, Nx4 numpy matrix
        # INPUT (2): v_max_lim joint velocity limit, 4x1 numpy vector
        # INPUT (3): a_max_lim joint acceleration limit, 4x1 numpy vector
        # INPUT (4): f_s trajectory sampling frequency, Float64
        # OUTPUT: Q_hc joint space trajectory sampled at frequency f_s,
        #              Mx4 numpy matrix

        # TODO:

        Q_hc = []
        return Q_hc

def main(args=None):
    myORLAB = LV2627_priprema()
    
    sol_dk = myORLAB.get_dk([0, 0, 0, 0])
    print('DK: ', sol_dk)
    
    sol_ik = myORLAB.get_ik(sol_dk)
    print('IK: ', sol_ik)

    sol_ik_best = myORLAB.get_closest(sol_ik, [0.0, 0.0, 0.0, 0.0])
    print('Best: ', sol_ik_best)

if __name__ == '__main__':
    main()
