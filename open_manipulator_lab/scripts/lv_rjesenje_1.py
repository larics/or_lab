#!/usr/bin/env python3

from math import pi, floor
from math import sin, cos
from math import sqrt
from math import atan2, asin, acos
import numpy as np
import copy

class LV2627_priprema():

    def __init__(self):
        # Helper variables
        self.l = [0.0785, 0.128, 0.024, 0.124, 0.055, 0.105]
        self.gamma = atan2(self.l[1], self.l[2])
        self.h = (self.l[1]**2 + self.l[2]**2)**0.5
        
        self.DH_params_raw =  [[0,              self.l[0],              0,          -pi/2], 
                               [-self.gamma,    0,                      self.h,     0],
                               [+self.gamma,    0,                      self.l[3],  0],
                               [0,              0,                      self.l[4],  -pi/2],
                               [0,              self.l[5],              0,          0]]
        #                       theta           d                       a           alpha
        

    def get_dk(self, q):
        # Implement here direct kinematics
        # INPUT: q as a vector 4x1
        # OUTPUT: w as a vector 6x1
        # self.DH_params =  [[q[0],               self.l[0],  0,          -pi/2], 
        #                    [q[1]-self.gamma,    0,          self.h,     0],
        #                    [q[2]+self.gamma,    0,          self.l[3],  0],
        #                    [q[3],               0,          self.l[4],  -pi/2],
        #                    [0,                  self.l[5],  0,          0]]

        q_values = np.array([q[0], q[1], q[2], q[3], 0])
        self.DH_params = np.array(self.DH_params_raw.copy())
        self.DH_params[:, 0] += q_values

        T_t = np.eye(4)

        for i in range(0, 5):
            T_temp = np.eye(4)
            T_temp[0][0] =  cos(self.DH_params[i][0])
            T_temp[0][1] = -cos(self.DH_params[i][3])*sin(self.DH_params[i][0])
            T_temp[0][2] =  sin(self.DH_params[i][3])*sin(self.DH_params[i][0])
            T_temp[0][3] =  self.DH_params[i][2]*cos(self.DH_params[i][0])
            T_temp[1][0] =  sin(self.DH_params[i][0])
            T_temp[1][1] =  cos(self.DH_params[i][3])*cos(self.DH_params[i][0])
            T_temp[1][2] = -sin(self.DH_params[i][3])*cos(self.DH_params[i][0])
            T_temp[1][3] =  self.DH_params[i][2]*sin(self.DH_params[i][0])
            T_temp[2][1] =  sin(self.DH_params[i][3])
            T_temp[2][2] =  cos(self.DH_params[i][3])
            T_temp[2][3] =  self.DH_params[i][1]

            # print(T_temp)

            T_t = copy.deepcopy(np.matmul(T_t, T_temp))

        w = np.zeros(6)
        w[0] = T_t[0][3]
        w[1] = T_t[1][3]
        w[2] = T_t[2][3]
        w[3] = T_t[0][2]
        w[4] = T_t[1][2]
        w[5] = T_t[2][2]
        
        return w

    def get_ik(self, w):
        # Implement here inverse kinematics
        # INPUT (1): w 6x1 as a tool configuration vector, w = [x, y, z, wx, wy, wz]
        # OUTPUT: q_all 4xN as all inverse solutions

        # Get q1
        s_q1 = atan2(w[1] , w[0])

        # Get q3
        star_1 = w[0]*cos(s_q1) + w[1]*sin(s_q1)     - self.DH_params_raw[4][1]*(w[3]*cos(s_q1) + w[4]*sin(s_q1)) + self.DH_params_raw[3][2]*w[5]
        star_2 = -(w[2] - self.DH_params_raw[0][1] - self.DH_params_raw[4][1]*w[5] - self.DH_params_raw[3][2]*(w[3]*cos(s_q1) + w[4]*sin(s_q1)) )
        help_q3 = acos( (1/(2*self.l[3]*self.h) )*( ( star_1 )**2 + ( star_2 )**2 - self.l[3]**2 - self.h**2))

        s_q3_1 = -self.gamma + help_q3
        s_q3_2 = -self.gamma - help_q3
        
        # Get q2
        help_q2_a1 = star_1
        help_q2_b1_1 = self.l[3]*cos(s_q3_1) + self.h*cos(self.gamma)
        help_q2_c1_1 = self.l[3]*sin(s_q3_1) - self.h*sin(self.gamma)
        help_q2_b1_2 = self.l[3]*cos(s_q3_2) + self.h*cos(self.gamma)
        help_q2_c1_2 = self.l[3]*sin(s_q3_2) - self.h*sin(self.gamma)
        help_q2_a2 = star_2
        help_q2_b2_1 = self.l[3]*sin(s_q3_1) - self.h*sin(self.gamma)
        help_q2_c2_1 = self.l[3]*cos(s_q3_1) + self.h*cos(self.gamma)
        help_q2_b2_2 = self.l[3]*sin(s_q3_2) - self.h*sin(self.gamma)
        help_q2_c2_2 = self.l[3]*cos(s_q3_2) + self.h*cos(self.gamma)      

        s_q2_1 = atan2(help_q2_a2*help_q2_b1_1 - help_q2_a1*help_q2_b2_1, help_q2_a2*help_q2_c1_1 + help_q2_a1*help_q2_c2_1)
        s_q2_2 = atan2(help_q2_a2*help_q2_b1_2 - help_q2_a1*help_q2_b2_2, help_q2_a2*help_q2_c1_2 + help_q2_a1*help_q2_c2_2)

        # Get q4
        help_q4 = atan2(-(w[3]*cos(s_q1) + w[4]*sin(s_q1)), -w[5])

        s_q4_1 = -s_q2_1 - s_q3_1 + help_q4 # + pi/4 
        s_q4_2 = -s_q2_2 - s_q3_2 + help_q4 # + pi/4 

        # Output
        q_all = np.array([[self.wrap2PI(s_q1), self.wrap2PI(s_q2_1), self.wrap2PI(s_q3_1), self.wrap2PI(s_q4_1)], 
                 [self.wrap2PI(s_q1), self.wrap2PI(s_q2_2), self.wrap2PI(s_q3_2), self.wrap2PI(s_q4_2)]])

        return q_all

    def get_closest_ik(self, q_all, q0):
        # Find closest IK solution to robot pose q0
        # INPUT (1): q_all all IK solutions, 6xN
        # INPUT (2): q0 current joint state configuration
        # OUTPUT: q 6x1

        if (q_all.ndim == 1):
            # 1D 
            return q_all
        elif (q_all.ndim == 2):
            # 2D
            max_dist = 9999
            q_closest = np.zeros(4)
            for q in q_all:
                if (np.matmul((q-q0), (q-q0).transpose()) < max_dist): 
                    max_dist = np.matmul((q-q0), (q-q0).transpose())
                    q_closest = copy.deepcopy(q)
            return q_closest
        else:
            pass
    
    def wrap2PI(self, x):
        return (x-2*pi*floor(x/(2*pi)+0.5))
    

def main(args=None):
    myORLAB = LV2627_priprema()

    q = [0, 0, 0, 0]
    
    sol_dk = myORLAB.get_dk(q)
    print('DK: ', sol_dk)
    
    sol_ik = myORLAB.get_ik(sol_dk)
    print('IK: ', sol_ik)

    sol_ik_best = myORLAB.get_closest_ik(sol_ik, q)
    print('Best: ', sol_ik_best)

if __name__ == '__main__':
    main()
