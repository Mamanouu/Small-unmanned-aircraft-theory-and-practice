import sys
sys.path.append('D:\mavsim_public-main\mavsim_public-main\mavsim_python')
import numpy as np
from parameters import aerosonde_parameters as MAV

p = MAV.p0
q = MAV.q0
r = MAV.r0

fx = 0  # 10
fy = 0  # 10
fz = 0  # 10
Mx = 0  # 0.1
My = 0  # 0.1
Mz = 0  # 0.1
forces_moments = np.array([[fx, fy, fz, Mx, My, Mz]]).T
l = Mx
m = My
n = Mz

dyn = np.array([        [(MAV.gamma1*p*q) - (MAV.gamma2*q*r) + (MAV.gamma3*l) + (MAV.gamma4*n)],
                        [(MAV.gamma5*p*r) - (MAV.gamma6*(p**2-r**2)) + ((1/MAV.Jy)*m)],
                        [(MAV.gamma7*p*q) - (MAV.gamma1*q*r) + (MAV.gamma4*l) + (MAV.gamma8*n)]
                ])

p_dot, q_dot, r_dot = dyn

print(p_dot[0])
print(q_dot[0])
print(r_dot[0])

