import sys 
sys.path.append('D:\mavsim_public-main\mavsim_public-main\mavsim_python')
from tools.rotations import *
from parameters import aerosonde_parameters as mav
from models.mav_dynamics_forces import MavDynamics as dyn

state = np.array([
                    [mav.north0],
                    [mav.east0],
                    [mav.down0],
                    [mav.u0],
                    [mav.v0],
                    [mav.w0],
                    [mav.e0],
                    [mav.e1],
                    [mav.e2],
                    [mav.e3],
                    [mav.p0],
                    [mav.q0],
                    [mav.r0],
                  ])
# pos kinematics :

r = Quaternion2Rotation(np.array(state[6:10]))

pos_dot = np.dot(r, np.array(state[3:6]))

pn_dot, pe_dot, pd_dot = pos_dot

# pos dynamics :
fx = 25
fy = 0
fz = 100
mx = 0
my = 0
mz = 0

forces_moments = np.array([fx,fy,fz,mx,my,mz])
vg = np.array(state[3:6]).T
wbi = np.array(state[10:]).T

pos_dyn = np.cross(vg,wbi) + (np.dot((1/mav.mass), np.array(forces_moments[0:3])))


u_dot, v_dot, w_dot = pos_dyn[0]
# rotational kinematics :

phi, theta, psi = Quaternion2Euler(np.array(state[6:10]))

rot_mat = np.array([
                    [1,0,-np.sin(theta)],
                    [0,np.cos(phi),np.sin(phi)*np.cos(theta)],
                    [0,-np.sin(phi),np.cos(phi)*np.cos(theta)],
                    ])

rot_kin = np.dot(np.linalg.inv(rot_mat), np.array(state[10:]))

phi_dot, theta_dot, psi_dot = rot_kin


x = Euler2Rotation(phi_dot[0], theta_dot[0], psi_dot[0])
y = Rotation2Quaternion(x)

# rotational dynamics :
dyna = np.array([
                        [(MAV.gamma1*p*q) - (MAV.gamma2*q*r) + (MAV.gamma3*l) + (MAV.gamma4*n)],
                        [(MAV.gamma5*p*r) - (MAV.gamma6*(p**2-r**2)) + ((1/MAV.Jy)*m)],
                        [(MAV.gamma7*p*q) - (MAV.gamma1*q*r) + (MAV.gamma4*l) + (MAV.gamma8*n)]
                ])
p_dot, q_dot, r_dot = dyna[0]
print(p_dot)

x_dot = np.array([[pn_dot[0], pe_dot[0], pd_dot[0], u_dot, v_dot, w_dot, y[0][0], y[1][0], y[2][0], y[3][0],p_dot,q_dot,r_dot]])

print(x_dot)

