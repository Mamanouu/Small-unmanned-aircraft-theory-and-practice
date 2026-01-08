import numpy as np
import scipy.linalg as linalg
import matplotlib.pyplot as plt

def rotation_matrix(psi, theta, phi):
    """
    Converts euler angles to rotation matrix (R_b^i)
    """
    c_phi = np.cos(phi)
    s_phi = np.sin(phi)
    c_theta = np.cos(theta)
    s_theta = np.sin(theta)
    c_psi = np.cos(psi)
    s_psi = np.sin(psi)

    R_roll = np.array([[1, 0, 0],
                       [0, c_phi, -s_phi],
                       [0, s_phi, c_phi]])
    R_pitch = np.array([[c_theta, 0, s_theta],
                        [0, 1, 0],
                        [-s_theta, 0, c_theta]])
    R_yaw = np.array([[c_psi, -s_psi, 0],
                      [s_psi, c_psi, 0],
                      [0, 0, 1]])
    #R = np.dot(R_yaw, np.dot(R_pitch, R_roll))
    r = R_yaw @ R_pitch @ R_roll
    
    return r

def quaternion_from_R(R):
    """
    extract quaternion from rotation matrix
    """
    
    r11 = R[0][0]
    r12 = R[0][1]
    r13 = R[0][2]
    r21 = R[1][0]
    r22 = R[1][1]
    r23 = R[1][2]
    r31 = R[2][0]
    r32 = R[2][1]
    r33 = R[2][2]
    
    trace_r = np.trace(R)
    
    if trace_r > 0:
        e0 = 0.5 * np.sqrt(1 + trace_r)
    else:
        e0 = 0.5 * np.sqrt((1 + 2 * R[0, 0] - R[1, 1] - R[2, 2]) / 3)

    e1 = (R[2, 1] - R[1, 2]) / (4 * e0)
    e2 = (R[0, 2] - R[2, 0]) / (4 * e0)
    e3 = (R[1, 0] - R[0, 1]) / (4 * e0)
    
    q = np.array([e0, e1, e2, e3]).T
    return q

def rotation_matrix_from_qauternion(quaternion):
    e0, e1, e2, e3 = quaternion

    R = np.array([[e1 ** 2.0 + e0 ** 2.0 - e2 ** 2.0 - e3 ** 2.0, 2.0 * (e1 * e2 - e3 * e0), 2.0 * (e1 * e3 + e2 * e0)],
                  [2.0 * (e1 * e2 + e3 * e0), e2 ** 2.0 + e0 ** 2.0 - e1 ** 2.0 - e3 ** 2.0, 2.0 * (e2 * e3 - e1 * e0)],
                  [2.0 * (e1 * e3 - e2 * e0), 2.0 * (e2 * e3 + e1 * e0), e3 ** 2.0 + e0 ** 2.0 - e1 ** 2.0 - e2 ** 2.0]])
    R = R/np.linalg.det(R)

    return R

global_rotation_matrix = rotation_matrix(np.radians(-90), np.radians(15), np.radians(-30))
quaternion = quaternion_from_R(global_rotation_matrix)
global_rotation_quaternion = rotation_matrix_from_qauternion(quaternion)


initial_vector = np.array([1,0,0])

final_vector_matrix = np.dot(initial_vector, global_rotation_matrix)
final_vector_quaternion = np.dot(initial_vector, global_rotation_quaternion)

print(final_vector_matrix)
print(final_vector_quaternion)
print(f'Quaternion = {quaternion}')

fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')

ax.quiver(0, 0, 0, initial_vector[0], initial_vector[1], initial_vector[2], color='b', label='Initial Vector')
ax.quiver(0, 0, 0, final_vector_quaternion[0], final_vector_quaternion[1], final_vector_quaternion[2], color='r', label='rotated_vector_quaternion')
ax.quiver(0, 0, 0, final_vector_matrix[0], final_vector_matrix[1], final_vector_matrix[2], color='yellow', label='rotated_vector_matrix')
ax.quiver(0, 0, 0, quaternion[1], quaternion[2], quaternion[3], color='g', label='quaternion_vector')

ax.set_xlim([-1, 1])
ax.set_ylim([-1, 1])
ax.set_zlim([-1, 1])

# Set labels
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')

# Add legend
ax.legend()

# Show the plot
plt.show()