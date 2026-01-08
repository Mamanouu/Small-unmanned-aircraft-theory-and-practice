import numpy as np
import scipy.linalg as linalg
import matplotlib.pyplot as plt

def rotation_matrix(psi, theta, phi):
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

    r = R_yaw @ R_pitch @ R_roll
    return r

def quaternion_from_R(R):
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

def rotation_matrix_from_quaternion(quaternion):
    e0, e1, e2, e3 = quaternion

    R = np.array([[e0**2 + e1**2 - e2**2 - e3**2, 2 * (e1*e2 - e0*e3), 2 * (e1*e3 + e0*e2)],
                  [2 * (e1*e2 + e0*e3), e0**2 - e1**2 + e2**2 - e3**2, 2 * (e2*e3 - e0*e1)],
                  [2 * (e1*e3 - e0*e2), 2 * (e2*e3 + e0*e1), e0**2 - e1**2 - e2**2 + e3**2]])

    return R / np.linalg.det(R)

global_rotation_matrix = rotation_matrix(np.radians(-90), np.radians(15), np.radians(-30))
quaternion = quaternion_from_R(global_rotation_matrix)
global_rotation_quaternion = rotation_matrix_from_quaternion(quaternion)

initial_vector = np.array([1, 0, 0])

final_vector_matrix = np.dot(global_rotation_matrix, initial_vector)
final_vector_quaternion = np.dot(global_rotation_quaternion, initial_vector)

print("Final Vector (Matrix):", final_vector_matrix)
print("Final Vector (Quaternion):", final_vector_quaternion)

fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')

ax.quiver(0, 0, 0, initial_vector[0], initial_vector[1], initial_vector[2], color='b', label='Initial Vector')
ax.quiver(0, 0, 0, final_vector_quaternion[0], final_vector_quaternion[1], final_vector_quaternion[2], color='r', label='Rotated Vector (Quaternion)')
ax.quiver(0, 0, 0, final_vector_matrix[0], final_vector_matrix[1], final_vector_matrix[2], color='yellow', label='Rotated Vector (Matrix)')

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
