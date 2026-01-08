import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

def rotate_with_matrix(initial_vector, rotation_matrix):
    result_vector = np.dot(rotation_matrix, initial_vector)
    return result_vector

def rotate_with_quaternion(initial_vector, quaternion):
    # Assuming the quaternion is normalized
    quaternion_matrix = np.array([
        [1 - 2 * (quaternion[2]**2 + quaternion[3]**2), 2 * (quaternion[1]*quaternion[2] - quaternion[0]*quaternion[3]), 2 * (quaternion[1]*quaternion[3] + quaternion[0]*quaternion[2])],
        [2 * (quaternion[1]*quaternion[2] + quaternion[0]*quaternion[3]), 1 - 2 * (quaternion[1]**2 + quaternion[3]**2), 2 * (quaternion[2]*quaternion[3] - quaternion[0]*quaternion[1])],
        [2 * (quaternion[1]*quaternion[3] - quaternion[0]*quaternion[2]), 2 * (quaternion[2]*quaternion[3] + quaternion[0]*quaternion[1]), 1 - 2 * (quaternion[1]**2 + quaternion[2]**2)]
    ])
    result_vector = np.dot(quaternion_matrix, initial_vector)
    return result_vector

# Define the initial vector
initial_vector = np.array([1, 0, 0])

# Define the rotation axis and angle for both methods
rotation_axis = np.array([0, 0, 1])
rotation_angle = np.pi/2  # 90 degrees

# Create rotation matrix
rotation_matrix = np.array([
    [np.cos(rotation_angle) + rotation_axis[0]**2 * (1 - np.cos(rotation_angle)), rotation_axis[0]*rotation_axis[1]*(1 - np.cos(rotation_angle)) - rotation_axis[2]*np.sin(rotation_angle), rotation_axis[0]*rotation_axis[2]*(1 - np.cos(rotation_angle)) + rotation_axis[1]*np.sin(rotation_angle)],
    [rotation_axis[1]*rotation_axis[0]*(1 - np.cos(rotation_angle)) + rotation_axis[2]*np.sin(rotation_angle), np.cos(rotation_angle) + rotation_axis[1]**2 * (1 - np.cos(rotation_angle)), rotation_axis[1]*rotation_axis[2]*(1 - np.cos(rotation_angle)) - rotation_axis[0]*np.sin(rotation_angle)],
    [rotation_axis[2]*rotation_axis[0]*(1 - np.cos(rotation_angle)) - rotation_axis[1]*np.sin(rotation_angle), rotation_axis[2]*rotation_axis[1]*(1 - np.cos(rotation_angle)) + rotation_axis[0]*np.sin(rotation_angle), np.cos(rotation_angle) + rotation_axis[2]**2 * (1 - np.cos(rotation_angle))]
])

# Create quaternion for rotation
quaternion = np.array([np.cos(rotation_angle/2), rotation_axis[0]*np.sin(rotation_angle/2), rotation_axis[1]*np.sin(rotation_angle/2), rotation_axis[2]*np.sin(rotation_angle/2)])

# Rotate using matrix
result_matrix = rotate_with_matrix(initial_vector, rotation_matrix)

# Rotate using quaternion
result_quaternion = rotate_with_quaternion(initial_vector, quaternion)

# Print results
print("Result using rotation matrix:", result_matrix)
print("Result using quaternion:", result_quaternion)

# Plotting
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.quiver(0, 0, 0, initial_vector[0], initial_vector[1], initial_vector[2], color='b', label='Initial Vector')
ax.quiver(0, 0, 0, result_matrix[0], result_matrix[1], result_matrix[2], color='r', label='Rotated with Matrix')
ax.quiver(0, 0, 0, result_quaternion[0], result_quaternion[1], result_quaternion[2], color='g', label='Rotated with Quaternion')
ax.set_xlim([-1, 1])
ax.set_ylim([-1, 1])
ax.set_zlim([-1, 1])
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')
ax.legend()
plt.show()
