import numpy as np

# Function to perform quaternion-vector multiplication
def quaternion_vector_multiplication(q, v):
    q_conj = np.conjugate(q)  # Conjugate of the quaternion
    v_quat = np.concatenate(([0], v))  # Convert the 3D vector to a quaternion
    result_quat = q * v_quat * q_conj  # Quaternion multiplication
    result_vector = np.array([result_quat[0], result_quat[1], result_quat[2]])  # Convert the result to a 3D vector
    return result_vector

def global_rotation_matrix(roll, pitch, yaw):
    Rx = np.array([[1, 0, 0],
                   [0, np.cos(roll), -np.sin(roll)],
                   [0, np.sin(roll), np.cos(roll)]])
    
    Ry = np.array([[np.cos(pitch), 0, np.sin(pitch)],
                   [0, 1, 0],
                   [-np.sin(pitch), 0, np.cos(pitch)]])
    
    Rz = np.array([[np.cos(yaw), -np.sin(yaw), 0],
                   [np.sin(yaw), np.cos(yaw), 0],
                   [0, 0, 1]])
    
    return np.dot(np.dot(Rz, Ry), Rx)

# Initial quaternion representing the rotation
q = np.array([np.cos(np.radians(30) / 2), np.sin(np.radians(30) / 2), 0, 0])


# Initial 3D vector
initial_vector = np.array([1, 0, 0])

# Perform quaternion-vector multiplication
final_vector = quaternion_vector_multiplication(q, initial_vector)

# Display results
print("Initial Vector:", initial_vector)
print("Quaternion:", q)
print("Final Vector after quaternion-vector multiplication:", final_vector)
