import numpy as np

def euler_to_quaternion(phi, theta, psi):
    """
    Converts Euler angles to quaternions.
    :param phi: Roll angle (rotation around X-axis)
    :param theta: Pitch angle (rotation around Y-axis)
    :param psi: Yaw angle (rotation around Z-axis)
    :return: Quaternion representation (e0, e1, e2, e3)
    """
    e0 = np.cos(psi/2.0) * np.cos(theta/2.0) * np.cos(phi/2.0) + np.sin(psi/2.0) * np.sin(theta/2.0) * np.sin(phi/2.0)
    e1 = np.cos(psi/2.0) * np.cos(theta/2.0) * np.sin(phi/2.0) - np.sin(psi/2.0) * np.sin(theta/2.0) * np.cos(phi/2.0)
    e2 = np.cos(psi/2.0) * np.sin(theta/2.0) * np.cos(phi/2.0) + np.sin(psi/2.0) * np.cos(theta/2.0) * np.sin(phi/2.0)
    e3 = np.sin(psi/2.0) * np.cos(theta/2.0) * np.cos(phi/2.0) - np.cos(psi/2.0) * np.sin(theta/2.0) * np.sin(phi/2.0)

    return np.array([e0, e1, e2, e3])

# Example Euler angles (in radians)
phi = np.radians(30)
theta = np.radians(45)
psi = np.radians(60)

# Convert Euler angles to quaternions
quaternion = euler_to_quaternion(phi, theta, psi)
print("Quaternion representation:", quaternion)


def apply_quaternion_rotation(vector, quaternion):
    """
    Applies a quaternion rotation to a 3D vector.
    :param vector: Input 3D vector as np.array([x, y, z])
    :param quaternion: Quaternion representation (e0, e1, e2, e3)
    :return: Rotated 3D vector
    """
    vector_quaternion = np.concatenate(([0.0], vector))
    conjugate_quaternion = np.array([quaternion[0], -quaternion[1], -quaternion[2], -quaternion[3]])

    rotated_vector_quaternion = quaternion * vector_quaternion * conjugate_quaternion
    rotated_vector = rotated_vector_quaternion[1:]

    return rotated_vector

# Example 3D vector
original_vector = np.array([1.0, 0.0, 0.0])

# Apply quaternion rotation
rotated_vector = apply_quaternion_rotation(original_vector, quaternion)
print("Original Vector:", original_vector)
print("Rotated Vector:", rotated_vector)
