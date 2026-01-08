"""
mavsim_python: drawing tools
    - Beard & McLain, PUP, 2012
    - Update history:
        4/15/2019 - BGM
"""
import sys
import numpy as np
sys.path.append(r'C:\Users\VIVOBOOK\Desktop\my mavsim\mavsim_public-main\mavsim_python')
import pyqtgraph.opengl as gl
from tools.rotations import Euler2Rotation


class DrawMav:
    def __init__(self, state, window):
        """
        Draw the MAV.

        The input to this function is a (message) class with properties that define the state.
        The following properties are assumed:
            state.north  # north position
            state.east  # east position
            state.altitude   # altitude
            state.phi  # roll angle
            state.theta  # pitch angle
            state.psi  # yaw angle
        """
        # get points that define the non-rotated, non-translated mav and the mesh colors
        self.mav_points, self.mav_meshColors = self.get_points()

        mav_position = np.array([[state.north], [state.east], [-state.altitude]])  # NED coordinates
        # attitude of mav as a rotation matrix R from body to inertial
        R = Euler2Rotation(state.phi, state.theta, state.psi)
        # rotate and translate points defining mav
        rotated_points = self.rotate_points(self.mav_points, R)
        translated_points = self.translate_points(rotated_points, mav_position)
        # convert North-East Down to East-North-Up for rendering
        R = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])
        translated_points = R @ translated_points
        # convert points to triangular mesh defined as array of three 3D points (Nx3x3)
        mesh = self.points_to_mesh(translated_points)
        self.mav_body = gl.GLMeshItem(vertexes=mesh,  # defines the triangular mesh (Nx3x3)
                                      vertexColors=self.mav_meshColors,  # defines mesh colors (Nx1)
                                      drawEdges=True,  # draw edges between mesh elements
                                      smooth=False,  # speeds up rendering
                                      computeNormals=False)  # speeds up rendering
        #self.mav_body.setGLOptions('translucent')
        # ============= options include
        # opaque        Enables depth testing and disables blending
        # translucent   Enables depth testing and blending
        #               Elements must be drawn sorted back-to-front for
        #               translucency to work correctly.
        # additive      Disables depth testing, enables blending.
        #               Colors are added together, so sorting is not required.
        # ============= ======================================================
        window.addItem(self.mav_body)  # add body to plot
        # default_window_size = (500, 500)
        # window.resize(*default_window_size)


    def update(self, state):
        mav_position = np.array([[state.north], [state.east], [-state.altitude]])  # NED coordinates
        # attitude of mav as a rotation matrix R from body to inertial
        R = Euler2Rotation(state.phi, state.theta, state.psi)
        # rotate and translate points defining mav
        rotated_points = self.rotate_points(self.mav_points, R)
        translated_points = self.translate_points(rotated_points, mav_position)
        # convert North-East Down to East-North-Up for rendering
        R = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])
        translated_points = R @ translated_points
        # convert points to triangular mesh defined as array of three 3D points (Nx3x3)
        mesh = self.points_to_mesh(translated_points)
        # draw MAV by resetting mesh using rotated and translated points
        self.mav_body.setMeshData(vertexes=mesh, vertexColors=self.mav_meshColors)

    def rotate_points(self, points, R):
        "Rotate points by the rotation matrix R"
        rotated_points = R @ points
        return rotated_points

    def translate_points(self, points, translation):
        "Translate points by the vector translation"
        translated_points = points + np.dot(translation, np.ones([1, points.shape[1]]))
        return translated_points

    def get_points(self):
        """"
            Points that define the mav, and the colors of the triangular mesh
            Define the points on the aircraft following diagram in Figure C.3
        """
        ##### TODO #####
        # define MAV body parameters
        fuse_h = 5
        fuse_w = 5
        wing_w = 20
        wing_l = 6
        fuse_l1 = 10
        fuse_l2 = 8
        fuse_l3 = 15
        tail_l = 5
        tail_w = 10
        

        # Define the points on the aircraft following diagram Fig 2.14
        # points are in NED coordinates
        ##### TODO #####
        points = np.array([[   10,   0,   0],  # point 1 [0]
                           [    8,   1,  -1],  # point 2 [1]
                           [    8,  -1,  -1],  # point 3 [2]
                           [    8,  -1,   1],  # point 4 [3]
                           [    8,   1,   1],  # point 5 [4]
                           [  -15,   0,   0],  # point 6 [5]
                           [    0,  10,   0],  # point 7 [6]
                           [   -4,  10,   0],  # point 8 [7]
                           [   -4, -10,   0],  # point 9 [8]
                           [    0, -10,   0],  # point 10 [9]
                           [-12.5, 3.5,   0],  # point 11 [10]
                           [  -15, 3.5,   0],  # point 12 [11]
                           [  -15,-3.5,   0],  # point 13 [12]
                           [-12.5,-3.5,   0],  # point 14 [13]
                           [-12.5,   0,   0],  # point 15 [14]
                           [  -15,   0,-3.5],  # point 16 [15]
                           ]).T

        # scale points for better rendering
        scale = 1.5
        points = scale * points

        #   define the colors for each face of triangular mesh
        red = np.array([1., 0., 0., 1])
        green = np.array([0., 1., 0., 1])
        blue = np.array([0., 0., 1., 1])
        yellow = np.array([1., 1., 0., 1])
        meshColors = np.empty((13, 3, 4), dtype=np.float32)

        # Assign colors for each mesh section
        ##### TODO #####
        meshColors[0] = yellow # nose-top
        meshColors[1] = yellow # nose-right
        meshColors[2] = yellow # nose-bot
        meshColors[3] = yellow # nose-left
        meshColors[4] = green # fuse-top
        meshColors[5] = green # fuse-right
        meshColors[6] = green # fuse-bot
        meshColors[7] = green # fuse-left
        meshColors[8] = red # wing-le
        meshColors[9] = red # wing-te
        meshColors[10] = blue # tail-le
        meshColors[11] = blue # tail-te
        meshColors[12] = yellow # tail-te

        return points, meshColors

    def points_to_mesh(self, points):
        """"
        Converts points to triangular mesh
        Each mesh face is defined by three 3D points
          (a rectangle requires two triangular mesh faces)
        """
        points = points.T

        #Define each section of the mesh with 3 points
        ##### TODO #####
        mesh = np.array([[points[0], points[1], points[2]], #nose-top
                         [points[0], points[1], points[4]], #nose-right
                         [points[0], points[3], points[4]], #nose-bot
                         [points[0], points[2], points[3]], #nose-left
                         [points[1], points[2], points[5]], #fuse-top
                         [points[1], points[4], points[5]], #fuse-right
                         [points[3], points[4], points[5]], #fuse-bot
                         [points[2], points[3], points[5]], #fuse-left
                         [points[6], points[7], points[9]], #wing-le
                         [points[7], points[8], points[9]], #wing-te
                         [points[10], points[11], points[13]], #tail-le
                         [points[11], points[12], points[13]], #tail-te
                         [points[5], points[14], points[15]], #rudder
                         ])

        return mesh
