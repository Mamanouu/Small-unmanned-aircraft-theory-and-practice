"""
mavsimPy
    - Chapter 4 assignment for Beard & McLain, PUP, 2012
    - Update history:  
        12/27/2018 - RWB
        1/17/2019 - RWB
        1/5/2023 - David L. Christiansen
        7/13/2023 - RWB
"""
import os, sys
sys.path.append(r'C:\Users\VIVOBOOK\Desktop\my mavsim\mavsim_public-main\mavsim_python')
# insert parent directory at beginning of python search path
from pathlib import Path
sys.path.insert(0,os.fspath(Path(__file__).parents[1]))
# use QuitListener for Linux or PC <- doesn't work on Mac
#from tools.quit_listener import QuitListener
import pyqtgraph as pg
import parameters.simulation_parameters as SIM
from models.mav_dynamics_control import MavDynamics
from models.wind_simulation import WindSimulation
from viewers.mav_viewer import MavViewer
from viewers.data_viewer import DataViewer
from message_types.msg_delta import MsgDelta
import numpy as np

#quitter = QuitListener()
from PyQt5 import QtWidgets, QtCore

class DeltaControlWidget(QtWidgets.QWidget):
    def __init__(self, delta):
        super().__init__()
        self.delta = delta

        # Define maximum deflection angles (in degrees)
        max_deflection_deg = 30.0
        max_deflection_rad = np.deg2rad(max_deflection_deg)  # Convert to radians if necessary
        scale_factor = 1000  # Scale factor to handle float values

        # Create sliders with the defined limits and associated labels
        self.elevator_slider, self.elevator_label = self.create_slider(-max_deflection_rad, max_deflection_rad, self.delta.elevator, "Elevator", scale_factor)
        self.aileron_slider, self.aileron_label = self.create_slider(-max_deflection_rad, max_deflection_rad, self.delta.aileron, "Aileron", scale_factor)
        self.rudder_slider, self.rudder_label = self.create_slider(-max_deflection_rad, max_deflection_rad, self.delta.rudder, "Rudder", scale_factor)
        self.throttle_slider, self.throttle_label = self.create_slider(0.0, 1.0, self.delta.throttle, "Throttle", scale_factor)  # Throttle is typically between 0 and 1

        layout = QtWidgets.QVBoxLayout()
        layout.addWidget(self.elevator_label)
        layout.addWidget(self.elevator_slider)
        layout.addWidget(self.aileron_label)
        layout.addWidget(self.aileron_slider)
        layout.addWidget(self.rudder_label)
        layout.addWidget(self.rudder_slider)
        layout.addWidget(self.throttle_label)
        layout.addWidget(self.throttle_slider)

        self.setLayout(layout)

    def create_slider(self, min_val, max_val, init_val, label, scale_factor):
        slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        slider.setMinimum(int(min_val * scale_factor))
        slider.setMaximum(int(max_val * scale_factor))
        slider.setValue(int(init_val * scale_factor))

        label_widget = QtWidgets.QLabel(f"{label}: {np.rad2deg(init_val):.2f}°" if 'Throttle' not in label else f"{label}: {init_val:.2f}")

        slider.valueChanged.connect(lambda value: self.update_delta(value / scale_factor, label, label_widget))

        return slider, label_widget

    def update_delta(self, value, label, label_widget):
        if label == "Elevator":
            self.delta.elevator = value
        elif label == "Aileron":
            self.delta.aileron = value
        elif label == "Rudder":
            self.delta.rudder = value
        elif label == "Throttle":
            self.delta.throttle = value

        # Update the label text
        label_widget.setText(f"{label}: {np.rad2deg(value):.2f}°" if 'Throttle' not in label else f"{label}: {value:.2f}")

        print(f"{label} set to {np.rad2deg(value):.2f}°" if 'Throttle' not in label else f"{label} set to {value:.2f}")


VIDEO = False
PLOTS = True
ANIMATION = True
SAVE_PLOT_IMAGE = False

if VIDEO is True:
    from viewers.video_writer import VideoWriter
    video = VideoWriter(video_name="chap4_video.avi",
                        bounding_box=(0, 0, 10000, 10000),
                        output_rate=SIM.ts_video)

#initialize the visualization
if ANIMATION or PLOTS:
    app = pg.QtWidgets.QApplication([]) # use the same main process for Qt applications
if ANIMATION:
    mav_view = MavViewer(app=app)  # initialize the mav viewer
if PLOTS:
    # initialize view of data plots
    data_view = DataViewer(app=app,dt=SIM.ts_simulation, plot_period=SIM.ts_plot_refresh, 
                           data_recording_period=SIM.ts_plot_record_data, time_window_length=30)

# initialize elements of the architecture
wind = WindSimulation(SIM.ts_simulation)
mav = MavDynamics(SIM.ts_simulation)
delta = MsgDelta()
# Create the delta control widget
#delta_widget = DeltaControlWidget(delta)
#delta_widget.show()

# initialize the simulation time
sim_time = SIM.start_time
plot_time = sim_time
end_time = 180


# main simulation loop
print("Press 'Esc' to exit...")
throtle_to_zero = 0.1
while sim_time < end_time:
    # ------- set control surfaces -------------
    #if sim_time >= 10 :
    #    delta.elevator = 0
    #    delta.aileron = 0.0 #0.001836
    #    delta.rudder = 0 #-0.0003026
    #    delta.throttle = 0
    #else :
    delta.elevator = 1 #-0.1248
    delta.aileron = 0. #0.001836
    delta.rudder = 0. #-0.0003026
    delta.throttle = 0.8

    # ------- physical system -------------
    current_wind = wind.update()  # get the new wind vector
    mav.update(delta, current_wind)  # propagate the MAV dynamics

    # -------update viewer-------------
    if ANIMATION:
        mav_view.update(mav.true_state)  # plot body of MAV
    if PLOTS:
        plot_time = sim_time
        data_view.update(mav.true_state,  # true states
                            None,  # estimated states
                            None,  # commanded states
                            delta)  # inputs to aircraft
    if ANIMATION or PLOTS:
        app.processEvents()
    if VIDEO is True:
        video.update(sim_time)
        
    # -------Check to Quit the Loop-------
    # if quitter.check_quit():
    #     break

    # -------increment time-------------
    sim_time += SIM.ts_simulation


if SAVE_PLOT_IMAGE:
    data_view.save_plot_image("ch4_plot")

if VIDEO is True:
    video.close()