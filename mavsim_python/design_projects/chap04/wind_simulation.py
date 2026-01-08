"""
Class to determine wind velocity at any given moment,
calculates a steady wind speed and uses a stochastic
process to represent wind gusts. (Follows section 4.4 in uav book)
"""
import os, sys
sys.path.append(r'C:\Users\VIVOBOOK\Desktop\my mavsim\mavsim_public-main\mavsim_python')
from tools.transfer_function import TransferFunction
import numpy as np
from parameters import aerosonde_parameters as MAV
from parameters import simulation_parameters as SIM

from tools.transfer_function import TransferFunction
import numpy as np

class WindSimulation:
    def __init__(self, Ts, gust_flag=True, steady_state=np.array([[0., 0., 0.]]).T):
        self._steady_state = steady_state
        self._Ts = Ts
        Va = MAV.Va0
        # Select parameters based on altitude (use Table 4.1 from the image)
        Lu = 200  # Light turbulence at low altitude
        Lv = 200
        Lw = 50
        sigma_u = 1.06  # Standard deviation (light turbulence)
        sigma_v = 1.06
        sigma_w = 0.7

        # Dryden transfer functions (from the image and UAV book)
        self.u_w = TransferFunction(num=np.array([[sigma_u * np.sqrt(2 * Va / (np.pi * Lu))]]),
                                    den=np.array([[1, Va / Lu]]), Ts=Ts)
        self.v_w = TransferFunction(num=np.array([[sigma_v * np.sqrt(3 * Va / (np.pi * Lv)), 
                                                   sigma_v * Va / np.sqrt(3 * Lv)]]),
                                    den=np.array([[1, 2 * Va / Lv, (Va / Lv)**2]]), Ts=Ts)
        self.w_w = TransferFunction(num=np.array([[sigma_w * np.sqrt(3 * Va / (np.pi * Lw)), 
                                                   sigma_w * Va / np.sqrt(3 * Lw)]]),
                                    den=np.array([[1, 2 * Va / Lw, (Va / Lw)**2]]), Ts=Ts)

    def update(self):
        # Generate the gust using white noise as input to the transfer functions
        gust = np.array([[self.u_w.update(np.random.randn())],
                         [self.v_w.update(np.random.randn())],
                         [self.w_w.update(np.random.randn())]])
        
        # Combine steady-state wind with gust
        return np.concatenate((self._steady_state, gust))
