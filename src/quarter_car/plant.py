# Functions for plant definition
import numpy as np
from scipy.signal import StateSpace, lsim


def passive_system(plant):
    """Builds the passive plant (without controller input) from the plant dictionary"""
    A = np.array(plant["A"])
    B_w = np.array(plant["B_w"]).reshape(-1,1)
    C = np.array(plant["C"])
    D_w = np.array(plant["D_w"]).reshape(-1,1)
    passive_plant = StateSpace(A,B_w,C,D_w)
    return passive_plant

def active_system(plant,K):
    """Builds the active plant (with controller input) from the plant dictionary"""
    A = np.array(plant["A"])
    B_u = np.array(plant["B_w"]).reshape(-1,1)
    C = np.array(plant["C"])
    D_u = np.array(plant["D_w"]).reshape(-1,1)

    A_act = A - B_u @ K
    B_act = B_u
    C_act = C - D_u @ K
    D_act = D_u

    active_plant = StateSpace(A_act,B_act,C_act,D_act)
    return active_plant

def simulate(system,t,zr_dot):
    """Simulates the plant with given input zr_dot and time array t"""
    _, y_out, _ = lsim(system,zr_dot,t)
    return y_out