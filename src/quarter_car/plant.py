# Functions for plant definition
import numpy as np
from scipy.signal import StateSpace


def passive_system(plant):
    A = np.array(plant["A"])
    B_w = np.array(plant["B_w"]).reshape(-1,1)
    C = np.array(plant["C"])
    D_w = np.array(plant["D_w"]).reshape(4,1)
    passive_plant = StateSpace(A,B_w,C,D_w)
    return passive_plant

def active_system(plant,K):
    A = np.array(plant["A"])
    B_u = np.array(plant["B_u"]).reshape(4,1)
    C = np.array(plant["C"])
    D_u = np.array(plant["D_u"]).reshape(4,1)

    A_act = A - B_u @ K
    B_act = B_u
    C_act = C - D_u @ K
    D_act = D_u

    active_plant = StateSpace(A_act,B_act,C_act,D_act)
    return active_plant