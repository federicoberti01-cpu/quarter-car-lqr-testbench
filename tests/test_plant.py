from quarter_car.plant import passive_system, active_system
import numpy as np
import pytest
from numpy.testing import assert_allclose

def test_plant_build(plant,K):
    pass_plant = passive_system(plant)
    act_plant = active_system(plant,K)

    B_w = np.array(pass_plant.B)
    B_u = np.array(act_plant.B)
    assert B_w.shape == (4,1)
    assert B_u.shape == (4,1)
    assert not np.allclose(B_w, B_u)

