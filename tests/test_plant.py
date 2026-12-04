import numpy as np
import pytest
from numpy.testing import assert_allclose
from quarter_car.loader import load_sim
from quarter_car.plant import passive_system, active_system, simulate
from quarter_car.scenarios import make_road

SCENARIOS = ["ramp","bump","rough"]
OUT_COLUMNS_NR = [0,1,2,3]
COLUMNS_ID = ["ddz_s","defl_susp","defl_tire","u"]


def test_plant_build(plant,K):
    # Tests the correct building of the plant
    pass_plant = passive_system(plant)
    act_plant = active_system(plant,K)

    B_w = np.array(pass_plant.B)
    B_u = np.array(act_plant.B)
    assert B_w.shape == (4,1)
    assert B_u.shape == (4,1)
    assert np.array(pass_plant.A).shape == (4,4)

@pytest.mark.parametrize("scenario",SCENARIOS ,ids = ["ramp","bump","rough"])
def test_simulation(plant,K, scen_conf,rough_scenario_comp, scenario):
    # Tests the correct functioning of the simulate function
    pass_plant = passive_system(plant)
    act_plant = active_system(plant,K)

    t_sim, zr_dot = make_road(scenario, scen_conf["scenarios"][scenario],
                              scen_conf["sim"]["dt"], comps = rough_scenario_comp if scenario == "rough" else None)
    y_pass = simulate(pass_plant, t_sim, zr_dot)
    y_act = simulate(act_plant, t_sim, zr_dot)

    assert y_pass.shape == (len(t_sim),4)
    assert y_act.shape == (len(t_sim),4)

@pytest.mark.parametrize("scenario", SCENARIOS)
@pytest.mark.parametrize("out_column",OUT_COLUMNS_NR, ids = COLUMNS_ID)
def test_K_equivalency(plant, scen_conf,rough_scenario_comp, scenario, out_column):
    # Tests if setting K = 0 in the active system actually produces the same input as the passive system.
    pass_plant = passive_system(plant)
    act_plant = active_system(plant,K=np.zeros((1,4)))

    t_sim, zr_dot = make_road(scenario, scen_conf["scenarios"][scenario],
                              scen_conf["sim"]["dt"], comps = rough_scenario_comp if scenario == "rough" else None)
    y_pass = simulate(pass_plant, t_sim, zr_dot)
    y_act = simulate(act_plant, t_sim, zr_dot)

    assert_allclose(y_pass[:,out_column], y_act[:,out_column], rtol = 1e-12)

@pytest.mark.parametrize("scenario", ["ramp","bump"])
@pytest.mark.parametrize("out_column, matlab_columns",zip(OUT_COLUMNS_NR,COLUMNS_ID), ids = COLUMNS_ID)
def test_matlab_output_equivalency(ref_dir, plant, scenario, out_column, matlab_columns):
    # Tests that passive simulation on the time and input vector from matlab .csv coincide with the matlab exports.
    # It does so only for ramp and bump, since rough requires downsampling
    matlab_sim = load_sim(ref_dir, scenario, "passive")
    pass_plant = passive_system(plant)

    y_pass = simulate(pass_plant, matlab_sim["t"], matlab_sim["zr_dot"])

    assert_allclose(y_pass[:,out_column], matlab_sim[matlab_columns], rtol = 1e-6, atol = 1e-6)
