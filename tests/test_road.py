from quarter_car.loader import load_sim, load_json
from quarter_car.scenarios import time_vector, make_road
import numpy as np
import pytest
from numpy.testing import assert_allclose


# This test suite ensures road inputs are correctly transferred between Matlab and Python
def test_time_vector_length():
  #Tests that the generated time vectors are consistent with Matlab for length
  t_vector = time_vector(10, 1e-3)
  assert len(t_vector) == 10001

def test_time_start_and_end():
  # Tests that the generated time vectors are consistent with Matlab for start and end
  t_vector = time_vector(10, 1e-3)
  assert_allclose([t_vector[0], t_vector[-1]], [0,10], atol = 1e-6)

def test_time_matlab_matching(ref_dir):
  # Tests that the time vector from matlab is consistent with the python generated one
  matlab_sim = load_sim(ref_dir,"bump","passive")

  py_sim_t = time_vector(10, 1e-3)
  assert len(py_sim_t) == len(matlab_sim["t"])
  assert_allclose(py_sim_t, matlab_sim["t"], rtol = 0, atol = 1e-6)

def test_ramp_matlab_matching(ref_dir, scen_conf):
  # Tests that the bump road scenario from matlab is consistent with the python generated one
  matlab_sim = load_sim(ref_dir,"ramp","passive")
  scen_dt = scen_conf["sim"]["dt"]

  _, py_sim_zrdot = make_road("ramp",scen_conf["scenarios"]["ramp"],scen_dt)

  assert len(py_sim_zrdot) == len(matlab_sim["zr_dot"])
  assert_allclose(py_sim_zrdot, matlab_sim["zr_dot"], rtol = 1e-6, atol = 1e-9)

def test_bump_matlab_matching(ref_dir, scen_conf):
  # Tests that the bump road scenario from matlab is consistent with the python generated one
  matlab_sim = load_sim(ref_dir,"bump","passive")
  scen_dt = scen_conf["sim"]["dt"]

  _, py_sim_zrdot = make_road("bump",scen_conf["scenarios"]["bump"],scen_dt)

  assert len(py_sim_zrdot) == len(matlab_sim["zr_dot"])
  assert_allclose(py_sim_zrdot, matlab_sim["zr_dot"], rtol = 1e-6, atol = 1e-9)

def test_rough_matlab_matching(ref_dir, scen_conf, rough_scenario_comp):
  # Tests that the rough road scenario from matlab is consistent with the python generated one
  matlab_sim = load_sim(ref_dir,"rough","passive")
  scen_dt = scen_conf["sim"]["dt"]

  _,py_sim_zrdot = make_road("rough",scen_conf["scenarios"]["rough"],
                             scen_dt, comps = rough_scenario_comp)
  N = 10# Downsampling effect from matlab

  assert len(py_sim_zrdot[::N]) == len(matlab_sim["zr_dot"])
  assert_allclose(py_sim_zrdot[::N], matlab_sim["zr_dot"], rtol = 1e-6, atol = 1e-9)

@pytest.mark.parametrize("scenario,downsampling",[
                          ("ramp",1),
                          ("bump",1),
                          ("rough",10),
  ],ids = ["ramp","bump","rough"])
def test_road_matches(ref_dir,scen_conf, rough_scenario_comp, scenario, downsampling):
    matlab_sim = load_sim(ref_dir,scenario,"passive")
    scen_dt = scen_conf["sim"]["dt"]

    t,py_sim_zrdot = make_road(scenario, scen_conf["scenarios"][scenario],
                               scen_dt, rough_scenario_comp if scenario == "rough" else None)

    assert len(py_sim_zrdot[::downsampling]) == len(matlab_sim["zr_dot"])
    assert_allclose(t[::downsampling], matlab_sim["t"], rtol = 1e-6, atol = 1e-9)
    assert_allclose(py_sim_zrdot[::downsampling], matlab_sim["zr_dot"], rtol = 1e-6, atol = 1e-9)
