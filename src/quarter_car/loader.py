import json
import numpy as np

def load_json(ref_dir, name):
    return json.loads((ref_dir / name).read_text())

def load_plant(ref_dir):
    d = load_json(ref_dir, "plant_nominal.json")
    return d

def load_sim(ref_dir, scenario, system):
    path = ref_dir / f"sim_{scenario}_{system}.csv"
    return np.genfromtxt(path, delimiter=",", names=True)   # columns by name: data["t"]