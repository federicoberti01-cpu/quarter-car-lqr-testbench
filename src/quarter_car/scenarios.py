# Functions for scenario definition in Python
import numpy as np


def time_vector(t_end,dt):
    """Defines a time vector of t_end duration and dt step"""
    t_vec = np.arange(0,t_end+dt,dt)
    return t_vec

def bump_velocity(t, height, length, speed, start_time):
    """Road vertical velocity for a raised-cosine bump (units: m/s).
    The velocity is zero before the bump starts and after it ends.
    """
    zr_dot = np.zeros_like(t)
    t_rel = t - start_time
    duration = length / speed
    on_bump = (t_rel >= 0) & (t_rel <= duration)
    x = speed * t_rel[on_bump]
    zr_dot[on_bump] = (height * np.pi * speed / length) * np.sin(2 * np.pi * x / length)
    return zr_dot

def ramp_velocity(t, height, length, speed, start_time):
    """Ramp velocity for a linear bump (units: m/s)."""

    zr_dot = np.zeros_like(t)
    t_rel = t - start_time
    duration = length / speed
    on_ramp = (t_rel >= 0) & (t_rel <= duration)

    x = speed * t_rel[on_ramp]
    zr_dot[on_ramp] = (height/length) * speed
    return zr_dot

def rough_velocity(t, speed, freqs, amps, phases):
    """Road vertical velocity (m/s) as a sum of harmonics.
    freqs: spatial frequencies n_i (cycles/m); amps: A_i (m); phases: phi_i (rad).
    z_r(t)     =  sum_i A_i cos(2 pi n_i v t + phi_i)
    z_r_dot(t) = -sum_i A_i 2 pi n_i v sin(2 pi n_i v t + phi_i)
    """
    x = speed * t                                  # distance travelled (m)
    zr_dot = np.zeros_like(t)
    for n_i, a_i, phi_i in zip(freqs, amps, phases):
        zr_dot -= a_i * 2 * np.pi * n_i * speed * np.sin(2 * np.pi * n_i * x + phi_i)
    return zr_dot

def make_road(name, sc, dt, comps=None):
    """Return (t, zr_dot) for one scenario. sc is that scenario's config dictionary."""
    t = time_vector(sc["t_end"], dt)
    if name == "bump":
        zr_dot = bump_velocity(t, sc["height_m"], sc["length_m"],
                               sc["speed_mps"], sc["lead_in_s"])
    elif name == "ramp":
        zr_dot = ramp_velocity(t, sc["height_m"], sc["length_m"],
                               sc["speed_mps"], sc["lead_in_s"])
    elif name == "rough":
        if comps is None:
            raise ValueError("the rough scenario needs the road components")
        zr_dot = rough_velocity(
            t,
            sc["speed_mps"],
            np.asarray(comps["n_cycles_per_m"], dtype=float),
            np.asarray(comps["amplitude_m"], dtype=float),
            np.asarray(comps["phase_rad"], dtype=float),
        )
    else:
        raise ValueError(f"unsupported scenario: {name}")
    return t, zr_dot
