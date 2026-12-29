"""config/vehicle_model.yaml must describe the simulator's vehicle and the real thrusters."""
import os
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from conftest import CONFIG, HERE
from scipy.spatial.transform import Rotation

from hsr_ekf.dynamics import load_thrusters

SRC = os.path.join(HERE, "..", "..")
MODELS = os.path.join(SRC, "simulation", "simulation", "models")


def read_xml(*path):
    with open(os.path.join(MODELS, *path)) as f:
        return ET.fromstring(re.sub(r"(</?|\s)gz:", r"\1gz_", f.read()))


def numbers(element):
    return np.array([float(n) for n in element.text.split()])


def pose(element):
    p = element.find("pose")
    p = np.zeros(6) if p is None else numbers(p)
    return p[:3], Rotation.from_euler("xyz", p[3:]).as_matrix()


def test_mass_properties_match_the_simulator(params):
    mass = volume = 0.0
    moment, buoyancy_moment, inertia = np.zeros(3), np.zeros(3), np.zeros((3, 3))
    for link in read_xml("auv", "model.urdf").iter("link"):
        origin, R = pose(link)
        inertial = link.find("inertial")
        offset, R_inertial = pose(inertial)
        m, r = float(inertial.find("mass").text), origin + R @ offset
        xx, xy, xz, yy, yz, zz = (float(inertial.find(f"inertia/{k}").text)
                                  for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"))
        R = R @ R_inertial
        inertia += R @ [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]] @ R.T
        inertia += m * (r @ r * np.eye(3) - np.outer(r, r))
        mass, moment = mass + m, moment + m * r
        box = numbers(link.find("collision/geometry/box/size")).prod()
        volume, buoyancy_moment = volume + box, buoyancy_moment + box * origin
    assert np.isclose(params.mass, mass)
    assert np.isclose(params.displacement, 1000 * volume)
    assert np.allclose(params.r_g, moment / mass, atol=1e-4)
    assert np.allclose(params.r_b, buoyancy_moment / volume, atol=1e-4)
    assert np.allclose(params.inertia, inertia, atol=1e-4)


def test_hydrodynamic_coefficients_match_the_simulator(params):
    plugin = next(p for p in read_xml("world.urdf").iter("plugin") if "hydrodynamics" in p.get("filename"))
    tags = {"added_mass": "xDotU yDotV zDotW kDotP mDotQ nDotR", "linear_drag": "xU yV zW kP mQ nR",
            "quadratic_drag": "xUabsU yVabsV zWabsW kPabsP mQabsQ nRabsR"}
    for name, names in tags.items():
        assert np.allclose(getattr(params, name), [float(plugin.find(t).text) for t in names.split()])


def test_thrusters_match_the_allocator_except_the_zeroed_heights():
    with open(CONFIG) as f:
        ours = np.array(yaml.safe_load(f)["thrusters"], dtype=float)
    with open(os.path.join(SRC, "hardware", "hardware", "thrusters.yaml")) as f:
        theirs = yaml.safe_load(f)
    theirs = np.array([[theirs[f"thruster_{i}"][k] for k in ("x", "y", "z", "dx", "dy", "dz")]
                       for i in range(8)], dtype=float)
    assert np.all(theirs[:4, 2] == 0), "allocator heights changed; revisit vehicle_model.yaml"
    theirs[:4, 2] = 0.0925
    assert np.allclose(ours, theirs)


def test_thrust_limits_match_the_pwm_clip():
    sys.path.insert(0, os.path.join(SRC, "hardware"))
    from hardware.utils.thrusters import thrust_to_pwm

    _, (low, high) = load_thrusters(CONFIG)
    assert abs(thrust_to_pwm(low) - 1250) <= 1
    assert abs(thrust_to_pwm(high) - 1750) <= 1


def test_thruster_map_agrees_with_the_allocator_on_force_and_yaw():
    """Only the torque from the zeroed heights (roll, pitch from thrusters 0-3) may differ."""
    B, _ = load_thrusters(CONFIG)
    forward = B @ [-1, 1, -1, 1, 0, 0, 0, 0]
    assert np.allclose(forward[[1, 2, 3, 5]], 0, atol=1e-9)
    assert np.isclose(forward[4], 0.0925 * forward[0])
    assert np.allclose((B @ [0, 0, 0, 0, 1, 1, 1, 1])[[0, 1, 3, 4, 5]], 0, atol=1e-9)


def test_dvl_offset_matches_the_dvl_driver():
    with open(os.path.join(HERE, "..", "config", "filter.yaml")) as f:
        ours = yaml.safe_load(f)["/**"]["ros__parameters"]["dvl_offset"]
    with open(os.path.join(SRC, "hardware", "hardware", "sensors.yaml")) as f:
        assert ours == yaml.safe_load(f)["dvl_0"]["sensor_pos_in_base"]
