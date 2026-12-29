"""Shared test helpers: numerical derivatives, random states, vehicles."""
import os
import sys
from dataclasses import replace

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..")]

from hsr_ekf.dynamics import load_params  # noqa: E402

CONFIG = os.path.join(HERE, "..", "config", "vehicle_model.yaml")


@pytest.fixture
def params():
    return load_params(CONFIG)


@pytest.fixture
def awkward_params(params):
    """Off-axis centres and full inertia, so no term can hide behind a zero."""
    return replace(params, r_g=np.array([0.02, -0.01, -0.03]), r_b=np.array([-0.01, 0.015, 0.02]),
                   inertia=np.array([[0.55, 0.02, -0.03], [0.02, 0.65, 0.01], [-0.03, 0.01, 0.8]]))


@pytest.fixture
def rng():
    return np.random.default_rng(0)
