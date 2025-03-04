"""Shared fixtures"""

import numpy as np
import pytest
from commonroad.scenario.lanelet import Lanelet
from commonroad.scenario.scenario import Scenario, ScenarioID
from commonroad_dc import pycrccosy
from commonroad_dc.geometry.geometry import CurvilinearCoordinateSystem


@pytest.fixture
def ccs() -> pycrccosy.CurvilinearCoordinateSystem:
    return CurvilinearCoordinateSystem(np.array([[0, 1], [1, 1]]))


@pytest.fixture
def scenario() -> Scenario:
    lanelet = Lanelet(np.array([[0, 2], [1, 2]]), np.array([[0, 1], [1, 1]]), np.array([[0, 0], [1, 0]]), 42)
    scenario = Scenario(0.1, ScenarioID())
    scenario.add_objects([lanelet])
    return scenario
