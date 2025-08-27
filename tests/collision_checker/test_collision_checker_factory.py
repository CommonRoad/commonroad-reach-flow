from unittest.mock import Mock

import numpy as np
import pytest
from commonroad.common.common_scenario import ScenarioID
from commonroad.scenario.lanelet import Lanelet
from commonroad.scenario.scenario import Scenario
from commonroad_clcs import pycrccosy
from cr_reach_flow.collision_checker.collision_checker_factory import CollisionCheckerFactory


@pytest.fixture
def ccs() -> pycrccosy.CurvilinearCoordinateSystem:
    return pycrccosy.CurvilinearCoordinateSystem(np.array([[0, 1], [0.5, 1], [1, 1]]))


@pytest.fixture
def scenario() -> Scenario:
    lanelet = Lanelet(np.array([[0, 2], [1, 2]]), np.array([[0, 1], [1, 1]]), np.array([[0, 0], [1, 0]]), 42)
    scenario = Scenario(0.1, ScenarioID())
    scenario.add_objects([lanelet])
    return scenario


@pytest.fixture
def cpp_factory_mock() -> Mock:
    return Mock()


@pytest.fixture
def collision_checker_factory(cpp_factory_mock: Mock) -> CollisionCheckerFactory:
    factory = CollisionCheckerFactory(0, 10, 1.0)
    factory._cpp_factory = cpp_factory_mock
    return factory


def test_create_cartesian_collision_checker(
    scenario: Scenario, collision_checker_factory: CollisionCheckerFactory, cpp_factory_mock: Mock
) -> None:
    collision_checker_factory.create_cartesian_collision_checker(scenario)
    cpp_factory_mock.create_cartesian_collision_checker.assert_called_once()
    _check_args(cpp_factory_mock.create_cartesian_collision_checker)


def test_create_curvilinear_collision_checker(
    scenario: Scenario,
    ccs: pycrccosy.CurvilinearCoordinateSystem,
    collision_checker_factory: CollisionCheckerFactory,
    cpp_factory_mock: Mock,
) -> None:
    collision_checker_factory.create_curvilinear_collision_checker(scenario, ccs)
    cpp_factory_mock.create_curvilinear_collision_checker.assert_called_once()
    _check_args(cpp_factory_mock.create_curvilinear_collision_checker)
    assert cpp_factory_mock.create_curvilinear_collision_checker.call_args[0][2] == ccs


@pytest.mark.parametrize("rasterize_exclude_static", [True, False])
def test_create_rasterized_curvilinear_collision_checker(
    scenario: Scenario,
    ccs: pycrccosy.CurvilinearCoordinateSystem,
    collision_checker_factory: CollisionCheckerFactory,
    cpp_factory_mock: Mock,
    rasterize_exclude_static: bool,
) -> None:
    collision_checker_factory.create_rasterized_curvilinear_collision_checker(scenario, ccs, rasterize_exclude_static)
    cpp_factory_mock.create_rasterized_curvilinear_collision_checker.assert_called_once()
    _check_args(cpp_factory_mock.create_rasterized_curvilinear_collision_checker)
    args = cpp_factory_mock.create_rasterized_curvilinear_collision_checker.call_args[0]
    assert args[2] == ccs
    assert args[3] == rasterize_exclude_static


def _check_args(mock: Mock) -> None:
    args = mock.call_args[0]
    assert len(args[0]) == 2  # there is a static polyline for both the left and right boundary of the road
    assert args[1] == {step: [] for step in range(0, 11)}  # there are no dynamic polylines
