"""Shared fixtures"""

from pathlib import Path
from typing import Optional, Tuple

import commonroad_route_planner.fast_api.fast_api as route_planner
import pytest
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.scenario import Scenario
from commonroad_clcs.clcs import CurvilinearCoordinateSystem
from commonroad_clcs.config import CLCSParams
from cr_reach_flow.scenario.resampling import resample_scenario

_PROJECT_DIR = Path(__file__).parent.parent


@pytest.fixture
def project_dir() -> Path:
    return _PROJECT_DIR


def _load_scenario_from_file(
    scenario_path: Path, dt: Optional[float] = None
) -> Tuple[Scenario, PlanningProblem, CurvilinearCoordinateSystem]:
    scenario, planning_problems = CommonRoadFileReader(scenario_path).open()
    if dt is not None:
        scenario, planning_problems = resample_scenario(scenario, planning_problems, dt)
    planning_problem = list(planning_problems.planning_problem_dict.values())[0]
    route = route_planner.generate_reference_path_from_lanelet_network_and_planning_problem(
        scenario.lanelet_network, planning_problem
    )
    ccs = CurvilinearCoordinateSystem(route.reference_path, CLCSParams())
    return scenario, planning_problem, ccs


@pytest.fixture
def zam_merge_scenario() -> Tuple[Scenario, PlanningProblem, CurvilinearCoordinateSystem]:
    return _load_scenario_from_file(_PROJECT_DIR / "scenarios/original/ZAM_Merge-1_1_T-1.xml")
