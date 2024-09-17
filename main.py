import time
from typing import List, Tuple

import commonroad_dc.pycrccosy as pycrccosy
import numpy as np
import seaborn as sns
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.geometry.shape import Polygon
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.scenario import Scenario
from commonroad.visualization.draw_params import MPDrawParams, ShapeParams
from commonroad.visualization.mp_renderer import MPRenderer
from commonroad_dc.geometry.geometry import CurvilinearCoordinateSystem
from commonroad_route_planner.route_planner import RoutePlanner
from matplotlib import pyplot as plt
from matplotlib.pyplot import Axes, Slider

import cr_reach_flow.cr_reach_flow_core as core
from cr_reach_flow.collision_checker.collision_checker_factory import CollisionCheckerFactory
from cr_reach_flow.scenario.resampling import resample_scenario


def main() -> None:
    # config values
    dt = 0.08
    step_start = 0
    step_end = 30
    initial_uncertainty = 0.01
    point_mass_params = core.layers.propagation.PointMassParameters()
    point_mass_params.a_lon_min = -9.5
    point_mass_params.a_lon_max = 11.5
    point_mass_params.a_lat_min = -2.0
    point_mass_params.a_lat_max = 2.0
    point_mass_params.v_lon_min = 0.0
    point_mass_params.v_lon_max = 50.8
    point_mass_params.v_lat_min = -4.0
    point_mass_params.v_lat_max = 4.0
    predicate_config = core.model_checking.PredicateConfiguration()
    inflation_radius = (
        predicate_config.ego_width / 2
        if predicate_config.ego_width < predicate_config.ego_length
        else predicate_config.ego_length / 2
    )
    splitter_params = core.layers.semantic.SemanticSplitterParameters()
    splitter_params.minimum_region_area = 0.01
    splitter_params.lanelet_inflation_radius = inflation_radius
    # read scenario
    # scenario_path = "scenarios/ZAM_Merge-1_1_T-1.xml"
    # scenario_path = "scenarios/ZAM_Yield-1_1_T-1.xml"
    # scenario_path = "scenarios/USA_US101-6_1_T-1.xml"
    scenario_path = "scenarios/ZAM_Tutorial-1_2_T-1.xml"
    scenario, planning_problems = CommonRoadFileReader(scenario_path).open()
    scenario, planning_problems = resample_scenario(scenario, planning_problems, dt)
    planning_problem = list(planning_problems.planning_problem_dict.values())[0]

    # plan route and create clcs
    route = RoutePlanner(scenario, planning_problem).plan_routes().retrieve_first_route()
    splitter_params.route_lanelet_ids = set(route.lanelet_ids)
    reference_path = pycrccosy.Util.resample_polyline(route.reference_path, 2.0)
    clcs = pycrccosy.CurvilinearCoordinateSystem(reference_path)

    # create reach set executor
    cc = CollisionCheckerFactory(step_start, step_end, inflation_radius).create_curvilinear_collision_checker(
        scenario, clcs
    )
    # specs = ["G (!Behind_V8 -> LeftOf_V8)"]
    # specs = ["F G InFrontOf_V8"]
    # specs = ["G InLanelet_1"]
    # specs = ["F[10,10] G (LeftOf_V8 -> (Behind_V8 | InFrontOf_V8))"]
    # specs = [
    #     """
    #     G (OnMainCarriageway & Behind_V8 & OnAccessRamp_V8 & F OnMainCarriageway_V8 ->
    #         !(!OnRightLane & F OnRightLane))
    #     """
    # ]
    # specs = ["G (InSameLane_V44 & Behind_V44 & !CutIn_V44 -> SafeDistance_V44)"]
    # specs = [
    #     "(G[0, 15] ((OnRightLane) | (!Behind_V100) | (!OnMainCarriageway) | (!OnAccessRamp_V100) | (G[0, inf] (!OnRightLane)) | (G[0, inf] (!OnMainCarriageway_V100))))",  # noqa: E501
    #     "(G[0, 15] ((OnRightLane) | (!Behind_V101) | (!OnMainCarriageway) | (!OnAccessRamp_V101) | (G[0, inf] (!OnRightLane)) | (G[0, inf] (!OnMainCarriageway_V101))))",  # noqa: E501
    #     "(G[0, 15] ((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (!OnAccessRamp_V102) | (G[0, inf] (!OnRightLane)) | (G[0, inf] (!OnMainCarriageway_V102))))",  # noqa: E501
    #     "(G[0, 15] ((OnRightLane) | (!Behind_V103) | (!OnMainCarriageway) | (!OnAccessRamp_V103) | (G[0, inf] (!OnRightLane)) | (G[0, inf] (!OnMainCarriageway_V103))))",  # noqa: E501
    #     "(G[0, 15] ((OnRightLane) | (!Behind_V104) | (!OnMainCarriageway) | (!OnAccessRamp_V104) | (G[0, inf] (!OnRightLane)) | (G[0, inf] (!OnMainCarriageway_V104))))",  # noqa: E501
    #     "(G[0, 15] ((OnRightLane) | (!Behind_V105) | (!OnMainCarriageway) | (!OnAccessRamp_V105) | (G[0, inf] (!OnRightLane)) | (G[0, inf] (!OnMainCarriageway_V105))))"  # noqa: E501
    # ]
    # specs = ["(((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[16, inf] (!OnMainCarriageway_V102))) & (G[0, 6] ((OnRightLane) | (!Behind_V103) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)))) & (G[1, 1] ((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[15, inf] (!OnMainCarriageway_V102)))) & (G[2, 2] ((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[14, inf] (!OnMainCarriageway_V102)))) & (G[3, 3] ((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[13, inf] (!OnMainCarriageway_V102)))) & (G[4, 4] ((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[12, inf] (!OnMainCarriageway_V102)))) & (G[5, 5] ((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[11, inf] (!OnMainCarriageway_V102)))) & (G[6, 6] ((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[10, inf] (!OnMainCarriageway_V102)))) & (G[7, 7] ((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[9, inf] (!OnMainCarriageway_V102)))) & (G[8, 8] ((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[8, inf] (!OnMainCarriageway_V102)))) & (G[9, 9] ((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[7, inf] (!OnMainCarriageway_V102)))) & (G[10, 10] ((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[6, inf] (!OnMainCarriageway_V102)))) & (G[11, 11] ((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[5, inf] (!OnMainCarriageway_V102)))) & (G[12, 12] ((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[4, inf] (!OnMainCarriageway_V102)))) & (G[13, 13] ((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[3, inf] (!OnMainCarriageway_V102)))) & (G[14, 14] ((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[2, inf] (!OnMainCarriageway_V102)))) & (G[15, 15] ((OnRightLane) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[1, inf] (!OnMainCarriageway_V102)))))"]  # noqa: E501
    # specs = ["(((!Behind_V102) | (G[7, inf] (!OnRightLane)) | (G[16, inf] (!OnMainCarriageway_V102))) & ((F[11, 12] ((!CutIn_V103) & (G[1, 1] (CutIn_V103)))) | (G[10, 10] (G[1, 1] (CutIn_V103))) | (G[13, 13] (!InSameLane_V103)) | (G[13, 13] ((KeepsSafeDistancePrec_V101) | (KeepsSafeDistancePrec_V102) | (KeepsSafeDistancePrec_V103)))) & ((F[11, 13] ((!CutIn_V103) & (G[1, 1] (CutIn_V103)))) | (G[10, 10] (G[1, 1] (CutIn_V103))) | (G[14, 14] (!InSameLane_V103)) | (G[14, 14] ((KeepsSafeDistancePrec_V101) | (KeepsSafeDistancePrec_V102) | (KeepsSafeDistancePrec_V103)))) & ((F[11, 14] ((!CutIn_V103) & (G[1, 1] (CutIn_V103)))) | (G[10, 10] (G[1, 1] (CutIn_V103))) | (G[15, 15] (!InSameLane_V103)) | (G[15, 15] ((KeepsSafeDistancePrec_V101) | (KeepsSafeDistancePrec_V102) | (KeepsSafeDistancePrec_V103)))) & ((G[7, 7] (KeepsSafeDistancePrec_V103)) | (G[7, 7] (!InSameLane_V103))) & ((G[8, 8] (KeepsSafeDistancePrec_V103)) | (G[8, 8] (!InSameLane_V103))) & ((G[9, 9] (KeepsSafeDistancePrec_V103)) | (G[9, 9] (!InSameLane_V103))) & ((G[9, 9] (!InSameLane_V103)) | (G[9, 9] ((KeepsSafeDistancePrec_V103) | (KeepsSafeDistancePrec_V104)))) & ((G[10, 10] (KeepsSafeDistancePrec_V103)) | (G[10, 10] (!InSameLane_V103))) & ((G[10, 10] (!InSameLane_V103)) | (G[10, 10] ((KeepsSafeDistancePrec_V103) | (KeepsSafeDistancePrec_V104)))) & ((G[10, 10] (G[1, 1] (CutIn_V103))) | (G[11, 11] (KeepsSafeDistancePrec_V103)) | (G[11, 11] (!InSameLane_V103))) & ((G[10, 10] (G[1, 1] (CutIn_V103))) | (G[11, 11] ((!CutIn_V103) & (G[1, 1] (CutIn_V103)))) | (G[12, 12] (!InSameLane_V103)) | (G[12, 12] ((KeepsSafeDistancePrec_V101) | (KeepsSafeDistancePrec_V102) | (KeepsSafeDistancePrec_V103)))) & ((G[11, 11] (!InSameLane_V104)) | (G[11, 11] ((KeepsSafeDistancePrec_V103) | (KeepsSafeDistancePrec_V104)))) & ((G[11, 11] (!InSameLane_V105)) | (G[11, 11] ((KeepsSafeDistancePrec_V103) | (KeepsSafeDistancePrec_V104) | (KeepsSafeDistancePrec_V105)))) & ((G[12, 12] (KeepsSafeDistancePrec_V102)) | (G[12, 12] (!Behind_V102)) | (G[12, 12] (!InSameLane_V102))) & ((G[12, 12] (!InSameLane_V101)) | (G[12, 12] ((KeepsSafeDistancePrec_V101) | (KeepsSafeDistancePrec_V102))) | (G[12, 12] ((!Behind_V101) | (!Behind_V102)))) & ((G[12, 12] (!InSameLane_V104)) | (G[12, 12] ((KeepsSafeDistancePrec_V101) | (KeepsSafeDistancePrec_V102) | (KeepsSafeDistancePrec_V103) | (KeepsSafeDistancePrec_V104)))) & ((G[12, 12] (!InSameLane_V105)) | (G[12, 12] ((KeepsSafeDistancePrec_V101) | (KeepsSafeDistancePrec_V102) | (KeepsSafeDistancePrec_V103) | (KeepsSafeDistancePrec_V104) | (KeepsSafeDistancePrec_V105)))) & ((G[13, 13] (KeepsSafeDistancePrec_V102)) | (G[13, 13] (!Behind_V102)) | (G[13, 13] (!InSameLane_V102))) & ((G[13, 13] (!InSameLane_V101)) | (G[13, 13] ((KeepsSafeDistancePrec_V101) | (KeepsSafeDistancePrec_V102))) | (G[13, 13] ((!Behind_V101) | (!Behind_V102)))) & ((G[13, 13] (!InSameLane_V104)) | (G[13, 13] ((KeepsSafeDistancePrec_V101) | (KeepsSafeDistancePrec_V102) | (KeepsSafeDistancePrec_V103) | (KeepsSafeDistancePrec_V104)))) & ((G[13, 13] (!InSameLane_V105)) | (G[13, 13] ((KeepsSafeDistancePrec_V101) | (KeepsSafeDistancePrec_V102) | (KeepsSafeDistancePrec_V103) | (KeepsSafeDistancePrec_V104) | (KeepsSafeDistancePrec_V105)))) & ((G[14, 14] (KeepsSafeDistancePrec_V102)) | (G[14, 14] (!Behind_V102)) | (G[14, 14] (!InSameLane_V102))) & ((G[14, 14] (!InSameLane_V101)) | (G[14, 14] ((KeepsSafeDistancePrec_V101) | (KeepsSafeDistancePrec_V102))) | (G[14, 14] ((!Behind_V101) | (!Behind_V102)))) & ((G[14, 14] (!InSameLane_V104)) | (G[14, 14] ((KeepsSafeDistancePrec_V101) | (KeepsSafeDistancePrec_V102) | (KeepsSafeDistancePrec_V103) | (KeepsSafeDistancePrec_V104)))) & ((G[14, 14] (!InSameLane_V105)) | (G[14, 14] ((KeepsSafeDistancePrec_V101) | (KeepsSafeDistancePrec_V102) | (KeepsSafeDistancePrec_V103) | (KeepsSafeDistancePrec_V104) | (KeepsSafeDistancePrec_V105)))) & ((G[15, 15] (KeepsSafeDistancePrec_V102)) | (G[15, 15] (!InSameLane_V102)) | (G[15, 15] ((!Behind_V101) | (!Behind_V102)))) & ((G[15, 15] (!Behind_V101)) | (G[15, 15] (!InSameLane_V101)) | (G[15, 15] ((KeepsSafeDistancePrec_V101) | (KeepsSafeDistancePrec_V102)))) & ((G[15, 15] (!InSameLane_V104)) | (G[15, 15] ((KeepsSafeDistancePrec_V101) | (KeepsSafeDistancePrec_V102) | (KeepsSafeDistancePrec_V103) | (KeepsSafeDistancePrec_V104)))) & ((G[15, 15] (!InSameLane_V105)) | (G[15, 15] ((KeepsSafeDistancePrec_V101) | (KeepsSafeDistancePrec_V102) | (KeepsSafeDistancePrec_V103) | (KeepsSafeDistancePrec_V104) | (KeepsSafeDistancePrec_V105)))) & (G[1, 1] ((!Behind_V102) | (G[6, inf] (!OnRightLane)) | (G[15, inf] (!OnMainCarriageway_V102)))) & (G[1, 1] (G[6, inf] (!OnRightLane))) & (G[2, 2] ((!Behind_V102) | (G[5, inf] (!OnRightLane)) | (G[14, inf] (!OnMainCarriageway_V102)))) & (G[2, 2] (G[5, inf] (!OnRightLane))) & (G[3, 3] ((!Behind_V102) | (G[4, inf] (!OnRightLane)) | (G[13, inf] (!OnMainCarriageway_V102)))) & (G[3, 3] (G[4, inf] (!OnRightLane))) & (G[4, 4] ((!Behind_V102) | (G[3, inf] (!OnRightLane)) | (G[12, inf] (!OnMainCarriageway_V102)))) & (G[4, 4] (G[3, inf] (!OnRightLane))) & (G[5, 5] ((!Behind_V102) | (G[2, inf] (!OnRightLane)) | (G[11, inf] (!OnMainCarriageway_V102)))) & (G[5, 5] (G[2, inf] (!OnRightLane))) & (G[6, 6] ((!Behind_V102) | (G[1, inf] (!OnRightLane)) | (G[10, inf] (!OnMainCarriageway_V102)))) & (G[6, 6] (G[1, inf] (!OnRightLane))) & (G[7, 7] ((OnRightLane) | (!Behind_V102) | (G[0, inf] (!OnRightLane)) | (G[9, inf] (!OnMainCarriageway_V102)))) & (G[8, 8] ((OnRightLane) | (!Behind_V102) | (G[0, inf] (!OnRightLane)) | (G[8, inf] (!OnMainCarriageway_V102)))) & (G[9, 9] ((OnRightLane) | (!Behind_V102) | (G[0, inf] (!OnRightLane)) | (G[7, inf] (!OnMainCarriageway_V102)))) & (G[10, 10] ((OnRightLane) | (!Behind_V102) | (G[0, inf] (!OnRightLane)) | (G[6, inf] (!OnMainCarriageway_V102)))) & (G[11, 11] ((OnRightLane) | (!Behind_V102) | (G[0, inf] (!OnRightLane)) | (G[5, inf] (!OnMainCarriageway_V102)))) & (G[12, 12] ((OnRightLane) | (!Behind_V102) | (G[0, inf] (!OnRightLane)) | (G[4, inf] (!OnMainCarriageway_V102)))) & (G[13, 13] ((OnRightLane) | (!Behind_V102) | (G[0, inf] (!OnRightLane)) | (G[3, inf] (!OnMainCarriageway_V102)))) & (G[14, 14] ((OnRightLane) | (!Behind_V102) | (G[0, inf] (!OnRightLane)) | (G[2, inf] (!OnMainCarriageway_V102)))) & (G[15, 15] ((OnRightLane) | (!Behind_V101) | (!Behind_V102) | (!OnMainCarriageway) | (G[0, inf] (!OnRightLane)) | (G[1, inf] (!OnMainCarriageway_V102)))) & (G[7, inf] (!OnRightLane)))"]  # noqa: E501
    # specs = [
    #     "(((F[0, 3] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[4, 4] (KeepsSafeDistancePrec_V10531))) & ((F[0, 4] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[5, 5] (KeepsSafeDistancePrec_V10531))) & ((F[0, 5] ((!CutIn_V10525) & (G[1, 1] (CutIn_V10525)))) | (G[29, 29] (KeepsSafeDistancePrec_V10525)) | (G[29, 29] (!Behind_V10525)) | (G[29, 29] (!InSameLane_V10525))) & ((F[0, 5] ((!CutIn_V10525) & (G[1, 1] (CutIn_V10525)))) | (G[30, 30] (KeepsSafeDistancePrec_V10525)) | (G[30, 30] (!Behind_V10525)) | (G[30, 30] (!InSameLane_V10525))) & ((F[0, 5] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[6, 6] (KeepsSafeDistancePrec_V10531))) & ((F[0, 6] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[7, 7] (KeepsSafeDistancePrec_V10531))) & ((F[0, 7] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[8, 8] (KeepsSafeDistancePrec_V10531))) & ((F[0, 8] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[9, 9] (KeepsSafeDistancePrec_V10531))) & ((F[0, 9] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[10, 10] (KeepsSafeDistancePrec_V10531))) & ((F[0, 10] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[11, 11] (KeepsSafeDistancePrec_V10531))) & ((F[0, 11] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[12, 12] (KeepsSafeDistancePrec_V10531))) & ((F[0, 12] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[13, 13] (KeepsSafeDistancePrec_V10531))) & ((F[0, 13] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[14, 14] ((KeepsSafeDistancePrec_V10531) | (KeepsSafeDistancePrec_V10533)))) & ((F[0, 14] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[15, 15] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531) | (KeepsSafeDistancePrec_V10533)))) & ((F[0, 15] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[16, 16] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531) | (KeepsSafeDistancePrec_V10533)))) & ((F[0, 16] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[17, 17] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531) | (KeepsSafeDistancePrec_V10533)))) & ((F[0, 17] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[18, 18] (!InSameLane_V10531)) | (G[18, 18] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531) | (KeepsSafeDistancePrec_V10533)))) & ((F[0, 18] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[19, 19] (!InSameLane_V10531)) | (G[19, 19] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531) | (KeepsSafeDistancePrec_V10533)))) & ((F[0, 19] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[20, 20] (!InSameLane_V10531)) | (G[20, 20] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 20] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[21, 21] (!InSameLane_V10531)) | (G[21, 21] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 21] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[22, 22] (!InSameLane_V10531)) | (G[22, 22] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 22] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[23, 23] (!InSameLane_V10531)) | (G[23, 23] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 23] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[24, 24] (!InSameLane_V10531)) | (G[24, 24] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 24] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[25, 25] (!InSameLane_V10531)) | (G[25, 25] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 25] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[26, 26] (!InSameLane_V10531)) | (G[26, 26] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 26] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[27, 27] (!InSameLane_V10531)) | (G[27, 27] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 27] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[28, 28] (!InSameLane_V10531)) | (G[28, 28] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 28] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[29, 29] (!InSameLane_V10531)) | (G[29, 29] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 29] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[30, 30] (!InSameLane_V10531)) | (G[30, 30] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[15, 15] (KeepsSafeDistancePrec_V10527)) | (G[15, 15] (!Behind_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[16, 16] (KeepsSafeDistancePrec_V10527)) | (G[16, 16] (!Behind_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[17, 17] (KeepsSafeDistancePrec_V10527)) | (G[17, 17] (!Behind_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[18, 18] (KeepsSafeDistancePrec_V10527)) | (G[18, 18] (!Behind_V10527)) | (G[18, 18] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[19, 19] (KeepsSafeDistancePrec_V10527)) | (G[19, 19] (!Behind_V10527)) | (G[19, 19] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[20, 20] (KeepsSafeDistancePrec_V10527)) | (G[20, 20] (!Behind_V10527)) | (G[20, 20] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[21, 21] (KeepsSafeDistancePrec_V10527)) | (G[21, 21] (!Behind_V10527)) | (G[21, 21] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[22, 22] (KeepsSafeDistancePrec_V10527)) | (G[22, 22] (!Behind_V10527)) | (G[22, 22] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[23, 23] (KeepsSafeDistancePrec_V10527)) | (G[23, 23] (!Behind_V10527)) | (G[23, 23] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[24, 24] (KeepsSafeDistancePrec_V10527)) | (G[24, 24] (!Behind_V10527)) | (G[24, 24] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[25, 25] (KeepsSafeDistancePrec_V10527)) | (G[25, 25] (!Behind_V10527)) | (G[25, 25] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[26, 26] (KeepsSafeDistancePrec_V10527)) | (G[26, 26] (!Behind_V10527)) | (G[26, 26] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[27, 27] (KeepsSafeDistancePrec_V10527)) | (G[27, 27] (!Behind_V10527)) | (G[27, 27] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[28, 28] (KeepsSafeDistancePrec_V10527)) | (G[28, 28] (!Behind_V10527)) | (G[28, 28] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[29, 29] (KeepsSafeDistancePrec_V10527)) | (G[29, 29] (!Behind_V10527)) | (G[29, 29] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[30, 30] (KeepsSafeDistancePrec_V10527)) | (G[30, 30] (!Behind_V10527)) | (G[30, 30] (!InSameLane_V10527))) & ((F[15, 16] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[17, 17] (!InSameLane_V10530)) | (G[17, 17] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10533)))) & ((F[15, 17] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[18, 18] (!InSameLane_V10530)) | (G[18, 18] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10533)))) & ((F[15, 18] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[19, 19] (!InSameLane_V10530)) | (G[19, 19] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10533)))) & ((F[15, 19] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[20, 20] (KeepsSafeDistancePrec_V10530)) | (G[20, 20] (!InSameLane_V10530))) & ((F[15, 20] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[21, 21] (KeepsSafeDistancePrec_V10530)) | (G[21, 21] (!InSameLane_V10530))) & ((F[15, 21] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[22, 22] (KeepsSafeDistancePrec_V10530)) | (G[22, 22] (!InSameLane_V10530))) & ((F[15, 22] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[23, 23] (KeepsSafeDistancePrec_V10530)) | (G[23, 23] (!InSameLane_V10530))) & ((F[15, 23] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[24, 24] (KeepsSafeDistancePrec_V10530)) | (G[24, 24] (!InSameLane_V10530))) & ((F[15, 24] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[25, 25] (KeepsSafeDistancePrec_V10530)) | (G[25, 25] (!InSameLane_V10530))) & ((F[15, 25] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[26, 26] (KeepsSafeDistancePrec_V10530)) | (G[26, 26] (!InSameLane_V10530))) & ((F[15, 26] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[27, 27] (KeepsSafeDistancePrec_V10530)) | (G[27, 27] (!InSameLane_V10530))) & ((F[15, 27] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[28, 28] (KeepsSafeDistancePrec_V10530)) | (G[28, 28] (!InSameLane_V10530))) & ((F[15, 28] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[29, 29] (KeepsSafeDistancePrec_V10530)) | (G[29, 29] (!InSameLane_V10530))) & ((F[15, 29] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[30, 30] (KeepsSafeDistancePrec_V10530)) | (G[30, 30] (!InSameLane_V10530))) & ((G[14, 14] (KeepsSafeDistancePrec_V10533)) | (G[14, 14] (!InSameLane_V10533))) & ((G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[15, 15] (!InSameLane_V10530)) | (G[15, 15] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10533)))) & ((G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[15, 15] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[16, 16] (!InSameLane_V10530)) | (G[16, 16] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10533)))) & ((G[15, 15] (KeepsSafeDistancePrec_V10533)) | (G[15, 15] (!InSameLane_V10533))) & ((G[16, 16] (KeepsSafeDistancePrec_V10533)) | (G[16, 16] (!InSameLane_V10533))) & ((G[17, 17] (KeepsSafeDistancePrec_V10533)) | (G[17, 17] (!InSameLane_V10533))) & ((G[18, 18] (KeepsSafeDistancePrec_V10533)) | (G[18, 18] (!InSameLane_V10533))) & ((G[19, 19] (KeepsSafeDistancePrec_V10533)) | (G[19, 19] (!InSameLane_V10533))))",  # noqa: E501
    #     "((G[0, 6] ((OnRightLane) | (G[0, inf] (!OnRightLane)))) & (G[0, 13] ((OnRightLane) | (G[0, inf] (!OnRightLane)))) & (G[0, 30] ((OnRightLane) | (G[0, inf] (!OnRightLane)))))",  # noqa: E501
    # ]
    specs = [
        "(((F[15, 16] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[17, 17] (!InSameLane_V10530)) | (G[17, 17] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10533)))) & ((F[15, 17] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[18, 18] (!InSameLane_V10530)) | (G[18, 18] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10533)))) & ((F[15, 18] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[19, 19] (!InSameLane_V10530)) | (G[19, 19] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10533)))) & ((F[15, 19] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[20, 20] (KeepsSafeDistancePrec_V10530)) | (G[20, 20] (!InSameLane_V10530))) & ((F[15, 20] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[21, 21] (KeepsSafeDistancePrec_V10530)) | (G[21, 21] (!InSameLane_V10530))) & ((F[15, 21] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[22, 22] (KeepsSafeDistancePrec_V10530)) | (G[22, 22] (!InSameLane_V10530))) & ((F[15, 22] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[23, 23] (KeepsSafeDistancePrec_V10530)) | (G[23, 23] (!InSameLane_V10530))) & ((F[15, 23] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[24, 24] (KeepsSafeDistancePrec_V10530)) | (G[24, 24] (!InSameLane_V10530))) & ((F[15, 24] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[25, 25] (KeepsSafeDistancePrec_V10530)) | (G[25, 25] (!InSameLane_V10530))) & ((F[15, 25] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[26, 26] (KeepsSafeDistancePrec_V10530)) | (G[26, 26] (!InSameLane_V10530))) & ((F[15, 26] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[27, 27] (KeepsSafeDistancePrec_V10530)) | (G[27, 27] (!InSameLane_V10530))) & ((F[15, 27] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[28, 28] (KeepsSafeDistancePrec_V10530)) | (G[28, 28] (!InSameLane_V10530))) & ((F[15, 28] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[29, 29] (KeepsSafeDistancePrec_V10530)) | (G[29, 29] (!InSameLane_V10530))) & ((F[15, 29] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[30, 30] (KeepsSafeDistancePrec_V10530)) | (G[30, 30] (!InSameLane_V10530))) & ((G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[15, 15] (!InSameLane_V10530)) | (G[15, 15] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10533)))) & ((G[14, 14] (G[1, 1] (CutIn_V10530))) | (G[15, 15] ((!CutIn_V10530) & (G[1, 1] (CutIn_V10530)))) | (G[16, 16] (!InSameLane_V10530)) | (G[16, 16] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10533)))))",  # noqa: E501
        "(((F[0, 3] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[4, 4] (KeepsSafeDistancePrec_V10531))) & ((F[0, 4] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[5, 5] (KeepsSafeDistancePrec_V10531))) & ((F[0, 5] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[6, 6] (KeepsSafeDistancePrec_V10531))) & ((F[0, 6] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[7, 7] (KeepsSafeDistancePrec_V10531))) & ((F[0, 7] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[8, 8] (KeepsSafeDistancePrec_V10531))) & ((F[0, 8] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[9, 9] (KeepsSafeDistancePrec_V10531))) & ((F[0, 9] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[10, 10] (KeepsSafeDistancePrec_V10531))) & ((F[0, 10] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[11, 11] (KeepsSafeDistancePrec_V10531))) & ((F[0, 11] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[12, 12] (KeepsSafeDistancePrec_V10531))) & ((F[0, 12] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[13, 13] (KeepsSafeDistancePrec_V10531))) & ((F[0, 13] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[14, 14] ((KeepsSafeDistancePrec_V10531) | (KeepsSafeDistancePrec_V10533)))) & ((F[0, 14] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[15, 15] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531) | (KeepsSafeDistancePrec_V10533)))) & ((F[0, 15] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[16, 16] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531) | (KeepsSafeDistancePrec_V10533)))) & ((F[0, 16] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[17, 17] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531) | (KeepsSafeDistancePrec_V10533)))) & ((F[0, 17] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[18, 18] (!InSameLane_V10531)) | (G[18, 18] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531) | (KeepsSafeDistancePrec_V10533)))) & ((F[0, 18] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[19, 19] (!InSameLane_V10531)) | (G[19, 19] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531) | (KeepsSafeDistancePrec_V10533)))) & ((F[0, 19] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[20, 20] (!InSameLane_V10531)) | (G[20, 20] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 20] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[21, 21] (!InSameLane_V10531)) | (G[21, 21] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 21] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[22, 22] (!InSameLane_V10531)) | (G[22, 22] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 22] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[23, 23] (!InSameLane_V10531)) | (G[23, 23] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 23] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[24, 24] (!InSameLane_V10531)) | (G[24, 24] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 24] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[25, 25] (!InSameLane_V10531)) | (G[25, 25] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 25] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[26, 26] (!InSameLane_V10531)) | (G[26, 26] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 26] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[27, 27] (!InSameLane_V10531)) | (G[27, 27] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 27] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[28, 28] (!InSameLane_V10531)) | (G[28, 28] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 28] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[29, 29] (!InSameLane_V10531)) | (G[29, 29] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))) & ((F[0, 29] ((!CutIn_V10531) & (G[1, 1] (CutIn_V10531)))) | (G[30, 30] (!InSameLane_V10531)) | (G[30, 30] ((KeepsSafeDistancePrec_V10530) | (KeepsSafeDistancePrec_V10531)))))",  # noqa: E501
        "(((G[14, 14] (KeepsSafeDistancePrec_V10533)) | (G[14, 14] (!InSameLane_V10533))) & ((G[15, 15] (KeepsSafeDistancePrec_V10533)) | (G[15, 15] (!InSameLane_V10533))) & ((G[16, 16] (KeepsSafeDistancePrec_V10533)) | (G[16, 16] (!InSameLane_V10533))) & ((G[17, 17] (KeepsSafeDistancePrec_V10533)) | (G[17, 17] (!InSameLane_V10533))) & ((G[18, 18] (KeepsSafeDistancePrec_V10533)) | (G[18, 18] (!InSameLane_V10533))) & ((G[19, 19] (KeepsSafeDistancePrec_V10533)) | (G[19, 19] (!InSameLane_V10533))))",  # noqa: E501
        "(((F[0, 5] ((!CutIn_V10525) & (G[1, 1] (CutIn_V10525)))) | (G[29, 29] (KeepsSafeDistancePrec_V10525)) | (G[29, 29] (!Behind_V10525)) | (G[29, 29] (!InSameLane_V10525))) & ((F[0, 5] ((!CutIn_V10525) & (G[1, 1] (CutIn_V10525)))) | (G[30, 30] (KeepsSafeDistancePrec_V10525)) | (G[30, 30] (!Behind_V10525)) | (G[30, 30] (!InSameLane_V10525))))",  # noqa: E501
        "(((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[15, 15] (KeepsSafeDistancePrec_V10527)) | (G[15, 15] (!Behind_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[16, 16] (KeepsSafeDistancePrec_V10527)) | (G[16, 16] (!Behind_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[17, 17] (KeepsSafeDistancePrec_V10527)) | (G[17, 17] (!Behind_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[18, 18] (KeepsSafeDistancePrec_V10527)) | (G[18, 18] (!Behind_V10527)) | (G[18, 18] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[19, 19] (KeepsSafeDistancePrec_V10527)) | (G[19, 19] (!Behind_V10527)) | (G[19, 19] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[20, 20] (KeepsSafeDistancePrec_V10527)) | (G[20, 20] (!Behind_V10527)) | (G[20, 20] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[21, 21] (KeepsSafeDistancePrec_V10527)) | (G[21, 21] (!Behind_V10527)) | (G[21, 21] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[22, 22] (KeepsSafeDistancePrec_V10527)) | (G[22, 22] (!Behind_V10527)) | (G[22, 22] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[23, 23] (KeepsSafeDistancePrec_V10527)) | (G[23, 23] (!Behind_V10527)) | (G[23, 23] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[24, 24] (KeepsSafeDistancePrec_V10527)) | (G[24, 24] (!Behind_V10527)) | (G[24, 24] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[25, 25] (KeepsSafeDistancePrec_V10527)) | (G[25, 25] (!Behind_V10527)) | (G[25, 25] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[26, 26] (KeepsSafeDistancePrec_V10527)) | (G[26, 26] (!Behind_V10527)) | (G[26, 26] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[27, 27] (KeepsSafeDistancePrec_V10527)) | (G[27, 27] (!Behind_V10527)) | (G[27, 27] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[28, 28] (KeepsSafeDistancePrec_V10527)) | (G[28, 28] (!Behind_V10527)) | (G[28, 28] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[29, 29] (KeepsSafeDistancePrec_V10527)) | (G[29, 29] (!Behind_V10527)) | (G[29, 29] (!InSameLane_V10527))) & ((F[4, 8] ((!CutIn_V10527) & (G[1, 1] (CutIn_V10527)))) | (G[3, 3] (G[1, 1] (CutIn_V10527))) | (G[30, 30] (KeepsSafeDistancePrec_V10527)) | (G[30, 30] (!Behind_V10527)) | (G[30, 30] (!InSameLane_V10527))))",  # noqa: E501
        "(G[0, 30] ((OnRightLane) | (G[0, inf] (!OnRightLane))))",  # noqa: E501
        "(G[0, 13] ((OnRightLane) | (G[0, inf] (!OnRightLane))))",  # noqa: E501
        "(G[0, 6] ((OnRightLane) | (G[0, inf] (!OnRightLane))))",  # noqa: E501
    ]
    # specs = ["true"]
    automaton = core.model_checking.FiniteAutomaton(specs)
    init = core.initializers.base_set.CurvilinearUncertaintyInitializer(clcs, *([initial_uncertainty] * 4))
    layers = [
        core.layers.propagation.PointMassPropagator(dt, point_mass_params),
        core.layers.semantic.SemanticSplitter(automaton, scenario_path, dt, clcs, splitter_params),
        core.layers.meta.GroupedByAutomatonStates(core.layers.repartition.PositionRepartitioner()),
        core.layers.collision.CollisionFilter(cc),
        core.layers.meta.GroupedByAutomatonStates(core.layers.repartition.PositionRepartitioner()),
    ]
    post = [
        core.post_processors.pruning.SemanticFinalStatePruner(automaton),
        core.post_processors.pruning.DanglingNodePruner(),
    ]
    draw_with_regions(step_start, scenario, planning_problem, layers[1].lanelet_regions, clcs, plt.gca())
    plt.show()

    rs = core.executors.DynamicReachExecutor(
        init, core.layers.meta.Sequential(layers), core.post_processors.meta.Sequential(post)
    )
    # rs = core.executors.DynamicOtfCorridorExtractor(
    #     init, core.layers.meta.Sequential(layers), core.post_processors.meta.Sequential(post)
    # )

    # rs = core.executors.CollisionReachExecutor(dt, params, cc, initial_uncertainty, clcs)
    # rs = core.executors.CollisionOtfCorridorExtractor(dt, params, cc, initial_uncertainty, clcs)

    # rs = core.executors.SemanticReachExecutor(dt, params, cc, initial_uncertainty, specs, scenario_path, clcs)
    # rs = core.executors.SemanticOtfCorridorExtractor(dt, params, cc, initial_uncertainty, specs, scenario_path, clcs)

    tic = time.perf_counter()
    rs.initialize(*initialize_from_planning_problem(planning_problem))
    toc = time.perf_counter()
    print(f"Initialization took {toc - tic:3f} seconds")

    # for _ in range(1):
    #     # compute reachable sets
    #     tic = time.perf_counter()
    #     rs.compute_next_corridor(step_start + 1, step_end)
    #     toc = time.perf_counter()
    #     print(f"Reachable set computation took {toc - tic:3f} seconds")
    #
    #     # create corridors
    #     tic = time.perf_counter()
    #     driving_corridors = rs.extract_corridors()
    #     toc = time.perf_counter()
    #     print(f"Driving corridor extraction took {toc - tic:3f} seconds")
    #
    #     for corridor in driving_corridors:
    #         draw_with_slider(step_start, step_end, scenario, planning_problem, corridor.reach_graph, clcs)

    # compute reachable sets
    tic = time.perf_counter()
    rs.compute(step_start + 1, step_end)
    toc = time.perf_counter()
    print(f"Reachable set computation took {toc - tic:3f} seconds")

    # create reachability graph
    tic = time.perf_counter()
    graph = rs.get_post_processed_reach_graph()
    toc = time.perf_counter()
    print(f"Graph creation took {toc - tic:3f} seconds")

    draw_with_slider(step_start, step_end, scenario, planning_problem, graph, clcs)

    # extract driving corridors
    tic = time.perf_counter()
    dc_extractor = core.driving_corridor.DynamicDrivingCorridorExtractor()
    driving_corridors = dc_extractor.extract(graph)
    toc = time.perf_counter()
    print(f"Driving corridor extraction took {toc - tic:3f} seconds")
    print(f"Found {len(driving_corridors)} driving corridors")

    for corridor in driving_corridors:
        draw_with_slider(step_start, step_end, scenario, planning_problem, corridor.reach_graph, clcs)


def initialize_from_planning_problem(planning_problem: PlanningProblem) -> Tuple[int, float, float, float, float]:
    """Create arguments to initialize an executor from a planning problem."""
    state = planning_problem.initial_state
    return state.time_step, state.position[0], state.position[1], state.velocity, state.orientation


def draw_with_slider(
    step_start: int,
    step_end: int,
    scenario: Scenario,
    planning_problem: PlanningProblem,
    graph: core.reach_graph.DynamicReachGraph,
    clcs: CurvilinearCoordinateSystem,
) -> None:
    fig, ax = plt.subplots()
    step_slider = Slider(
        fig.add_axes([0.2, 0.1, 0.65, 0.03]),
        "Step",
        step_start,
        step_end,
        valinit=step_start,
        valstep=1,
        initcolor="none",
    )
    draw_with_reach_set(int(step_slider.val), scenario, planning_problem, graph, clcs, ax)

    def update(val):
        step = int(step_slider.val)
        draw_with_reach_set(step, scenario, planning_problem, graph, clcs, ax)

    step_slider.on_changed(update)
    plt.show()


def draw_with_reach_set(
    step: int,
    scenario: Scenario,
    planning_problem: PlanningProblem,
    graph: core.reach_graph.DynamicReachGraph,
    clcs: CurvilinearCoordinateSystem,
    ax: Axes,
) -> None:
    """Draw the scenario with the reachable set."""
    # draw scenario
    draw_params = MPDrawParams()
    draw_params.time_begin = step
    rnd = MPRenderer(draw_params, ax=ax)
    scenario.draw(rnd)
    planning_problem.draw(rnd)

    # draw reachable set
    reach_set_params = ShapeParams(facecolor="deepskyblue", edgecolor="black")
    for node in graph.get_nodes_at_step(step):
        drivable_area = node.set.position_rectangle
        cart_polygons = convert_to_cartesian_polygons(drivable_area, clcs, split_wrt_angle=True)
        for polygon in cart_polygons:
            polygon.draw(rnd, reach_set_params)

    rnd.render()


def draw_with_regions(
    step: int,
    scenario: Scenario,
    planning_problem: PlanningProblem,
    regions: List[core.regions.Region],
    clcs: CurvilinearCoordinateSystem,
    ax: Axes,
) -> None:
    """Draw the scenario with the lanelet regions."""
    # draw scenario
    draw_params = MPDrawParams()
    draw_params.time_begin = step
    rnd = MPRenderer(draw_params, ax=ax)
    scenario.draw(rnd)
    planning_problem.draw(rnd)

    # draw reions
    colors = sns.color_palette("deep")
    color_idx = 0
    for region in regions:
        region_params = ShapeParams(facecolor=colors[color_idx % len(colors)], edgecolor="black")
        vertices = [clcs.convert_to_cartesian_coords(*v) for v in region.polygon.vertices]
        polygon = Polygon(np.array(vertices))
        polygon.draw(rnd, region_params)
        color_idx += 1

    rnd.render()


def convert_to_cartesian_polygons(
    rectangle_cvln, CLCS: pycrccosy.CurvilinearCoordinateSystem, split_wrt_angle: bool
) -> List[Polygon]:
    """
    Returns a list of rectangles converted to Cartesian coordinate system.

    If `split_wrt_angle` set to True, the converted rectangles will be further split into smaller ones if their
    upper and lower edges has a difference in angle greater than a threshold. This is to smoothen the plotting.
    """
    return convert_to_cartesian_polygon(rectangle_cvln.bounds, CLCS, split_wrt_angle)


def convert_to_cartesian_polygon(
    tuple_vertices, CLCS: pycrccosy.CurvilinearCoordinateSystem, split_wrt_angle
) -> List[Polygon]:
    """Converts a curvilinear polygon into list of cartesian polygons.

    If split_wrt_angle is set to True, the converted rectangle will be recursively split if its upper and lower edges
    have a difference in angle greater than the threshold.
    """
    p_lon_min, p_lat_min, p_lon_max, p_lat_max = tuple_vertices

    try:
        vertex1 = CLCS.convert_to_cartesian_coords(p_lon_min, p_lat_min)
        vertex2 = CLCS.convert_to_cartesian_coords(p_lon_max, p_lat_min)
        vertex3 = CLCS.convert_to_cartesian_coords(p_lon_max, p_lat_max)
        vertex4 = CLCS.convert_to_cartesian_coords(p_lon_min, p_lat_max)

    except ValueError:
        return []

    else:
        vector_p_lon_min = vertex1 - vertex4
        vector_p_lon_max = vertex2 - vertex3
        unit_vector_1 = vector_p_lon_min / np.linalg.norm(vector_p_lon_min)
        unit_vector_2 = vector_p_lon_max / np.linalg.norm(vector_p_lon_max)
        dot_product = np.dot(unit_vector_1, unit_vector_2)
        angle = np.arccos(dot_product)

        if split_wrt_angle and np.abs(angle) > 0.2:
            p_lon_mid = (p_lon_min + p_lon_max) / 2

            list_polygons_p_lon_min = convert_to_cartesian_polygon(
                (p_lon_min, p_lat_min, p_lon_mid, p_lat_max), CLCS, True
            )
            list_polygon_p_lon_max = convert_to_cartesian_polygon(
                (p_lon_mid, p_lat_min, p_lon_max, p_lat_max), CLCS, True
            )

            return list_polygons_p_lon_min + list_polygon_p_lon_max

        else:
            return [Polygon(np.array((vertex1, vertex2, vertex3, vertex4)))]


if __name__ == "__main__":
    main()
