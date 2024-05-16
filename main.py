import time
from typing import List, Tuple

import commonroad_dc.pycrccosy as pycrccosy
import numpy as np
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.geometry.shape import Polygon
from commonroad.scenario_definition.protobuf_format.generated_scripts.planning_problem_pb2 import PlanningProblem
from commonroad.visualization.draw_params import MPDrawParams
from commonroad.visualization.mp_renderer import MPRenderer
from commonroad_dc.geometry.util import compute_orientation_from_polyline, compute_pathlength_from_polyline
from commonroad_route_planner.route_planner import RoutePlanner
from matplotlib import pyplot as plt

import cr_reach_flow.cr_reach_flow_core as core
from cr_reach_flow.collision_checker.collision_checker_factory import CollisionCheckerFactory


def main():
    # read scenario
    scenario, planning_problems = CommonRoadFileReader("scenarios/ZAM_Merge-1_1_T-1.xml").open()
    planning_problem = list(planning_problems.planning_problem_dict.values())[0]

    # plan route and create clcs
    route = RoutePlanner(scenario, planning_problem).plan_routes().retrieve_first_route()
    reference_path = pycrccosy.Util.resample_polyline(route.reference_path, 2.0)
    clcs = pycrccosy.CurvilinearCoordinateSystem(reference_path)

    # create reach set executor
    cc = CollisionCheckerFactory(0, 30, 0.9).create_curvilinear_collision_checker(scenario, clcs)
    params = core.layers.propagation.PointMassParameters()
    params.a_lon_min = -6.0
    params.a_lon_max = 6.0
    params.v_lon_min = 0.0
    params.v_lon_max = 20.0
    rs = core.executors.SemanticReachSet(0.1, params, cc)

    # compute initial set
    initial_state = compute_initial_state_cvln(planning_problem, clcs)
    uncertainty = 0.01
    initial_lon = core.sets.Polygon(
        initial_state[0] - uncertainty,
        initial_state[2] - uncertainty,
        initial_state[0] + uncertainty,
        initial_state[2] + uncertainty,
    )
    initial_lat = core.sets.Polygon(
        initial_state[1] - uncertainty,
        initial_state[3] - uncertainty,
        initial_state[1] + uncertainty,
        initial_state[3] + uncertainty,
    )
    initial_set = core.sets.BaseSet(initial_lon, initial_lat)
    initial_node = core.nodes.SemanticReachNode(initial_set)
    rs.set_nodes(0, [initial_node])

    # compute reachable sets
    step_end = 30
    tic = time.perf_counter()
    rs.compute(0, step_end + 1)
    toc = time.perf_counter()
    print(f"Reachable set computation took {toc - tic:3f} seconds")

    for step in range(0, step_end + 1):
        draw_params = MPDrawParams()
        draw_params.time_begin = step
        rnd = MPRenderer(draw_params)
        scenario.draw(rnd)
        planning_problem.draw(rnd)
        for node in rs.get_nodes(step):
            drivable_area = node.set.position_rectangle
            cart_polygons = convert_to_cartesian_polygons(drivable_area, clcs, split_wrt_angle=True)
            for polygon in cart_polygons:
                polygon.draw(rnd)
        rnd.render()
        plt.show()


def compute_initial_state_cvln(
    planning_problem: PlanningProblem, clcs: pycrccosy.CurvilinearCoordinateSystem
) -> Tuple[float, float, float, float]:
    """
    Computes the initial state of the ego vehicle given a planning problem or a state in a curvilinear coordinate
    system.

    .. note::
        For the transformation of the ego vehicle's velocity to the curvilinear coordinate system, it is assumed
        that d * kappa_ref << 1 holds, where d is the distance of the ego vehicle to the reference path and kappa_ref
        is the curvature of the reference path

    :param planning_problem: The planning problem
    :param clcs: The curvilinear coordinate system
    :return: The initial state in the curvilinear coordinate system: longitudinal position, lateral position,
        longitudinal velocity, lateral velocity
    """
    initial_state = planning_problem.initial_state

    x, y = initial_state.position
    orientation = initial_state.orientation
    v = initial_state.velocity

    p_lon, p_lat = clcs.convert_to_curvilinear_coords(x, y)

    reference_path = np.array(clcs.reference_path())
    ref_orientation = compute_orientation_from_polyline(reference_path)
    ref_path_length = compute_pathlength_from_polyline(reference_path)
    orientation_interpolated = np.interp(p_lon, ref_path_length, ref_orientation)

    v_lon = v * np.cos(orientation - orientation_interpolated)
    v_lat = v * np.sin(orientation - orientation_interpolated)

    return p_lon, p_lat, v_lon, v_lat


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
