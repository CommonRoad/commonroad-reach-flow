from typing import List, Tuple

import numpy as np
import seaborn as sns
from commonroad.geometry.shape import Polygon
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.scenario import Scenario
from commonroad.visualization.draw_params import MPDrawParams, ShapeParams
from commonroad.visualization.mp_renderer import MPRenderer
from commonroad_clcs import pycrccosy
from commonroad_clcs.pycrccosy import CurvilinearCoordinateSystem
from matplotlib import pyplot as plt
from matplotlib.axes import Axes
from matplotlib.widgets import Slider

import cr_reach_flow.cr_reach_flow_core as core


def draw_with_slider(
    step_start: int,
    step_end: int,
    scenario: Scenario,
    planning_problem: PlanningProblem,
    graph: core.graphs.DynamicReachGraph,
    clcs: CurvilinearCoordinateSystem,
) -> None:
    """Draw the scenario with the reachable set over all time steps.

    Creates an interactive plot with a slider to select a specific time step.

    :param step_start: The first time step to show.
    :param step_end: The last time step to show.
    :param scenario: The scenario.
    :param planning_problem: The planning problem.
    :param graph: The reachability graph.
    :param clcs: The curvilinear coordinate system of the reachable set.
    """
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
    graph: core.graphs.DynamicReachGraph,
    clcs: CurvilinearCoordinateSystem,
    ax: Axes,
) -> None:
    """Draw the scenario with the reachable set.

    :param step: The time step to show.
    :param scenario: The scenario.
    :param planning_problem: The planning problem.
    :param graph: The reachability graph.
    :param clcs: The curvilinear coordinate system of the reachable set.
    :param ax: The matplotlib axes to draw on.
    """
    # draw scenario
    draw_params = MPDrawParams()
    draw_params.time_begin = step
    draw_params.dynamic_obstacle.show_label = True
    rnd = MPRenderer(draw_params, ax=ax)
    scenario.draw(rnd)
    planning_problem.draw(rnd)

    # draw reachable set
    reach_set_params = ShapeParams(facecolor="deepskyblue", edgecolor="black")
    for node in graph.get_nodes_at_step(step):
        drivable_area = node.set.position_rectangle.bounds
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
    """Draw the scenario with the lanelet regions.

    :param step: The time step to show.
    :param scenario: The scenario.
    :param planning_problem: The planning problem.
    :param regions: The lanelet regions.
    :param clcs: The curvilinear coordinate system of the regions.
    :param ax: The matplotlib axes to draw on.
    """
    # draw scenario
    draw_params = MPDrawParams()
    draw_params.time_begin = step
    rnd = MPRenderer(draw_params, ax=ax)
    scenario.draw(rnd)
    planning_problem.draw(rnd)

    # draw regions
    colors = sns.color_palette("deep")
    color_idx = 0
    for region in regions:
        region_params = ShapeParams(facecolor=colors[color_idx % len(colors)], edgecolor="black")
        vertices = [clcs.convert_to_cartesian_coords(*v) for v in region.vertices]
        polygon = Polygon(np.array(vertices))
        polygon.draw(rnd, region_params)
        color_idx += 1

    rnd.render()


def convert_to_cartesian_polygons(
    rectangle: Tuple[float, float, float, float], CLCS: CurvilinearCoordinateSystem, split_wrt_angle: bool
) -> List[Polygon]:
    """Converts a curvilinear rectangle into list of Cartesian polygons.

    :param rectangle: The rectangle in curvilinear coordinates.
    :param CLCS: The curvilinear coordinate system.
    :param split_wrt_angle: If True, the converted rectangle will be recursively split if its upper and lower edges
        have a difference in angle greater than the threshold. This is to smoothen the plotting.
    :return: The list of Cartesian polygons.
    """
    p_lon_min, p_lat_min, p_lon_max, p_lat_max = rectangle

    try:
        vertex1 = CLCS.convert_to_cartesian_coords(p_lon_min, p_lat_min)
        vertex2 = CLCS.convert_to_cartesian_coords(p_lon_max, p_lat_min)
        vertex3 = CLCS.convert_to_cartesian_coords(p_lon_max, p_lat_max)
        vertex4 = CLCS.convert_to_cartesian_coords(p_lon_min, p_lat_max)

    except (pycrccosy.CurvilinearProjectionDomainLongitudinalError, pycrccosy.CurvilinearProjectionDomainLateralError):
        return []

    else:
        vector_p_lon_min = vertex1 - vertex4
        vector_p_lon_max = vertex2 - vertex3
        unit_vector_1 = vector_p_lon_min / np.linalg.norm(vector_p_lon_min)
        unit_vector_2 = vector_p_lon_max / np.linalg.norm(vector_p_lon_max)
        dot_product = np.clip(np.dot(unit_vector_1, unit_vector_2), -1, 1)
        angle = np.arccos(dot_product)

        if split_wrt_angle and np.abs(angle) > 0.2:
            p_lon_mid = (p_lon_min + p_lon_max) / 2

            list_polygons_p_lon_min = convert_to_cartesian_polygons(
                (p_lon_min, p_lat_min, p_lon_mid, p_lat_max), CLCS, True
            )
            list_polygon_p_lon_max = convert_to_cartesian_polygons(
                (p_lon_mid, p_lat_min, p_lon_max, p_lat_max), CLCS, True
            )

            return list_polygons_p_lon_min + list_polygon_p_lon_max

        else:
            return [Polygon(np.array((vertex1, vertex2, vertex3, vertex4)))]
