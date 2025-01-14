from typing import List

import numpy as np
import seaborn as sns
from commonroad.geometry.shape import Polygon
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.scenario import Scenario
from commonroad.visualization.draw_params import MPDrawParams, ShapeParams
from commonroad.visualization.mp_renderer import MPRenderer
from commonroad_dc.pycrccosy import CurvilinearCoordinateSystem
from matplotlib import pyplot as plt
from matplotlib.axes import Axes
from matplotlib.widgets import Slider

import cr_reach_flow.cr_reach_flow_core as core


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
    # print(step, " --> " , graph.get_nodes_at_step(step))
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
    rectangle_cvln, CLCS: CurvilinearCoordinateSystem, split_wrt_angle: bool
) -> List[Polygon]:
    """
    Returns a list of rectangles converted to Cartesian coordinate system.

    If `split_wrt_angle` set to True, the converted rectangles will be further split into smaller ones if their
    upper and lower edges has a difference in angle greater than a threshold. This is to smoothen the plotting.
    """
    return convert_to_cartesian_polygon(rectangle_cvln.bounds, CLCS, split_wrt_angle)


def convert_to_cartesian_polygon(tuple_vertices, CLCS: CurvilinearCoordinateSystem, split_wrt_angle) -> List[Polygon]:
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
