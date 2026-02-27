from typing import Dict, List, Tuple, Union

import commonroad_clcs.pycrccosy as pycrccosy
import commonroad_dc.pycrcc as pycrcc
import more_itertools
import numpy as np
from commonroad.geometry.shape import Circle, Polygon, Rectangle, Shape, ShapeGroup
from commonroad.scenario.scenario import Scenario
from commonroad_dc.boundary import boundary

import cr_reach_flow.cr_reach_flow_core as core


class CollisionCheckerFactory:
    """Factory for creating collision checkers."""

    _cpp_factory: core.collision_checker.CollisionCheckerFactory
    _step_start: int
    _step_end: int

    def __init__(self, step_start: int, step_end: int, inflation_radius: float, num_threads: int = 4):
        """Create a collision checker factory.

        :param inflation_radius: All obstacles are inflated by a circle with this radius to account for the vehicle's
            size
        :param num_threads: Number of threads to use for creating the collision checkers
        """
        self._step_start = step_start
        self._step_end = step_end
        self._cpp_factory = core.collision_checker.CollisionCheckerFactory(inflation_radius, num_threads)

    def create_cartesian_collision_checker(self, scenario: Scenario) -> pycrcc.CollisionChecker:
        """Create a collision checker with obstacles in cartesian coordinate system.

        :param scenario: The scenario containing the obstacles to consider
        :return: The collision checker
        """
        static_polylines, dynamic_polylines = self._extract_polylines_from_scenario(scenario)
        return self._cpp_factory.create_cartesian_collision_checker(static_polylines, dynamic_polylines)

    def create_curvilinear_collision_checker(
        self, scenario: Scenario, clcs: pycrccosy.CurvilinearCoordinateSystem
    ) -> pycrcc.CollisionChecker:
        """Create a collision checker with obstacles converted into curvilinear coordinate system.

        :param scenario: The scenario containing the obstacles to consider
        :param clcs: The curvilinear coordinate system
        :return: The collision checker
        """
        static_polylines, dynamic_polylines = self._extract_polylines_from_scenario(scenario)
        return self._cpp_factory.create_curvilinear_collision_checker(static_polylines, dynamic_polylines, clcs)

    def create_rasterized_curvilinear_collision_checker(
        self, scenario: Scenario, clcs: pycrccosy.CurvilinearCoordinateSystem, rasterize_exclude_static: bool = True
    ) -> pycrcc.CollisionChecker:
        """Create a collision checker with obstacles rasterized and converted into curvilinear coordinate system.

        :param scenario: The scenario containing the obstacles to consider
        :param clcs: The curvilinear coordinate system
        :param rasterize_exclude_static: If true, static obstacles are excluded from rasterization
        :return: The collision checker
        """
        static_polylines, dynamic_polylines = self._extract_polylines_from_scenario(scenario)
        return self._cpp_factory.create_rasterized_curvilinear_collision_checker(
            static_polylines, dynamic_polylines, clcs, rasterize_exclude_static
        )

    def _extract_polylines_from_scenario(
        self, scenario: Scenario
    ) -> Tuple[List[np.ndarray], Dict[int, List[np.ndarray]]]:
        """Extract polylines of static and dynamic obstacles from a given scenario.

        :param scenario: The scenario containing the obstacles to consider
        :return: A tuple of the static polylines and a mapping of time steps to dynamic polylines
        """

        # static obstacles
        # magic numbers are taken from previous implementation
        road_boundary, _ = boundary.create_road_boundary_obstacle(scenario, method="obb_rectangles", width=2e-3)
        static_obstacles = scenario.static_obstacles + [road_boundary]
        static_polylines = list(
            more_itertools.flatten(
                self._vertices_from_shape(obstacle.occupancy_at_time(0).shape) for obstacle in static_obstacles
            )
        )

        # dynamic obstacles
        dynamic_polylines = {
            step: list(
                more_itertools.flatten(
                    self._vertices_from_shape(obstacle.occupancy_at_time(step).shape)
                    for obstacle in scenario.dynamic_obstacles
                    if obstacle.occupancy_at_time(step) is not None
                )
            )
            for step in range(self._step_start, self._step_end + 1)
        }
        return static_polylines, dynamic_polylines

    @staticmethod
    def _vertices_from_shape(shape: Union[Shape, Rectangle, Circle, Polygon, ShapeGroup]) -> List[np.ndarray]:
        """Compute the outer vertices of a shape.

        :param shape: The shape to extract the vertices from
        :return: The list of vertices
        """

        match shape:
            case Rectangle() as rect:
                return [rect.vertices]
            case Circle() as circ:
                return [Polygon(circ.shapely_object.buffer(0.01).exterior).vertices]
            case Polygon() as poly:
                return [poly.vertices]
            case ShapeGroup() as group:
                return list(
                    more_itertools.flatten(
                        CollisionCheckerFactory._vertices_from_shape(shape) for shape in group.shapes
                    )
                )
            case _:
                raise ValueError(f"Unsupported shape type: {type(shape)}")
