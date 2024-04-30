#pragma once

#include "cr_reach_flow/sets/rectangle.hpp"

#include <collision/collision_checker.h>
#include <collision/narrowphase/polygon.h>
#include <collision/narrowphase/rectangle_aabb.h>
#include <geometry/curvilinear_coordinate_system.h>

namespace reach_flow::collision_checker {
class CollisionCheckerFactory {
  public:
    using Polyline = std::vector<Eigen::Vector2d, Eigen::aligned_allocator<Eigen::Vector2d>>;

    /**
     * Constructor of factory class.
     *
     * @param inflation_radius All obstacles are inflated by a circle with this radius to account for the vehicle's
     * size.
     * @param num_omp_threads Number of OpenMP threads to be used in parallel computing.
     */
    explicit CollisionCheckerFactory(double inflation_radius, int num_omp_threads = 4)
        : buffer_config(BufferConfig{inflation_radius}), num_omp_threads(num_omp_threads){};

    /**
     * Creates a collision checker with obstacles in cartesian coordinate system.
     *
     * @param vec_polylines_static vector of polylines describing static obstacles
     * @param map_step_to_vec_polylines_dynamic map from step to vector of polylines describing dynamic obstacles
     * @return pointer to collision checker
     */
    collision::CollisionCheckerPtr
    create_cartesian_collision_checker(std::vector<Polyline> const &vec_polylines_static,
                                       std::unordered_map<int, std::vector<Polyline>> const &map_step_to_vec_polylines_dynamic);

    /**
     * Creates a collision checker with obstacles converted into curvilinear coordinate system.
     *
     * @param vec_polylines_static vector of polylines describing static obstacles
     * @param map_step_to_vec_polylines_dynamic map from step to vector of polylines describing dynamic obstacles
     * @param CLCS a curvilinear coordinate system object
     * @return pointer to collision checker
     */
    collision::CollisionCheckerPtr
    create_curvilinear_collision_checker(std::vector<Polyline> const &vec_polylines_static,
                                         std::unordered_map<int, std::vector<Polyline>> const &map_step_to_vec_polylines_dynamic,
                                         std::shared_ptr<geometry::CurvilinearCoordinateSystem> const &CLCS);

    /**
     * Creates a collision checker with obstacles rasterized and converted into curvilinear coordinate system.
     *
     * @param vec_polylines_static vector of polylines describing static obstacles
     * @param map_step_to_vec_polylines_dynamic map from step to vector of polylines describing dynamic obstacles
     * @param CLCS a curvilinear coordinate system object
     * @param rasterize_exclude_static if true, static obstacles are excluded from rasterization
     * @return pointer to collision checker
     */
    collision::CollisionCheckerPtr create_rasterized_curvilinear_collision_checker(
        std::vector<Polyline> const &vec_polylines_static,
        std::unordered_map<int, std::vector<Polyline>> const &map_step_to_vec_polylines_dynamic,
        std::shared_ptr<geometry::CurvilinearCoordinateSystem> const &CLCS, bool rasterize_exclude_static = true);

  private:
    using GeometryPoint = boost::geometry::model::d2::point_xy<double>;
    using GeometryPolygon = boost::geometry::model::polygon<GeometryPoint>;

    /// Struct storing buffer strategies used in Boost.Geometry library.
    struct BufferConfig {
        double buffer_distance;
        const size_t points_per_circle{5};
        boost::geometry::strategy::buffer::distance_symmetric<double> distance_strategy;
        boost::geometry::strategy::buffer::join_round join_strategy;
        boost::geometry::strategy::buffer::end_round end_strategy;
        boost::geometry::strategy::buffer::point_circle circle_strategy;
        boost::geometry::strategy::buffer::side_straight side_strategy;

        explicit BufferConfig(double const &buffer_distance);
    };

    const BufferConfig buffer_config;
    const int num_omp_threads;

    /**
     * Create a collision checker from a set of static and dynamic shapes.
     *
     * @param shapes_static static obstacles that are present at all time steps
     * @param shapes_dynamic mapping from time step to a list of dynamic obstacles
     * @return pointer to collision checker
     */
    static collision::CollisionCheckerPtr create_collision_checker_from_shapes(
        const std::vector<std::shared_ptr<collision::Shape>> &shapes_static,
        const std::unordered_map<int, std::vector<std::shared_ptr<collision::Shape>>> &shapes_dynamic);

    /// Creates axis-aligned bounding boxes in curvilinear coordinate system from polylines in Cartesian coordinate
    /// system. The converted polygons are overapproximated with one AABB in CVLN frame.
    /// @param vec_polylines vector of polylines to be considered
    /// @param CLCS a curvilinear coordinate system object
    /// @return vector of pointers to rectangles
    std::vector<collision::RectangleAABBPtr> create_curvilinear_aabbs_from_cartesian_polylines(
        std::vector<Polyline> const &vec_polylines, std::shared_ptr<geometry::CurvilinearCoordinateSystem> const &CLCS);

    /// Creates axis-aligned bounding boxes in curvilinear coordinate system from polylines in Cartesian coordinate
    /// system. With Rasterization: The converted polygons are rasterized and approximated with multiple AABBs in CVLN
    /// frame. This reduces overapproximation of converted polygons.
    /// @param vec_polylines vector of polylines to be considered
    /// @param CLCS a curvilinear coordinate system object
    /// @param rasterize_exclude_static if true, static obstacles are excluded from rasterization
    /// @return vector of pointers to rectangles
    std::tuple<std::vector<collision::RectangleAABBPtr>, std::unordered_map<int, std::vector<collision::RectangleAABBPtr>>>
    create_curvilinear_aabbs_from_cartesian_polylines_rasterized(
        std::vector<Polyline> const &vec_polylines_static,
        std::unordered_map<int, std::vector<Polyline>> const &map_step_to_vec_polylines_dynamic,
        std::shared_ptr<geometry::CurvilinearCoordinateSystem> const &CLCS, bool rasterize_exclude_static);

    /// Converts an Eigen polyline into a Boost.Geometry polygon.
    static GeometryPolygon convert_polyline_to_geometry_polygon(Polyline const &polyline);

    /// Dilates the input polygon with the given buffer config.
    GeometryPolygon inflate_polygon(GeometryPolygon const &polygon);

    /// Converts a Boost.Geometry polygon into an Eigen polyline.
    static Polyline convert_geometry_polygon_to_polyline(GeometryPolygon const &polygon);

    /// Creates an axis-aligned bounding box from the input polyline.
    static collision::RectangleAABBPtr create_aabb_from_polyline(Polyline const &polyline);

    /// Returns a bounding box of the input polyline in the longitudinal and lateral directions.
    static reach_flow::sets::Rectangle obtain_polyline_bounding_box(Polyline const &polyline);

    /// creates Cartesian collision polygons from a given polyline. The input polyline is inflated (Minkowski Sum) using
    /// Boost.Geometry's Buffer functions
    /// @param vec_polylines vector of polylines to be considered
    std::vector<collision::PolygonPtr>
    create_cartesian_polygons_from_polylines(std::vector<Polyline> const &vec_polylines);

    /// Creates a collision Polygon from the input Polyline.
    static collision::PolygonPtr create_polygon_from_polyline(Polyline const &polyline);
};
} // namespace reach_flow::collision_checker