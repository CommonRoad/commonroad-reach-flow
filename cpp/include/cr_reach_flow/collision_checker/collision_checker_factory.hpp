#pragma once

#include "collision/collision_checker.h"
#include "collision/narrowphase/polygon.h"
#include "collision/narrowphase/rectangle_aabb.h"
#include "geometry/curvilinear_coordinate_system.h"

namespace reach_flow::collision_checker {
class CollisionCheckerFactory {
  public:
    using Polyline = std::vector<Eigen::Vector2d, Eigen::aligned_allocator<Eigen::Vector2d>>;

    /// Creates a collision checker with obstacles in cartesian coordinate system.
    /// @param vec_polylines_static vector of polylines describing static obstacles
    /// @param map_step_to_vec_polylines_dynamic map from step to vector of polylines describing dynamic obstacles
    /// @param radius_disc_vehicle radius of the three discs approximating the occupancy of the vehicle
    /// @param num_omp_threads number of threads for parallel computing
    /// @return pointer to collision checker
    collision::CollisionCheckerPtr
    create_cartesian_collision_checker(std::vector<Polyline> const &vec_polylines_static,
                                       std::map<int, std::vector<Polyline>> const &map_step_to_vec_polylines_dynamic,
                                       double const &radius_disc_vehicle, int const &num_omp_threads);

    /// Creates a collision checker with obstacles converted into curvilinear coordinate system.
    /// @param vec_polylines_static vector of polylines describing static obstacles
    /// @param map_step_to_vec_polylines_dynamic map from step to vector of polylines describing dynamic obstacles
    /// @param CLCS a curvilinear coordinate system object
    /// @param radius_disc_vehicle radius of the three discs approximating the occupancy of the vehicle
    /// @param num_omp_threads number of threads for parallel computing
    /// @return pointer to collision checker
    collision::CollisionCheckerPtr
    create_curvilinear_collision_checker(std::vector<Polyline> const &vec_polylines_static,
                                         std::map<int, std::vector<Polyline>> const &map_step_to_vec_polylines_dynamic,
                                         std::shared_ptr<geometry::CurvilinearCoordinateSystem> const &CLCS,
                                         double const &radius_disc_vehicle, int const &num_omp_threads,
                                         bool const &rasterize_obstacles, bool const &rasterize_exclude_static);

  private:
    using GeometryPoint = boost::geometry::model::d2::point_xy<double>;
    using GeometryPolygon = boost::geometry::model::polygon<GeometryPoint>;

    /// Struct storing buffer strategies used in Boost.Geometry library.
    struct BufferConfig {
        double buffer_distance;
        int const points_per_circle{5};
        boost::geometry::strategy::buffer::distance_symmetric<double> distance_strategy;
        boost::geometry::strategy::buffer::join_round join_strategy;
        boost::geometry::strategy::buffer::end_round end_strategy;
        boost::geometry::strategy::buffer::point_circle circle_strategy;
        boost::geometry::strategy::buffer::side_straight side_strategy;

        explicit BufferConfig(double const &buffer_distance);
    };

    /// Creates axis-aligned bounding boxes in curvilinear coordinate system from polylines in Cartesian coordinate
    /// system. The converted polygons are overapproximated with one AABB in CVLN frame.
    /// @param vec_polylines vector of polylines to be considered
    /// @param CLCS a curvilinear coordinate system object
    /// @param num_threads number of threads for parallel computing
    /// @param buffer_config buffer config used in Boost.Geometry library
    /// @return vector of pointers to rectangles
    std::vector<collision::RectangleAABBPtr> create_curvilinear_aabbs_from_cartesian_polylines(
        std::vector<Polyline> const &vec_polylines, std::shared_ptr<geometry::CurvilinearCoordinateSystem> const &CLCS,
        int const &num_threads, BufferConfig const &buffer_config);

    /// Creates axis-aligned bounding boxes in curvilinear coordinate system from polylines in Cartesian coordinate
    /// system. With Rasterization: The converted polygons are rasterized and approximated with multiple AABBs in CVLN
    /// frame. This reduces overapproximation of converted polygons.
    /// @param vec_polylines vector of polylines to be considered
    /// @param CLCS a curvilinear coordinate system object
    /// @param num_threads number of threads for parallel computing
    /// @param buffer_config buffer config used in Boost.Geometry library
    /// @return vector of pointers to rectangles
    std::tuple<std::vector<collision::RectangleAABBPtr>, std::map<int, std::vector<collision::RectangleAABBPtr>>>
    create_curvilinear_aabbs_from_cartesian_polylines_rasterized(
        std::vector<Polyline> const &vec_polylines_static,
        std::map<int, std::vector<Polyline>> const &map_step_to_vec_polylines_dynamic,
        std::shared_ptr<geometry::CurvilinearCoordinateSystem> const &CLCS, int const &num_threads,
        BufferConfig const &buffer_config, bool const &rasterize_exclude_static);

    /// Converts an Eigen polyline into a Boost.Geometry polygon.
    GeometryPolygon convert_polyline_to_geometry_polygon(Polyline const &polyline);

    /// Dilates the input polygon with the given buffer config.
    GeometryPolygon inflate_polygon(GeometryPolygon const &polygon, BufferConfig const &buffer_config);

    /// Converts a Boost.Geometry polygon into an Eigen polyline.
    Polyline convert_geometry_polygon_to_polyline(GeometryPolygon const &polygon);

    /// Creates an axis-aligned bounding box from the input polyline.
    collision::RectangleAABBPtr create_aabb_from_polyline(Polyline const &polyline);

    /// Returns a tuple of the minimum/maximum coordinates of the input polyline in the longitudinal and lateral
    /// directions.
    std::tuple<double, double, double, double> obtain_extremum_coordinates_of_polyline(Polyline const &polyline);

    /// Creates an axis-aligned bounding box from the input coordinates.
    collision::RectangleAABBPtr create_aabb_from_coordinates(double const &p_lon_min, double const &p_lat_min,
                                                             double const &p_lon_max, double const &p_lat_max);

    /// creates Cartesian collision polygons from a given polyline. The input polyline is inflated (Minkowski Sum) using
    /// Boost.Geometry's Buffer functions
    /// @param vec_polylines vector of polylines to be considered
    /// @param num_threads number of threads for parallel computing
    /// @param buffer_config buffer config used in Boost.Geometry library
    std::vector<collision::PolygonPtr>
    create_cartesian_polygons_from_polylines(std::vector<Polyline> const &vec_polylines, int const &num_threads,
                                             BufferConfig const &buffer_config);

    /// Creates a collision Polygon from the input Polyline.
    collision::PolygonPtr create_polygon_from_polyline(Polyline const &polyline);
};
} // namespace reach_flow::factories