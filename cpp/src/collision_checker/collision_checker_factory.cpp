#include "cr_reach_flow/collision_checker/collision_checker_factory.hpp"

#include "cr_reach_flow/collision_checker/conversion.hpp"

#include <collision/time_variant_collision_object.h>

#include <Eigen/Dense>

#include <algorithm>
#include <ranges>

using namespace reach_flow::collision_checker;
using collision::CollisionCheckerPtr;
using collision::Polygon;
using collision::PolygonPtr;
using collision::RectangleAABBPtr;
using collision::ShapeGroup;
using collision::TimeVariantCollisionObject;
using namespace geometry;
namespace bg = boost::geometry;

CollisionCheckerFactory::BufferConfig::BufferConfig(double const &buffer_distance)
    : buffer_distance(buffer_distance),
      distance_strategy(bg::strategy::buffer::distance_symmetric<double>(buffer_distance)),
      join_strategy(bg::strategy::buffer::join_round(points_per_circle)),
      end_strategy(bg::strategy::buffer::end_round(points_per_circle)),
      circle_strategy(bg::strategy::buffer::point_circle(points_per_circle)) {}

// ========= Cartesian Collision Checker =========

CollisionCheckerPtr CollisionCheckerFactory::create_cartesian_collision_checker(
    std::vector<Polyline> const &vec_polylines_static,
    std::map<int, std::vector<Polyline>> const &map_step_to_vec_polylines_dynamic) {

    // 1. process static obstacles - inflate each polyline and convert to collision Polygon
    auto polygons_static = create_cartesian_polygons_from_polylines(vec_polylines_static);
    std::vector<std::shared_ptr<collision::Shape>> shapes_static{std::make_move_iterator(polygons_static.begin()),
                                                                 std::make_move_iterator(polygons_static.end())};

    // 2. process dynamic obstacles - create a shape group for each time step and add inflated Polygons (from polylines)
    // into it
    auto _shapes_dynamic = map_step_to_vec_polylines_dynamic | std::views::transform([this](const auto &pair) {
                               auto polygons = create_cartesian_polygons_from_polylines(pair.second);
                               std::vector<std::shared_ptr<collision::Shape>> shapes{
                                   std::make_move_iterator(polygons.begin()), std::make_move_iterator(polygons.end())};
                               return std::make_pair(pair.first, shapes);
                           });
    std::map<int, std::vector<std::shared_ptr<collision::Shape>>> shapes_dynamic{_shapes_dynamic.begin(),
                                                                                 _shapes_dynamic.end()};
    return create_collision_checker_from_shapes(shapes_static, shapes_dynamic);
}

std::vector<PolygonPtr>
CollisionCheckerFactory::create_cartesian_polygons_from_polylines(std::vector<Polyline> const &vec_polylines) {
    // rough estimate for polylines processed by each thread
    const auto reserve_size = vec_polylines.size() / static_cast<size_t>(num_omp_threads);
    std::vector<std::vector<PolygonPtr>> thread_local_results(num_omp_threads);

#pragma omp parallel num_threads(num_omp_threads) default(none)                                                        \
    shared(vec_polylines, buffer_config, reserve_size, thread_local_results)
    {
        auto &vec_polygons_thread = thread_local_results[omp_get_thread_num()];
        vec_polygons_thread.reserve(reserve_size);

#pragma omp for nowait
        for (auto const &polyline : vec_polylines) {
            auto polygon_geometry = convert_polyline_to_geometry_polygon(polyline);
            auto polygon_inflated = inflate_polygon(polygon_geometry);
            auto polyline_inflated = convert_geometry_polygon_to_polyline(polygon_inflated);

            if (polyline_inflated.size() >= 2) {
                vec_polygons_thread.emplace_back(create_polygon_from_polyline(polyline_inflated));
            }
        }
    }

    // Merge thread-local results into the shared vector in a deterministic order
    // initialize output vector of collision Polygons
    std::vector<PolygonPtr> vec_polygons;
    vec_polygons.reserve(vec_polylines.size());
    for (const auto &local_result : thread_local_results) {
        std::ranges::move(local_result, std::back_inserter(vec_polygons));
    }
    return vec_polygons;
}

// ========= Curvilinear Collision Checker =========

CollisionCheckerPtr CollisionCheckerFactory::create_curvilinear_collision_checker(
    std::vector<Polyline> const &vec_polylines_static,
    std::map<int, std::vector<Polyline>> const &map_step_to_vec_polylines_dynamic,
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> const &CLCS) {

    // 1. process static obstacles - convert each polyline into an aabb
    auto aabbs_static = create_curvilinear_aabbs_from_cartesian_polylines(vec_polylines_static, CLCS);
    std::vector<std::shared_ptr<collision::Shape>> shapes_static{std::make_move_iterator(aabbs_static.begin()),
                                                                 std::make_move_iterator(aabbs_static.end())};

    // 2. process dynamic obstacles - create a shape group for each time step and add aabbs (from polylines) into it
    auto _shapes_dynamic = map_step_to_vec_polylines_dynamic | std::views::transform([this, &CLCS](const auto &pair) {
                               auto aabbs = create_curvilinear_aabbs_from_cartesian_polylines(pair.second, CLCS);
                               std::vector<std::shared_ptr<collision::Shape>> shapes{
                                   std::make_move_iterator(aabbs.begin()), std::make_move_iterator(aabbs.end())};
                               return std::make_pair(pair.first, shapes);
                           });
    std::map<int, std::vector<std::shared_ptr<collision::Shape>>> shapes_dynamic{_shapes_dynamic.begin(),
                                                                                 _shapes_dynamic.end()};
    return create_collision_checker_from_shapes(shapes_static, shapes_dynamic);
}

std::vector<RectangleAABBPtr> CollisionCheckerFactory::create_curvilinear_aabbs_from_cartesian_polylines(
    std::vector<Polyline> const &vec_polylines, std::shared_ptr<geometry::CurvilinearCoordinateSystem> const &CLCS) {
    // rough estimate for polylines processed by each thread
    const auto reserve_size = vec_polylines.size() / static_cast<size_t>(num_omp_threads);
    std::vector<std::vector<RectangleAABBPtr>> thread_local_results(num_omp_threads);

#pragma omp parallel num_threads(num_omp_threads) default(none)                                                        \
    shared(vec_polylines, buffer_config, CLCS, reserve_size, thread_local_results)
    {
        auto &vec_aabbs_thread = thread_local_results[omp_get_thread_num()];
        vec_aabbs_thread.reserve(reserve_size);

#pragma omp for nowait
        for (auto const &polyline : vec_polylines) {
            auto polygon_geometry = convert_polyline_to_geometry_polygon(polyline);
            auto polygon_inflated = inflate_polygon(polygon_geometry);
            auto polyline_inflated = convert_geometry_polygon_to_polyline(polygon_inflated);

            auto polyline_CVLN = CLCS->convertListOfPointsToCurvilinearCoords(polyline_inflated, 1);
            if (polyline_CVLN.size() >= 2) {
                vec_aabbs_thread.emplace_back(create_aabb_from_polyline(polyline_CVLN));
            }
        }
    }

    std::vector<RectangleAABBPtr> vec_aabbs;
    vec_aabbs.reserve(vec_polylines.size());
    // Merge thread-local results into the shared vector in a deterministic order
    for (const auto &local_result : thread_local_results) {
        std::ranges::move(local_result, std::back_inserter(vec_aabbs));
    }
    return vec_aabbs;
}

// ========= Rasterized Curvilinear Collision Checker =========

collision::CollisionCheckerPtr CollisionCheckerFactory::create_rasterized_curvilinear_collision_checker(
    std::vector<Polyline> const &vec_polylines_static,
    std::map<int, std::vector<Polyline>> const &map_step_to_vec_polylines_dynamic,
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> const &CLCS, bool rasterize_exclude_static) {

    // rasterization: obstacles are rasterized in CVLN with multiple AABBs -> less overapproximation
    // rasterization of static obstacles can be excluded by setting rasterize_exclude_static=True

    // static obstacles are only rasterized if rasterize_exclude_static is false,
    // otherwise they are overapproximated with just one AABB
    std::vector<collision::RectangleAABBPtr> aabbs_static;
    if (rasterize_exclude_static) {
        aabbs_static = create_curvilinear_aabbs_from_cartesian_polylines(vec_polylines_static, CLCS);
    } else {
        constexpr int static_time_step = -1;
        auto static_polyline_map = std::map<int, std::vector<Polyline>>{{static_time_step, vec_polylines_static}};
        aabbs_static = create_curvilinear_aabbs_from_cartesian_polylines_rasterized(static_polyline_map, CLCS)
                           .at(static_time_step);
    }
    std::vector<std::shared_ptr<collision::Shape>> shapes_static{std::make_move_iterator(aabbs_static.begin()),
                                                                 std::make_move_iterator(aabbs_static.end())};

    // dynamic obstacles are always rasterized
    auto map_step_to_vec_aabb_CVLN_dynamic =
        create_curvilinear_aabbs_from_cartesian_polylines_rasterized(map_step_to_vec_polylines_dynamic, CLCS);
    auto _shapes_dynamic = map_step_to_vec_aabb_CVLN_dynamic | std::views::transform([](const auto &pair) {
                               return std::make_pair(pair.first, std::vector<std::shared_ptr<collision::Shape>>{
                                                                     std::make_move_iterator(pair.second.begin()),
                                                                     std::make_move_iterator(pair.second.end())});
                           });
    std::map<int, std::vector<std::shared_ptr<collision::Shape>>> shapes_dynamic{_shapes_dynamic.begin(),
                                                                                 _shapes_dynamic.end()};

    return create_collision_checker_from_shapes(shapes_static, shapes_dynamic);
}

std::map<int, std::vector<RectangleAABBPtr>>
CollisionCheckerFactory::create_curvilinear_aabbs_from_cartesian_polylines_rasterized(
    std::map<int, std::vector<Polyline>> const &time_step_to_polylines,
    std::shared_ptr<geometry::CurvilinearCoordinateSystem> const &CLCS) {

    // boost geometry polygon for projection domain for pre-filtering
    auto proj_domain_polyline = CLCS->projectionDomainBorder();
    auto proj_domain_geometry_polygon = convert_polyline_to_geometry_polygon(proj_domain_polyline);

    // reserve memory for inflated polylines
    auto expected_polylines = std::accumulate(time_step_to_polylines.begin(), time_step_to_polylines.end(), 0UL,
                                              [](auto sum, const auto &pair) { return sum + pair.second.size(); });
    std::vector<Polyline> inflated_polylines;
    inflated_polylines.reserve(expected_polylines);
    std::vector<int> polyline_groups;
    polyline_groups.reserve(expected_polylines);
    std::vector<int> time_steps;
    time_steps.reserve(time_step_to_polylines.size());

    // inflate polylines that are within the projection domain
    int group_id = 0;
    for (auto const &[step, vec_polylines_dynamic] : time_step_to_polylines) {
        auto added_group = false;
        for (auto const &polyline : vec_polylines_dynamic) {
            auto polygon_geometry = convert_polyline_to_geometry_polygon(polyline);
            if (bg::intersects(polygon_geometry, proj_domain_geometry_polygon)) {
                auto polygon_inflated = inflate_polygon(polygon_geometry);
                auto polyline_inflated = convert_geometry_polygon_to_polyline(polygon_inflated);

                // add polyline to output with the current group_id id
                inflated_polylines.emplace_back(std::move(polyline_inflated));
                polyline_groups.push_back(group_id);
                added_group = true;
            }
        }
        // if we added a new group, increment the group id and store the time step for later restoration
        if (added_group) {
            ++group_id;
            time_steps.push_back(step);
        }
    }

    // convert to CVLN and rasterize
    std::vector<std::vector<EigenPolyline>> transformed_polygon;
    std::vector<std::vector<EigenPolyline>> transformed_polygon_rasterized;
    // ATTENTION: This function pretends to take arbitrary group ids,
    // however, the group ids must be between 0 and n - 1 (where n is the third argument),
    // since they are apparently used as indices somewhere
    CLCS->convertListOfPolygonsToCurvilinearCoordsAndRasterize(inflated_polylines, polyline_groups, group_id,
                                                               num_omp_threads, transformed_polygon,
                                                               transformed_polygon_rasterized);

    // create a map from time step to vector of rasterized AABBs
    std::map<int, std::vector<RectangleAABBPtr>> map_step_to_vec_aabbs_dynamic;
    for (size_t i = 0; i < transformed_polygon_rasterized.size(); ++i) {
        std::vector<RectangleAABBPtr> vec_aabbs_dynamic;
        vec_aabbs_dynamic.reserve(transformed_polygon_rasterized[i].size());
        for (const auto &polyline_CVLN : transformed_polygon_rasterized[i]) {
            vec_aabbs_dynamic.emplace_back(create_aabb_from_polyline(polyline_CVLN));
        }
        map_step_to_vec_aabbs_dynamic.insert({time_steps[i], vec_aabbs_dynamic});
    }

    return map_step_to_vec_aabbs_dynamic;
}

// ========= Common Helper Functions =========

CollisionCheckerPtr CollisionCheckerFactory::create_collision_checker_from_shapes(
    const std::vector<std::shared_ptr<collision::Shape>> &shapes_static,
    const std::map<int, std::vector<std::shared_ptr<collision::Shape>>> &shapes_dynamic) {
    // create the collision checker
    auto collision_checker = std::make_shared<collision::CollisionChecker>();

    // static obstacles
    if (!shapes_static.empty()) {
        auto shape_group_static = std::make_shared<ShapeGroup>();
        for (const auto &shape : shapes_static) {
            shape_group_static->addToGroup(shape);
        }
        collision_checker->addCollisionObject(shape_group_static);
    }

    // dynamic obstacles
    if (!shapes_dynamic.empty()) {
        // Get the minimum time for the dynamic obstacles
        // since std::map is ordered, this is always the key of the first element
        auto start_time = shapes_dynamic.cbegin()->first;

        // Create a time-variant collision object for the dynamic obstacles
        auto tvo_dynamic = std::make_shared<TimeVariantCollisionObject>(start_time);

        // Now iterate over all shapes
        // If there is no shape for a given time step, we need to add an empty shape group, since the collision checker
        // expects that the obstacles are added in the order of time
        auto done_until = start_time;
        for (const auto &[step, shapes] : shapes_dynamic) {
            // Fill skipped time steps with empty shape groups
            while (done_until < step) {
                tvo_dynamic->appendObstacle(std::make_shared<ShapeGroup>());
                ++done_until;
            }

            // Add the shapes for the current time step
            auto shape_group = std::make_shared<ShapeGroup>();
            for (const auto &shape : shapes) {
                shape_group->addToGroup(shape);
            }
            tvo_dynamic->appendObstacle(shape_group);
            done_until = step + 1;
        }
        collision_checker->addCollisionObject(tvo_dynamic);
    }

    return collision_checker;
}

PolygonPtr CollisionCheckerFactory::create_polygon_from_polyline(Polyline const &polyline) {
    std::vector<Eigen::Vector2d> outer_vertices;
    outer_vertices.reserve(polyline.size());
    for (auto const &vertex : polyline) {
        outer_vertices.emplace_back(vertex[0], vertex[1]);
    }

    std::vector<std::vector<Eigen::Vector2d>> hole_vertices{};
    // std::vector<collision::TriangleConstPtr> mesh_triangles;

    return std::make_shared<Polygon>(outer_vertices, hole_vertices, 0,
                                     collision::triangulation::TriangulationQuality());
}

CollisionCheckerFactory::GeometryPolygon
CollisionCheckerFactory::convert_polyline_to_geometry_polygon(Polyline const &polyline) {
    // prepare a vector of Boost.Geometry points
    std::vector<GeometryPoint> vec_points_geometry;
    vec_points_geometry.reserve(polyline.size());
    for (auto const &vertex : polyline) {
        vec_points_geometry.emplace_back(vertex.x(), vertex.y());
    }

    // create Boost.Geometry polygon
    auto polygon_geometry = GeometryPolygon{};
    polygon_geometry.outer().assign(vec_points_geometry.begin(), vec_points_geometry.end());
    bg::correct(polygon_geometry);

    return polygon_geometry;
}

CollisionCheckerFactory::GeometryPolygon CollisionCheckerFactory::inflate_polygon(GeometryPolygon const &polygon) {
    // declare the input and the output
    bg::model::multi_polygon<GeometryPolygon> multi_polygon_input;
    multi_polygon_input.emplace_back(polygon);

    bg::model::multi_polygon<GeometryPolygon> multi_polygon_output;

    // compute buffered polygon
    bg::buffer(multi_polygon_input, multi_polygon_output, buffer_config.distance_strategy, buffer_config.side_strategy,
               buffer_config.join_strategy, buffer_config.end_strategy, buffer_config.circle_strategy);

    if (multi_polygon_output.size() != 1) {
        throw std::logic_error("<CollisionChecker> Buffering polygon failed.");
    }

    return multi_polygon_output[0];
}

CollisionCheckerFactory::Polyline
CollisionCheckerFactory::convert_geometry_polygon_to_polyline(GeometryPolygon const &polygon) {
    Polyline polyline;

    for (const auto &vertex : polygon.outer()) {
        polyline.emplace_back(vertex.x(), vertex.y());
    }

    return polyline;
}

RectangleAABBPtr CollisionCheckerFactory::create_aabb_from_polyline(Polyline const &polyline) {
    auto [lon_min, lon_max] =
        std::ranges::minmax(polyline | std::views::transform([](const auto &vertex) { return vertex.x(); }));
    auto [lat_min, lat_max] =
        std::ranges::minmax(polyline | std::views::transform([](const auto &vertex) { return vertex.y(); }));
    return conversion::rect_to_aabb({lon_min, lat_min, lon_max, lat_max});
}
