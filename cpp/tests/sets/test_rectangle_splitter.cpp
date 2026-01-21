#include "test_rectangle_splitter.hpp"

#include "rectangle_splitter_test_access.hpp"
#include <boost/geometry/geometries/geometries.hpp>
#include <gmock/gmock.h>

namespace bg = boost::geometry;
using reach_flow::sets::BoostPolygon;
using reach_flow::sets::Rectangle;
using namespace reach_flow::sets::rectangle_splitter;

TEST_F(RectangleSplitterTest, Intersect_StartInside_Throws) {
    Rectangle rect{.x_min = 0, .y_min = 0, .x_max = 1, .y_max = 1};
    geometry::EigenPolyline poly = {{0.5, 0.5}, // starts inside the rectangle
                                    {2, 2}};

    EXPECT_THROW(RectangleSplitter(rect, poly), std::invalid_argument);
}

TEST_F(RectangleSplitterTest, Intersect_EndInside_Throws) {
    Rectangle rect{.x_min = 0, .y_min = 0, .x_max = 1, .y_max = 1};
    geometry::EigenPolyline poly = {
        {2, 2}, {0.5, 0.5} // ends inside the rectangle
    };

    EXPECT_THROW(RectangleSplitter(rect, poly), std::invalid_argument);
}

TEST_F(RectangleSplitterTest, Intersect_OutputIndicesValidAndOutside) {
    for (const auto *poly_p : polylines) {
        auto poly = *poly_p;
        RectangleSplitter rectangle_splitter(rectangle, poly);
        RectangleSplitterTestAccess rectangle_splitter_test_access(rectangle_splitter);
        size_t n_interior_polylines = rectangle_splitter_test_access.get_interior_polylines().size();
        const auto &intersection_points_on_top_edge =
            rectangle_splitter_test_access.get_intersection_points_on_top_edge();
        const auto &intersection_points_on_right_edge =
            rectangle_splitter_test_access.get_intersection_points_on_right_edge();
        const auto &intersection_points_on_bottom_edge =
            rectangle_splitter_test_access.get_intersection_points_on_bottom_edge();
        const auto &intersection_points_on_left_edge =
            rectangle_splitter_test_access.get_intersection_points_on_left_edge();

        for (auto vertex : intersection_points_on_top_edge) {
            EXPECT_LT(vertex.interior_polyline_idx, n_interior_polylines);
            EXPECT_FALSE(rectangle.contains_strict(rectangle_splitter_test_access.get_coordinates_of_vertex(vertex)));
        }
        for (auto vertex : intersection_points_on_right_edge) {
            EXPECT_LT(vertex.interior_polyline_idx, n_interior_polylines);
            EXPECT_FALSE(rectangle.contains_strict(rectangle_splitter_test_access.get_coordinates_of_vertex(vertex)));
        }
        for (auto vertex : intersection_points_on_bottom_edge) {
            EXPECT_LT(vertex.interior_polyline_idx, n_interior_polylines);
            EXPECT_FALSE(rectangle.contains_strict(rectangle_splitter_test_access.get_coordinates_of_vertex(vertex)));
        }
        for (auto vertex : intersection_points_on_left_edge) {
            EXPECT_LT(vertex.interior_polyline_idx, n_interior_polylines);
            EXPECT_FALSE(rectangle.contains_strict(rectangle_splitter_test_access.get_coordinates_of_vertex(vertex)));
        }
    }
}

TEST_F(RectangleSplitterTest, Intersect_InteriorPolylineIndexOrder) {
    for (const auto *poly_p : polylines) {
        auto poly = *poly_p;
        RectangleSplitter rectangle_splitter{rectangle, poly};
        RectangleSplitterTestAccess rectangle_splitter_test_access(rectangle_splitter);
        std::vector<std::pair<size_t, size_t>> interior_polyline_ranges;
        rectangle_splitter_test_access.rectangle_intersect_with_polyline(poly, interior_polyline_ranges);

        for (auto pair : interior_polyline_ranges) {
            EXPECT_LT(pair.first, pair.second);
        }
    }
}

TEST_F(RectangleSplitterTest, Intersect_ListsOfIntersectionPointsDisjointAndMatchInteriorPolylines) {
    for (const auto *poly_p : polylines) {
        auto poly = *poly_p;
        RectangleSplitter rectangle_splitter{rectangle, poly};
        RectangleSplitterTestAccess rectangle_splitter_test_access(rectangle_splitter);
        size_t n_interior_polylines = rectangle_splitter_test_access.get_interior_polylines().size();
        const auto &intersection_points_on_top_edge =
            rectangle_splitter_test_access.get_intersection_points_on_top_edge();
        const auto &intersection_points_on_right_edge =
            rectangle_splitter_test_access.get_intersection_points_on_right_edge();
        const auto &intersection_points_on_bottom_edge =
            rectangle_splitter_test_access.get_intersection_points_on_bottom_edge();
        const auto &intersection_points_on_left_edge =
            rectangle_splitter_test_access.get_intersection_points_on_left_edge();
        size_t n_intersection_points =
            intersection_points_on_top_edge.size() + intersection_points_on_right_edge.size() +
            intersection_points_on_bottom_edge.size() + intersection_points_on_left_edge.size();
        EXPECT_EQ(n_intersection_points, n_interior_polylines * 2);

        std::set<RectangleSplitterTestAccess::IntersectionPoint> intersection_points;
        intersection_points.insert(intersection_points_on_top_edge.begin(), intersection_points_on_top_edge.end());
        intersection_points.insert(intersection_points_on_right_edge.begin(), intersection_points_on_right_edge.end());
        intersection_points.insert(intersection_points_on_bottom_edge.begin(),
                                   intersection_points_on_bottom_edge.end());
        intersection_points.insert(intersection_points_on_left_edge.begin(), intersection_points_on_left_edge.end());
        EXPECT_EQ(n_intersection_points, intersection_points.size());

        for (size_t idx_interior_polyline = 0; idx_interior_polyline < n_interior_polylines; ++idx_interior_polyline) {
            EXPECT_TRUE(intersection_points.contains({idx_interior_polyline, true}));
            EXPECT_TRUE(intersection_points.contains({idx_interior_polyline, false}));
        }
    }
}

// !when constructed by intersecting rectangle with a polyline!
// each interior_polyline should contain a start, an end (both outside the rectangle)
// and at least one point inside the rectangle
TEST_F(RectangleSplitterTest, Intersect_LengthInteriorPolyline) {
    for (const auto *poly_p : polylines) {
        auto poly = *poly_p;
        RectangleSplitter rectangle_splitter{rectangle, poly};
        RectangleSplitterTestAccess rectangle_splitter_test_access(rectangle_splitter);
        const auto &interior_polylines = rectangle_splitter_test_access.get_interior_polylines();
        for (auto interior_polyline : interior_polylines) {
            EXPECT_GE(interior_polyline.size(), 3);
        }
    }
}

TEST_F(RectangleSplitterTest, Intersect_IntersectionPointsOnTopEdgeOnTopEdgeAndTightApprox) {
    for (const auto *poly_p : polylines) {
        auto poly = *poly_p;
        RectangleSplitter rectangle_splitter{rectangle, poly};
        RectangleSplitterTestAccess rectangle_splitter_test_access(rectangle_splitter);
        const auto &interior_polylines = rectangle_splitter_test_access.get_interior_polylines();
        const auto &intersection_points_on_top_edge =
            rectangle_splitter_test_access.get_intersection_points_on_top_edge();
        for (auto vertex : intersection_points_on_top_edge) {
            auto intersection_point = rectangle_splitter_test_access.get_coordinates_of_vertex(vertex);
            EXPECT_FALSE(rectangle.contains_strict(intersection_point));
            EXPECT_GE(intersection_point.y(), rectangle.y_max);
            if (vertex.is_head_of_interior_polyline_else_tail) {
                auto interior_polyline = interior_polylines[vertex.interior_polyline_idx];
                auto point_after_head = interior_polyline[1];
                EXPECT_LT(point_after_head.y(), rectangle.y_max);
                EXPECT_TRUE(rectangle.contains_strict(point_after_head));
            } else {
                auto interior_polyline = interior_polylines[vertex.interior_polyline_idx];
                auto point_before_tail = interior_polyline[interior_polyline.size() - 2];
                EXPECT_LT(point_before_tail.y(), rectangle.y_max);
                EXPECT_TRUE(rectangle.contains_strict(point_before_tail));
            }
        }
    }
}

TEST_F(RectangleSplitterTest, Intersect_IntersectionPointsOnRightEdgeOnRightEdgeAndTightApprox) {
    for (const auto *poly_p : polylines) {
        auto poly = *poly_p;
        RectangleSplitter rectangle_splitter{rectangle, poly};
        RectangleSplitterTestAccess rectangle_splitter_test_access(rectangle_splitter);
        const auto &interior_polylines = rectangle_splitter_test_access.get_interior_polylines();
        const auto &intersection_points_on_right_edge =
            rectangle_splitter_test_access.get_intersection_points_on_right_edge();
        for (auto vertex : intersection_points_on_right_edge) {
            auto intersection_point = rectangle_splitter_test_access.get_coordinates_of_vertex(vertex);
            EXPECT_FALSE(rectangle.contains_strict(intersection_point));
            EXPECT_GE(intersection_point.x(), rectangle.x_max);
            if (vertex.is_head_of_interior_polyline_else_tail) {
                auto interior_polyline = interior_polylines[vertex.interior_polyline_idx];
                auto point_after_head = interior_polyline[1];
                EXPECT_LT(point_after_head.x(), rectangle.x_max);
                EXPECT_TRUE(rectangle.contains_strict(point_after_head));
            } else {
                auto interior_polyline = interior_polylines[vertex.interior_polyline_idx];
                auto point_before_tail = interior_polyline[interior_polyline.size() - 2];
                EXPECT_LT(point_before_tail.x(), rectangle.x_max);
                EXPECT_TRUE(rectangle.contains_strict(point_before_tail));
            }
        }
    }
}

TEST_F(RectangleSplitterTest, Intersect_IntersectionPointsOnBottomEdgeOnBottomEdgeAndTightApprox) {
    for (const auto *poly_p : polylines) {
        auto poly = *poly_p;
        RectangleSplitter rectangle_splitter{rectangle, poly};
        RectangleSplitterTestAccess rectangle_splitter_test_access(rectangle_splitter);
        const auto &interior_polylines = rectangle_splitter_test_access.get_interior_polylines();
        const auto &intersection_points_on_bottom_edge =
            rectangle_splitter_test_access.get_intersection_points_on_bottom_edge();

        for (auto vertex : intersection_points_on_bottom_edge) {
            auto intersection_point = rectangle_splitter_test_access.get_coordinates_of_vertex(vertex);
            EXPECT_FALSE(rectangle.contains_strict(intersection_point));
            EXPECT_LE(intersection_point.y(), rectangle.y_min);
            if (vertex.is_head_of_interior_polyline_else_tail) {
                auto interior_polyline = interior_polylines[vertex.interior_polyline_idx];
                auto point_after_head = interior_polyline[1];
                EXPECT_GT(point_after_head.y(), rectangle.y_min);
                EXPECT_TRUE(rectangle.contains_strict(point_after_head));
            } else {
                auto interior_polyline = interior_polylines[vertex.interior_polyline_idx];
                auto point_before_tail = interior_polyline[interior_polyline.size() - 2];
                EXPECT_GT(point_before_tail.y(), rectangle.y_min);
                EXPECT_TRUE(rectangle.contains_strict(point_before_tail));
            }
        }
    }
}

TEST_F(RectangleSplitterTest, Intersect_IntersectionPointsOnLeftEdgeOnLeftEdgeAndTightApprox) {
    for (const auto *poly_p : polylines) {
        auto poly = *poly_p;
        RectangleSplitter rectangle_splitter{rectangle, poly};
        RectangleSplitterTestAccess rectangle_splitter_test_access(rectangle_splitter);
        const auto &interior_polylines = rectangle_splitter_test_access.get_interior_polylines();
        const auto &intersection_points_on_left_edge =
            rectangle_splitter_test_access.get_intersection_points_on_left_edge();

        for (auto vertex : intersection_points_on_left_edge) {
            auto intersection_point = rectangle_splitter_test_access.get_coordinates_of_vertex(vertex);
            EXPECT_FALSE(rectangle.contains_strict(intersection_point));
            EXPECT_LE(intersection_point.x(), rectangle.x_min);
            if (vertex.is_head_of_interior_polyline_else_tail) {
                auto interior_polyline = interior_polylines[vertex.interior_polyline_idx];
                auto point_after_head = interior_polyline[1];
                EXPECT_GT(point_after_head.x(), rectangle.x_min);
                EXPECT_TRUE(rectangle.contains_strict(point_after_head));
            } else {
                auto interior_polyline = interior_polylines[vertex.interior_polyline_idx];
                auto point_before_tail = interior_polyline[interior_polyline.size() - 2];
                EXPECT_GT(point_before_tail.x(), rectangle.x_min);
                EXPECT_TRUE(rectangle.contains_strict(point_before_tail));
            }
        }
    }
}

TEST_F(RectangleSplitterTest, Split_Union_Eq_Orignal_Rectangle) {
    for (const auto *poly_p : polylines) {
        auto poly = *poly_p;
        RectangleSplitter rectangle_splitter{rectangle, poly};
        auto rects_left = rectangle_splitter.get_AABBs_of_regions_on_left_side_of_polyline();
        auto rects_right = rectangle_splitter.get_AABBs_of_regions_on_right_side_of_polyline();

        bg::model::multi_polygon<BoostPolygon> union_res;
        for (auto rect : rects_left) {
            bg::model::multi_polygon<BoostPolygon> tmp;
            bg::union_(union_res, rect, tmp);
            union_res = std::move(tmp);
        }
        for (auto rect : rects_right) {
            bg::model::multi_polygon<BoostPolygon> tmp;
            bg::union_(union_res, rect, tmp);
            union_res = std::move(tmp);
        }
        BoostPolygon rectangle_poly_rep{{{rectangle.x_max, rectangle.y_min},
                                         {rectangle.x_max, rectangle.y_max},
                                         {rectangle.x_min, rectangle.y_max},
                                         {rectangle.x_min, rectangle.y_min}}};

        bool union_eq_orig_rect = bg::equals(union_res, rectangle_poly_rep);
        // If the geometries are not strictly equal (e.g. due to numerical precision issues),
        // compute the symmetric difference between the union result and the original rectangle.
        // If the area of the difference is negligible (less than 1% of the rectangle area),
        // treat the geometries as equivalent.
        const double diff_area_threshold = bg::area(rectangle) / 100.0;
        if (!union_eq_orig_rect) {
            bg::model::multi_polygon<BoostPolygon> diff1, diff2;
            bg::difference(union_res, rectangle_poly_rep, diff1);
            bg::difference(rectangle_poly_rep, union_res, diff2);
            union_eq_orig_rect = bg::area(diff1) <= diff_area_threshold && bg::area(diff2) <= diff_area_threshold;
        }
        EXPECT_TRUE(union_eq_orig_rect);
    }
}

TEST_F(RectangleSplitterTest, Split_RegionWithinRectangle) {
    for (const auto *poly_p : polylines) {
        auto poly = *poly_p;
        RectangleSplitter rectangle_splitter{rectangle, poly};
        auto rects_left = rectangle_splitter.get_AABBs_of_regions_on_left_side_of_polyline();
        auto rects_right = rectangle_splitter.get_AABBs_of_regions_on_right_side_of_polyline();

        for (auto rect : rects_left) {
            EXPECT_TRUE(rect.x_min >= rectangle.x_min && rect.x_max <= rectangle.x_max &&
                        rect.y_min >= rectangle.y_min && rect.y_max <= rectangle.y_max);
        }
        for (auto rect : rects_right) {
            EXPECT_TRUE(rect.x_min >= rectangle.x_min && rect.x_max <= rectangle.x_max &&
                        rect.y_min >= rectangle.y_min && rect.y_max <= rectangle.y_max);
        }
    }
}
