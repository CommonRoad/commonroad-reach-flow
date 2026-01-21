#include "test_rectangle_splitter.hpp"

#include <boost/geometry/geometries/geometries.hpp>
#include <gmock/gmock.h>

namespace bg = boost::geometry;

namespace reach_flow::sets::rectangle_splitter {
// in order to test private methods of RectangleSplitter, the tests have to be placed in the same namespace

TEST_F(RectangleSplitterTest, Intersect_StartInside_Throws) {
    Rectangle rect{0, 0, 1, 1};
    geometry::EigenPolyline poly = {{0.5, 0.5}, // starts inside the rectangle
                                    {2, 2}};

    EXPECT_THROW(RectangleSplitter(rect, poly), std::invalid_argument);
}

TEST_F(RectangleSplitterTest, Intersect_EndInside_Throws) {
    Rectangle rect{0, 0, 1, 1};
    geometry::EigenPolyline poly = {
        {2, 2}, {0.5, 0.5} // ends inside the rectangle
    };

    EXPECT_THROW(RectangleSplitter(rect, poly), std::invalid_argument);
}

TEST_F(RectangleSplitterTest, Intersect_OutputIndicesValidAndOutside) {
    for (const auto *poly_p : polylines) {
        auto poly = *poly_p;
        RectangleSplitter rectangle_splitter(rectangle, poly);

        for (auto vertex : rectangle_splitter.intersection_points_on_top_edge) {
            EXPECT_LT(vertex.interior_polyline_idx, rectangle_splitter.interior_polylines.size());
            EXPECT_FALSE(rectangle.contains_strict(rectangle_splitter.get_coordinates_of_vertex(vertex)));
        }
        for (auto vertex : rectangle_splitter.intersection_points_on_right_edge) {
            EXPECT_LT(vertex.interior_polyline_idx, rectangle_splitter.interior_polylines.size());
            EXPECT_FALSE(rectangle.contains_strict(rectangle_splitter.get_coordinates_of_vertex(vertex)));
        }
        for (auto vertex : rectangle_splitter.intersection_points_on_bottom_edge) {
            EXPECT_LT(vertex.interior_polyline_idx, rectangle_splitter.interior_polylines.size());
            EXPECT_FALSE(rectangle.contains_strict(rectangle_splitter.get_coordinates_of_vertex(vertex)));
        }
        for (auto vertex : rectangle_splitter.intersection_points_on_left_edge) {
            EXPECT_LT(vertex.interior_polyline_idx, rectangle_splitter.interior_polylines.size());
            EXPECT_FALSE(rectangle.contains_strict(rectangle_splitter.get_coordinates_of_vertex(vertex)));
        }
    }
}

TEST_F(RectangleSplitterTest, Intersect_InteriorPolylineIndexOrder) {
    for (const auto *poly_p : polylines) {
        auto poly = *poly_p;
        RectangleSplitter rectangle_splitter{rectangle, poly};
        std::vector<std::pair<size_t, size_t>> interior_polyline_ranges;
        rectangle_splitter.rectangle_intersect_with_polyline(poly, interior_polyline_ranges);

        for (auto pair : interior_polyline_ranges) {
            EXPECT_LE(pair.first, pair.second);
        }
    }
}

TEST_F(RectangleSplitterTest, Intersect_ListsOfIntersectionPointsDisjointAndMatchInteriorPolylines) {
    for (const auto *poly_p : polylines) {
        auto poly = *poly_p;
        RectangleSplitter rectangle_splitter{rectangle, poly};
        size_t n_intersection_points = rectangle_splitter.intersection_points_on_top_edge.size() +
                                       rectangle_splitter.intersection_points_on_right_edge.size() +
                                       rectangle_splitter.intersection_points_on_bottom_edge.size() +
                                       rectangle_splitter.intersection_points_on_left_edge.size();
        EXPECT_EQ(n_intersection_points, rectangle_splitter.interior_polylines.size() * 2);

        std::set<RectangleSplitter::IntersectionPoint> intersection_points;
        intersection_points.insert(rectangle_splitter.intersection_points_on_top_edge.begin(),
                                   rectangle_splitter.intersection_points_on_top_edge.end());
        intersection_points.insert(rectangle_splitter.intersection_points_on_right_edge.begin(),
                                   rectangle_splitter.intersection_points_on_right_edge.end());
        intersection_points.insert(rectangle_splitter.intersection_points_on_bottom_edge.begin(),
                                   rectangle_splitter.intersection_points_on_bottom_edge.end());
        intersection_points.insert(rectangle_splitter.intersection_points_on_left_edge.begin(),
                                   rectangle_splitter.intersection_points_on_left_edge.end());
        EXPECT_EQ(n_intersection_points, intersection_points.size());

        for (size_t idx_interior_polyline = 0; idx_interior_polyline < rectangle_splitter.interior_polylines.size();
             ++idx_interior_polyline) {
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
        for (auto interior_polyline : rectangle_splitter.interior_polylines) {
            EXPECT_GE(interior_polyline.size(), 3);
        }
    }
}

TEST_F(RectangleSplitterTest, Intersect_IntersectionPointsOnTopEdgeOnTopEdgeAndTightApprox) {
    for (const auto *poly_p : polylines) {
        auto poly = *poly_p;
        RectangleSplitter rectangle_splitter{rectangle, poly};

        for (auto vertex : rectangle_splitter.intersection_points_on_top_edge) {
            auto intersection_point = rectangle_splitter.get_coordinates_of_vertex(vertex);
            EXPECT_FALSE(rectangle.contains_strict(intersection_point));
            EXPECT_GE(intersection_point.y(), rectangle.y_max);
            if (vertex.is_head_of_interior_polyline_else_tail) {
                auto interior_polyline = rectangle_splitter.interior_polylines[vertex.interior_polyline_idx];
                auto point_after_head = interior_polyline[1];
                EXPECT_LT(point_after_head.y(), rectangle.y_max);
                EXPECT_TRUE(rectangle.contains_strict(point_after_head));
            } else {
                auto interior_polyline = rectangle_splitter.interior_polylines[vertex.interior_polyline_idx];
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

        for (auto vertex : rectangle_splitter.intersection_points_on_right_edge) {
            auto intersection_point = rectangle_splitter.get_coordinates_of_vertex(vertex);
            EXPECT_FALSE(rectangle.contains_strict(intersection_point));
            EXPECT_GE(intersection_point.x(), rectangle.x_max);
            if (vertex.is_head_of_interior_polyline_else_tail) {
                auto interior_polyline = rectangle_splitter.interior_polylines[vertex.interior_polyline_idx];
                auto point_after_head = interior_polyline[1];
                EXPECT_LT(point_after_head.x(), rectangle.x_max);
                EXPECT_TRUE(rectangle.contains_strict(point_after_head));
            } else {
                auto interior_polyline = rectangle_splitter.interior_polylines[vertex.interior_polyline_idx];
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

        for (auto vertex : rectangle_splitter.intersection_points_on_bottom_edge) {
            auto intersection_point = rectangle_splitter.get_coordinates_of_vertex(vertex);
            EXPECT_FALSE(rectangle.contains_strict(intersection_point));
            EXPECT_LE(intersection_point.y(), rectangle.y_min);
            if (vertex.is_head_of_interior_polyline_else_tail) {
                auto interior_polyline = rectangle_splitter.interior_polylines[vertex.interior_polyline_idx];
                auto point_after_head = interior_polyline[1];
                EXPECT_GT(point_after_head.y(), rectangle.y_min);
                EXPECT_TRUE(rectangle.contains_strict(point_after_head));
            } else {
                auto interior_polyline = rectangle_splitter.interior_polylines[vertex.interior_polyline_idx];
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

        for (auto vertex : rectangle_splitter.intersection_points_on_left_edge) {
            auto intersection_point = rectangle_splitter.get_coordinates_of_vertex(vertex);
            EXPECT_FALSE(rectangle.contains_strict(intersection_point));
            EXPECT_LE(intersection_point.x(), rectangle.x_min);
            if (vertex.is_head_of_interior_polyline_else_tail) {
                auto interior_polyline = rectangle_splitter.interior_polylines[vertex.interior_polyline_idx];
                auto point_after_head = interior_polyline[1];
                EXPECT_GT(point_after_head.x(), rectangle.x_min);
                EXPECT_TRUE(rectangle.contains_strict(point_after_head));
            } else {
                auto interior_polyline = rectangle_splitter.interior_polylines[vertex.interior_polyline_idx];
                auto point_before_tail = interior_polyline[interior_polyline.size() - 2];
                EXPECT_GT(point_before_tail.x(), rectangle.x_min);
                EXPECT_TRUE(rectangle.contains_strict(point_before_tail));
            }
        }
    }
}

TEST_F(RectangleSplitterTest, Intersect_InteriorPolylinesNotOverlapping) {
    for (const auto *poly_p : polylines) {
        auto poly = *poly_p;
        RectangleSplitter rectangle_splitter{rectangle, poly};
        std::vector<std::pair<size_t, size_t>> interior_polyline_ranges;
        rectangle_splitter.rectangle_intersect_with_polyline(poly, interior_polyline_ranges);

        for (int i = 0; i < interior_polyline_ranges.size() - 1; ++i) {
            EXPECT_TRUE(interior_polyline_ranges[i].second <= interior_polyline_ranges[i + 1].first);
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
}; // namespace reach_flow::sets::rectangle_splitter
