#include "test_partitioned_rectangle.hpp"

#include <boost/geometry/geometries/geometries.hpp>
#include <gmock/gmock.h>

namespace bg = boost::geometry;

// TEST_F(RectanglePolylineIntersectTest, Intersect_StartInside_Throws) {
//     reach_flow::sets::Rectangle rect{0, 0, 1, 1};
//     geometry::EigenPolyline poly = {{0.5, 0.5}, // starts inside the rectangle
//                                     {2, 2}};
//
//     std::vector<std::pair<size_t, size_t>> interior_polylines;
//     std::vector<size_t> t, r, b, l;
//
//     EXPECT_THROW(rect.intersect_with_polyline(poly, interior_polylines, t, r, b, l), std::invalid_argument);
// }
//
// TEST_F(RectanglePolylineIntersectTest, Intersect_EndInside_Throws) {
//     reach_flow::sets::Rectangle rect{0, 0, 1, 1};
//     geometry::EigenPolyline poly = {
//         {2, 2}, {0.5, 0.5} // ends inside the rectangle
//     };
//
//     std::vector<std::pair<size_t, size_t>> interior_polylines;
//     std::vector<size_t> t, r, b, l;
//
//     EXPECT_THROW(rect.intersect_with_polyline(poly, interior_polylines, t, r, b, l), std::invalid_argument);
// }
//
// TEST_F(RectanglePolylineIntersectTest, Intersect_OutputIndicesValidAndOutside) {
//     std::vector<std::pair<size_t, size_t>> interior;
//     std::vector<size_t> t, r, b, l;
//
//     for (const auto *poly_p : polylines) {
//         interior.clear();
//         t.clear();
//         r.clear();
//         b.clear();
//         l.clear();
//
//         auto poly = *poly_p;
//         rectangle.intersect_with_polyline(poly, interior, t, r, b, l);
//
//         for (const auto *intersections : {&t, &r, &b, &l}) {
//             for (auto idx : *intersections) {
//                 EXPECT_LT(idx, poly.size());
//                 EXPECT_FALSE(rectangle.contains_strict(poly[idx]));
//             }
//         }
//     }
// }
//
// TEST_F(RectanglePolylineIntersectTest, Intersect_InteriorPolylineIndexOrder) {
//     std::vector<std::pair<size_t, size_t>> interior;
//     std::vector<size_t> t, r, b, l;
//
//     for (const auto *poly_p : polylines) {
//         interior.clear();
//         t.clear();
//         r.clear();
//         b.clear();
//         l.clear();
//
//         auto poly = *poly_p;
//         rectangle.intersect_with_polyline(poly, interior, t, r, b, l);
//
//         for (auto pair : interior) {
//             EXPECT_LE(pair.first, pair.second);
//         }
//     }
// }
//
// TEST_F(RectanglePolylineIntersectTest, Intersect_IntersectionPointsOnTopEdge) {
//     std::vector<std::pair<size_t, size_t>> interior;
//     std::vector<size_t> t, r, b, l;
//
//     for (const auto *poly_p : polylines) {
//         interior.clear();
//         t.clear();
//         r.clear();
//         b.clear();
//         l.clear();
//
//         auto poly = *poly_p;
//         rectangle.intersect_with_polyline(poly, interior, t, r, b, l);
//
//         for (auto idx : t) {
//             EXPECT_GE(poly[idx].y(), rectangle.y_max);
//             if (idx > 0 && idx < poly.size() - 1) {
//                 EXPECT_TRUE(poly[idx - 1].y() < rectangle.y_max || poly[idx + 1].y() < rectangle.y_max);
//             } else if (idx == 0) {
//                 EXPECT_TRUE(poly[idx + 1].y() < rectangle.y_max);
//             } else { // idx == poly.size() - 1
//                 EXPECT_TRUE(poly[idx - 1].y() < rectangle.y_max);
//             }
//         }
//     }
// }
//
// TEST_F(RectanglePolylineIntersectTest, Intersect_IntersectionPointsOnRightEdge) {
//     std::vector<std::pair<size_t, size_t>> interior;
//     std::vector<size_t> t, r, b, l;
//
//     for (const auto *poly_p : polylines) {
//         interior.clear();
//         t.clear();
//         r.clear();
//         b.clear();
//         l.clear();
//
//         auto poly = *poly_p;
//         rectangle.intersect_with_polyline(poly, interior, t, r, b, l);
//
//         for (auto idx : r) {
//             EXPECT_GE(poly[idx].x(), rectangle.x_max);
//             if (idx > 0 && idx < poly.size() - 1) {
//                 EXPECT_TRUE(poly[idx - 1].x() < rectangle.x_max || poly[idx + 1].x() < rectangle.x_max);
//             } else if (idx == 0) {
//                 EXPECT_TRUE(poly[idx + 1].x() < rectangle.x_max);
//             } else { // idx == poly.size() - 1
//                 EXPECT_TRUE(poly[idx - 1].x() < rectangle.x_max);
//             }
//         }
//     }
// }
//
// TEST_F(RectanglePolylineIntersectTest, Intersect_IntersectionPointsOnBottomEdge) {
//     std::vector<std::pair<size_t, size_t>> interior;
//     std::vector<size_t> t, r, b, l;
//
//     for (const auto *poly_p : polylines) {
//         interior.clear();
//         t.clear();
//         r.clear();
//         b.clear();
//         l.clear();
//
//         auto poly = *poly_p;
//         rectangle.intersect_with_polyline(poly, interior, t, r, b, l);
//
//         for (auto idx : b) {
//             EXPECT_LE(poly[idx].y(), rectangle.y_min);
//             if (idx > 0 && idx < poly.size() - 1) {
//                 EXPECT_TRUE(poly[idx - 1].y() > rectangle.y_min || poly[idx + 1].y() > rectangle.y_min);
//             } else if (idx == 0) {
//                 EXPECT_TRUE(poly[idx + 1].y() > rectangle.y_min);
//             } else { // idx == poly.size() - 1
//                 EXPECT_TRUE(poly[idx - 1].y() > rectangle.y_min);
//             }
//         }
//     }
// }
//
// TEST_F(RectanglePolylineIntersectTest, Intersect_IntersectionPointsOnLeftEdge) {
//     std::vector<std::pair<size_t, size_t>> interior;
//     std::vector<size_t> t, r, b, l;
//
//     for (const auto *poly_p : polylines) {
//         interior.clear();
//         t.clear();
//         r.clear();
//         b.clear();
//         l.clear();
//
//         auto poly = *poly_p;
//         rectangle.intersect_with_polyline(poly, interior, t, r, b, l);
//
//         for (auto idx : l) {
//             EXPECT_LE(poly[idx].x(), rectangle.x_min);
//             if (idx > 0 && idx < poly.size() - 1) {
//                 EXPECT_TRUE(poly[idx - 1].x() > rectangle.x_min || poly[idx + 1].x() > rectangle.x_min);
//             } else if (idx == 0) {
//                 EXPECT_TRUE(poly[idx + 1].x() > rectangle.x_min);
//             } else { // idx == poly.size() - 1
//                 EXPECT_TRUE(poly[idx - 1].x() > rectangle.x_min);
//             }
//         }
//     }
// }
//
// TEST_F(RectanglePolylineIntersectTest, Intersect_InteriorPolylineEndpointsMatchIntersectionPoints) {
//     std::vector<std::pair<size_t, size_t>> interior;
//     std::vector<size_t> t, r, b, l;
//
//     for (const auto *poly_p : polylines) {
//         interior.clear();
//         t.clear();
//         r.clear();
//         b.clear();
//         l.clear();
//
//         auto poly = *poly_p;
//         rectangle.intersect_with_polyline(poly, interior, t, r, b, l);
//
//         std::set<size_t> endpoints;
//         for (auto [fst, snd] : interior) {
//             endpoints.insert(fst);
//             endpoints.insert(snd);
//         }
//
//         std::set<size_t> intersections;
//         intersections.insert(t.begin(), t.end());
//         intersections.insert(r.begin(), r.end());
//         intersections.insert(b.begin(), b.end());
//         intersections.insert(l.begin(), l.end());
//
//         EXPECT_EQ(intersections, endpoints);
//     }
// }
//
// TEST_F(RectanglePolylineIntersectTest, Intersect_IntersectionPointsOnDifferentEdgesDisjoint) {
//     std::vector<std::pair<size_t, size_t>> interior;
//     std::vector<size_t> t, r, b, l;
//
//     for (const auto *poly_p : polylines) {
//         interior.clear();
//         t.clear();
//         r.clear();
//         b.clear();
//         l.clear();
//
//         auto poly = *poly_p;
//         rectangle.intersect_with_polyline(poly, interior, t, r, b, l);
//
//         std::set<size_t> t_set, r_set, b_set, l_set;
//         t_set.insert(t.begin(), t.end());
//         r_set.insert(r.begin(), r.end());
//         b_set.insert(b.begin(), b.end());
//         l_set.insert(l.begin(), l.end());
//
//         auto disjoint = [](const auto &a, const auto &b) {
//             std::vector<size_t> inter;
//             std::set_intersection(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(inter));
//             return inter.empty();
//         };
//         EXPECT_TRUE(disjoint(t_set, r_set));
//         EXPECT_TRUE(disjoint(t_set, b_set));
//         EXPECT_TRUE(disjoint(t_set, l_set));
//         EXPECT_TRUE(disjoint(r_set, b_set));
//         EXPECT_TRUE(disjoint(r_set, l_set));
//         EXPECT_TRUE(disjoint(b_set, l_set));
//     }
// }
//
// TEST_F(RectanglePolylineIntersectTest, Intersect_InteriorPolylineCrossRectangleAndTightApprox) {
//     std::vector<std::pair<size_t, size_t>> interior;
//     std::vector<size_t> t, r, b, l;
//
//     for (const auto *poly_p : polylines) {
//         interior.clear();
//         t.clear();
//         r.clear();
//         b.clear();
//         l.clear();
//
//         auto poly = *poly_p;
//         rectangle.intersect_with_polyline(poly, interior, t, r, b, l);
//
//         for (auto [fst, snd] : interior) {
//             EXPECT_FALSE(rectangle.contains_strict(poly[fst]));
//             EXPECT_TRUE(rectangle.contains_strict(poly[fst + 1]));
//             EXPECT_TRUE(rectangle.contains_strict(poly[snd - 1]));
//             EXPECT_FALSE(rectangle.contains_strict(poly[snd]));
//         }
//     }
// }
//
// TEST_F(RectanglePolylineIntersectTest, Intersect_InteriorPolylinesNotOverlapping) {
//     std::vector<std::pair<size_t, size_t>> interior;
//     std::vector<size_t> t, r, b, l;
//
//     for (const auto *poly_p : polylines) {
//         interior.clear();
//         t.clear();
//         r.clear();
//         b.clear();
//         l.clear();
//
//         auto poly = *poly_p;
//         rectangle.intersect_with_polyline(poly, interior, t, r, b, l);
//
//         for (int i = 0; i < interior.size() - 1; ++i) {
//             EXPECT_TRUE(interior[i].second <= interior[i + 1].first);
//         }
//     }
// }
//
// TEST_F(RectangleSplitWithPolylineTest, Split_StartInside_Throws) {
//     reach_flow::sets::Rectangle rect{0, 0, 1, 1};
//     geometry::EigenPolyline poly = {{0.5, 0.5}, // starts inside the rectangle
//                                     {2, 2}};
//     Eigen::Vector2d p = {2, 3};
//     EXPECT_THROW(rect.split_with_polyline_and_get_regions_on_same_side_of_polyline_as_point(poly, p),
//                  std::invalid_argument);
//     EXPECT_THROW(rect.split_with_polyline_and_get_regions_on_opposite_side_of_polyline_as_point(poly, p),
//                  std::invalid_argument);
// }
//
// TEST_F(RectangleSplitWithPolylineTest, Split_EndInside_Throws) {
//     reach_flow::sets::Rectangle rect{0, 0, 1, 1};
//     geometry::EigenPolyline poly = {
//         {2, 2}, {0.5, 0.5} // ends inside the rectangle
//     };
//
//     Eigen::Vector2d p = {2, 3};
//     EXPECT_THROW(rect.split_with_polyline_and_get_regions_on_same_side_of_polyline_as_point(poly, p),
//                  std::invalid_argument);
//     EXPECT_THROW(rect.split_with_polyline_and_get_regions_on_opposite_side_of_polyline_as_point(poly, p),
//                  std::invalid_argument);
// }
//
// TEST_F(RectangleSplitWithPolylineTest, Split_Union_Eq_Orignal_Rectangle) {
//     Eigen::Vector2d p = {20, 30};
//     for (const auto *poly_p : polylines) {
//         auto rects_same_side =
//             rectangle.split_with_polyline_and_get_regions_on_same_side_of_polyline_as_point(*poly_p, p);
//         auto rects_oppo_side =
//             rectangle.split_with_polyline_and_get_regions_on_opposite_side_of_polyline_as_point(*poly_p, p);
//
//         bg::model::multi_polygon<reach_flow::sets::BoostPolygon> union_res;
//         for (auto rect : rects_same_side) {
//             bg::model::multi_polygon<reach_flow::sets::BoostPolygon> tmp;
//             bg::union_(union_res, rect, tmp);
//             union_res = std::move(tmp);
//         }
//         for (auto rect : rects_oppo_side) {
//             bg::model::multi_polygon<reach_flow::sets::BoostPolygon> tmp;
//             bg::union_(union_res, rect, tmp);
//             union_res = std::move(tmp);
//         }
//         reach_flow::sets::BoostPolygon rectangle_poly_rep{{{rectangle.x_max, rectangle.y_min},
//                                                            {rectangle.x_max, rectangle.y_max},
//                                                            {rectangle.x_min, rectangle.y_max},
//                                                            {rectangle.x_min, rectangle.y_min}}};
//
//         bool union_eq_orig_rect = bg::equals(union_res, rectangle_poly_rep);
//         // If the geometries are not strictly equal (e.g. due to numerical precision issues),
//         // compute the symmetric difference between the union result and the original rectangle.
//         // If the area of the difference is negligible (less than 1% of the rectangle area),
//         // treat the geometries as equivalent.
//         const double diff_area_threshold = bg::area(rectangle) / 100.0;
//         if (!union_eq_orig_rect) {
//             bg::model::multi_polygon<reach_flow::sets::BoostPolygon> diff1, diff2;
//             bg::difference(union_res, rectangle_poly_rep, diff1);
//             bg::difference(rectangle_poly_rep, union_res, diff2);
//             union_eq_orig_rect = bg::area(diff1) <= diff_area_threshold && bg::area(diff2) <= diff_area_threshold;
//         }
//         EXPECT_TRUE(union_eq_orig_rect);
//     }
// }
//
// TEST_F(RectangleSplitWithPolylineTest, Split_RegionWithinRectangle) {
//     Eigen::Vector2d p = {20, 30};
//     for (const auto *poly_p : polylines) {
//         auto rects_same_side =
//             rectangle.split_with_polyline_and_get_regions_on_same_side_of_polyline_as_point(*poly_p, p);
//         auto rects_oppo_side =
//             rectangle.split_with_polyline_and_get_regions_on_opposite_side_of_polyline_as_point(*poly_p, p);
//
//         for (auto rect : rects_same_side) {
//             EXPECT_TRUE(rect.x_min >= rectangle.x_min && rect.x_max <= rectangle.x_max &&
//                         rect.y_min >= rectangle.y_min && rect.y_max <= rectangle.y_max);
//         }
//         for (auto rect : rects_oppo_side) {
//             EXPECT_TRUE(rect.x_min >= rectangle.x_min && rect.x_max <= rectangle.x_max &&
//                         rect.y_min >= rectangle.y_min && rect.y_max <= rectangle.y_max);
//         }
//     }
// }
