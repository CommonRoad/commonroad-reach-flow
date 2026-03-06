#pragma once

#include "cr_reach_flow/sets/polygon.hpp"
#include "cr_reach_flow/sets/rectangle.hpp"

namespace bg = boost::geometry;

namespace reach_flow::sets {
class BaseSet {
  private:
    ReachPolygon polygon_lon;
    ReachPolygon polygon_lat;

    /// Check whether it is necessary to perform a halfspace intersection given current and target bounds.
    /// @param current current bound of the polygon
    /// @param target target bound of the polygon
    /// @param is_max if true, current and target bound are treated as maximal bounds, otherwise as minimal bounds.
    /// @returns true iff the halfspace intersection is necessary.
    [[nodiscard]] static bool _is_halfspace_intersection_necessary(double current, double target, bool is_max) {
        return is_max ? target < current : target > current;
    };

  public:
    // Constructors

    BaseSet() = default;

    BaseSet(ReachPolygon polygon_lon, ReachPolygon polygon_lat);

    /**
     * Compute the convex union (union then convex hull) of the given base sets.
     *
     * @param sets The base sets to unify.
     * @return The base set representing the convex union of the given base sets.
     */
    static BaseSet convex_union(std::vector<BaseSet> sets);

    /**
     * Check whether this base set is approximately equal to another base set.
     *
     * Will modify the base sets by sorting the vertices of their polygons before comparing them.
     *
     * @param other The other base set.
     * @param epsilon The maximum distance between corresponding vertices.
     * @return True iff the base sets are approximately equal.
     */
    bool approx_equal(const BaseSet &other, double epsilon = 1e-6) const;

    /**
     * Check whether the base set intersects with another base set.
     *
     * @param other The other base set.
     * @return True iff the base sets intersect.
     */
    bool intersects(const BaseSet &other) const;

    /**
     * Check whether the interiors of the base set intersects with the interior of another base set.
     *
     * In contrast to intersects, this method returns false if the base sets only share a boundary.
     * In other words, the 4D-volume of the intersection must be greater than zero.
     *
     * @param other The other base set.
     * @return True iff the interiors of the base sets intersect.
     */
    bool interior_intersects(const BaseSet &other) const;

    /**
     * Check whether the base set fully contains the given base set.
     *
     * @param other The other base set.
     * @return True iff the base set fully contains the other base set.
     */
    bool contains(const BaseSet &other) const;

    /**
     * Check whether the base set contains the given point.
     *
     * @param p_lon The longitudinal position of the point.
     * @param p_lat The lateral position of the point.
     * @param v_lon The longitudinal velocity of the point.
     * @param v_lat The lateral velocity of the point.
     * @return True iff the base set contains the point.
     */
    bool contains(double p_lon, double p_lat, double v_lon, double v_lat) const;

    /**
     * Check whether the base set contains the given point.
     *
     * @param point The point as tuple (p_lon, p_lat, v_lon, v_lat).
     * @return True iff the base set contains the point.
     */
    bool contains(const std::tuple<double, double, double, double> &point) const {
        const auto &[p_lon, p_lat, v_lon, v_lat] = point;
        return contains(p_lon, p_lat, v_lon, v_lat);
    }

    // Getters

    [[nodiscard]] ReachPolygon &lon_polygon() { return polygon_lon; };

    [[nodiscard]] const ReachPolygon &lon_polygon() const { return polygon_lon; };

    [[nodiscard]] ReachPolygon &lat_polygon() { return polygon_lat; };

    [[nodiscard]] const ReachPolygon &lat_polygon() const { return polygon_lat; };

    [[nodiscard]] Rectangle position_rectangle() const;

    [[nodiscard]] double p_lon_min() const { return polygon_lon.x_min(); }

    [[nodiscard]] double p_lon_max() const { return polygon_lon.x_max(); }

    [[nodiscard]] double v_lon_min() const { return polygon_lon.y_min(); }

    [[nodiscard]] double v_lon_max() const { return polygon_lon.y_max(); }

    [[nodiscard]] double p_lat_min() const { return polygon_lat.x_min(); }

    [[nodiscard]] double p_lat_max() const { return polygon_lat.x_max(); }

    [[nodiscard]] double v_lat_min() const { return polygon_lat.y_min(); }

    [[nodiscard]] double v_lat_max() const { return polygon_lat.y_max(); }

    [[nodiscard]] bool empty() const { return polygon_lon.empty() || polygon_lat.empty(); }

    // Clamps in longitudinal direction

    void clamp_p_lon_min(double min_value);

    void clamp_p_lon_max(double max_value);

    void clamp_v_lon_min(double min_value);

    void clamp_v_lon_max(double max_value);

    // Clamps in lateral direction

    void clamp_p_lat_min(double min_value);

    void clamp_p_lat_max(double max_value);

    void clamp_v_lat_min(double min_value);

    void clamp_v_lat_max(double max_value);

    // Clamp position box

    void clamp_to_inside_of_box(bg::model::box<bg::model::d2::point_xy<double>> box);

    [[nodiscard]] static std::vector<BaseSet>
    clamp_to_outside_of_box(BaseSet base_set, bg::model::box<bg::model::d2::point_xy<double>> box);

    std::vector<BaseSet> clamp_to_inside_of_rectangles(const std::vector<Rectangle> &rects);
};
} // namespace reach_flow::sets
