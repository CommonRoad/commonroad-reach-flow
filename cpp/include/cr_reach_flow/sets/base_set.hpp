#pragma once

#include <utility>

#include "polygon.hpp"

namespace reach_flow::sets {
class BaseSet {
  private:
    std::shared_ptr<Polygon> polygon_lon;
    std::shared_ptr<Polygon> polygon_lat;

    /// Check whether it is necessary to perform a halfspace intersection given current and target bounds.
    /// @param current current bound of the polygon
    /// @param target target bound of the polygon
    /// @param is_max if true, current and target bound are treated as maximal bounds, otherwise as minimal bounds.
    /// @returns true iff the halfspace intersection is necessary.
    [[nodiscard]] static inline bool _is_halfspace_intersection_necessary(double current, double target, bool is_max) {
        return is_max ? target < current : target > current;
    };

  public:
    // Constructors

    BaseSet() = default;

    BaseSet(std::shared_ptr<Polygon> polygon_lon, std::shared_ptr<Polygon> polygon_lat);

    // Getters

    [[nodiscard]] inline std::shared_ptr<Polygon> lon_polygon() const { return polygon_lon; };

    [[nodiscard]] inline std::shared_ptr<Polygon> lat_polygon() const { return polygon_lat; };

    [[nodiscard]] std::tuple<double, double, double, double> position_rectangle() const;

    [[nodiscard]] inline double p_lon_min() const { return polygon_lon->x_min(); }

    [[nodiscard]] inline double p_lon_max() const { return polygon_lon->x_max(); }

    [[nodiscard]] inline double v_lon_min() const { return polygon_lon->y_min(); }

    [[nodiscard]] inline double v_lon_max() const { return polygon_lon->y_max(); }

    [[nodiscard]] inline double p_lat_min() const { return polygon_lat->x_min(); }

    [[nodiscard]] inline double p_lat_max() const { return polygon_lat->x_max(); }

    [[nodiscard]] inline double v_lat_min() const { return polygon_lat->y_min(); }

    [[nodiscard]] inline double v_lat_max() const { return polygon_lat->y_max(); }

    [[nodiscard]] inline bool empty() const { return polygon_lon->empty() || polygon_lat->empty(); }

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
};
} // namespace reach_flow::sets
