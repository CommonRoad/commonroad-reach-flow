#include "cr_reach_flow/collision_checker/conversion.hpp"

#include <Eigen/Dense>

namespace conversion = reach_flow::collision_checker::conversion;
using namespace reach_flow;

std::unique_ptr<collision::RectangleAABB> conversion::rect_to_aabb(const sets::Rectangle &rectangle) {
    auto center = rectangle.center();
    auto length = rectangle.length();
    auto width = rectangle.width();
    return std::make_unique<collision::RectangleAABB>(length / 2, width / 2, Eigen::Vector2d(center.x, center.y));
}

sets::Rectangle conversion::aabb_to_rect(const collision::RectangleAABB &aabb) {
    auto x_min = aabb.center_x() - aabb.r_x();
    auto y_min = aabb.center_y() - aabb.r_y();
    auto x_max = aabb.center_x() + aabb.r_x();
    auto y_max = aabb.center_y() + aabb.r_y();

    return {x_min, y_min, x_max, y_max};
}
