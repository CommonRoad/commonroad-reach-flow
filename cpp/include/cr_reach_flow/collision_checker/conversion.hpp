#pragma once

#include "cr_reach_flow/sets/rectangle.hpp"

#include <collision/narrowphase/rectangle_aabb.h>

#include <memory>

namespace reach_flow::collision_checker::conversion {
/**
 * Create an axis-aligned bounding box (AABB) from the given rectangle.
 *
 * @param rectangle The rectangle.
 * @return The AABB.
 */
[[nodiscard]] std::unique_ptr<collision::RectangleAABB> rect_to_aabb(const sets::Rectangle &rectangle);

/**
 * Create a rectangle from the given axis-aligned bounding box (AABB).
 *
 * @param aabb The AABB.
 * @return The rectangle.
 */
[[nodiscard]] sets::Rectangle aabb_to_rect(const collision::RectangleAABB &rectangle);
} // namespace reach_flow::collision_checker::conversion
