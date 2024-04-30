#pragma once

#include <collision/collision_checker.h>

struct CollisionCheckerWrapper {
    collision::CollisionCheckerPtr inner;
};
