#pragma once

#include <collision/collision_checker.h>
#include <geometry/curvilinear_coordinate_system.h>

struct CLCSWrapper {
    geometry::CurvilinearCoordinateSystemPtr inner;
};

struct CCWrapper {
    collision::CollisionCheckerPtr inner;
};
