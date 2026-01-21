#pragma once

#include "cr_reach_flow/sets/rectangle_splitter.hpp"

#include <gtest/gtest.h>

// in order to test private methods of RectangleSplitter, this class has to be placed in the same namespace
namespace reach_flow::sets::rectangle_splitter {

class RectangleSplitterTest : public testing::Test {
  protected:
    const Rectangle rectangle{.x_min = 0, .y_min = 0, .x_max = 5, .y_max = 10};
    const geometry::EigenPolyline polyline_horizontal = {{0, 5}, {2, 5}, {4, 5}, {8, 5}};
    const geometry::EigenPolyline polyline_vertical = {{3, 0}, {3, 2}, {3, 5}, {3, 8}, {3, 10}};
    const geometry::EigenPolyline polyline_diagonal = {{0, 0}, {1, 2}, {2, 4}, {3, 6}, {4, 8}, {6, 12}};
    const geometry::EigenPolyline polyline_shared_vertex = {{-1, 3}, {0, 2}, {1, 1},
                                                            {2, 0}, // this vertex is shared by two interior_polylines
                                                            {3, 1},  {4, 2}, {5, 3}};
    const geometry::EigenPolyline polyline_complex = {
        {-0.5, 0.35}, {0, 0.5},   {0.5, 0.58}, {1, 0.75},    {1.5, 0.8},  {2, 0.9},    {2.5, 0.92},
        {3, 1.1},     {3.5, 1.2}, {4, 1.4},    {4.5, 1.5},   {5, 1.6},    {5.5, 1.7},  {5.7, 2.1},
        {5.4, 2.9},   {4.8, 3.3}, {4.2, 3.75}, {4.15, 4.22}, {4.4, 4.8},  {4.7, 5.3},  {4.85, 5.82},
        {5, 6.3},     {5.5, 8.6}, {5.6, 9},    {5.5, 9.9},   {4.8, 10.3}, {3.8, 10.3}, {3.3, 9.5},
        {2.7, 8.5},   {2, 7.5},   {1.2, 6.4},  {0.25, 5.8},  {-0.3, 5.6}};
    const geometry::EigenPolyline *polylines[5] = {&polyline_horizontal, &polyline_vertical, &polyline_diagonal,
                                                   &polyline_shared_vertex, &polyline_complex};
};
} // namespace reach_flow::sets::rectangle_splitter
