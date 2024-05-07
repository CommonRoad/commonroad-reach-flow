#pragma once

#include "cr_reach_flow/layers/repartition/helper/segment_tree.hpp"
#include "cr_reach_flow/sets/rectangle.hpp"

#include <map>
#include <memory>
#include <vector>

namespace reach_flow::layers::repartition::helper {
struct SweepLine {
    /// Representation of a vertical line
    struct Line {
        double x_pos;
        double y_low;
        double y_high;
    };

    /// Possible types of events in the sweep line algorithm.
    enum class EventType : uint8_t {
        /// Entering (left edge)
        ENTER,
        /// Exiting (right edge)
        EXIT
    };

    /// Event in the sweep line algorithm.
    /// It is assumed that the line is swept from left to right. The left edge of a rectangle is typed 'ENTER',
    /// and the right edge 'EXIT'.
    struct Event {
        EventType type;
        double x_pos;
        double y_low;
        double y_high;

        Event(EventType event_type, double x_pos, double y_low, double y_high);

        bool operator==(Event const &other) const;
    };

    inline static CounterSegmentTree tree_counter = CounterSegmentTree();
    inline static ToggleSegmentTree tree_toggle = ToggleSegmentTree();

    /// Returns a vector of vertical segments for the input rectangles.
    static std::vector<Line>
    obtain_vertical_segments_from_rectangles(std::vector<reach_flow::sets::Rectangle> const &vec_rectangles);

    /// Creates a vector of sorted events with the given vector of rectangles.
    static std::vector<Event> create_events(std::vector<reach_flow::sets::Rectangle> const &vec_rectangles);

    /// Sorts events.
    static void sort_events(std::vector<Event> &vec_events);

    /// Creates a vector of vertical segments from vector of events.
    static std::vector<Line> create_vertical_segments_from_events(std::vector<Event> const &vec_events);

    /// Returns a vector of vertical segments with the tree and event.
    static std::vector<Line> create_vertical_segments_from_event(Event const &event);

    /// Returns a vector of rectangles from the given vertical segments.
    static std::vector<reach_flow::sets::Rectangle>
    create_rectangles_from_vertical_segments(std::vector<Line> const &vec_rectangles);

    /// Computes the extremum lateral positions of a vector of segments.
    static std::tuple<double, double>
    compute_extremum_lateral_positions_of_segments(std::vector<Line> const &vec_segments);

    /// Create a map that maps x to a vector of rectangles whose left edge is aligned with x.
    static std::map<double, std::vector<reach_flow::sets::Rectangle>>
    create_p_lon_to_rectangles_map(std::vector<Line> const &vec_segments);

    /// Return a vector of rectangles with possible merging.
    static std::vector<reach_flow::sets::Rectangle> merge_rectangles_with_same_lateral_coordinates(
        std::map<double, std::vector<reach_flow::sets::Rectangle>> &map_p_lon_to_vec_rectangles);

    /// Returns true of the two rectangles have the same lateral positions.
    static bool rectangles_have_same_p_lat(reach_flow::sets::Rectangle const &rectangle1,
                                           reach_flow::sets::Rectangle const &rectangle2);
};
} // namespace reach_flow::layers::repartition::helper
