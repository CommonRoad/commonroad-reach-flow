#pragma once

#include "cr_reach_flow/layers/repartition/helper/segment_tree.hpp"
#include "cr_reach_flow/sets/rectangle.hpp"

#include <map>
#include <memory>
#include <vector>

namespace reach_flow::layers::repartition::helper {
/// Representation of a vertical line
struct Line {
    double x_pos;
    double y_low;
    double y_high;

    bool operator==(const Line &other) const = default;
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
    // Ordering is important for defaulted operator<=>
    // We want the lexicographic order of (x_pos, type, y_low, y_high)
    double x_pos;
    EventType type;
    double y_low;
    double y_high;

    Event(EventType event_type, double x_pos, double y_low, double y_high);

    auto operator<=>(const Event &other) const = default;
};

class SweepLine {
  private:
    CounterSegmentTree tree_counter;
    ToggleSegmentTree tree_toggle;

    /// Creates a vector of vertical segments from vector of events.
    std::vector<Line> create_vertical_segments_from_events(std::vector<Event> const &vec_events);

    /// Returns a vector of vertical segments with the tree and event.
    std::vector<Line> create_vertical_segments_from_event(Event const &event);

    /// Create a map that maps x to a vector of rectangles whose left edge is aligned with x.
    std::map<double, std::vector<reach_flow::sets::Rectangle>>
    create_x_pos_to_rectangles_map(std::vector<Line> const &segments);

    /// Return a vector of rectangles with possible merging.
    static std::vector<reach_flow::sets::Rectangle> merge_rectangles_with_same_y_position(
        std::map<double, std::vector<reach_flow::sets::Rectangle>> &x_pos_to_rectangles);

    /// Returns true of the two rectangles have the same lateral positions.
    static bool rectangles_have_same_y_position(reach_flow::sets::Rectangle const &rectangle1,
                                                reach_flow::sets::Rectangle const &rectangle2);

  public:
    /// Returns a vector of vertical segments for the input rectangles.
    std::vector<Line>
    obtain_vertical_segments_from_rectangles(std::vector<reach_flow::sets::Rectangle> const &vec_rectangles);

    /// Returns a vector of rectangles from the given vertical segments.
    std::vector<reach_flow::sets::Rectangle>
    create_rectangles_from_vertical_segments(std::vector<Line> const &vec_segments);

    /**
     * Repartition the given rectangles.
     *
     * This operation removes overlap between the rectangles.
     * Moreover, it merges rectangles if possible to minimize their number.
     *
     * @param vec_rectangles The rectangles to repartition.
     * @return The repartitioned rectangles.
     */
    static std::vector<sets::Rectangle> repartition_rectangles(const std::vector<sets::Rectangle> &vec_rectangles);
};
} // namespace reach_flow::layers::repartition::helper
