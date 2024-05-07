#include "cr_reach_flow/layers/repartition/helper/sweep_line.hpp"
#include <algorithm>

using namespace reach_flow::layers::repartition::helper;

using Event = SweepLine::Event;
using Line = SweepLine::Line;

SweepLine::Event::Event(EventType event_type, double x_pos, double y_low, double y_high)
    : type(event_type), x_pos(x_pos), y_low(y_low), y_high(y_high) {}

bool SweepLine::Event::operator==(const Event &other) const {
    return this->type == other.type && this->x_pos == other.x_pos && this->y_low == other.y_low &&
           this->y_high == other.y_high;
}

/// *Steps*:
/// 1. create a segment tree with min/max y-position of rectangles
/// 2. create events of line sweeping: left = ENTER, right = EXIT
/// 3. create vertical segments with events
std::vector<Line>
SweepLine::obtain_vertical_segments_from_rectangles(std::vector<reach_flow::sets::Rectangle> const &vec_rectangles) {
    if (vec_rectangles.empty()) {
        return {};
    }

    // Step 1
    auto y_min_rectangles =
        std::ranges::min(vec_rectangles | std::views::transform([](const auto &rectangle) { return rectangle.y_min; }));
    auto y_max_rectangles =
        std::ranges::max(vec_rectangles | std::views::transform([](const auto &rectangle) { return rectangle.y_max; }));
    SweepLine::tree_counter = CounterSegmentTree(y_min_rectangles, y_max_rectangles);

    // Step 2
    auto vec_events = SweepLine::create_events(vec_rectangles);

    // Step 3
    auto vec_segments_vertical = create_vertical_segments_from_events(vec_events);

    return vec_segments_vertical;
}

std::vector<Event> SweepLine::create_events(std::vector<reach_flow::sets::Rectangle> const &vec_rectangles) {
    std::vector<Event> vec_events;
    vec_events.reserve(vec_rectangles.size());

    for (auto const &rectangle : vec_rectangles) {
        vec_events.emplace_back(EventType::ENTER, rectangle.x_min, rectangle.y_min, rectangle.y_max);

        vec_events.emplace_back(EventType::EXIT, rectangle.x_max, rectangle.y_min, rectangle.y_max);
    }

    sort_events(vec_events);

    return vec_events;
}

/// Comparisons are made in sequence on:
/// 1. x-position of rectangles
/// 2. type of the event
/// 3. lower y-position
void SweepLine::sort_events(std::vector<Event> &vec_events) {
    std::sort(vec_events.begin(), vec_events.end(), [](const auto &event_a, const auto &event_b) {
        if (event_a.x_pos < event_b.x_pos) {
            return true;
        }
        if (event_a.x_pos > event_b.x_pos) {
            return false;
        }

        if (event_a.type == EventType::ENTER && event_b.type == EventType::EXIT) {
            return true;
        }
        if (event_a.type == EventType::EXIT && event_b.type == EventType::ENTER) {
            return false;
        }

        if (event_a.y_low < event_b.y_low) {
            return true;
        }
        if (event_a.y_low > event_b.y_low) {
            return false;
        }

        return false;
    });
}

/// For each event, query the tree to get the nonactive intervals, which is the desired vertical segment.
std::vector<Line> SweepLine::create_vertical_segments_from_events(std::vector<Event> const &vec_events) {
    std::vector<Line> vec_segments_vertical;

    for (auto const &event : vec_events) {
        if (event.type == EventType::ENTER) {
            auto vec_segments_from_event = create_vertical_segments_from_event(event);
            vec_segments_vertical.insert(vec_segments_vertical.end(),
                                         std::make_move_iterator(vec_segments_from_event.begin()),
                                         std::make_move_iterator(vec_segments_from_event.end()));

            tree_counter.activate(event.y_low, event.y_high);
        } else {
            tree_counter.deactivate(event.y_low, event.y_high);

            auto vec_segments_from_event = create_vertical_segments_from_event(event);
            vec_segments_vertical.insert(vec_segments_vertical.end(),
                                         std::make_move_iterator(vec_segments_from_event.begin()),
                                         std::make_move_iterator(vec_segments_from_event.end()));
        }
    }
    return vec_segments_vertical;
}

std::vector<Line> SweepLine::create_vertical_segments_from_event(Event const &event) {
    std::vector<Line> vec_segments;

    auto stack_intervals_y = SweepLine::tree_counter.get_stack_of_non_active_intervals(event.y_low, event.y_high);

    while (!stack_intervals_y.empty()) {
        auto p_lat_high = stack_intervals_y.top();
        stack_intervals_y.pop();
        auto p_lat_low = stack_intervals_y.top();
        stack_intervals_y.pop();
        auto p_lon = event.x_pos;

        vec_segments.emplace_back(p_lon, p_lat_low, p_lat_high);
    }

    return vec_segments;
}

/// *Steps*:
/// 1. Create a segment tree with the list of segments.
/// 2. Create a dictionary that maps x to a list of rectangles whose left edge is aligned with x.
/// 3. Merge rectangles that share the same coordinates of of p_lat.
std::vector<reach_flow::sets::Rectangle>
SweepLine::create_rectangles_from_vertical_segments(std::vector<Line> const &vec_segments) {
    // Step 1
    auto [p_lat_min_segments, p_lat_max_segments] = compute_extremum_lateral_positions_of_segments(vec_segments);
    SweepLine::tree_toggle = ToggleSegmentTree(p_lat_min_segments, p_lat_max_segments);

    // Step 2
    auto map_p_lon_to_vec_rectangles = create_p_lon_to_rectangles_map(vec_segments);

    // Step 3
    auto vec_rectangles_final = merge_rectangles_with_same_lateral_coordinates(map_p_lon_to_vec_rectangles);

    return vec_rectangles_final;
}

std::tuple<double, double>
SweepLine::compute_extremum_lateral_positions_of_segments(std::vector<Line> const &vec_segments) {
    auto p_lat_min_segments = std::numeric_limits<double>::infinity();
    auto p_lat_max_segments = -std::numeric_limits<double>::infinity();

    for (auto const &segment : vec_segments) {
        p_lat_min_segments = std::min(p_lat_min_segments, segment.y_low);
        p_lat_max_segments = std::max(p_lat_max_segments, segment.y_high);
    }

    return {p_lat_min_segments, p_lat_max_segments};
}

/// *Steps*:
/// 1. Create a dictionary that maps x to list of tuples of p_lat from segments
/// 2. Iterate through x, retrieve relevant tuples of p_lat and toggle the status of segments between these p_lat
/// in the segment tree. Get intervals of active segments and create rectangles.
std::map<double, std::vector<reach_flow::sets::Rectangle>>
SweepLine::create_p_lon_to_rectangles_map(std::vector<Line> const &vec_segments) {
    if (vec_segments.empty()) {
        return {};
    }

    std::map<double, std::vector<reach_flow::sets::Rectangle>> map_p_lon_to_vec_rectangles;

    // Step 1
    std::map<double, std::vector<std::tuple<double, double>>> map_p_lon_to_vec_tuples_p_lat;
    std::vector<double> vec_p_lon;
    vec_p_lon.reserve(vec_segments.size());

    for (auto const &segment : vec_segments) {
        map_p_lon_to_vec_tuples_p_lat[segment.x_pos].emplace_back(segment.y_low, segment.y_high);
        vec_p_lon.emplace_back(segment.x_pos);
    }
    vec_p_lon.erase(unique(vec_p_lon.begin(), vec_p_lon.end()), vec_p_lon.end());

    // Step 2
    for (size_t i = 0; i < vec_p_lon.size() - 1; ++i) {
        auto p_lon_min = vec_p_lon[i];
        auto p_lon_max = vec_p_lon[i + 1];
        auto vec_tuples_p_lat = map_p_lon_to_vec_tuples_p_lat[p_lon_min];

        for (auto const &[p_lat_min, p_lat_max] : vec_tuples_p_lat) {
            tree_toggle.toggle(p_lat_min, p_lat_max);
        }

        auto stack_intervals_active = tree_toggle.get_stack_of_active_intervals();
        while (!stack_intervals_active.empty()) {
            auto p_lat_max = stack_intervals_active.top();
            stack_intervals_active.pop();
            auto p_lat_min = stack_intervals_active.top();
            stack_intervals_active.pop();

            map_p_lon_to_vec_rectangles[p_lon_min].emplace_back(p_lon_min, p_lat_min, p_lon_max, p_lat_max);
        }
    }

    return map_p_lon_to_vec_rectangles;
}

/// Iterate through pairs of lists of rectangles, if there is a right rectangle with the same lateral coordinates,
/// then do not add to list. Instead, the right rectangle is popped and replaced by the merged one.
std::vector<reach_flow::sets::Rectangle> SweepLine::merge_rectangles_with_same_lateral_coordinates(
    std::map<double, std::vector<reach_flow::sets::Rectangle>> &map_p_lon_to_vec_rectangles) {

    std::vector<reach_flow::sets::Rectangle> vec_rectangles_merged;

    std::vector<double> vec_p_lon;
    vec_p_lon.reserve(map_p_lon_to_vec_rectangles.size());
    for (auto const &[key, val] : map_p_lon_to_vec_rectangles) {
        vec_p_lon.emplace_back(key);
    }

    for (size_t i = 0; i < vec_p_lon.size() - 1; ++i) {
        auto p_lon_left = vec_p_lon[i];
        auto p_lon_right = vec_p_lon[i + 1];

        auto &vec_rectangles_left = map_p_lon_to_vec_rectangles[p_lon_left];
        auto &vec_rectangles_right = map_p_lon_to_vec_rectangles[p_lon_right];

        for (auto const &rectangle_left : vec_rectangles_left) {
            auto add_to_list = true;

            for (auto const &rectangle_right : vec_rectangles_right) {
                if (rectangles_have_same_p_lat(rectangle_left, rectangle_right) &&
                    rectangle_left.x_max >= rectangle_right.x_min) {
                    auto it_end =
                        std::remove(vec_rectangles_right.begin(), vec_rectangles_right.end(), rectangle_right);
                    vec_rectangles_right.erase(it_end, vec_rectangles_right.end());

                    vec_rectangles_right.emplace_back(rectangle_left.x_min, rectangle_left.y_min, rectangle_right.x_max,
                                                      rectangle_left.y_max);
                    add_to_list = false;
                    break;
                }
            }

            if (add_to_list) {
                vec_rectangles_merged.emplace_back(rectangle_left);
            }
        }
    }
    // add rectangles from the last vector into final vector
    for (auto const &rectangle : map_p_lon_to_vec_rectangles[vec_p_lon.back()]) {
        vec_rectangles_merged.emplace_back(rectangle);
    }

    return vec_rectangles_merged;
}

bool SweepLine::rectangles_have_same_p_lat(reach_flow::sets::Rectangle const &rectangle1,
                                           reach_flow::sets::Rectangle const &rectangle2) {
    return rectangle1.y_min == rectangle2.y_min && rectangle1.y_max == rectangle2.y_max;
}
