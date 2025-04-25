#pragma once

#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/model_checking/finite_automaton.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include "cr_reach_flow/driving_corridor/driving_corridor.hpp"
#include "cr_reach_flow/driving_corridor/driving_corridor_extractor.hpp"
#include "cr_reach_flow/executors/tracks_parents.hpp"
#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"
#include "cr_reach_flow/nodes/base_set_represented.hpp"

#include <cmath>
#include <iostream>
#include <map>
#include <ranges>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <chrono>

namespace reach_flow::executors {

template <typename T> class HeuristicComputation {
  private:
    double initial_velocity;   // To store initial velocity for velocity utility calculation
    double initial_position_x; // To store initial x poistion for position utility calculation

    std::vector<std::string> lex_ordering = {"min_violation", "time_step", "area",
                                             "velocity",      "position",  "reference_path"};

    using Vertex = reach_flow::reach_graph::ReachGraph<T>::Vertex;

    using State = std::vector<unsigned int>;

    /**
     * Compute the area utilities of the connected components of the reachability graph at the given time step.
     *
     * @param conn_comps The set of connected components at a given time step.
     * @param reach_nodes The set of reach nodes at a given time step.
     * @param vertices The set of vertices at a given time step.
     * @return Vector ordered connected components based on the area utility.
     *
     */
    std::vector<std::pair<std::unordered_set<Vertex>, double>>
    compute_area_utilities(const auto &conn_comps, const auto &reach_nodes, const auto &vertices);

    /**
     * Compute the velocity utilities of the connected components of the reachability graph at the given time step.
     *
     * @param conn_comps The set of connected components at a given time step.
     * @param reach_nodes The set of reach nodes at a given time step.
     * @param vertices The set of vertices at a given time step.
     * @param time_step The time step.
     * @param dt The time step size.
     * @param a_lon_max The maximal longitudinal acceleration.
     * @return Vector ordered connected components based on the velocity utility.
     *
     */
    std::vector<std::pair<std::unordered_set<Vertex>, double>>
    compute_velocity_utilities(const auto &conn_comps, const auto &reach_nodes, const auto &vertices, int time_step,
                               double dt, double a_lon_max);

    /**
     * Compute the position utilities of the connected components of the reachability graph at the given time step.
     *
     * @param conn_comps The set of connected components at a given time step.
     * @param reach_nodes The set of reach nodes at a given time step.
     * @param vertices The set of vertices at a given time step.
     * @param time_step The time step.
     * @param dt The time step size.
     * @param a_lon_max The maximal longitudinal acceleration.
     * @return Vector ordered connected components based on the position utility.
     *
     */
    std::vector<std::pair<std::unordered_set<Vertex>, double>>
    compute_position_utilities(const auto &conn_comps, const auto &reach_nodes, const auto &vertices, int time_step,
                               double dt, double a_lon_max);
    /**
     * Compute the number of trap counts for each vertex of the reachability graph at the given time step.
     *
     * @param reach_graph The reachability graph.
     * @param conn_comps The set of connected components at a given time step.
     * @param vertices The set of vertices at a given time step.
     * @param automaton The specification automaton.
     * @return Vector of pair vertices with its respective trap counts.
     *
     */
    std::vector<std::pair<Vertex, int>>
    compute_trap_counts(const reach_flow::reach_graph::ReachGraph<T> &reach_graph, const auto &conn_comps,
                        const auto &vertices, const reach_flow::model_checking::FiniteAutomaton &automaton);

  public:
    /**
     * Initialize the initial_velocity and initial longitudinal acceleration
     *
     * @param initial_velocity The initial velocity of the ego vehicle.
     * @param initial_position_x The initial longitudinal position of the ego vehicle.
     *
     */
    HeuristicComputation(double initial_velocity, double initial_position_x)
        : initial_velocity(initial_velocity), initial_position_x(initial_position_x) {}

    /**
     * Compute all the utilities of the connected components of the reachability graph at the given time step.
     *
     * @param reach_graph The reachability graph.
     * @param time_step The time step.
     * @param dt The time step size.
     * @param a_lon_max The maximal longitudinal acceleration.
     * @param automaton The specification automaton.
     * @return Vector ordered connected components based on minimum violation of traffic rules and
     *   the drivability heuristics.
     *
     */
    // std::pair<std::vector<std::pair<std::unordered_set<Vertex>, int>>,
    // std::unordered_map<std::string, std::pair<std::vector<std::pair<std::unordered_set<Vertex>, double>>, double>>
    // compute_utilities(const reach_flow::reach_graph::ReachGraph<T> &reach_graph, int time_step, double dt,
    //                   double a_lon_max, const reach_flow::model_checking::FiniteAutomaton &automaton);
    std::pair<
        std::vector<std::pair<std::unordered_set<Vertex>, int>>,
        std::unordered_map<std::string, std::pair<std::vector<std::pair<std::unordered_set<Vertex>, double>>, double>>>
    compute_utilities(const reach_flow::reach_graph::ReachGraph<T> &reach_graph, int time_step, double dt,
                      double a_lon_max, const reach_flow::model_checking::FiniteAutomaton &automaton);

    /**
     * Compute all the drivability utilities of the connected components of the reachability graph at the given time
     * step.
     *
     * @param reach_graph The reachability graph.
     * @param time_step The time step.
     * @param dt The time step size.
     * @param a_lon_max The maximal longitudinal acceleration.
     * @return Vector ordered connected components based on the drivability heuristics.
     *
     */
    std::pair<
        std::vector<std::pair<std::unordered_set<Vertex>, double>>,
        std::unordered_map<std::string, std::pair<std::vector<std::pair<std::unordered_set<Vertex>, double>>, double>>>
    compute_drivability_utilities(
        const reach_flow::reach_graph::ReachGraph<T> &reach_graph, int time_step, double dt, double a_lon_max,
        std::unordered_map<std::string, std::pair<std::vector<std::pair<std::unordered_set<Vertex>, double>>, double>>
            heuristics_time = {});
};

template <typename T>
std::pair<std::vector<std::pair<std::unordered_set<typename HeuristicComputation<T>::Vertex>, int>>,
          std::unordered_map<
              std::string,
              std::pair<std::vector<std::pair<std::unordered_set<typename HeuristicComputation<T>::Vertex>, double>>,
                        double>>>
HeuristicComputation<T>::compute_utilities(const reach_flow::reach_graph::ReachGraph<T> &reach_graph, int time_step,
                                           double dt, double a_lon_max,
                                           const reach_flow::model_checking::FiniteAutomaton &automaton) {

    std::vector<std::pair<Vertex, int>> trap_counts;
    std::vector<std::pair<std::unordered_set<Vertex>, int>> min_violation_utility;
    std::vector<std::pair<std::unordered_set<Vertex>, double>> drivability_utility;

    std::unordered_map<std::string, std::pair<std::vector<std::pair<std::unordered_set<Vertex>, double>>, double>>
        heuristics_time;

    // Compute connected components on drivable area rectangles
    const std::vector<Vertex> &vertices = reach_graph.get_vertices_at_step(time_step);
    auto reach_nodes_ =
        vertices | std::views::transform([&reach_graph](const auto &vertex) { return reach_graph[vertex].second; });
    std::vector<std::shared_ptr<T>> reach_nodes{reach_nodes_.begin(), reach_nodes_.end()};
    auto conn_comps = driving_corridor::ConnectedComponentExtractor<T>::connected_components_by_annotation(reach_nodes);

    // Compute Minimum violation of traffic rules heuristic
    auto tic = std::chrono::high_resolution_clock::now();
    trap_counts = compute_trap_counts(reach_graph, conn_comps, vertices, automaton);

    // group the vertices based on their respective conn_comps and assign a trap count from its set of vertices.
    std::vector<std::unordered_set<Vertex>> component_vertices_list;

    for (const auto &comp : conn_comps) {
        std::unordered_set<Vertex> comp_vertices;
        int tc = 0;
        for (const auto &idx : comp) {
            auto vertex = vertices.at(idx);
            comp_vertices.insert(vertex);
            auto it = std::find_if(trap_counts.begin(), trap_counts.end(),
                                   [&vertex](const auto &pair) { return pair.first == vertex; });
            if (it != trap_counts.end()) {
                tc += it->second;
            }
        }
        min_violation_utility.emplace_back(comp_vertices, tc);
    }
    auto toc = std::chrono::high_resolution_clock::now();
    auto tictoc = (std::chrono::duration<double>(toc - tic)).count();
    // Convert int to double
    std::vector<std::pair<std::unordered_set<Vertex>, double>> min_violation_utility_double;
    for (const auto &entry : min_violation_utility) {
        min_violation_utility_double.emplace_back(entry.first, static_cast<double>(entry.second));
    }
    heuristics_time["Minimum_Violation"] = std::make_pair(min_violation_utility_double, tictoc);

    // Compute drivability heuristic
    tic = std::chrono::high_resolution_clock::now();
    auto drivability_utility_values =
        compute_drivability_utilities(reach_graph, time_step, dt, a_lon_max, heuristics_time);
    toc = std::chrono::high_resolution_clock::now();
    drivability_utility = drivability_utility_values.first;
    for (const auto &pair : drivability_utility) {
        std::cout << "D{ {";
        for (const auto &vertex : pair.first) {
            std::cout << vertex << " ";
        }
        std::cout << "}, " << pair.second << " }\n";
    }
    heuristics_time = drivability_utility_values.second;

    tictoc = (std::chrono::duration<double>(toc - tic)).count();
    heuristics_time["Drivability_Utilities"] = std::make_pair(drivability_utility, tictoc);

    // Combine the vectors into a vector of tuples
    std::vector<std::tuple<std::unordered_set<Vertex>, int, double>> combined_utility;
    for (size_t i = 0; i < min_violation_utility.size(); ++i) {
        combined_utility.emplace_back(min_violation_utility[i].first, min_violation_utility[i].second,
                                      drivability_utility[i].second);
    }

    // Sort the combined vector lexicographically
    std::sort(combined_utility.begin(), combined_utility.end(), [](const auto &lhs, const auto &rhs) {
        // Lexicographical comparison by area, then velocity
        if (std::get<1>(lhs) != std::get<1>(rhs)) {
            return std::get<1>(lhs) < std::get<1>(rhs); // Compare trap_count ascending
        }
        return std::get<2>(lhs) > std::get<2>(rhs); // Compare drivability_utility's double descending
    });

    // Split the sorted tuples back into the original vectors
    for (size_t i = 0; i < combined_utility.size(); ++i) {
        min_violation_utility[i].first = std::get<0>(combined_utility[i]);
        min_violation_utility[i].second = std::get<1>(combined_utility[i]);
    }

    return std::make_pair(min_violation_utility, heuristics_time);
}

template <typename T>
std::pair<std::vector<std::pair<std::unordered_set<typename HeuristicComputation<T>::Vertex>, double>>,
          std::unordered_map<
              std::string,
              std::pair<std::vector<std::pair<std::unordered_set<typename HeuristicComputation<T>::Vertex>, double>>,
                        double>>>
HeuristicComputation<T>::compute_drivability_utilities(
    const reach_flow::reach_graph::ReachGraph<T> &reach_graph, int time_step, double dt, double a_lon_max,
    std::unordered_map<
        std::string,
        std::pair<std::vector<std::pair<std::unordered_set<typename HeuristicComputation<T>::Vertex>, double>>, double>>
        heuristics_time) {

    // Compute connected components on drivable area rectangles
    const std::vector<Vertex> &vertices = reach_graph.get_vertices_at_step(time_step);
    auto reach_nodes_ =
        vertices | std::views::transform([&reach_graph](const auto &vertex) { return reach_graph[vertex].second; });
    std::vector<std::shared_ptr<T>> reach_nodes{reach_nodes_.begin(), reach_nodes_.end()};
    auto conn_comps = driving_corridor::ConnectedComponentExtractor<T>::connected_components_by_annotation(reach_nodes);

    std::vector<std::pair<std::unordered_set<Vertex>, double>> area_utility;
    std::vector<std::pair<std::unordered_set<Vertex>, double>> velocity_utility;
    std::vector<std::pair<std::unordered_set<Vertex>, double>> position_utility;
    std::vector<std::pair<std::unordered_set<Vertex>, double>> drivability_utility;

    // std::unordered_map<std::string, double> heuristics_time;

    // Iterate and call each function based on the vector order
    for (const auto &func_name : lex_ordering) {
        if (func_name == "area") {
            auto tic = std::chrono::high_resolution_clock::now();
            area_utility = compute_area_utilities(conn_comps, reach_nodes, vertices);
            auto toc = std::chrono::high_resolution_clock::now();
            for (const auto &pair : area_utility) {
                std::cout << "{ {";
                for (const auto &vertex : pair.first) {
                    std::cout << vertex << " ";
                }
                std::cout << "}, " << pair.second << " }\n";
            }
            auto tictoc = (std::chrono::duration<double>(toc - tic)).count();
            heuristics_time["Area"] = std::make_pair(area_utility, tictoc);
        }
        if (func_name == "velocity") {
            auto tic = std::chrono::high_resolution_clock::now();
            velocity_utility = compute_velocity_utilities(conn_comps, reach_nodes, vertices, time_step, dt, a_lon_max);
            auto toc = std::chrono::high_resolution_clock::now();
            for (const auto &pair : velocity_utility) {
                std::cout << "{ {";
                for (const auto &vertex : pair.first) {
                    std::cout << vertex << " ";
                }
                std::cout << "}, " << pair.second << " }\n";
            }
            auto tictoc = (std::chrono::duration<double>(toc - tic)).count();
            heuristics_time["Velocity"] = std::make_pair(velocity_utility, tictoc);
        }
        if (func_name == "position") {
            auto tic = std::chrono::high_resolution_clock::now();
            position_utility = compute_position_utilities(conn_comps, reach_nodes, vertices, time_step, dt, a_lon_max);
            auto toc = std::chrono::high_resolution_clock::now();
            for (const auto &pair : position_utility) {
                std::cout << "{ {";
                for (const auto &vertex : pair.first) {
                    std::cout << vertex << " ";
                }
                std::cout << "}, " << pair.second << " }\n";
            }
            auto tictoc = (std::chrono::duration<double>(toc - tic)).count();
            heuristics_time["Position"] = std::make_pair(position_utility, tictoc);
        }
    }

    // Lambda function to find or insert an entry
    auto find_or_insert = [&](const std::unordered_set<Vertex> &vertices, double value) {
        bool found = false;
        for (auto &entry : drivability_utility) {
            if (entry.first == vertices) {
                entry.second += value; // Update existing entry
                found = true;
                break;
            }
        }
        if (!found) {
            drivability_utility.emplace_back(vertices, value);
        }
    };

    // Process each utility component
    for (const auto &[vertices, area_util_value] : area_utility) {
        find_or_insert(vertices, 0.34 * area_util_value);
    }
    for (const auto &[vertices, velocity_util_value] : velocity_utility) {
        find_or_insert(vertices, 0.33 * velocity_util_value);
    }
    for (const auto &[vertices, position_util_value] : position_utility) {
        find_or_insert(vertices, 0.33 * position_util_value);
    }

    return std::make_pair(drivability_utility, heuristics_time);
}

template <typename T> std::vector<std::pair<std::unordered_set<typename HeuristicComputation<T>::Vertex>, double>>
HeuristicComputation<T>::compute_area_utilities(const auto &conn_comps, const auto &reach_nodes, const auto &vertices) {
    // Compute the area of connected components
    auto conn_comps_area_ =
        conn_comps | std::views::transform([&reach_nodes, &vertices](const auto &comp) {
            auto area = 0.0;
            for (const auto &idx : comp) {
                area += reach_nodes.at(idx)->get_set().position_rectangle().area();
            }
            auto comp_vertices =
                comp | std::views::transform([&vertices](const auto &idx) { return vertices.at(idx); });
            return std::make_pair(std::unordered_set<Vertex>{comp_vertices.begin(), comp_vertices.end()}, area);
        });

    auto conn_comps_area =
        std::vector<std::pair<std::unordered_set<Vertex>, double>>{conn_comps_area_.begin(), conn_comps_area_.end()};
    std::vector<double> areas;

    // Get a vector of all areas for each connected component
    for (const auto &[vertices, area] : conn_comps_area) {
        areas.push_back(area);
    }
    // Update area based on max_area
    if (areas.size() > 0) {
        auto max_area = *std::max_element(areas.begin(), areas.end());
        for (size_t i = 0; i < conn_comps_area.size(); ++i) {
            conn_comps_area[i].second = conn_comps_area[i].second / max_area; // Modify area
        }
    }

    return conn_comps_area;
}

template <typename T> std::vector<std::pair<std::unordered_set<typename HeuristicComputation<T>::Vertex>, double>>
HeuristicComputation<T>::compute_velocity_utilities(const auto &conn_comps, const auto &reach_nodes,
                                                    const auto &vertices, int time_step, double dt, double a_lon_max) {
    auto w_k_ =
        conn_comps | std::views::transform([&reach_nodes, &vertices](const auto &comp) {
            std::vector<double> w_k_area;
            auto w_k_total_area = 0.0;
            for (const auto &idx : comp) {
                w_k_total_area += reach_nodes.at(idx)->get_set().position_rectangle().area();
            }

            for (const auto &idx : comp) {
                auto w_k_area_i = (reach_nodes.at(idx)->get_set().position_rectangle().area()) / w_k_total_area;

                // Get and store the values of the
                double v_lon_max_i = reach_nodes.at(idx)->get_set().v_lon_max();
                double v_lon_min_i = reach_nodes.at(idx)->get_set().v_lon_min();

                auto weight = (w_k_area_i * (v_lon_min_i + v_lon_max_i)) / 2;

                w_k_area.push_back(weight);
            }

            auto comp_vertices =
                comp | std::views::transform([&vertices](const auto &idx) { return vertices.at(idx); });
            return std::make_pair(std::unordered_set<Vertex>{comp_vertices.begin(), comp_vertices.end()}, w_k_area);
        });

    auto w_k = std::vector<std::pair<std::unordered_set<Vertex>, std::vector<double>>>{w_k_.begin(), w_k_.end()};

    // Calculate w_mean for each connected component
    std::vector<double> w_mean;
    for (const auto &[vertices, weights] : w_k) {
        double w_mean_i = 0.0;

        // Calculate w_mean = sum of (w_k(i) * mean_projection) for each weight in this component
        for (size_t i = 0; i < weights.size(); ++i) {
            w_mean_i += weights[i];
        }
        w_mean.push_back(w_mean_i); // Store the w_mean for this component
    }

    // Now to calculate velocity utilities
    std::vector<std::pair<std::unordered_set<Vertex>, double>> velocity_utility;

    for (size_t i = 0; i < w_mean.size(); ++i) {
        velocity_utility.push_back(
            std::make_pair(std::unordered_set<Vertex>(), 0.0)); // Add a new pair with default values
        velocity_utility[i].second =
            (w_mean[i]) / ((a_lon_max * dt * time_step) + initial_velocity); // Calculate velocity utility
        velocity_utility[i].first = w_k[i].first;                            // Store respective vertices
        if (std::isnan(velocity_utility[i].second)) {
            velocity_utility[i].second = 0;
        }
    }

    // Log the values in connected_components
    auto conn_comps_vel =
        std::vector<std::pair<std::unordered_set<Vertex>, double>>{velocity_utility.begin(), velocity_utility.end()};

    // Sort connected components by area in descending order
    // std::ranges::sort(conn_comps_vel, [](const auto &lhs, const auto &rhs) { return lhs.second > rhs.second; });

    return conn_comps_vel;
}

template <typename T> std::vector<std::pair<std::unordered_set<typename HeuristicComputation<T>::Vertex>, double>>
HeuristicComputation<T>::compute_position_utilities(const auto &conn_comps, const auto &reach_nodes,
                                                    const auto &vertices, int time_step, double dt, double a_lon_max) {
    // Calculate the value of w_k
    auto w_k_ =
        conn_comps | std::views::transform([&reach_nodes, &vertices](const auto &comp) {
            std::vector<double> w_k_area;
            auto w_k_total_area = 0.0;
            for (const auto &idx : comp) {
                w_k_total_area += reach_nodes.at(idx)->get_set().position_rectangle().area();
            }
            for (const auto &idx : comp) {
                auto w_k_area_i = (reach_nodes.at(idx)->get_set().position_rectangle().area()) / w_k_total_area;

                double p_lon_max_i = reach_nodes.at(idx)->get_set().p_lon_max();
                double p_lon_min_i = reach_nodes.at(idx)->get_set().p_lon_min();

                auto weight = (w_k_area_i * (p_lon_min_i + p_lon_max_i)) / 2;
                w_k_area.push_back(weight);
            }

            auto comp_vertices =
                comp | std::views::transform([&vertices](const auto &idx) { return vertices.at(idx); });
            return std::make_pair(std::unordered_set<Vertex>{comp_vertices.begin(), comp_vertices.end()}, w_k_area);
        });

    auto w_k = std::vector<std::pair<std::unordered_set<Vertex>, std::vector<double>>>{w_k_.begin(), w_k_.end()};

    // Calculate w_mean for each connected component
    std::vector<double> w_mean;
    for (const auto &[vertices, weights] : w_k) {
        double w_mean_i = 0.0;

        // Calculate w_mean = sum of (w_k(i) * mean_projection) for each weight in this component
        for (size_t i = 0; i < weights.size(); ++i) {
            w_mean_i += weights[i];
        }
        w_mean.push_back(w_mean_i); // Store the w_mean for this component
    }

    // Now to calculate velocity utilities
    std::vector<std::pair<std::unordered_set<Vertex>, double>> position_utility;
    for (size_t i = 0; i < w_mean.size(); ++i) {
        position_utility.push_back(
            std::make_pair(std::unordered_set<Vertex>(), 0.0)); // Add a new pair with default values
        double dt_k = dt * time_step;
        double den = (0.5 * a_lon_max * dt_k * dt_k) + (initial_velocity * dt_k) + initial_position_x;
        position_utility[i].second = w_mean[i] / den; // Calculate position utility
        position_utility[i].first = w_k[i].first;     // Store respective vertices
        if (std::isnan(position_utility[i].second)) {
            position_utility[i].second = 0;
        }
    }

    // // Log the values in connected_components
    auto conn_comps_pos =
        std::vector<std::pair<std::unordered_set<Vertex>, double>>{position_utility.begin(), position_utility.end()};

    // Sort connected components by area in descending order
    // std::ranges::sort(conn_comps_pos, [](const auto &lhs, const auto &rhs) { return lhs.second > rhs.second; });

    return conn_comps_pos;
}

template <typename T> std::vector<std::pair<typename HeuristicComputation<T>::Vertex, int>>
HeuristicComputation<T>::compute_trap_counts(const reach_flow::reach_graph::ReachGraph<T> &reach_graph,
                                             const auto &conn_comps, const auto &vertices,
                                             const reach_flow::model_checking::FiniteAutomaton &automaton) {

    std::vector<std::tuple<Vertex, int, int>> vertex_trap_counts_time;
    std::vector<std::pair<Vertex, int>> vertex_trap_counts; // Pair of vertex and its corresponding trap count

    // Iterate over each vertex to calculate the trap count
    // Set the min_violation_utility to be in conn_comps
    for (const auto &comp : conn_comps) {
        std::unordered_set<Vertex> comp_vertices;
        for (const auto &idx : comp) {
            auto vertex = vertices.at(idx);
            comp_vertices.insert(vertex);

            // Retrieve the states for the current vertex
            auto states = reach_graph[vertex].second->get_current_automaton_states();
            auto timestep = reach_graph[vertex].first;

            int trap_count = 0;

            // Count trap states using FiniteAutomaton's is_trap_state
            for (const auto &state : states) {
                try {
                    if (automaton.is_trap_state(state)) {
                        trap_count++;
                    }
                } catch (const std::exception &e) {
                    std::cerr << "Exception caught: " << e.what() << "\n";
                }
            }
            // Store the vertex and its trap count
            vertex_trap_counts_time.emplace_back(vertex, trap_count, timestep);
        }
    }
    // Sort the vertices based on their trap counts (ascending order)
    if (!vertex_trap_counts_time.empty()) {
        std::sort(vertex_trap_counts_time.begin(), vertex_trap_counts_time.end(), [](const auto &lhs, const auto &rhs) {
            // Lexicographical comparison by trap count, then time_step
            if (std::get<1>(lhs) != std::get<1>(rhs)) {
                return std::get<1>(lhs) < std::get<1>(rhs); // Compare trap count (ascending)
            }
            return std::get<2>(lhs) > std::get<2>(rhs); // Compare time_step (descending)
        });
    }
    // Transform the original vector into the new vector
    std::transform(
        vertex_trap_counts_time.begin(), vertex_trap_counts_time.end(), std::back_inserter(vertex_trap_counts),
        [](const std::tuple<Vertex, int, int> &tup) { return std::make_pair(std::get<0>(tup), std::get<1>(tup)); });
    return vertex_trap_counts;
}
} // namespace reach_flow::executors
