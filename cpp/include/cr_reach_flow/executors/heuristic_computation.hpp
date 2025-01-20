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
#include <ranges>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <chrono>

namespace reach_flow::executors {

template <typename T> class HeuristicComputation {
  private:
    double initial_velocity; // To store initial velocity for velocity utility calculation

    std::vector<std::string> lex_ordering = {"min_violation", "time_step", "area",
                                             "velocity",      "position",  "reference_path"};

    using Vertex = reach_flow::reach_graph::ReachGraph<T>::Vertex;

    using State = std::vector<unsigned int>;

  public:
    // reach_flow::model_checking::FiniteAutomaton finite_automaton;

    // Constructor to initialize any required parameters
    HeuristicComputation(double initial_velocity) : initial_velocity(initial_velocity) {}

    /**
     * Compute the all utilities of the connected components of the reachability graph at the given time step.
     *
     * @param conn_comps_area_ A vector containing areas of the connected components for a specific timestep.
     * @param time_step The time step.
     */
    auto compute_utilities(const reach_flow::reach_graph::ReachGraph<T> &reach_graph, int time_step, double dt,
                           double a_lon_max, const reach_flow::model_checking::FiniteAutomaton &automaton) {

        std::vector<std::pair<Vertex, int>> trap_counts;
        std::vector<std::pair<std::unordered_set<Vertex>, int>> min_violation_utility;
        std::vector<std::pair<std::unordered_set<Vertex>, double>> area_utility;
        std::vector<std::pair<std::unordered_set<Vertex>, double>> velocity_utility;

        std::unordered_map<std::string, double> heuristics_time;

        // Compute connected components on drivable area rectangles
        const std::vector<Vertex> &vertices = reach_graph.get_vertices_at_step(time_step);
        auto reach_nodes_ =
            vertices | std::views::transform([&reach_graph](const auto &vertex) { return reach_graph[vertex].second; });
        std::vector<std::shared_ptr<T>> reach_nodes{reach_nodes_.begin(), reach_nodes_.end()};
        auto conn_comps =
            driving_corridor::ConnectedComponentExtractor<T>::connected_components_by_annotation(reach_nodes);

        // Iterate and call each function based on the vector order
        for (const auto &func_name : lex_ordering) {
            if (func_name == "min_violation") {
                auto tic = std::chrono::high_resolution_clock::now();
                trap_counts = compute_trap_counts(reach_graph, conn_comps, vertices, automaton);

                // group the vertices based on their respective conn_comps and assign a trap count from its set of
                // vertices.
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
                heuristics_time["Minimum_Violation"] = (std::chrono::duration<double>(toc - tic)).count();
            }
            if (func_name == "area") {
                auto tic = std::chrono::high_resolution_clock::now();
                area_utility = compute_area_utilities(conn_comps, reach_nodes, vertices);
                auto toc = std::chrono::high_resolution_clock::now();
                heuristics_time["Area"] = (std::chrono::duration<double>(toc - tic)).count();
            } // "position", "reference_path"
            if (func_name == "velocity") {
                auto tic = std::chrono::high_resolution_clock::now();
                velocity_utility =
                    compute_velocity_utilities(conn_comps, reach_nodes, vertices, time_step, dt, a_lon_max);
                auto toc = std::chrono::high_resolution_clock::now();
                heuristics_time["Velocity"] = (std::chrono::duration<double>(toc - tic)).count();
            }
        }

        // Combine the vectors into a vector of tuples
        std::vector<std::tuple<std::unordered_set<Vertex>, int, double, double>> combined_utility;
        for (size_t i = 0; i < area_utility.size(); ++i) {
            combined_utility.emplace_back(min_violation_utility[i].first, min_violation_utility[i].second,
                                          area_utility[i].second, velocity_utility[i].second);
        }

        // Sort the combined vector lexicographically
        std::sort(combined_utility.begin(), combined_utility.end(), [](const auto &lhs, const auto &rhs) {
            // Lexicographical comparison by area, then velocity
            if (std::get<1>(lhs) != std::get<1>(rhs)) {
                return std::get<1>(lhs) < std::get<1>(rhs); // Compare trap_count ascending
            } else if (std::get<2>(lhs) != std::get<2>(rhs)) {
                return std::get<2>(lhs) > std::get<2>(rhs); // Compare area_utility's double descending
            }
            return std::get<3>(lhs) > std::get<3>(rhs); // Compare velocity_utility's double descending
        });

        // Split the sorted tuples back into the original vectors
        for (size_t i = 0; i < combined_utility.size(); ++i) {
            min_violation_utility[i].first = std::get<0>(combined_utility[i]);
            min_violation_utility[i].second = std::get<1>(combined_utility[i]);
        }

        // Combine the vectors into a vector of tuples for obtaining drivability conn_comps
        std::vector<std::tuple<std::unordered_set<Vertex>, double, double>> combined_utility_drivability_utilities;
        for (size_t i = 0; i < area_utility.size(); ++i) {
            combined_utility_drivability_utilities.emplace_back(area_utility[i].first, area_utility[i].second,
                                                                velocity_utility[i].second);
        }

        // Sort the combined vector lexicographically
        std::sort(combined_utility_drivability_utilities.begin(), combined_utility_drivability_utilities.end(),
                  [](const auto &lhs, const auto &rhs) {
                      // Lexicographical comparison by area, then velocity
                      if (std::get<1>(lhs) != std::get<1>(rhs)) {
                          return std::get<1>(lhs) > std::get<1>(rhs); // Compare area_utility's double descending
                      }
                      return std::get<2>(lhs) > std::get<2>(rhs); // Compare velocity_utility's double descending
                  });

        // Split the sorted tuples back into the original vectors
        for (size_t i = 0; i < combined_utility_drivability_utilities.size(); ++i) {
            area_utility[i].first = std::get<0>(combined_utility_drivability_utilities[i]);
            area_utility[i].second = std::get<1>(combined_utility_drivability_utilities[i]);
        }

        return std::make_pair(min_violation_utility, heuristics_time);
    }

    auto compute_drivability_utilities(const reach_flow::reach_graph::ReachGraph<T> &reach_graph, int time_step,
                                       double dt, double a_lon_max) {

        // Compute connected components on drivable area rectangles
        const std::vector<Vertex> &vertices = reach_graph.get_vertices_at_step(time_step);
        auto reach_nodes_ =
            vertices | std::views::transform([&reach_graph](const auto &vertex) { return reach_graph[vertex].second; });
        std::vector<std::shared_ptr<T>> reach_nodes{reach_nodes_.begin(), reach_nodes_.end()};
        auto conn_comps =
            driving_corridor::ConnectedComponentExtractor<T>::connected_components_by_annotation(reach_nodes);

        std::vector<std::pair<std::unordered_set<Vertex>, double>> area_utility;
        std::vector<std::pair<std::unordered_set<Vertex>, double>> velocity_utility;
        std::vector<std::pair<std::unordered_set<Vertex>, double>> conn_comps_area;

        std::unordered_map<std::string, double> heuristics_time;

        // Iterate and call each function based on the vector order
        for (const auto &func_name : lex_ordering) {
            if (func_name == "area") {
                auto tic = std::chrono::high_resolution_clock::now();
                area_utility = compute_area_utilities(conn_comps, reach_nodes, vertices);
                auto toc = std::chrono::high_resolution_clock::now();
                heuristics_time["Area"] = (std::chrono::duration<double>(toc - tic)).count();
            } // "position", "reference_path"
            if (func_name == "velocity") {
                auto tic = std::chrono::high_resolution_clock::now();
                velocity_utility =
                    compute_velocity_utilities(conn_comps, reach_nodes, vertices, time_step, dt, a_lon_max);
                auto toc = std::chrono::high_resolution_clock::now();
                heuristics_time["Velocity"] = (std::chrono::duration<double>(toc - tic)).count();
            }
        }

        // Combine the vectors into a vector of tuples
        std::vector<std::tuple<std::unordered_set<Vertex>, double, double>> combined_utility;
        for (size_t i = 0; i < area_utility.size(); ++i) {
            combined_utility.emplace_back(area_utility[i].first, area_utility[i].second, velocity_utility[i].second);
        }

        // Sort the combined vector lexicographically
        std::sort(combined_utility.begin(), combined_utility.end(), [](const auto &lhs, const auto &rhs) {
            // Lexicographical comparison by area, then velocity
            if (std::get<1>(lhs) != std::get<1>(rhs)) {
                return std::get<1>(lhs) < std::get<1>(rhs); // Compare area_utility's double descending
            }
            return std::get<2>(lhs) > std::get<2>(rhs); // Compare velocity_utility's double descending
        });

        // Split the sorted tuples back into the original vectors
        for (size_t i = 0; i < combined_utility.size(); ++i) {
            area_utility[i].first = std::get<0>(combined_utility[i]);
            area_utility[i].second = std::get<1>(combined_utility[i]);
        }

        return std::make_pair(area_utility, heuristics_time);
    }

    /**
     * Compute area utilities for connected components.
     *
     * @param conn_comps Connected components.
     * @param reach_nodes Reachable nodes associated with vertices.
     * @param vertices The vertices corresponding to connected components.
     * @return Vector of pairs (vertices set, area utility).
     */
    auto compute_area_utilities(const auto &conn_comps, const auto &reach_nodes, const auto &vertices) {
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

        auto conn_comps_area = std::vector<std::pair<std::unordered_set<Vertex>, double>>{conn_comps_area_.begin(),
                                                                                          conn_comps_area_.end()};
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
        // Sort connected components by area in descending order
        std::ranges::sort(conn_comps_area, [](const auto &lhs, const auto &rhs) { return lhs.second > rhs.second; });

        return conn_comps_area;
    }

    /**
     * Compute velocity utilities for connected components.
     *
     * @param conn_comps Connected components.
     * @param reach_nodes Reachable nodes associated with vertices.
     * @param vertices The vertices corresponding to connected components.
     * @param time_step The current time step.
     * @return Vector of pairs (vertices set, velocity utility).
     */
    auto compute_velocity_utilities(const auto &conn_comps, const auto &reach_nodes, const auto &vertices,
                                    int time_step, double dt, double a_lon_max) {
        // auto dt;

        // Calculate the value of w_k: Should be a vector
        // w_k(i) = area (r_k(i)) / summation(over-r_k(l) E c_k(j))--(area(r_k(l)))
        auto w_k_ =
            conn_comps | std::views::transform([&reach_nodes, &vertices](const auto &comp) {
                std::vector<double> w_k_area;
                // std::cout << "Next connected component..." << std::endl;
                auto w_k_total_area = 0.0;
                for (const auto &idx : comp) {
                    w_k_total_area += reach_nodes.at(idx)->get_set().position_rectangle().area();
                    // std::cout << "w_k_total_area i : " << reach_nodes.at(idx)->get_set().position_rectangle().area()
                    //           << std::endl;
                }
                // std::cout << "Final w_k_total_area : " << w_k_total_area << std::endl;

                // std::vector<double> a_lon_max_curr;
                for (const auto &idx : comp) {
                    auto w_k_area_i = (reach_nodes.at(idx)->get_set().position_rectangle().area()) / w_k_total_area;

                    // Get and store the values of the
                    double v_lon_max_i = reach_nodes.at(idx)->get_set().v_lon_max();
                    double v_lon_min_i = reach_nodes.at(idx)->get_set().v_lon_min();

                    auto weight = (w_k_area_i * (v_lon_min_i + v_lon_max_i)) / 2;

                    // std::cout << "Weight : " << weight << " w_k_area_i : " << w_k_area_i
                    //           << " v_lon_max_i : " << v_lon_max_i << " v_lon_min_i : " << v_lon_min_i << std::endl;
                    w_k_area.push_back(weight);
                }

                // std::cout << "Size of w_k_area : " << w_k_area.size() << std::endl;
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
            // std::cout << "w_mean_i " << w_mean_i << "weights size " << weights.size() << std::endl;
            w_mean.push_back(w_mean_i); // Store the w_mean for this component
        }

        // Now to calculate velocity utilities
        std::vector<std::pair<std::unordered_set<Vertex>, double>> velocity_utility;

        // std::cout << "a_lon_max : " << a_lon_max <<std::endl;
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

        // // Log the values in connected_components
        auto conn_comps_vel = std::vector<std::pair<std::unordered_set<Vertex>, double>>{velocity_utility.begin(),
                                                                                         velocity_utility.end()};

        // Sort connected components by area in descending order
        std::ranges::sort(conn_comps_vel, [](const auto &lhs, const auto &rhs) { return lhs.second > rhs.second; });

        return conn_comps_vel;
    }

    // /**
    //  * Compute the position utilities of the connected components of the reachability graph at the given time step.
    //  *
    //  * @param conn_comps_area_ A vector containing areas of the connected components for a specific timestep.
    //  * @param time_step The time step.
    //  */
    // auto compute_position_utilities(const auto &conn_comps, const auto &reach_nodes, const auto &vertices,
    //                                 int time_step);

    // /**
    //  * Compute the reference path utilities of the connected components of the reachability graph at the given time
    //  * step.
    //  *
    //  * @param conn_comps_area_ A vector containing areas of the connected components for a specific timestep.
    //  * @param time_step The time step.
    //  */
    // auto compute_reference_path_utilities(const auto &conn_comps, const auto &reach_nodes, const auto &vertices,
    //                                       int time_step);

    auto compute_trap_counts(const reach_flow::reach_graph::ReachGraph<T> &reach_graph, const auto &conn_comps,
                             const auto &vertices, const reach_flow::model_checking::FiniteAutomaton &automaton) {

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
                // std::cout << "Vertex at " << idx << ", Trap count = " << trap_count << std::endl;
                // Store the vertex and its trap count
                vertex_trap_counts_time.emplace_back(vertex, trap_count, timestep);
            }
        }
        // Sort the vertices based on their trap counts (ascending order)
        if (!vertex_trap_counts_time.empty()) {
            std::sort(vertex_trap_counts_time.begin(), vertex_trap_counts_time.end(),
                      [](const auto &lhs, const auto &rhs) {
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

    // auto compute_trap_counts(const reach_flow::reach_graph::ReachGraph<T> &reach_graph,
    //                             const auto &conn_comps,
    //                             const auto &vertices,
    //                             const reach_flow::model_checking::FiniteAutomaton &automaton) {

    //     std::vector<std::tuple<Vertex, int, int>> vertex_trap_counts_time;
    //     std::vector<std::pair<Vertex, int>> vertex_trap_counts;

    //     std::unordered_set<Vertex> compliant_nodes;
    //     std::unordered_set<Vertex> violating_nodes;

    //     // Iterate over each component
    //     for (const auto &comp : conn_comps) {
    //         for (const auto &idx : comp) {
    //             auto vertex = vertices.at(idx);

    //             // Retrieve the states for the current vertex
    //             auto states = reach_graph[vertaex].second->get_current_automaton_states();
    //             auto timestep = reach_graph[vertex].first;

    //             int trap_count = 0;
    //             bool is_compliant = true;

    //             // Check if the current state is a trap state
    //             for (const auto &state : states) {
    //                 try {
    //                     if (automaton.is_trap_state(state)) {
    //                         trap_count++;
    //                         is_compliant = false; // Mark as violating if any state is a trap state
    //                     }
    //                 } catch (const std::exception &e) {
    //                     std::cerr << "Exception caught: " << e.what() << "\n";
    //                 }
    //             }

    //             // Categorize nodes
    //             if (is_compliant) {
    //                 compliant_nodes.insert(vertex);
    //             } else {
    //                 violating_nodes.insert(vertex);
    //             }

    //             // Store vertex, trap count, and timestep
    //             vertex_trap_counts_time.emplace_back(vertex, trap_count, timestep);
    //         }
    //     }

    //     // Sort with a priority on rule compliance
    //     if (!vertex_trap_counts_time.empty()) {
    //         std::sort(vertex_trap_counts_time.begin(), vertex_trap_counts_time.end(),
    //                 [&compliant_nodes](const auto &lhs, const auto &rhs) {
    //                     bool lhs_compliant = compliant_nodes.contains(std::get<0>(lhs));
    //                     bool rhs_compliant = compliant_nodes.contains(std::get<0>(rhs));

    //                     if (lhs_compliant != rhs_compliant) {
    //                         return lhs_compliant > rhs_compliant; // Prioritize compliant nodes
    //                     }

    //                     // Lexicographical comparison by trap count, then time_step
    //                     if (std::get<1>(lhs) != std::get<1>(rhs)) {
    //                         return std::get<1>(lhs) < std::get<1>(rhs); // Compare trap count (ascending)
    //                     }
    //                     return std::get<2>(lhs) > std::get<2>(rhs); // Compare time_step (descending)
    //                 });
    //     }

    //     // Transform into the output format
    //     std::transform(
    //         vertex_trap_counts_time.begin(), vertex_trap_counts_time.end(), std::back_inserter(vertex_trap_counts),
    //         [](const std::tuple<Vertex, int, int> &tup) { return std::make_pair(std::get<0>(tup), std::get<1>(tup));
    //         });

    //     return vertex_trap_counts;
    // }
};
} // namespace reach_flow::executors
