#pragma once

#include "cr_reach_flow/driving_corridor/driving_corridor.hpp"
#include "cr_reach_flow/driving_corridor/driving_corridor_extractor.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"
#include "cr_reach_flow/driving_corridor/utility_heuristic/utility_factory.hpp"
#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/executors/tracks_parents.hpp"
#include "cr_reach_flow/model_checking/finite_automaton.hpp"

#include <ranges>

namespace reach_flow::executors {
template <TracksParents T, bool MinViolation = false> class OtfCorridorExtractor {
  private:
    using Vertex = typename reach_graph::ReachGraph<T>::Vertex;
    using VertexUtility =
        std::conditional_t<MinViolation,
                           driving_corridor::utility_heuristic::connected_component::LazyLexValue<T, int, int, double>,
                           driving_corridor::utility_heuristic::connected_component::LazyLexValue<T, int, double>>;
    template <std::totally_ordered U> using UtilityPtr =
        std::shared_ptr<driving_corridor::utility_heuristic::connected_component::ConnectedComponentUtility<T, U>>;

    ReachExecutor<T> executor;

    std::unordered_map<int, std::unordered_set<Vertex>> unprocessed_vertices;

    // Vectors should be kept sorted by utility heuristic in ascending order
    std::unordered_map<int, std::vector<std::pair<std::unordered_set<Vertex>, VertexUtility>>> unprocessed_conn_comps;

    std::unordered_map<int, bool> are_conn_comps_updated;

    const UtilityPtr<VertexUtility> utility_heuristic;

    std::unordered_set<std::set<std::shared_ptr<T>>, boost::hash<std::set<std::shared_ptr<T>>>> returned_corridors;

    /**
     * Use the executor to compute the successors of a list of vertices at a given time step.
     *
     * @param time_step The time step of the vertices.
     * @param vertices The vertices to process.
     */
    void expand_vertices(int time_step, const std::vector<Vertex> &vertices);

    /**
     * Select the vertices in the specified time range to process next.
     *
     * @param start The smallest time step to look for unprocessed vertices.
     * @param end The largest time step to look for unprocessed vertices.
     * @return The selected time step and vertices or std::nullopt if no unprocessed vertices are available.
     */
    std::optional<std::pair<int, std::vector<Vertex>>> select_vertices(int start, int end);

    /**
     * Get the utility value of the given connected component at the current time step.
     *
     * @param conn_comp The connected component.
     * @param time_step The current time step.
     * @return The utility value.
     */
    VertexUtility get_connected_component_utility(const std::unordered_set<Vertex> &conn_comp, int time_step);

    /**
     * Update the internally stored connected components of the reachability graph at the given time step.
     *
     * @param time_step The time step.
     */
    void update_connected_components(int time_step);

    const static inline driving_corridor::utility_heuristic::UtilityFactory<T> utility_factory{};

    /**
     * Create the default drivability heuristic (sum of drivable area).
     *
     * @return The default drivability heuristic.
     */
    static UtilityPtr<double> make_default_drivability_heuristic() {
        return utility_factory.make_sum_utility(utility_factory.make_area_utility());
    }

    /**
     * Create the utility heuristic to use for on-the-fly driving corridor extraction from a drivability heuristic.
     *
     * @param drivability_heuristic The drivability heuristic.
     * @return The utility heuristic for on-the-fly driving corridor extraction.
     */
    static UtilityPtr<VertexUtility> make_utility_heuristic(UtilityPtr<double> drivability_heuristic)
        requires(!MinViolation)
    {
        return utility_factory.make_lexicographic_utility(utility_factory.make_time_step_utility(),
                                                          std::move(drivability_heuristic));
    }

    /**
     * Create the utility heuristic to use for on-the-fly driving corridor extraction from a drivability heuristic when
     * minimum violation corridor extraction is enabled.
     *
     * @param drivability_heuristic The drivability heuristic.
     * @param automaton The specification automaton for minimum violation analysis.
     * @param final_time_step The final time step of the reachability analysis.
     * @return The utility heuristic for on-the-fly driving corridor extraction.
     */
    static UtilityPtr<VertexUtility> make_utility_heuristic(UtilityPtr<double> drivability_heuristic,
                                                            std::shared_ptr<model_checking::FiniteAutomaton> automaton,
                                                            int final_time_step)
        requires(MinViolation)
    {
        return utility_factory.make_lexicographic_utility(
            utility_factory.make_trap_state_utility(std::move(automaton), final_time_step),
            utility_factory.make_time_step_utility(), std::move(drivability_heuristic));
    }

  public:
    /**
     * Create an on-the-fly driving corridor extractor.
     *
     * @param initializer Initializer object to determine the initial reachable sets from the initial state.
     * @param processing_layer Processing layer indicating the actions for each time step.
     * @param post_processor Optional post-processor to apply to the reachability graph before extracting driving
     *     corridors.
     * @param drivability_heuristic Optional utility heuristic to determine the drivability of a connected component.
     *     If this is std::nullopt, we use the sum of the drivable area by default.
     */
    OtfCorridorExtractor(
        std::shared_ptr<initializers::NodeInitializer<T>> initializer,
        std::shared_ptr<layers::Layer<T>> processing_layer,
        std::optional<std::shared_ptr<post_processors::PostProcessor<T>>> post_processor = std::nullopt,
        std::optional<UtilityPtr<double>> drivability_heuristic = std::nullopt)
        requires(!MinViolation)
        : executor(initializer, processing_layer, post_processor),
          utility_heuristic(
              make_utility_heuristic(std::move(drivability_heuristic.value_or(make_default_drivability_heuristic())))) {
    }

    /**
     * Create an on-the-fly driving corridor extractor from a reachability suite.
     *
     * @param suite The reachability suite determining the initializer, processing layer, and post-processor.
     * @param drivability_heuristic Optional utility heuristic to determine the drivability of a connected component.
     *     If this is std::nullopt, we use the sum of the drivable area by default.
     */
    explicit OtfCorridorExtractor(suites::ReachSuite<T> suite,
                                  std::optional<UtilityPtr<double>> drivability_heuristic = std::nullopt)
        requires(!MinViolation)
        : OtfCorridorExtractor(std::move(suite.initializer), std::move(suite.processing_layer),
                               std::move(suite.post_processor), drivability_heuristic) {}

    /**
     * Create a minimum violation on-the-fly driving corridor extractor.
     *
     * @param automaton The specification automaton to use for minimum violation analysis.
     * @param final_time_step The final time step of the reachability analysis.
     * @param initializer Initializer object to determine the initial reachable sets from the initial state.
     * @param processing_layer Processing layer indicating the actions for each time step.
     * @param post_processor Optional post-processor to apply to the reachability graph before extracting driving
     *     corridors.
     * @param drivability_heuristic Optional utility heuristic to determine the drivability of a connected component.
     *     If this is std::nullopt, we use the sum of the drivable area by default.
     */
    OtfCorridorExtractor(
        std::shared_ptr<model_checking::FiniteAutomaton> automaton, int final_time_step,
        std::shared_ptr<initializers::NodeInitializer<T>> initializer,
        std::shared_ptr<layers::Layer<T>> processing_layer,
        std::optional<std::shared_ptr<post_processors::PostProcessor<T>>> post_processor = std::nullopt,
        std::optional<UtilityPtr<double>> drivability_heuristic = std::nullopt)
        requires(MinViolation)
        : executor(initializer, processing_layer, post_processor),
          utility_heuristic(
              make_utility_heuristic(std::move(drivability_heuristic.value_or(make_default_drivability_heuristic())),
                                     std::move(automaton), final_time_step)) {}

    /**
     * Create a minimum violation on-the-fly driving corridor extractor from a reachability suite.
     *
     * @param automaton The specification automaton to use for minimum violation analysis.
     * @param final_time_step The final time step of the reachability analysis.
     * @param suite The reachability suite determining the initializer, processing layer, and post-processor.
     * @param drivability_heuristic Optional utility heuristic to determine the drivability of a connected component.
     *     If this is std::nullopt, we use the sum of the drivable area by default.
     */
    explicit OtfCorridorExtractor(std::shared_ptr<model_checking::FiniteAutomaton> automaton, int final_time_step,
                                  suites::ReachSuite<T> suite,
                                  std::optional<UtilityPtr<double>> drivability_heuristic = std::nullopt)
        requires(MinViolation)
        : OtfCorridorExtractor(std::move(automaton), final_time_step, std::move(suite.initializer),
                               std::move(suite.processing_layer), std::move(suite.post_processor),
                               drivability_heuristic) {}

    /**
     * Initialize the reachability analysis with the given initial state.
     *
     * @param state The initial state.
     */
    void initialize(const State &state);

    /**
     * Compute the reachable sets needed to extract the next driving corridor at the given time step.
     *
     * @param time_step The time step.
     */
    void compute_next_corridor(int time_step);

    /**
     * Compute the reachable sets needed to extract the next driving corridor.
     *
     * Considers only the time steps between the given start and end time steps for computing new reachable sets.
     *
     * @param start The start time step (inclusive).
     * @param end The end time step (inclusive).
     */
    void compute_next_corridor(int start, int end);

    /**
     * Extract driving corridors from the reachability graph computed so far.
     *
     * If available, the post-processor is applied before extracting the driving corridors.
     *
     * @param shape If non-null the driving corridors must overlap with this shape in the final time step.
     *     It is expected that the shape is already in the same coordinate system as the reachability graph.
     * @param max_corridors The maximum number of corridors to extract.
     * @return The extracted driving corridors.
     */
    std::vector<driving_corridor::DrivingCorridor<T>>
    extract_corridors(const std::shared_ptr<Shape> &shape = nullptr,
                      int max_corridors = std::numeric_limits<int>::max());

    /**
     * Get an immutable reference to the reachability graph.
     *
     * @return An immutable reference to the reachability graph.
     */
    const reach_graph::ReachGraph<T> &get_reach_graph() const { return executor.get_reach_graph(); }

    /**
     * Create a reachability graph from the computed reachable sets, applying the post-processor if available.
     *
     * @return The post-processed reachability graph.
     */
    reach_graph::ReachGraph<T> get_post_processed_reach_graph() const {
        auto reach_graph = executor.get_reach_graph();
        // Delete all unprocessed vertices
        for (const auto &[_, vertices] : unprocessed_vertices) {
            for (const auto &vertex : vertices) {
                reach_graph.remove_vertex(vertex);
            }
        }
        // Apply regular post-processing
        executor.post_process(reach_graph);
        return reach_graph;
    }
};

template <TracksParents T, bool MinViolation>
void OtfCorridorExtractor<T, MinViolation>::initialize(const State &state) {
    executor.initialize(state);
    const auto &reach_graph = executor.get_reach_graph();
    for (auto &vertex : reach_graph.get_vertices()) {
        const auto &[time_step, _] = reach_graph[vertex];
        unprocessed_vertices[time_step].insert(vertex);
    }
}

template <TracksParents T, bool MinViolation>
void OtfCorridorExtractor<T, MinViolation>::compute_next_corridor(int time_step) {
    compute_next_corridor(time_step, time_step);
}

template <TracksParents T, bool MinViolation>
void OtfCorridorExtractor<T, MinViolation>::compute_next_corridor(int start, int end) {
    // start and end refer to the new time steps we want to compute
    // However, we need them in terms of the already computed time steps, so decrement both
    --start;
    --end;
    while (true) {
        auto selected_opt = select_vertices(start, end + 1);
        if (!selected_opt.has_value()) {
            // No unprocessed vertices left
            return;
        }
        const auto &[time_step, vertices] = selected_opt.value();

        // Remove selected vertices from the unprocessed vertices
        std::ranges::for_each(
            vertices, [this, &time_step](const auto &vertex) { unprocessed_vertices[time_step].erase(vertex); });

        if (time_step != end + 1) {
            // Expand the selected vertices by computing their successors
            expand_vertices(time_step, vertices);
        } else {
            // We selected vertices of the final time step for expansion
            // Thus, there might be new corridors, and we need to return control to the user
            return;
        }
    }
}

template <TracksParents T, bool MinViolation>
void OtfCorridorExtractor<T, MinViolation>::expand_vertices(int time_step, const std::vector<Vertex> &vertices) {
    int next_step = time_step + 1;

    // Compute the successors of the selected vertices for the next time step
    auto with_parents = executor.compute_successors(next_step, vertices);
    auto new_vertices = executor.add_nodes(next_step, std::move(with_parents));

    // If there are new vertices, we need to recompute the connected components at the next time step
    if (!new_vertices.empty()) {
        are_conn_comps_updated[next_step] = false;
    }

    // Newly generated vertices are not processed yet
    std::ranges::move(new_vertices,
                      std::inserter(unprocessed_vertices[next_step], unprocessed_vertices[next_step].end()));
}

template <TracksParents T, bool MinViolation>
std::optional<std::pair<int, std::vector<typename OtfCorridorExtractor<T, MinViolation>::Vertex>>>
OtfCorridorExtractor<T, MinViolation>::select_vertices(int start, int end) {
    // Find time steps in the relevant range that have unprocessed vertices
    auto unprocessed_time_steps_ = unprocessed_vertices | std::views::filter([&start, &end](const auto &kv_pair) {
                                       return start <= kv_pair.first && kv_pair.first <= end && !kv_pair.second.empty();
                                   }) |
                                   std::views::keys;
    std::vector<int> unprocessed_time_steps{unprocessed_time_steps_.begin(), unprocessed_time_steps_.end()};
    if (unprocessed_time_steps.empty()) {
        // All vertices are already processed
        return std::nullopt;
    }

    // Update the connected components at these time steps, including sorting by heuristic (if necessary)
    std::ranges::for_each(unprocessed_time_steps,
                          [this](const auto &time_step) { update_connected_components(time_step); });

    // Consider the first connected component of each of the time steps that still has unprocessed vertices ...
    auto best_cc_per_step = unprocessed_time_steps | std::views::transform([this](const auto &step) {
                                // back() must exist, since there is at least one unprocessed vertex for the time steps
                                // we consider
                                const auto &[conn_comp, utility] = unprocessed_conn_comps.at(step).back();
                                return std::make_tuple(step, conn_comp, utility);
                            });
    // ... and take the one with the largest utility
    const auto &[time_step, best_conn_comp, _] =
        std::ranges::max(best_cc_per_step, {}, [](const auto &tuple) { return std::get<2>(tuple); });

    // Remove the selected connected component from the unprocessed connected components
    unprocessed_conn_comps[time_step].pop_back();

    return std::make_pair(time_step, std::vector<Vertex>{best_conn_comp.begin(), best_conn_comp.end()});
}

template <TracksParents T, bool MinViolation> typename OtfCorridorExtractor<T, MinViolation>::VertexUtility
OtfCorridorExtractor<T, MinViolation>::get_connected_component_utility(const std::unordered_set<Vertex> &conn_comp,
                                                                       int time_step) {
    auto reach_nodes = conn_comp | std::views::transform([this](const auto &vertex) {
                           return executor.get_reach_graph()[vertex].second;
                       });
    return utility_heuristic->compute_utility({reach_nodes.begin(), reach_nodes.end()}, time_step);
}

template <TracksParents T, bool MinViolation>
void OtfCorridorExtractor<T, MinViolation>::update_connected_components(int time_step) {
    if (are_conn_comps_updated.contains(time_step) && are_conn_comps_updated.at(time_step)) {
        return;
    }

    // TODO: Maybe it is possible to speed up the computation of the connected components using the previous results

    const auto &reach_graph = executor.get_reach_graph();

    // Compute connected components on drivable area rectangles
    const auto &vertices = reach_graph.get_vertices_at_step(time_step);
    auto reach_nodes_ =
        vertices | std::views::transform([&reach_graph](const auto &vertex) { return reach_graph[vertex].second; });
    std::vector<std::shared_ptr<T>> reach_nodes{reach_nodes_.begin(), reach_nodes_.end()};
    auto conn_comps = driving_corridor::ConnectedComponentExtractor<T>::connected_components_by_annotation(reach_nodes);

    auto conn_comps_utility_ =
        // Map the connected components to the corresponding vertex sets
        conn_comps | std::views::transform([this, &vertices](const auto &comp) {
            auto comp_vertices =
                comp | std::views::transform([&vertices](const auto &idx) { return vertices.at(idx); });
            return std::unordered_set<Vertex>{comp_vertices.begin(), comp_vertices.end()};
        }) |
        // Remove connected components that do not contain any unprocessed vertices
        std::views::filter([this, &time_step](const auto &comp_vertices) {
            const auto &unprocessed_at_step = unprocessed_vertices.at(time_step);
            return std::ranges::any_of(comp_vertices, [this, &unprocessed_at_step](const auto &vertex) {
                return unprocessed_at_step.contains(vertex);
            });
        }) |
        // Compute the utility of the connected components
        std::views::transform([this, &time_step](const auto &comp_vertices) {
            auto utility = get_connected_component_utility(comp_vertices, time_step);
            return std::make_pair(std::move(comp_vertices), std::move(utility));
        });
    auto conn_comps_utility = std::vector<std::pair<std::unordered_set<Vertex>, VertexUtility>>{
        conn_comps_utility_.begin(), conn_comps_utility_.end()};

    // Sort connected components by utility in ascending order
    std::ranges::sort(conn_comps_utility, {}, [](const auto &pair) { return pair.second; });

    unprocessed_conn_comps[time_step].clear();
    std::ranges::move(conn_comps_utility, std::back_inserter(unprocessed_conn_comps[time_step]));

    are_conn_comps_updated[time_step] = true;
}

template <TracksParents T, bool MinViolation> std::vector<driving_corridor::DrivingCorridor<T>>
OtfCorridorExtractor<T, MinViolation>::extract_corridors(const std::shared_ptr<Shape> &shape, int max_corridors) {
    // TODO: Maybe we can reuse the connected components here
    // TODO: Disable predictive components of the utility heuristic
    auto driving_corridor_extractor = driving_corridor::DrivingCorridorExtractor<T, VertexUtility>{utility_heuristic};
    auto reach_graph = this->get_post_processed_reach_graph();

    auto driving_corridors = driving_corridor_extractor.extract(reach_graph, shape, max_corridors);

    // Filter out driving corridors that we already returned previously
    std::vector<driving_corridor::DrivingCorridor<T>> filtered_corridors;
    filtered_corridors.reserve(driving_corridors.size());
    for (auto &corridor : driving_corridors) {
        auto step_start = corridor.get_reach_graph().get_initial_time_step();
        auto step_end = corridor.get_reach_graph().get_final_time_step();

        // Get pointers to nodes contained in the corridor
        std::set<std::shared_ptr<T>> contained_nodes;
        for (int step = step_start; step <= step_end; ++step) {
            auto nodes_at_step = corridor.get_reach_graph().get_nodes_at_step(step);
            std::ranges::move(nodes_at_step, std::inserter(contained_nodes, contained_nodes.end()));
        }

        // If we haven't returned this corridor before, add it to the list of filtered corridors
        if (!returned_corridors.contains(contained_nodes)) {
            filtered_corridors.emplace_back(std::move(corridor));
            returned_corridors.emplace(std::move(contained_nodes));
        }
    }

    return filtered_corridors;
}

} // namespace reach_flow::executors
