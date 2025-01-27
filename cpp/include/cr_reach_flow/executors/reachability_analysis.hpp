#pragma once

#include "cr_reach_flow/driving_corridor/utility_heuristic/connected_component/connected_component_utility.hpp"
#include "cr_reach_flow/executors/frontiers/best_first_frontier.hpp"
#include "cr_reach_flow/executors/frontiers/frontier.hpp"
#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/executors/tracks_parents.hpp"
#include "cr_reach_flow/model_checking/finite_automaton.hpp"

namespace reach_flow::executors {
enum class StepResult : std::uint8_t {
    GOAL_REACHED,
    FRONTIER_EMPTY,
    OK, // Success without reaching a goal
};

template <TracksParents T, bool MinViolation = false> class ReachabilityAnalysis {
  private:
    using Vertex = typename reach_graph::ReachGraph<T>::Vertex;
    template <std::totally_ordered U> using UtilityPtr =
        std::shared_ptr<driving_corridor::utility_heuristic::connected_component::ConnectedComponentUtility<T, U>>;

    ReachExecutor<T> executor;
    std::shared_ptr<frontiers::Frontier<T>> frontier;

    /**
     * Compute the successors of a list of vertices at a given time step and add the results to the frontier.
     *
     * @param time_step The time step of the vertices.
     * @param vertices The vertices to process.
     */
    void expand_vertices(int time_step, const std::vector<Vertex> &vertices);

  public:
    /**
     * Create a reachability analysis.
     *
     * @param initial_time_step The initial time step of the reachability analysis.
     * @param final_time_step The final time step of the reachability analysis.
     * @param initializer Initializer object to determine the initial reachable sets from the initial state.
     * @param processing_layer Processing layer indicating the actions for each time step.
     * @param post_processor Optional post-processor to apply to the reachability graph.
     * @param drivability_heuristic Optional utility heuristic to determine the drivability of a connected component.
     *     If this is std::nullopt, we use the sum of the drivable area by default.
     */
    ReachabilityAnalysis(
        int initial_time_step, int final_time_step, std::shared_ptr<initializers::NodeInitializer<T>> initializer,
        std::shared_ptr<layers::Layer<T>> processing_layer,
        std::optional<std::shared_ptr<post_processors::PostProcessor<T>>> post_processor = std::nullopt,
        std::optional<UtilityPtr<double>> drivability_heuristic = std::nullopt)
        requires(!MinViolation)
        : executor(initial_time_step, final_time_step, initializer, processing_layer, post_processor),
          frontier(std::make_shared<frontiers::BestFirstFrontier<T, MinViolation>>(std::move(drivability_heuristic))) {}

    /**
     * Create a reachability analysis from a reachability suite.
     *
     * @param initial_time_step The initial time step of the reachability analysis.
     * @param final_time_step The final time step of the reachability analysis.
     * @param suite The reachability suite determining the initializer, processing layer, and post-processor.
     * @param drivability_heuristic Optional utility heuristic to determine the drivability of a connected component.
     *     If this is std::nullopt, we use the sum of the drivable area by default.
     */
    explicit ReachabilityAnalysis(int initial_time_step, int final_time_step, suites::ReachSuite<T> suite,
                                  std::optional<UtilityPtr<double>> drivability_heuristic = std::nullopt)
        requires(!MinViolation)
        : ReachabilityAnalysis(initial_time_step, final_time_step, std::move(suite.initializer),
                               std::move(suite.processing_layer), std::move(suite.post_processor),
                               drivability_heuristic) {}

    /**
     * Create a minimum violation on-the-fly driving corridor extractor.
     *
     * @param initial_time_step The initial time step of the reachability analysis.
     * @param final_time_step The final time step of the reachability analysis.
     * @param automaton The specification automaton to use for minimum violation analysis.
     * @param initializer Initializer object to determine the initial reachable sets from the initial state.
     * @param processing_layer Processing layer indicating the actions for each time step.
     * @param post_processor Optional post-processor to apply to the reachability graph before extracting driving
     *     corridors.
     * @param drivability_heuristic Optional utility heuristic to determine the drivability of a connected component.
     *     If this is std::nullopt, we use the sum of the drivable area by default.
     */
    ReachabilityAnalysis(
        int initial_time_step, int final_time_step, std::shared_ptr<model_checking::FiniteAutomaton> automaton,
        std::shared_ptr<initializers::NodeInitializer<T>> initializer,
        std::shared_ptr<layers::Layer<T>> processing_layer,
        std::optional<std::shared_ptr<post_processors::PostProcessor<T>>> post_processor = std::nullopt,
        std::optional<UtilityPtr<double>> drivability_heuristic = std::nullopt)
        requires(MinViolation)
        : executor(initial_time_step, final_time_step, initializer, processing_layer, post_processor),
          frontier(std::make_shared<frontiers::BestFirstFrontier<T, MinViolation>>(
              std::move(automaton), final_time_step, std::move(drivability_heuristic))) {}

    /**
     * Create a minimum violation on-the-fly driving corridor extractor from a reachability suite.
     *
     * @param initial_time_step The initial time step of the reachability analysis.
     * @param final_time_step The final time step of the reachability analysis.
     * @param automaton The specification automaton to use for minimum violation analysis.
     * @param suite The reachability suite determining the initializer, processing layer, and post-processor.
     * @param drivability_heuristic Optional utility heuristic to determine the drivability of a connected component.
     *     If this is std::nullopt, we use the sum of the drivable area by default.
     */
    explicit ReachabilityAnalysis(int initial_time_step, int final_time_step,
                                  std::shared_ptr<model_checking::FiniteAutomaton> automaton,
                                  suites::ReachSuite<T> suite,
                                  std::optional<UtilityPtr<double>> drivability_heuristic = std::nullopt)
        requires(MinViolation)
        : ReachabilityAnalysis(initial_time_step, final_time_step, std::move(automaton), std::move(suite.initializer),
                               std::move(suite.processing_layer), std::move(suite.post_processor),
                               drivability_heuristic) {}

    /**
     * Initialize the reachability analysis with the given initial state.
     *
     * @param state The initial state.
     */
    void initialize(const State &state);

    /**
     * Perform one step of the reachability analysis.
     *
     * This means, choose a set of nodes from the frontier and compute their successors.
     *
     * @return Whether the goal has been reached, the frontier is empty, or the step was successful without reaching a
     * goal.
     */
    StepResult compute_next_step();

    /**
     * Run the reachability analysis until it reaches the final time step for the next time.
     *
     * @return True if a goal has been reached and false if the computation was stopped because the frontier was empty.
     */
    bool run_to_next_goal();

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
        return executor.get_post_processed_reach_graph();
    }
};

template <TracksParents T, bool MinViolation>
void ReachabilityAnalysis<T, MinViolation>::initialize(const State &state) {
    auto time_step = static_cast<int>(state.getTimeStep());
    auto initial_nodes = executor.compute_initial_nodes(state);
    frontier->add(time_step, std::move(initial_nodes));
}
template <TracksParents T, bool MinViolation> StepResult ReachabilityAnalysis<T, MinViolation>::compute_next_step() {
    auto selected_opt = frontier->pop_next_nodes(executor.get_initial_time_step(), executor.get_final_time_step());
    if (!selected_opt.has_value()) {
        // No unprocessed nodes left
        return StepResult::FRONTIER_EMPTY;
    }
    const auto &[time_step, nodes] = selected_opt.value();
    auto vertices = executor.add_nodes_to_reach_graph(time_step, std::move(nodes));

    if (time_step == executor.get_final_time_step()) {
        return StepResult::GOAL_REACHED;
    }

    // Expand the new vertices by computing their successors
    expand_vertices(time_step, vertices);
    return StepResult::OK;
}

template <TracksParents T, bool MinViolation> bool ReachabilityAnalysis<T, MinViolation>::run_to_next_goal() {
    auto last_result = StepResult::OK;
    while (last_result == StepResult::OK) {
        last_result = compute_next_step();
    }
    return last_result == StepResult::GOAL_REACHED;
}

template <TracksParents T, bool MinViolation>
void ReachabilityAnalysis<T, MinViolation>::expand_vertices(int time_step, const std::vector<Vertex> &vertices) {
    int next_step = time_step + 1;

    // Compute the successors of the selected vertices for the next time step
    auto new_nodes = executor.compute_successors(next_step, vertices);

    // Add the successors to the frontier
    frontier->add(next_step, std::move(new_nodes));
}

} // namespace reach_flow::executors
