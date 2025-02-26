#pragma once

#include <boost/graph/adjacency_list.hpp>
#include <boost/graph/copy.hpp>
#include <boost/graph/filtered_graph.hpp>
#include <boost/graph/graph_traits.hpp>

#include <numeric>
#include <queue>

namespace reach_flow::graphs {

template <typename T> struct TimedGraphNode {
    unsigned long id;
    int time_step;
    T data;
};

template <typename Derived, typename T> class TimedGraphCRTP {
    // Types
  private:
    struct VertexProperty {
        TimedGraphNode<T> timed_node;
        bool deleted;
    };
    using Graph = boost::adjacency_list<boost::vecS, boost::vecS, boost::bidirectionalS, VertexProperty>;
    using DegreeSizeType = typename boost::graph_traits<Graph>::degree_size_type;

  public:
    using Vertex = typename boost::graph_traits<Graph>::vertex_descriptor;

    // Members
  private:
    Graph boost_graph;

    int initial_time_step;
    int final_time_step;

    unsigned long next_node_id = 0;

    /**
     * Create a reachability graph from its internal fields.
     *
     * @param boost_graph The backing boost graph.
     * @param initial_time_step The initial time step.
     * @param final_time_step The final time step.
     * @param next_node_id The next node ID that is not taken yet.
     */
    explicit TimedGraphCRTP(Graph boost_graph, int initial_time_step, int final_time_step, unsigned long next_node_id)
        : boost_graph(std::move(boost_graph)), initial_time_step(initial_time_step), final_time_step(final_time_step),
          next_node_id(next_node_id) {}

    /**
     * Compute the shortest path starting from any source to any goal.
     *
     * Note that costs are associated with vertices and not edges.
     * Internally, this uses a Dijkstra-like algorithm, so that all costs have to be positive.
     *
     * @tparam GoalTest Function from Vertex to bool.
     * @tparam VertexCost Function from Vertex to double.
     * @param sources The source vertices.
     * @param goal_test Determine whether a vertex is a goal.
     * @param vertex_cost Determine the cost of a vertex.
     * @param predecessor Map to store the best predecessors of vertices.
     * @param distance Map to store the shortest distance to vertices.
     * @param ignored_edges Edges in the graph that should be ignored.
     *      For each vertex, this maps lists its successors that should be ignored.
     * @return The reached goal vertex or std::nullopt if no path was found.
     */
    template <typename GoalTest, typename VertexCost>
        requires(std::is_invocable_r_v<bool, GoalTest, const Vertex &> &&
                 std::is_invocable_r_v<double, VertexCost, const Vertex &>)
    std::optional<Vertex>
    dijkstra_shortest_path(std::vector<Vertex> sources, GoalTest goal_test, VertexCost vertex_cost,
                           std::unordered_map<Vertex, Vertex> &predecessor,
                           std::unordered_map<Vertex, double> &distance,
                           const std::unordered_map<Vertex, std::unordered_set<Vertex>> &ignored_edges = {}) const {
        // Why not just use boost::dijkstra_shortest_paths? Multiple reasons:
        // 1. We need to associate costs with vertices, not edges
        // 2. We want to terminate early when we find a goal
        // 3. We want to provide a lambda for computing the cost
        // 4. We want to exploit the special properties of our graph
        // 5. We need to support multiple sources
        // 6. The documentation of boost::dijkstra_shortest_paths is horrible

        for (const auto &src : sources) {
            distance[src] = vertex_cost(src);
            predecessor[src] = src;
        }

        auto cmp = [&distance](Vertex a, Vertex b) { return distance.at(a) > distance.at(b); };
        std::priority_queue<Vertex, std::vector<Vertex>, decltype(cmp)> queue(cmp, std::move(sources));
        while (!queue.empty()) {
            auto best = queue.top();
            queue.pop();
            if (goal_test(best)) {
                return best;
            }
            for (auto succ : get_successors(best)) {
                // Skip any ignored edges
                if (ignored_edges.contains(best) && ignored_edges.at(best).contains(succ)) {
                    continue;
                }
                // Since we associate costs with vertices and not edges, we reach a vertex with the cheapest cost iff
                // we see it for the first time (if we see it later again, the path to the parent has higher cost,
                // but the cost of the vertex itself is unchanged)
                // However, an early goal test is not possible, since we still might find another goal with lower cost
                if (!distance.contains(succ)) {
                    distance[succ] = vertex_cost(succ) + distance[best];
                    predecessor[succ] = best;
                    queue.push(succ);
                }
            }
        }

        return std::nullopt;
    }

  protected:
    /**
     * Add a new node to the graph.
     *
     * Does not update the time step range.
     *
     * @param time_step The time step of the node.
     * @param node The new node.
     * @return The vertex associated with the new node.
     */
    Vertex add_node_unchecked(int time_step, T node) {
        return boost::add_vertex(
            {.timed_node = {.id = next_node_id++, .time_step = time_step, .data = std::move(node)}, .deleted = false},
            boost_graph);
    }

    /**
     * Return a copy of the graph that only contains the vertices that satisfy the given predicate.
     *
     * @param should_keep_vertex Function determining whether a vertex should be kept in the new graph.
     * @return A new graph containing only the vertices for which the predicate returns true.
     */
    Derived filter_graph(const std::function<bool(Vertex)> &should_keep_vertex) const;

    /**
     * Filter deleted vertices from the backing boost graph.
     *
     * @return The filtered graph.
     */
    auto filter_deleted() const {
        return boost::filtered_graph(boost_graph, boost::keep_all{},
                                     std::function([this](Vertex vert) { return !boost_graph[vert].deleted; }));
    }

  public:
    /**
     * Create an empty timed graph.
     */
    TimedGraphCRTP()
        : initial_time_step(std::numeric_limits<int>::max()), final_time_step(std::numeric_limits<int>::min()) {}

    /**
     * Create an empty timed graph for the given time range.
     *
     * @param initial_time_step The initial time step.
     * @param final_time_step The final time step.
     */
    TimedGraphCRTP(int initial_time_step, int final_time_step)
        : initial_time_step(initial_time_step), final_time_step(final_time_step) {}

    /**
     * Get the initial time step.
     *
     * @return The initial time step.
     */
    int get_initial_time_step() const { return initial_time_step; }

    /**
     * Get the final time step.
     *
     * @return The final time step.
     */
    int get_final_time_step() const { return final_time_step; }

    /**
     * Get the information stored in the vertex as mutable reference.
     *
     * @param vertex A vertex descriptor.
     * @return A pair of the time step and the reach node.
     */
    TimedGraphNode<T> &operator[](const Vertex &vertex) {
        auto &prop = boost_graph[vertex];
        return prop.timed_node;
    }

    /**
     * Get the information stored in the vertex.
     *
     * @param vertex A vertex descriptor.
     * @return A pair of the time step and the reach node.
     */
    const TimedGraphNode<T> &operator[](const Vertex &vertex) const {
        const auto &prop = boost_graph[vertex];
        return prop.timed_node;
    }

    /**
     * Get the information stored in the vertex.
     *
     * @param vertex A vertex descriptor.
     * @return A pair of the time step and the reach node.
     */
    const TimedGraphNode<T> &get_timed_node(const Vertex &vertex) const { return operator[](vertex); }

    /**
     * Get the number of nodes in the graph.
     *
     * @return The number of nodes in the graph.
     */
    size_t num_nodes() const;

    /**
     * Get the vertex descriptors of all vertices in the graph.
     *
     * @return The vertex descriptors of all vertices in the graph.
     */
    std::vector<Vertex> get_vertices() const;

    /**
     * Get the vertex descriptors of the vertices at the given time step.
     *
     * @param time_step The time step.
     * @return The vertex descriptors for the given time step.
     */
    std::vector<Vertex> get_vertices_at_step(int time_step) const;

    /**
     * Get the reach nodes at the given time step.
     *
     * @param time_step
     * @return The reach nodes at the given time step.
     */
    std::vector<T> get_nodes_at_step(int time_step) const;

    /**
     * Add a new node to the graph.
     *
     * Does not update the time step range.
     *
     * @param time_step The time step of the node.
     * @param node The new node.
     * @return The vertex associated with the new node.
     */
    Vertex add_node(int time_step, T node);

    /**
     * Add new nodes to the graph.
     *
     * @param time_step The time step of the nodes.
     * @param nodes The new nodes.
     * @return The vertices associated with the new nodes.
     */
    std::vector<Vertex> add_nodes(int time_step, std::vector<T> nodes);

    /**
     * Add an edge between two vertices.
     *
     * @param src The source vertex.
     * @param dst The destination vertex.
     */
    void add_edge(Vertex src, Vertex dst);

    /**
     * Remove the given vertex from the graph.
     *
     * @param vertex The vertex descriptor of the vertex to remove.
     */
    void remove_vertex(Vertex vertex);

    /**
     * Get the number of successors of the given vertex.
     *
     * @param vertex The vertex descriptor.
     * @return The number of successors.
     */
    DegreeSizeType num_successors(Vertex vertex) const { return boost::out_degree(vertex, filter_deleted()); }

    /**
     * Get the vertex descriptors of the successors of the given vertex.
     *
     * @param vertex The vertex descriptor.
     * @return The vertex descriptors of the successors.
     */
    std::vector<Vertex> get_successors(Vertex vertex) const;

    /**
     * Get the number of predecessors of the given vertex.
     *
     * @param vertex The vertex descriptor.
     * @return The number of predecessors.
     */
    DegreeSizeType num_predecessors(Vertex vertex) const { return boost::in_degree(vertex, filter_deleted()); }

    /**
     * Get the vertex descriptors of the predecessors of the given vertex.
     *
     * @param vertex The vertex descriptor.
     * @return The vertex descriptors of the predecessors.
     */
    std::vector<Vertex> get_predecessors(Vertex vertex) const;

    /**
     * Return a copy of the graph that only contains the vertices in the given set.
     *
     * @param vertices The vertices to keep in the new graph.
     * @return A new graph with only the given vertices.
     */
    Derived filter_by_vertices(const std::unordered_set<Vertex> &vertices) const;

    /**
     * Compute the cost of the shortest path starting from any source to any goal.
     *
     * Note that costs are associated with vertices and not edges.
     * Internally, this uses a Dijkstra-like algorithm, so that all costs have to be positive.
     *
     * @tparam GoalTest Function from Vertex to bool.
     * @tparam VertexCost Function from Vertex to double.
     * @param sources The source vertices.
     * @param goal_test Determine whether a vertex is a goal.
     * @param vertex_cost Determine the cost of a vertex.
     * @return The cost of the shortest path to a goal.
     */
    template <typename GoalTest, typename VertexCost>
        requires(std::is_invocable_r_v<bool, GoalTest, const Vertex &> &&
                 std::is_invocable_r_v<double, VertexCost, const Vertex &>)
    double shortest_path_cost(std::vector<Vertex> sources, GoalTest goal_test, VertexCost vertex_cost) const {
        std::unordered_map<Vertex, Vertex> predecessor;
        std::unordered_map<Vertex, double> distance;
        const auto goal = dijkstra_shortest_path(std::move(sources), goal_test, vertex_cost, predecessor, distance);
        return goal.has_value() ? distance.at(goal.value()) : std::numeric_limits<double>::infinity();
    }

    /**
     * Compute the shortest path starting from any source to any goal.
     *
     * Note that costs are associated with vertices and not edges.
     * Internally, this uses a Dijkstra-like algorithm, so that all costs have to be positive.
     *
     * @tparam GoalTest Function from Vertex to bool.
     * @tparam VertexCost Function from Vertex to double.
     * @param sources The source vertices.
     * @param goal_test Determine whether a vertex is a goal.
     * @param vertex_cost Determine the cost of a vertex.
     * @param ignored_edges Edges in the graph that should be ignored.
     *      For each vertex, this maps lists its successors that should be ignored.
     * @return A pair of shortest path and its cost. If no path is found, the path will be empty with $\infty$ cost.
     */
    template <typename GoalTest, typename VertexCost>
        requires(std::is_invocable_r_v<bool, GoalTest, const Vertex &> &&
                 std::is_invocable_r_v<double, VertexCost, const Vertex &>)
    std::pair<std::vector<Vertex>, double>
    shortest_path(std::vector<Vertex> sources, GoalTest goal_test, VertexCost vertex_cost,
                  const std::unordered_map<Vertex, std::unordered_set<Vertex>> &ignored_edges = {}) const {
        std::unordered_map<Vertex, Vertex> predecessor;
        std::unordered_map<Vertex, double> distance;
        const auto goal_opt =
            dijkstra_shortest_path(std::move(sources), goal_test, vertex_cost, predecessor, distance, ignored_edges);
        if (!goal_opt.has_value()) {
            return {{}, std::numeric_limits<double>::infinity()};
        }
        const auto goal = goal_opt.value();
        std::vector<Vertex> path;
        path.emplace_back(goal);
        for (auto current = goal; current != predecessor[current]; current = predecessor[current]) {
            path.emplace_back(predecessor[current]);
        }
        std::ranges::reverse(path);
        return {path, distance[goal]};
    }

    /**
     * Compute the K shortest paths starting from any source to any goal.
     *
     * Note that costs are associated with vertices and not edges.
     * Internally, this uses a Dijkstra-like algorithm, so that all costs have to be positive.
     * Since the vertex cost may be evaluated multiple times for each vertex, it is advisable to cache the cost if it is
     * expensive to compute.
     *
     * @tparam GoalTest Function from Vertex to bool.
     * @tparam VertexCost Function from Vertex to double.
     * @param sources The source vertices.
     * @param num_paths The number K of paths to extract.
     * @param goal_test Determine whether a vertex is a goal.
     * @param vertex_cost Determine the cost of a vertex.
     * @return The K shortest paths. Note that there may be fewer than K paths in the graph.
     */
    template <typename GoalTest, typename VertexCost>
        requires(std::is_invocable_r_v<bool, GoalTest, const Vertex &> &&
                 std::is_invocable_r_v<double, VertexCost, const Vertex &>)
    std::vector<std::pair<std::vector<Vertex>, double>> k_shortest_paths(std::vector<Vertex> sources,
                                                                         const size_t num_paths, GoalTest goal_test,
                                                                         VertexCost vertex_cost) const {
        // Implementation based on pseudocode from https://en.wikipedia.org/wiki/Yen%27s_algorithm
        using Path = std::vector<Vertex>;
        using PathWithCost = std::pair<Path, double>;
        // Prepare spur nodes and root paths constructed from source nodes
        std::vector<std::pair<Vertex, PathWithCost>> source_spurs;
        for (const auto &src : sources) {
            source_spurs.emplace_back(src, PathWithCost{{}, 0.0});
        }

        // Set A from the algorithm
        std::vector<PathWithCost> shortest_paths;
        auto best_path = shortest_path(std::move(sources), goal_test, vertex_cost);
        if (best_path.first.empty()) {
            return {};
        }
        shortest_paths.emplace_back(best_path);
        // Set B from the algorithm
        std::vector<PathWithCost> candidates;

        for (size_t k = 0; k < num_paths - 1; ++k) {
            // Consider all source nodes as potential spurs
            auto spur_root_paths = source_spurs;
            // We can start with i = 1, since for i = 0, we choose a source node that we already added
            for (size_t i = 1; i < shortest_paths[k].first.size() - 1; ++i) {
                const auto spur_node = shortest_paths[k].first[i];
                auto root_path = std::vector(shortest_paths[k].first.begin(), shortest_paths[k].first.begin() + i);
                const auto root_cost =
                    std::transform_reduce(root_path.begin(), root_path.end(), 0.0, std::plus{}, vertex_cost);
                spur_root_paths.emplace_back(spur_node, PathWithCost{std::move(root_path), root_cost});
            }

            for (auto &[spur_node, root_path_with_cost] : spur_root_paths) {
                auto &[root_path, root_cost] = root_path_with_cost;
                const auto root_length = root_path.size();

                std::unordered_map<Vertex, std::unordered_set<Vertex>> removed_edges;
                for (const auto &path : shortest_paths) {
                    // If the root path is a prefix of a shortest path, ...
                    if (std::equal(root_path.begin(), root_path.end(), path.first.begin()) &&
                        path.first[root_length] == spur_node) {
                        // ... remove the edge on this path leaving the spur node
                        removed_edges[path.first[root_length]].emplace(path.first[root_length + 1]);
                    }
                }

                // We don't need to remove the nodes of the root path here, as we have a layered graph
                // Thus, they cannot appear in any path from the spur node

                auto [spur_path, spur_cost] = shortest_path({spur_node}, goal_test, vertex_cost, removed_edges);
                if (spur_path.empty()) {
                    continue;
                }

                // Add spur path to root path
                std::ranges::move(spur_path, std::back_inserter(root_path));
                auto total_path_with_cost = std::make_pair(std::move(root_path), root_cost + spur_cost);
                // Ignore the cost for the duplicate check, since floating point precision may cause issues otherwise
                if (std::ranges::find_if(candidates, [&total_path_with_cost](const auto &path_with_cost) {
                        return total_path_with_cost.first == path_with_cost.first;
                    }) == candidates.end()) {
                    candidates.emplace_back(std::move(total_path_with_cost));
                }
            }
            if (candidates.empty()) {
                break;
            }
            std::ranges::sort(candidates, std::greater{}, [](const auto &pair) { return pair.second; });
            shortest_paths.emplace_back(candidates.back());
            candidates.pop_back();
        }
        return shortest_paths;
    }
};

template <typename Derived, typename T> size_t TimedGraphCRTP<Derived, T>::num_nodes() const {
    auto [begin, end] = boost::vertices(filter_deleted());
    return std::distance(begin, end);
}

template <typename Derived, typename T>
std::vector<typename TimedGraphCRTP<Derived, T>::Vertex> TimedGraphCRTP<Derived, T>::get_vertices() const {
    auto [begin, end] = boost::vertices(filter_deleted());
    return std::vector<Vertex>{begin, end};
}

template <typename Derived, typename T> std::vector<typename TimedGraphCRTP<Derived, T>::Vertex>
TimedGraphCRTP<Derived, T>::get_vertices_at_step(int time_step) const {
    auto [begin, end] = boost::vertices(filter_deleted());
    std::vector<Vertex> vertices{};
    for (auto it = begin; it != end; ++it) {
        if (boost_graph[*it].timed_node.time_step == time_step) {
            vertices.emplace_back(*it);
        }
    }
    return vertices;
}

template <typename Derived, typename T>
std::vector<T> TimedGraphCRTP<Derived, T>::get_nodes_at_step(int time_step) const {
    auto vertices = get_vertices_at_step(time_step);
    std::vector<T> nodes;
    nodes.reserve(vertices.size());
    for (const auto &vertex : vertices) {
        nodes.emplace_back(boost_graph[vertex].timed_node.data);
    }
    return nodes;
}

template <typename Derived, typename T>
typename TimedGraphCRTP<Derived, T>::Vertex TimedGraphCRTP<Derived, T>::add_node(int time_step, T node) {
    initial_time_step = std::min(initial_time_step, time_step);
    final_time_step = std::max(final_time_step, time_step);
    return add_node_unchecked(time_step, std::move(node));
}

template <typename Derived, typename T> std::vector<typename TimedGraphCRTP<Derived, T>::Vertex>
TimedGraphCRTP<Derived, T>::add_nodes(int time_step, std::vector<T> nodes) {
    initial_time_step = std::min(initial_time_step, time_step);
    final_time_step = std::max(final_time_step, time_step);
    std::vector<Vertex> vertices;
    vertices.reserve(nodes.size());
    for (auto &node : nodes) {
        auto vertex = add_node_unchecked(time_step, std::move(node));
        vertices.emplace_back(vertex);
    }
    return vertices;
}

template <typename Derived, typename T> void TimedGraphCRTP<Derived, T>::add_edge(Vertex src, Vertex dst) {
    boost::add_edge(src, dst, boost_graph);
}

template <typename Derived, typename T> void TimedGraphCRTP<Derived, T>::remove_vertex(Vertex vertex) {
    boost_graph[vertex].deleted = true;
}

template <typename Derived, typename T> std::vector<typename TimedGraphCRTP<Derived, T>::Vertex>
TimedGraphCRTP<Derived, T>::get_predecessors(Vertex vertex) const {
    auto [begin, end] = boost::in_edges(vertex, filter_deleted());
    std::vector<Vertex> predecessors{};
    for (auto it = begin; it != end; ++it) {
        predecessors.emplace_back(boost::source(*it, boost_graph));
    }
    return predecessors;
}

template <typename Derived, typename T> std::vector<typename TimedGraphCRTP<Derived, T>::Vertex>
TimedGraphCRTP<Derived, T>::get_successors(Vertex vertex) const {
    auto [begin, end] = boost::out_edges(vertex, filter_deleted());
    std::vector<Vertex> successors{};
    for (auto it = begin; it != end; ++it) {
        successors.emplace_back(boost::target(*it, boost_graph));
    }
    return successors;
}

template <typename Derived, typename T>
Derived TimedGraphCRTP<Derived, T>::filter_by_vertices(const std::unordered_set<Vertex> &vertices) const {
    return filter_graph(std::function([&vertices](Vertex vert) { return vertices.contains(vert); }));
}

template <typename Derived, typename T>
Derived TimedGraphCRTP<Derived, T>::filter_graph(const std::function<bool(Vertex)> &should_keep_vertex) const {
    auto filtered = boost::filtered_graph(filter_deleted(), boost::keep_all{}, should_keep_vertex);

    Graph new_graph;
    boost::copy_graph(filtered, new_graph);
    return Derived{std::move(new_graph), initial_time_step, final_time_step, next_node_id};
}

template <typename T> class TimedGraph final : public TimedGraphCRTP<TimedGraph<T>, T> {
    using TimedGraphCRTP<TimedGraph, T>::TimedGraphCRTP;
};

} // namespace reach_flow::graphs
