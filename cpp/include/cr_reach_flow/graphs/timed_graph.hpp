#pragma once

#include <boost/graph/adjacency_list.hpp>
#include <boost/graph/copy.hpp>
#include <boost/graph/filtered_graph.hpp>
#include <boost/graph/graph_traits.hpp>

#include <queue>

namespace reach_flow::graphs {
template <typename Derived, typename T> class TimedGraphCRTP {
    // Types
  private:
    struct VertexProperty {
        std::pair<int, T> timed_node;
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

    /**
     * Create a reachability graph from its internal fields.
     *
     * @param boost_graph The backing boost graph.
     * @param initial_time_step The initial time step.
     * @param final_time_step The final time step.
     */
    explicit TimedGraphCRTP(Graph boost_graph, int initial_time_step, int final_time_step)
        : boost_graph(std::move(boost_graph)), initial_time_step(initial_time_step), final_time_step(final_time_step) {}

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
        return boost::add_vertex({{time_step, std::move(node)}, false}, boost_graph);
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
    std::pair<int, T> &operator[](const Vertex &vertex) {
        auto &prop = boost_graph[vertex];
        return prop.timed_node;
    }

    /**
     * Get the information stored in the vertex.
     *
     * @param vertex A vertex descriptor.
     * @return A pair of the time step and the reach node.
     */
    const std::pair<int, T> &operator[](const Vertex &vertex) const {
        const auto &prop = boost_graph[vertex];
        return prop.timed_node;
    }

    /**
     * Get the information stored in the vertex.
     *
     * @param vertex A vertex descriptor.
     * @return A pair of the time step and the reach node.
     */
    const std::pair<int, T> &get_timed_node(const Vertex &vertex) const { return operator[](vertex); }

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
     * @return The cost of the shortest path.
     */
    template <typename GoalTest, typename VertexCost>
        requires(std::is_invocable_r_v<bool, GoalTest, const Vertex &> &&
                 std::is_invocable_r_v<double, VertexCost, const Vertex &>)
    double shortest_path_cost(std::vector<Vertex> sources, GoalTest goal_test, VertexCost vertex_cost) const {
        // Why not just use boost::dijkstra_shortest_paths? Multiple reasons:
        // 1. We need to associate costs with vertices, not edges
        // 2. We want to terminate early when we find a goal
        // 3. We want to provide a lambda for computing the cost
        // 4. We want to exploit the special properties of our graph
        // 5. We need to support multiple sources
        // 6. The documentation of boost::dijkstra_shortest_paths is horrible

        std::unordered_map<Vertex, double> distance;
        // std::unordered_map<Vertex, Vertex> predecessor;
        for (const auto &src : sources) {
            distance[src] = vertex_cost(src);
            // predecessor[src] = src;
        }

        auto cmp = [&distance](Vertex a, Vertex b) { return distance.at(a) > distance.at(b); };
        std::priority_queue<Vertex, std::vector<Vertex>, decltype(cmp)> queue(cmp, std::move(sources));
        while (!queue.empty()) {
            auto best = queue.top();
            queue.pop();
            if (goal_test(best)) {
                return distance[best];
            }
            for (auto succ : get_successors(best)) {
                // Since we associate costs with vertices and not edges, we reach a vertex with the cheapest cost iff
                // we see it for the first time (if we see it later again, the path to the parent has higher cost,
                // but the cost of the vertex itself is unchanged)
                // However, an early goal test is not possible, since we still might find another goal with lower cost
                if (!distance.contains(succ)) {
                    distance[succ] = vertex_cost(succ) + distance[best];
                    // predecessor[succ] = best;
                    queue.push(succ);
                }
            }
        }

        return std::numeric_limits<double>::infinity();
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
        if (boost_graph[*it].timed_node.first == time_step) {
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
        nodes.emplace_back(boost_graph[vertex].timed_node.second);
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
    return Derived{std::move(new_graph), initial_time_step, final_time_step};
}

template <typename T> class TimedGraph final : public TimedGraphCRTP<TimedGraph<T>, T> {
    using TimedGraphCRTP<TimedGraph, T>::TimedGraphCRTP;
};

} // namespace reach_flow::graphs
