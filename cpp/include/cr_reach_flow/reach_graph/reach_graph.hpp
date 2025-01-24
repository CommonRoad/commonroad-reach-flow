#pragma once

#include "cr_reach_flow/executors/tracks_parents.hpp"

#include <boost/graph/adjacency_list.hpp>
#include <boost/graph/copy.hpp>
#include <boost/graph/filtered_graph.hpp>
#include <boost/graph/graph_traits.hpp>

#include <ranges>
#include <unordered_map>

namespace reach_flow::reach_graph {
template <reach_flow::executors::TracksParents T> class ReachGraph {
    // Types
  private:
    struct VertexProperty {
        int time_step;
        std::shared_ptr<T> node;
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
    explicit ReachGraph(Graph boost_graph, int initial_time_step, int final_time_step)
        : boost_graph(std::move(boost_graph)), initial_time_step(initial_time_step), final_time_step(final_time_step){};

    /**
     * Return a copy of the graph that only contains the vertices that satisfy the given predicate.
     *
     * @param should_keep_vertex Function determining whether a vertex should be kept in the new graph.
     * @return A new graph containing only the vertices for which the predicate returns true.
     */
    ReachGraph<T> filter_graph(const std::function<bool(Vertex)> &should_keep_vertex) const;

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
     * Create an empty reachability graph.
     */
    ReachGraph()
        : initial_time_step(std::numeric_limits<int>::max()), final_time_step(std::numeric_limits<int>::min()) {}

    /**
     * Create an empty reachability graph for the given time range.
     *
     * @param initial_time_step The initial time step.
     * @param final_time_step The final time step.
     */
    ReachGraph(int initial_time_step, int final_time_step)
        : initial_time_step(initial_time_step), final_time_step(final_time_step) {}

    /**
     * Create a reachability graph from a map of reach nodes over time.
     *
     * @param nodes_over_time A map of time steps to the reach nodes representing the reachable set at that time step.
     */
    explicit ReachGraph(std::unordered_map<int, std::vector<std::shared_ptr<T>>> nodes_over_time);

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
     * Get the information stored in the vertex.
     *
     * @param vertex A vertex descriptor.
     * @return A pair of the time step and the reach node.
     */
    std::pair<int, std::shared_ptr<T>> operator[](Vertex vertex) const {
        auto prop = boost_graph[vertex];
        return {prop.time_step, prop.node};
    }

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
    std::vector<std::shared_ptr<T>> get_nodes_at_step(int time_step) const;

    /**
     * Add new nodes to the graph.
     *
     * @param time_step The time step of the nodes.
     * @param nodes The new nodes.
     * @return The vertices associated with the new nodes.
     */
    std::vector<Vertex> add_nodes(int time_step, std::vector<std::shared_ptr<T>> nodes);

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
    ReachGraph<T> filter_by_vertices(const std::unordered_set<Vertex> &vertices) const;

    /**
     * Return a copy of the graph that only contains nodes that overlap a longitudinal trajectory.
     *
     * @param lon_trajectory The longitudinal trajectory.
     * @return A new graph containing only nodes overlapping with the longitudinal trajectory.
     */
    ReachGraph<T> filter_by_lon_trajectory(const std::unordered_map<int, double> &lon_trajectory) const;
};

template <reach_flow::executors::TracksParents T>
ReachGraph<T>::ReachGraph(std::unordered_map<int, std::vector<std::shared_ptr<T>>> nodes_over_time) {
    if (nodes_over_time.empty()) {
        initial_time_step = std::numeric_limits<int>::max();
        final_time_step = std::numeric_limits<int>::min();
    } else {
        auto [start, stop] = std::ranges::minmax(nodes_over_time | std::views::keys);
        initial_time_step = start;
        final_time_step = stop;
    }

    std::unordered_map<int, std::vector<Vertex>> vertices_over_time;
    vertices_over_time.reserve(nodes_over_time.size());
    // Add nodes to the graph
    for (const auto &[time_step, nodes] : nodes_over_time) {
        vertices_over_time[time_step].reserve(nodes.size());
        for (const auto &node : nodes) {
            auto desc = boost::add_vertex({time_step, std::make_shared<T>(*node), false}, boost_graph);
            vertices_over_time.at(time_step).emplace_back(desc);
        }
    }

    // Add edges according to the parent relation
    for (const auto &[time_step, vertices] : vertices_over_time) {
        for (const auto &vertex : vertices) {
            const auto &parents = boost_graph[vertex].node->get_parent_ids();
            if (!parents.empty() && !vertices_over_time.contains(time_step - 1)) {
                throw std::invalid_argument("Parents at initial time step must be empty");
            }
            for (const auto &parent : parents) {
                boost::add_edge(vertices_over_time.at(time_step - 1)[parent], vertex, boost_graph);
            }
        }
    }
}

template <reach_flow::executors::TracksParents T> size_t ReachGraph<T>::num_nodes() const {
    auto [begin, end] = boost::vertices(filter_deleted());
    return std::distance(begin, end);
}

template <reach_flow::executors::TracksParents T>
std::vector<typename ReachGraph<T>::Vertex> ReachGraph<T>::get_vertices() const {
    auto [begin, end] = boost::vertices(filter_deleted());
    return std::vector<Vertex>{begin, end};
}

template <reach_flow::executors::TracksParents T>
std::vector<typename ReachGraph<T>::Vertex> ReachGraph<T>::get_vertices_at_step(int time_step) const {
    auto [begin, end] = boost::vertices(filter_deleted());
    std::vector<Vertex> vertices{};
    for (auto it = begin; it != end; ++it) {
        if (boost_graph[*it].time_step == time_step) {
            vertices.emplace_back(*it);
        }
    }
    return vertices;
}

template <reach_flow::executors::TracksParents T>
std::vector<std::shared_ptr<T>> ReachGraph<T>::get_nodes_at_step(int time_step) const {
    auto vertices = get_vertices_at_step(time_step);
    std::vector<std::shared_ptr<T>> nodes;
    nodes.reserve(vertices.size());
    for (const auto &vertex : vertices) {
        nodes.emplace_back(boost_graph[vertex].node);
    }
    return nodes;
}

template <reach_flow::executors::TracksParents T> std::vector<typename ReachGraph<T>::Vertex>
ReachGraph<T>::add_nodes(int time_step, std::vector<std::shared_ptr<T>> nodes) {
    initial_time_step = std::min(initial_time_step, time_step);
    final_time_step = std::max(final_time_step, time_step);
    std::vector<Vertex> vertices;
    vertices.reserve(nodes.size());
    for (auto &node : nodes) {
        const auto &vertex = boost::add_vertex({time_step, std::move(node), false}, boost_graph);
        vertices.emplace_back(vertex);
    }
    return vertices;
}

template <reach_flow::executors::TracksParents T>
void ReachGraph<T>::add_edge(ReachGraph::Vertex src, ReachGraph::Vertex dst) {
    boost::add_edge(src, dst, boost_graph);
}

template <reach_flow::executors::TracksParents T> void ReachGraph<T>::remove_vertex(ReachGraph::Vertex vertex) {
    boost_graph[vertex].deleted = true;
}

template <reach_flow::executors::TracksParents T>
std::vector<typename ReachGraph<T>::Vertex> ReachGraph<T>::get_predecessors(ReachGraph::Vertex vertex) const {
    auto [begin, end] = boost::in_edges(vertex, filter_deleted());
    std::vector<Vertex> predecessors{};
    for (auto it = begin; it != end; ++it) {
        predecessors.emplace_back(boost::source(*it, boost_graph));
    }
    return predecessors;
}

template <reach_flow::executors::TracksParents T>
std::vector<typename ReachGraph<T>::Vertex> ReachGraph<T>::get_successors(ReachGraph::Vertex vertex) const {
    auto [begin, end] = boost::out_edges(vertex, filter_deleted());
    std::vector<Vertex> successors{};
    for (auto it = begin; it != end; ++it) {
        successors.emplace_back(boost::target(*it, boost_graph));
    }
    return successors;
}

template <reach_flow::executors::TracksParents T>
ReachGraph<T> ReachGraph<T>::filter_by_vertices(const std::unordered_set<Vertex> &vertices) const {
    return filter_graph(std::function([&vertices](Vertex vert) { return vertices.contains(vert); }));
}

template <reach_flow::executors::TracksParents T>
ReachGraph<T> ReachGraph<T>::filter_by_lon_trajectory(const std::unordered_map<int, double> &lon_trajectory) const {
    for (auto i = get_initial_time_step(); i <= get_final_time_step(); ++i) {
        if (!lon_trajectory.contains(i)) {
            throw std::invalid_argument(
                "The longitudinal trajectory must have a value for each time step in the graph.");
        }
    }

    constexpr double tolerance = 10e-3;
    return filter_graph(std::function([this, &lon_trajectory](Vertex vert) {
        const auto &prop = boost_graph[vert];
        const auto position_rectangle = prop.node->get_set().position_rectangle();
        const auto lon_point = lon_trajectory.at(prop.time_step);
        return position_rectangle.x_min - tolerance <= lon_point && position_rectangle.x_max + tolerance >= lon_point;
    }));
}

template <reach_flow::executors::TracksParents T>
ReachGraph<T> ReachGraph<T>::filter_graph(const std::function<bool(Vertex)> &should_keep_vertex) const {
    auto filtered = boost::filtered_graph(filter_deleted(), boost::keep_all{}, should_keep_vertex);

    Graph new_graph;
    boost::copy_graph(filtered, new_graph);
    return ReachGraph<T>(std::move(new_graph), initial_time_step, final_time_step);
}

} // namespace reach_flow::reach_graph
