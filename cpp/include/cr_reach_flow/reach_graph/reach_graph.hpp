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
    using VProperty = std::pair<int, std::shared_ptr<T>>;
    // Use boost::listS for vertices and edges so that descriptors remain valid after removing nodes
    using Graph = boost::adjacency_list<boost::listS, boost::listS, boost::bidirectionalS, VProperty>;
    using DegreeSizeType = boost::graph_traits<Graph>::degree_size_type;

  public:
    using Vertex = boost::graph_traits<Graph>::vertex_descriptor;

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

  public:
    /**
     * Create an empty reachability graph.
     */
    ReachGraph()
        : initial_time_step(std::numeric_limits<int>::max()), final_time_step(std::numeric_limits<int>::min()) {}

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
    VProperty &operator[](Vertex vertex) { return boost_graph[vertex]; }

    /**
     * Get the information stored in the vertex.
     *
     * @param vertex A vertex descriptor.
     * @return A pair of the time step and the reach node.
     */
    const VProperty &operator[](Vertex vertex) const { return boost_graph[vertex]; }

    /**
     * Get the number of nodes in the graph.
     *
     * @return The number of nodes in the graph.
     */
    size_t num_nodes() const { return boost::num_vertices(boost_graph); }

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
     * @return
     */
    std::vector<std::shared_ptr<T>> get_nodes_at_step(int time_step) const;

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
    DegreeSizeType num_successors(Vertex vertex) const { return boost::out_degree(vertex, boost_graph); }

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
    DegreeSizeType num_predecessors(Vertex vertex) const { return boost::in_degree(vertex, boost_graph); }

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
            auto desc = boost::add_vertex({time_step, std::make_shared<T>(*node)}, boost_graph);
            vertices_over_time.at(time_step).emplace_back(desc);
        }
    }

    // Add edges according to the parent relation
    for (const auto &[time_step, vertices] : vertices_over_time) {
        for (const auto &vertex : vertices) {
            const auto &parents = boost_graph[vertex].second->get_parent_ids();
            if (!parents.empty() && !vertices_over_time.contains(time_step - 1)) {
                throw std::invalid_argument("Parents at initial time step must be empty");
            }
            for (const auto &parent : parents) {
                boost::add_edge(vertices_over_time.at(time_step - 1)[parent], vertex, boost_graph);
            }
        }
    }
}

template <reach_flow::executors::TracksParents T>
std::vector<typename ReachGraph<T>::Vertex> ReachGraph<T>::get_vertices_at_step(int time_step) const {
    auto [begin, end] = boost::vertices(boost_graph);
    std::vector<Vertex> vertices{};
    for (auto it = begin; it != end; ++it) {
        if (boost_graph[*it].first == time_step) {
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
        nodes.emplace_back(boost_graph[vertex].second);
    }
    return nodes;
}

template <reach_flow::executors::TracksParents T>
std::vector<typename ReachGraph<T>::Vertex> ReachGraph<T>::add_nodes(int time_step, std::vector<T> nodes) {
    initial_time_step = std::min(initial_time_step, time_step);
    final_time_step = std::max(final_time_step, time_step);
    std::vector<Vertex> vertices;
    vertices.reserve(nodes.size());
    for (auto &node : nodes) {
        const auto &vertex = boost::add_vertex({time_step, std::make_shared<T>(std::move(node))}, boost_graph);
        vertices.emplace_back(vertex);
    }
    return vertices;
}

template <reach_flow::executors::TracksParents T>
void ReachGraph<T>::add_edge(ReachGraph::Vertex src, ReachGraph::Vertex dst) {
    boost::add_edge(src, dst, boost_graph);
}

template <reach_flow::executors::TracksParents T> void ReachGraph<T>::remove_vertex(ReachGraph::Vertex vertex) {
    // remove edges referencing the vertex
    boost::clear_vertex(vertex, boost_graph);
    // remove the vertex
    boost::remove_vertex(vertex, boost_graph);
}

template <reach_flow::executors::TracksParents T>
std::vector<typename ReachGraph<T>::Vertex> ReachGraph<T>::get_predecessors(ReachGraph::Vertex vertex) const {
    auto [begin, end] = boost::in_edges(vertex, boost_graph);
    std::vector<Vertex> predecessors{};
    for (auto it = begin; it != end; ++it) {
        predecessors.emplace_back(boost::source(*it, boost_graph));
    }
    return predecessors;
}

template <reach_flow::executors::TracksParents T>
std::vector<typename ReachGraph<T>::Vertex> ReachGraph<T>::get_successors(ReachGraph::Vertex vertex) const {
    auto [begin, end] = boost::out_edges(vertex, boost_graph);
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
        const auto &prop = (*this)[vert];
        const auto position_rectangle = prop.second->get_set().position_rectangle();
        const auto lon_point = lon_trajectory.at(prop.first);
        return position_rectangle.x_min - tolerance <= lon_point && position_rectangle.x_max + tolerance >= lon_point;
    }));
}

template <reach_flow::executors::TracksParents T>
ReachGraph<T> ReachGraph<T>::filter_graph(const std::function<bool(Vertex)> &should_keep_vertex) const {
    auto filtered = boost::filtered_graph(boost_graph, boost::keep_all{}, should_keep_vertex);

    // We need to create an index map manually to copy the boost graph, since we use listS as vertex storage
    // see https://www.boost.org/doc/libs/1_85_0/libs/graph/doc/copy_graph.html
    std::map<Vertex, size_t> index_map;
    size_t index = 0;
    for (auto [it, end] = boost::vertices(boost_graph); it != end; ++it) {
        index_map[*it] = index++;
    }

    Graph new_graph;
    boost::copy_graph(filtered, new_graph, boost::vertex_index_map(boost::make_assoc_property_map(index_map)));
    return ReachGraph<T>(std::move(new_graph), initial_time_step, final_time_step);
}

} // namespace reach_flow::reach_graph
