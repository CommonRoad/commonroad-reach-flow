#pragma once

#include "cr_reach_flow/executors/tracks_parents.hpp"

#include <boost/graph/adjacency_list.hpp>
#include <boost/graph/graph_traits.hpp>

#include <unordered_map>

namespace reach_flow::data_structure {
template <reach_flow::executors::TracksParents T> class ReachGraph {
    // Types
  private:
    using VProperty = std::pair<size_t, std::shared_ptr<T>>;
    using Graph = boost::adjacency_list<boost::vecS, boost::vecS, boost::bidirectionalS, VProperty>;
    using DegreeSizeType = boost::graph_traits<Graph>::degree_size_type;

  public:
    using Vertex = boost::graph_traits<Graph>::vertex_descriptor;

    // Members
  private:
    Graph boost_graph;
    std::unordered_map<size_t, std::vector<Vertex>> vertices_over_time;

  public:
    ReachGraph(std::unordered_map<size_t, std::vector<std::shared_ptr<T>>> nodes_over_time);

    VProperty &operator[](Vertex vertex) { return boost_graph[vertex]; }

    VProperty &operator[](Vertex vertex) const { return boost_graph[vertex]; }

    const std::vector<Vertex> &get_vertices_at_time_step(size_t time_step) const {
        return vertices_over_time.at(time_step);
    }

    void remove_vertex(Vertex vertex);

    DegreeSizeType num_successors(Vertex vertex) const { return boost::out_degree(vertex, boost_graph); }

    std::vector<Vertex> get_successors(Vertex vertex) const;

    DegreeSizeType num_predecessors(Vertex vertex) const { return boost::in_degree(vertex, boost_graph); }

    std::vector<Vertex> get_predecessors(Vertex vertex) const;
};

template <reach_flow::executors::TracksParents T>
ReachGraph<T>::ReachGraph(std::unordered_map<size_t, std::vector<std::shared_ptr<T>>> nodes_over_time) {
    vertices_over_time.reserve(nodes_over_time.size());
    // Add nodes to the graph
    for (auto &[time_step, nodes] : nodes_over_time) {
        vertices_over_time[time_step].reserve(nodes.size());
        for (auto &node : nodes) {
            auto desc = boost::add_vertex({time_step, std::move(node)}, boost_graph);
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
std::vector<typename ReachGraph<T>::Vertex> ReachGraph<T>::get_predecessors(ReachGraph::Vertex vertex) const {
    auto [begin, end] = boost::in_edges(vertex, boost_graph);
    std::vector<Vertex> predecessors;
    for (auto it = begin; it != end; ++it) {
        predecessors.emplace_back(boost::source(*it, boost_graph));
    }
    return predecessors;
}

template <reach_flow::executors::TracksParents T>
std::vector<typename ReachGraph<T>::Vertex> ReachGraph<T>::get_successors(ReachGraph::Vertex vertex) const {
    auto [begin, end] = boost::out_edges(vertex, boost_graph);
    std::vector<Vertex> successors;
    for (auto it = begin; it != end; ++it) {
        successors.emplace_back(boost::target(*it, boost_graph));
    }
    return successors;
}

template <reach_flow::executors::TracksParents T> void ReachGraph<T>::remove_vertex(ReachGraph::Vertex vertex) {
    // remove the vertex from the time step map
    std::erase(vertices_over_time.at(boost_graph[vertex].first), vertex);
    // remove edges referencing the vertex
    boost::clear_vertex(vertex, boost_graph);
    // remove the vertex
    boost::remove_vertex(vertex, boost_graph);
}

} // namespace reach_flow::data_structure
