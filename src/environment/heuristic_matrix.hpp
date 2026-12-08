#pragma once

#include <environment/graph.hpp>
#include <mutex>
#include <memory>

class HeuristicMatrix {
    // matrix[target (map pos)][source (graph node)] = dist[source -> target]
    mutable std::vector<std::vector<uint16_t>> matrix;
    mutable std::unique_ptr<std::mutex[]> mutexes;

    void build(uint32_t source, const Graph &graph) const;

public:
    HeuristicMatrix() = default;

    explicit HeuristicMatrix(const Graph &graph);

    // source is graph node
    // target is map pos
    // if dest is NONE(zero), then returns INVALID_DIST
    [[nodiscard]] uint32_t get(uint32_t source, uint32_t target) const;
};

HeuristicMatrix &get_hm();
