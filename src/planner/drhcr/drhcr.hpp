#pragma once

#include <environment/robot.hpp>
#include <environment/task.hpp>
#include <environment/position.hpp>
#include <vector>
#include <utils/time.hpp>
#include <unordered_set>

class DRHCR {
protected:
    std::vector<std::vector<ActionType>> plans;
    uint32_t W;
    uint32_t K;
    std::vector<uint32_t> steps_remaining;
    uint32_t map_size;
    uint32_t edges_size;

    // pos_reservations[t][pos] = robot_id or -1
    std::vector<std::vector<int32_t>> pos_reservations;
    // edge_reservations[t][edge] = robot_id or -1
    std::vector<std::vector<int32_t>> edge_reservations;

    // A* search infrastructure
    std::vector<std::vector<uint32_t>> visited;
    uint32_t visited_counter = 0;

    struct State {
        uint32_t node;
        uint32_t t;
        uint32_t f;     // g + h
        uint32_t id;
        uint32_t p_id;  // parent id
        ActionType action;

        bool operator>(const State &other) const {
            if (f != other.f) return f > other.f;
            return t < other.t;
        }
    };

    void build_reservations(const Robots &robots);
    void clear_reservation(uint32_t r, uint32_t start_node);
    void add_reservation(uint32_t r, uint32_t start_node,
                         const std::vector<ActionType> &path);

    bool has_higher_priority(uint32_t a, uint32_t b, const Robots &robots) const;
    uint32_t compute_dynamic_k(uint32_t r, const std::vector<ActionType>& path, const Robots &robots);

    // Returns path. Path is empty on failure.
    std::vector<ActionType> plan_agent(uint32_t r, const Robots &robots);

public:
    DRHCR(uint32_t num_agents);
    ~DRHCR();

    void plan(Robots &robots, const TaskPool &task_pool, uint32_t lookahead, TimePoint end_time);

    std::vector<ActionType> get_actions(const Robots &robots);
};
