#pragma once

#include <environment/robot.hpp>
#include <environment/task.hpp>
#include <environment/position.hpp>
#include <vector>
#include <utils/time.hpp>
#include <unordered_set>

struct DirtyKey {
    uint32_t node;
    uint32_t t;
    int32_t displaced_agent;

    bool operator==(const DirtyKey& other) const {
        return node == other.node && t == other.t && displaced_agent == other.displaced_agent;
    }
};

struct DirtyKeyHash {
    std::size_t operator()(const DirtyKey& k) const {
        return std::hash<uint32_t>()(k.node) ^ (std::hash<uint32_t>()(k.t) << 1) ^ (std::hash<int32_t>()(k.displaced_agent) << 2);
    }
};

class DRHCRPush {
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

    // A* search infrastructure (two layers: clean + dirty)
    std::vector<std::vector<uint32_t>> visited_clean;
    std::unordered_set<DirtyKey, DirtyKeyHash> visited_dirty;
    uint32_t visited_counter = 0;

    // Heatmap heuristic: penalizes paths going through congested areas
    // But it's unused in the current code
    std::vector<uint32_t> heatmap;

    struct State {
        uint32_t node;
        uint32_t t;
        uint32_t f;     // g + h
        uint32_t id;
        uint32_t p_id;  // parent id
        ActionType action;
        int32_t displaced_agent; // -1 = clean, >= 0 = which agent was displaced
        bool is_dirty;           // true if displaced someone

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

    struct PlanResult {
        std::vector<ActionType> path;
        int32_t displaced_agent = -1; // -1 = clean path
        int32_t displaced_t = -1;     // Timestep of collision, -1 if clean
    };

    PlanResult plan_agent_push(uint32_t r, const Robots &robots,
                               const std::vector<bool> &avoid_mask,
                               const std::vector<bool> &in_recursion_stack,
                               uint32_t effective_priority);

    bool push_plan(uint32_t r, const Robots &robots,
                   std::vector<bool> &in_recursion_stack,
                   std::vector<uint32_t> &visit_counts,
                   uint32_t effective_priority);

    uint32_t max_revisit;

    // Profiling metrics
    uint64_t total_astar_calls = 0;
    double total_astar_time_ms = 0.0;
    uint64_t total_agents_in_queue = 0;
    double total_build_reservations_time_ms = 0.0;
    uint64_t total_plan_calls = 0;

public:
    DRHCRPush(uint32_t num_agents);

    void set_obstacles(const std::vector<Position>& obs_prev,
                       const std::vector<std::vector<Position>>& obs_trajectory);

    void plan(Robots &robots, const TaskPool &task_pool, uint32_t lookahead, TimePoint end_time);

    std::vector<ActionType> get_actions(const Robots &robots);
};
