#include <planner/drhcr/drhcr.hpp>
#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <utils/assert.hpp>
#include <utils/time.hpp>
#include <queue>
#include <algorithm>
#include <iostream>

DRHCR::DRHCR(uint32_t num_agents) {
    plans.resize(num_agents);
    W = get_drhcr_w();
    K = get_drhcr_k();
    if (K == 0) K = W;
    steps_remaining.resize(num_agents);
    // Initial staggered steps remaining
    for (uint32_t r = 0; r < num_agents; r++) {
        steps_remaining[r] = (r % K) + 1;
    }
    map_size = get_map().get_size();
    edges_size = get_graph().get_edges_size();
    
    visited.assign(get_graph().get_nodes_size(), std::vector<uint32_t>(W + 1, 0));
}

DRHCR::~DRHCR() {
}

void DRHCR::build_reservations(const Robots &robots) {
    pos_reservations.assign(W + 1, std::vector<int32_t>(map_size, -1));
    edge_reservations.assign(W + 1, std::vector<int32_t>(edges_size + 1, -1));

    for (uint32_t r = 0; r < robots.size(); r++) {
        uint32_t current_node = robots[r].node;
        uint32_t current_pos = get_graph().get_pos(current_node).get_pos();
        pos_reservations[0][current_pos] = r;

        if (robots[r].is_disable()) {
            // Disabled agents (including endpoint-waiting) are immovable obstacles
            for (uint32_t t = 1; t <= W; t++) {
                pos_reservations[t][current_pos] = r;
            }
            continue;
        }

        // If it's a non-no-op agent, add its path to reservations
        if (!plans[r].empty()) {
            for (uint32_t i = 0; i < plans[r].size() && i < W; i++) {
                ActionType action = plans[r][i];
                uint32_t next_node = get_graph().get_to_node(current_node, static_cast<uint32_t>(action));
                uint32_t edge = get_graph().get_to_edge(current_node, static_cast<uint32_t>(action));
                uint32_t next_pos = get_graph().get_pos(next_node).get_pos();
                
                uint32_t t = i + 1;
                pos_reservations[t][next_pos] = r;
                if (edge != 0) {
                    edge_reservations[t][edge] = r;
                }
                current_node = next_node;
                current_pos = next_pos;
            }
            // For the remaining time up to W, it stays at the final position
            for (uint32_t t = plans[r].size() + 1; t <= W; t++) {
                pos_reservations[t][current_pos] = r;
            }
        } else {
            // It's a no-op agent, it waits at its current position until planned
            for (uint32_t t = 1; t <= W; t++) {
                pos_reservations[t][current_pos] = r;
            }
        }
    }
}

void DRHCR::clear_reservation(uint32_t r, uint32_t start_node) {
    uint32_t current_node = start_node;
    uint32_t current_pos = get_graph().get_pos(current_node).get_pos();

    if (pos_reservations[0][current_pos] == static_cast<int32_t>(r)) {
        pos_reservations[0][current_pos] = -1;
    }

    if (plans[r].empty()) {
        for (uint32_t t = 1; t <= W; t++) {
            if (pos_reservations[t][current_pos] == static_cast<int32_t>(r)) {
                pos_reservations[t][current_pos] = -1;
            }
        }
    } else {
        for (uint32_t i = 0; i < plans[r].size() && i < W; i++) {
            ActionType action = plans[r][i];
            uint32_t next_node = get_graph().get_to_node(current_node, static_cast<uint32_t>(action));
            uint32_t edge = get_graph().get_to_edge(current_node, static_cast<uint32_t>(action));
            uint32_t next_pos = get_graph().get_pos(next_node).get_pos();
            
            uint32_t t = i + 1;
            if (pos_reservations[t][next_pos] == static_cast<int32_t>(r)) {
                pos_reservations[t][next_pos] = -1;
            }
            if (edge != 0 && edge_reservations[t][edge] == static_cast<int32_t>(r)) {
                edge_reservations[t][edge] = -1;
            }
            current_node = next_node;
        }
        
        current_pos = get_graph().get_pos(current_node).get_pos();
        for (uint32_t t = plans[r].size() + 1; t <= W; t++) {
            if (pos_reservations[t][current_pos] == static_cast<int32_t>(r)) {
                pos_reservations[t][current_pos] = -1;
            }
        }
    }
}

void DRHCR::add_reservation(uint32_t r, uint32_t start_node, const std::vector<ActionType> &path) {
    uint32_t current_node = start_node;
    uint32_t current_pos = get_graph().get_pos(current_node).get_pos();
    pos_reservations[0][current_pos] = r;

    for (uint32_t i = 0; i < path.size() && i < W; i++) {
        ActionType action = path[i];
        uint32_t next_node = get_graph().get_to_node(current_node, static_cast<uint32_t>(action));
        uint32_t edge = get_graph().get_to_edge(current_node, static_cast<uint32_t>(action));
        uint32_t next_pos = get_graph().get_pos(next_node).get_pos();
        
        uint32_t t = i + 1;
        pos_reservations[t][next_pos] = r;
        if (edge != 0) {
            edge_reservations[t][edge] = r;
        }
        current_node = next_node;
        current_pos = next_pos;
    }
    for (uint32_t t = path.size() + 1; t <= W; t++) {
        pos_reservations[t][current_pos] = r;
    }
}

bool DRHCR::has_higher_priority(uint32_t a, uint32_t b, const Robots &robots) const {
    if (robots[a].priority != robots[b].priority) {
        return robots[a].priority < robots[b].priority;
    }
    return a < b;
}

uint32_t DRHCR::compute_dynamic_k(uint32_t r, const std::vector<ActionType>& path, const Robots &robots) {
    if (path.empty()) return 1;

    for (uint32_t i = 0; i < path.size(); i++) {
        if (path[i] == ActionType::WAIT) {
            return std::min(K, std::max<uint32_t>(1, i));
        }
    }

    return K;
}

std::vector<ActionType> DRHCR::plan_agent(uint32_t r, const Robots &robots) {
    uint32_t start_node = robots[r].node;
    uint32_t target = robots[r].target;

    std::vector<State> closed;
    visited_counter++;

    std::priority_queue<State, std::vector<State>, std::greater<State>> open;

    uint32_t start_h = get_hm().get(start_node, target);
    open.push({start_node, 0, start_h, 0, static_cast<uint32_t>(-1), ActionType::WAIT});
    closed.push_back({start_node, 0, start_h, 0, static_cast<uint32_t>(-1), ActionType::WAIT});
    visited[start_node][0] = visited_counter;

    int32_t best_state_at_W = -1;
    uint32_t min_h_at_W = static_cast<uint32_t>(-1);

    while (!open.empty()) {
        State curr = open.top();
        open.pop();

        if (curr.t == W) {
            uint32_t h = get_hm().get(curr.node, target);
            if (h < min_h_at_W) {
                min_h_at_W = h;
                best_state_at_W = curr.id;
            }
            if (h == 0) break; // Found a full path to target!
            continue;
        }

        uint32_t curr_pos = get_graph().get_pos(curr.node).get_pos();

        for (uint32_t action_idx = 0; action_idx < ACTIONS_NUM; action_idx++) {
            ActionType action = static_cast<ActionType>(action_idx);
            uint32_t next_node = get_graph().get_to_node(curr.node, action_idx);
            uint32_t edge = get_graph().get_to_edge(curr.node, action_idx);

            if (next_node == 0) continue;

            uint32_t next_pos = get_graph().get_pos(next_node).get_pos();
            uint32_t t = curr.t + 1;

            // Check hard constraints
            int32_t blocking_pos = pos_reservations[t][next_pos];
            if (blocking_pos != -1 && blocking_pos != static_cast<int32_t>(r)) {
                continue;
            }

            int32_t blocking_edge = -1;
            if (edge != 0) {
                blocking_edge = edge_reservations[t][edge];
            }
            if (blocking_edge != -1 && blocking_edge != static_cast<int32_t>(r)) {
                continue;
            }


            if (visited[next_node][t] == visited_counter) {
                continue; // Already visited
            }

            visited[next_node][t] = visited_counter;

            uint32_t h = get_hm().get(next_node, target);
            uint32_t g = t;
            uint32_t next_id = closed.size();

            State next_state = {next_node, t, g + h, next_id, curr.id, action};
            open.push(next_state);
            closed.push_back(next_state);
        }
    }

    std::vector<ActionType> path;
    if (best_state_at_W == -1) {
        return path;
    }

    // Reconstruct path
    uint32_t curr_id = best_state_at_W;
    while (curr_id != 0) {
        path.push_back(closed[curr_id].action);
        curr_id = closed[curr_id].p_id;
    }
    std::reverse(path.begin(), path.end());

    return path;
}

void DRHCR::plan(Robots &robots, const TaskPool &task_pool, uint32_t lookahead, TimePoint end_time) {
    std::vector<uint32_t> agents_to_plan;
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (robots[r].is_disable()) continue;

        if (steps_remaining[r] > 0) {
            steps_remaining[r]--;
        }
        
        bool need_replan = (steps_remaining[r] == 0) || plans[r].empty();
        if (need_replan) {
            agents_to_plan.push_back(r);
        }
    }

    std::sort(agents_to_plan.begin(), agents_to_plan.end(), [&](uint32_t a, uint32_t b) {
        return has_higher_priority(a, b, robots);
    });

    build_reservations(robots);

    for (uint32_t r : agents_to_plan) {
        if (get_now() >= end_time) {
            break;
        }

        std::vector<ActionType> old_plan = plans[r];
        clear_reservation(r, robots[r].node);

        std::vector<ActionType> path = plan_agent(r, robots);
        
        if (path.empty()) {
            // Restore old plan if no valid path was found to prevent overwriting higher priority agents
            path = old_plan;
            while (path.size() < W) {
                path.push_back(ActionType::WAIT);
            }
        }

        plans[r] = path;

        uint32_t dynamic_K = compute_dynamic_k(r, plans[r], robots);
        if (steps_remaining[r] == K) {
            steps_remaining[r] = dynamic_K;
        } else {
            steps_remaining[r] = std::min(steps_remaining[r], dynamic_K);
        }

        add_reservation(r, robots[r].node, plans[r]);
    }
}

std::vector<ActionType> DRHCR::get_actions(const Robots &robots) {
    std::vector<ActionType> actions(robots.size(), ActionType::WAIT);
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (!plans[r].empty()) {
            actions[r] = plans[r].front();
            plans[r].erase(plans[r].begin());
        }
    }
    return actions;
}
