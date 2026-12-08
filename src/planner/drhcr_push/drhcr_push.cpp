#include <planner/drhcr_push/drhcr_push.hpp>
#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <utils/assert.hpp>
#include <utils/time.hpp>
#include <queue>
#include <algorithm>
#include <iostream>

DRHCRPush::DRHCRPush(uint32_t num_agents) {
    plans.resize(num_agents);
    W = get_drhcr_w();
    K = get_drhcr_k();
    max_revisit = get_drhcr_max_replan();
    if (K == 0) K = W;
    steps_remaining.resize(num_agents);
    // Initial staggered steps remaining
    for (uint32_t r = 0; r < num_agents; r++) {
        steps_remaining[r] = (r % K) + 1;
    }
    map_size = get_map().get_size();
    edges_size = get_graph().get_edges_size();
    
    visited_clean.assign(get_graph().get_nodes_size(), std::vector<uint32_t>(W + 1, 0));

    heatmap.assign(get_graph().get_nodes_size() + 1, 0);
}

void DRHCRPush::build_reservations(const Robots &robots) {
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

void DRHCRPush::clear_reservation(uint32_t r, uint32_t start_node) {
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

void DRHCRPush::add_reservation(uint32_t r, uint32_t start_node, const std::vector<ActionType> &path) {
    // Reserve table for this agent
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

bool DRHCRPush::has_higher_priority(uint32_t a, uint32_t b, const Robots &robots) const {
    if (robots[a].priority != robots[b].priority) {
        return robots[a].priority < robots[b].priority;
    }
    return a < b;
}

uint32_t DRHCRPush::compute_dynamic_k(uint32_t r, const std::vector<ActionType>& path, const Robots &robots) {
    if (path.empty()) return 1;

    for (uint32_t i = 0; i < path.size(); i++) {
        if (path[i] == ActionType::WAIT) {
            return std::min(K, std::max<uint32_t>(1, i));
        }
    }

    return K;
}

DRHCRPush::PlanResult DRHCRPush::plan_agent_push(uint32_t r, const Robots &robots,
                                                 const std::vector<bool> &avoid_mask,
                                                 const std::vector<bool> &in_recursion_stack,
                                                 uint32_t effective_priority) {
    Timer astar_timer;
    total_astar_calls++;
    uint32_t start_node = robots[r].node;
    uint32_t target = robots[r].target;

    std::vector<State> closed;
    visited_counter++;
    visited_dirty.clear();

    std::priority_queue<State, std::vector<State>, std::greater<State>> open;

    uint32_t start_h = get_hm().get(start_node, target); // + heatmap[start_node];
    open.push({start_node, 0, start_h, 0, static_cast<uint32_t>(-1), ActionType::WAIT, -1, false});
    closed.push_back({start_node, 0, start_h, 0, static_cast<uint32_t>(-1), ActionType::WAIT, -1, false});
    visited_clean[start_node][0] = visited_counter;

    int32_t best_state_at_W = -1;
    uint32_t min_h_at_W = static_cast<uint32_t>(-1);

    while (!open.empty()) {
        State curr = open.top();
        open.pop();

        if (curr.t == W) {
            uint32_t h = get_hm().get(curr.node, target); // + heatmap[curr.node];
            if (h < min_h_at_W) {
                min_h_at_W = h;
                best_state_at_W = curr.id;
            }
            if (h == 0) break; // reached target
            continue;
        }

        for (uint32_t a = 0; a < ACTIONS_NUM; a++) {
            ActionType action = static_cast<ActionType>(a);
            uint32_t next_node = get_graph().get_to_node(curr.node, a);
            if (!next_node) continue; // Invalid action

            uint32_t next_pos = get_graph().get_pos(next_node).get_pos();
            uint32_t edge = get_graph().get_to_edge(curr.node, a);
            uint32_t next_t = curr.t + 1;

            // Find conflicts
            int32_t conflicting_agent1 = -1;
            int32_t conflicting_agent2 = -1;

            int32_t agent_at_pos = pos_reservations[next_t][next_pos];
            if (agent_at_pos != -1 && agent_at_pos != static_cast<int32_t>(r)) {
                conflicting_agent1 = agent_at_pos;
            }
            if (edge != 0) {
                int32_t agent_at_edge = edge_reservations[next_t][edge];
                if (agent_at_edge != -1 && agent_at_edge != static_cast<int32_t>(r)) {
                    conflicting_agent2 = agent_at_edge;
                }
            }

            bool conflict_ok = true;
            bool new_dirty = curr.is_dirty;
            int32_t new_displaced = curr.displaced_agent;

            auto process_conflict = [&](int32_t c_agent) {
                if (c_agent == -1) return true;
                if (robots[c_agent].is_disable() || has_higher_priority(c_agent, effective_priority, robots) || avoid_mask[c_agent * (W + 1) + next_t] || in_recursion_stack[c_agent]) {
                    return false; // blocked
                }
                // Lower-priority agent, not in avoid_set
                if (!new_dirty) {
                    new_dirty = true;
                    new_displaced = c_agent;
                    return true;
                } else if (new_displaced == c_agent) {
                    return true; // Allowed to pass through the same agent again
                } else {
                    return false; // cannot displace a second agent
                }
            };

            if (!process_conflict(conflicting_agent1)) conflict_ok = false;
            if (conflict_ok && !process_conflict(conflicting_agent2)) conflict_ok = false;

            if (!conflict_ok) continue; // blocked

            // Visited checks
            if (!new_dirty) {
                if (visited_clean[next_node][next_t] == visited_counter) {
                    continue;
                }
                visited_clean[next_node][next_t] = visited_counter;
            } else {
                DirtyKey key = {next_node, next_t, new_displaced};
                if (visited_dirty.count(key)) {
                    continue;
                }
                visited_dirty.insert(key);
            }

            uint32_t h = get_hm().get(next_node, target); // + heatmap[next_node];
            uint32_t f = next_t + h; // + (h >> 2);

            // Prefer to stay at the goal: heavily penalize moving away if we are already there
            uint32_t curr_h = get_hm().get(curr.node, target);
            if (curr_h == 0 && h != 0) {
                f += 10000;
            }
            uint32_t new_id = closed.size();

            State next_state = {next_node, next_t, f, new_id, curr.id, action, new_displaced, new_dirty};
            open.push(next_state);
            closed.push_back(next_state);
        }
    }

    if (best_state_at_W == -1) {
        total_astar_time_ms += astar_timer.get_ns() / 1e6;
        return PlanResult{std::vector<ActionType>(), -1, -1};
    }

    // Reconstruct path
    std::vector<ActionType> path;
    uint32_t curr_id = best_state_at_W;
    while (closed[curr_id].p_id != static_cast<uint32_t>(-1)) {
        path.push_back(closed[curr_id].action);
        curr_id = closed[curr_id].p_id;
    }
    std::reverse(path.begin(), path.end());
    
    int32_t final_displaced_agent = closed[best_state_at_W].displaced_agent;
    int32_t displaced_t = -1;
    if (final_displaced_agent != -1) {
        uint32_t temp_id = best_state_at_W;
        while (temp_id != static_cast<uint32_t>(-1)) {
            uint32_t parent = closed[temp_id].p_id;
            if (parent != static_cast<uint32_t>(-1) && !closed[parent].is_dirty && closed[temp_id].is_dirty) {
                displaced_t = closed[temp_id].t;
                break;
            }
            temp_id = parent;
        }
    }

    total_astar_time_ms += astar_timer.get_ns() / 1e6;
    return PlanResult{path, final_displaced_agent, displaced_t};
}

bool DRHCRPush::push_plan(uint32_t r, const Robots &robots,
                          std::vector<bool> &in_recursion_stack,
                          std::vector<uint32_t> &visit_counts,
                          uint32_t effective_priority) {
    if (visit_counts[r] >= max_revisit) {
        return false;
    }
    visit_counts[r]++;

    in_recursion_stack[r] = true;
    std::vector<bool> avoid_mask(robots.size() * (W + 1), false);

    while (true) {
        PlanResult result = plan_agent_push(r, robots, avoid_mask, in_recursion_stack, effective_priority);

        if (result.path.empty()) {
            in_recursion_stack[r] = false;
            return false;
        }

        if (result.displaced_agent == -1) {
            plans[r] = result.path;
            add_reservation(r, robots[r].node, result.path);
            in_recursion_stack[r] = false;
            
            uint32_t dynamic_K = compute_dynamic_k(r, plans[r], robots);
            if (steps_remaining[r] == K) {
                steps_remaining[r] = dynamic_K;
            } else {
                steps_remaining[r] = std::min(steps_remaining[r], dynamic_K);
            }
            return true;
        }

        uint32_t d = result.displaced_agent;

        std::vector<ActionType> saved_plans_r = plans[r];
        std::vector<ActionType> saved_plans_d = plans[d];

        clear_reservation(r, robots[r].node);
        plans[r] = result.path;
        add_reservation(r, robots[r].node, result.path);

        clear_reservation(d, robots[d].node);
        plans[d].clear();

        uint32_t next_effective_priority = has_higher_priority(d, effective_priority, robots) ? d : effective_priority;
        if (push_plan(d, robots, in_recursion_stack, visit_counts, next_effective_priority)) {
            in_recursion_stack[r] = false;
            
            uint32_t dynamic_K = compute_dynamic_k(r, plans[r], robots);
            if (steps_remaining[r] == K) {
                steps_remaining[r] = dynamic_K;
            } else {
                steps_remaining[r] = std::min(steps_remaining[r], dynamic_K);
            }
            return true;
        } else {
            clear_reservation(r, robots[r].node);
            plans[r] = saved_plans_r;
            if (!saved_plans_r.empty()) {
                add_reservation(r, robots[r].node, saved_plans_r);
            }

            clear_reservation(d, robots[d].node);
            plans[d] = saved_plans_d;
            if (!saved_plans_d.empty()) {
                add_reservation(d, robots[d].node, saved_plans_d);
            } else {
                // If it was a no-op agent, restore its implicit WAIT reservations
                uint32_t current_pos = get_graph().get_pos(robots[d].node).get_pos();
                pos_reservations[0][current_pos] = d;
                for (uint32_t t = 1; t <= W; t++) {
                    pos_reservations[t][current_pos] = d;
                }
            }

            if (result.displaced_t != -1) {
                avoid_mask[d * (W + 1) + result.displaced_t] = true;
            }
        }
    }

    in_recursion_stack[r] = false;
    return false;
}

void DRHCRPush::set_obstacles(const std::vector<Position>& obs_prev,
                             const std::vector<std::vector<Position>>& obs_trajectory) {
    // Old function that was never removed.
}

void DRHCRPush::plan(Robots &robots, const TaskPool &task_pool, uint32_t lookahead, TimePoint end_time) {
    std::vector<uint32_t> planning_queue;
    
    // Decay heatmap
    for (uint32_t& val : heatmap) {
        if (val > 0) val--;
    }
    
    // Identify no-op agents and K-replans
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (robots[r].is_disable()) continue;
        
        steps_remaining[r]--;

        bool is_noop = true;
        for (ActionType a : plans[r]) {
            if (a == ActionType::WAIT) continue;
#ifdef ENABLE_ROTATE_MODEL
            if (a == ActionType::ROTATE || a == ActionType::COUNTER_ROTATE) continue;
#endif
            is_noop = false;
            break;
        }
        
        if (is_noop) {
            uint32_t curr_pos = get_graph().get_pos(robots[r].node).get_pos();
            if (curr_pos == robots[r].target) {
                robots[r].priority = -1;
                plans[r].clear();
                continue;
            }
            plans[r].clear(); // Clear WAITs
            planning_queue.push_back(r);
        } else if (steps_remaining[r] == 0) {
            planning_queue.push_back(r);
            steps_remaining[r] = K;
        }
    }
    

    // Build Reservation table
    Timer br_timer;
    build_reservations(robots);
    total_build_reservations_time_ms += br_timer.get_ns() / 1e6;

    // Prioritize planning queue
    total_agents_in_queue += planning_queue.size();
    total_plan_calls++;
    std::stable_sort(planning_queue.begin(), planning_queue.end(), [&](uint32_t lhs, uint32_t rhs) {
        if (robots[lhs].priority != robots[rhs].priority) {
            return robots[lhs].priority < robots[rhs].priority;
        }
        return lhs < rhs;
    });

    // Plan for each agent in the planning queue
    for (uint32_t r : planning_queue) {
        if (get_now() >= end_time) {
            break;
        }

        clear_reservation(r, robots[r].node);
        plans[r].clear();

        std::vector<bool> in_recursion_stack(robots.size(), false);
        std::vector<uint32_t> visit_counts(robots.size(), 0);
        bool success = push_plan(r, robots, in_recursion_stack, visit_counts, r);

        if (!success) {
            // This shouldn't happen
            std::cout << "Agent " << r << " failed\n";
        }
    }
}

std::vector<ActionType> DRHCRPush::get_actions(const Robots &robots) {
    std::vector<ActionType> current_actions(plans.size(), ActionType::WAIT);
    for (uint32_t r = 0; r < plans.size(); r++) {
        if (!plans[r].empty()) {
            current_actions[r] = plans[r].front();
            plans[r].erase(plans[r].begin());
        }
    }
    return current_actions;
}
