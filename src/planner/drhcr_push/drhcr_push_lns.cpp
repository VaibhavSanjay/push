#include <planner/drhcr_push/drhcr_push_lns.hpp>
#include <environment/heuristic_matrix.hpp>

DRHCRPushLNS::DRHCRPushLNS(uint32_t num_agents) : DRHCRPush(num_agents) {}

uint32_t DRHCRPushLNS::get_lns_steps() const {
    return lns_steps;
}

double DRHCRPushLNS::compute_score(const Robots &robots) const {
    double score = 0;
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (robots[r].is_disable()) continue;
        if (plans[r].empty()) continue; // No plan means no score calculation

        // Trace the plan to find end node
        Position curr_pos = robots[r].pos;
        for (auto action : plans[r]) {
            curr_pos = curr_pos.simulate(action);
        }
        uint32_t end_node = get_graph().get_node(curr_pos);

        uint32_t target = robots[r].target;
        if (target == 0) {
            target = robots[r].pos.get_pos();
        }

        // Add heuristic distance to target
        score += get_hm().get(end_node, target);
    }
    return score;
}

bool DRHCRPushLNS::consider(double old_score, double new_score) const {
    return new_score <= old_score;
}

bool DRHCRPushLNS::lns_try_replan(uint32_t r, const Robots &robots) {
    if (robots[r].is_disable() || plans[r].empty()) return false;

    // Snapshot state
    auto old_plans = plans;
    auto old_pos_reservations = pos_reservations;
    auto old_edge_reservations = edge_reservations;
    auto old_steps_remaining = steps_remaining;
    
    // Clear reservation for agent r
    clear_reservation(r, robots[r].node);
    plans[r].clear();

    // Replan using push_plan
    std::vector<bool> in_recursion_stack(robots.size(), false);
    std::vector<uint32_t> visit_counts(robots.size(), 0);
    if (!push_plan(r, robots, in_recursion_stack, visit_counts, r)) {
        // Planning failed, restore state
        plans = old_plans;
        pos_reservations = old_pos_reservations;
        edge_reservations = old_edge_reservations;
        steps_remaining = old_steps_remaining;
        return false;
    }
    steps_remaining[r] = K;

    // Evaluate new score
    double new_score = compute_score(robots);
    if (consider(cur_score, new_score)) {
        cur_score = new_score;
        return true;
    } else {
        // Revert
        plans = old_plans;
        pos_reservations = old_pos_reservations;
        edge_reservations = old_edge_reservations;
        steps_remaining = old_steps_remaining;
        return false;
    }
}

void DRHCRPushLNS::plan(Robots &robots, const TaskPool &task_pool, 
                        uint32_t lookahead, TimePoint end_time, uint64_t seed) {
    // Initial plan
    DRHCRPush::plan(robots, task_pool, lookahead, end_time);

    // LNS loop
    cur_score = compute_score(robots);
    rnd = Randomizer(seed);
    
    std::vector<uint32_t> candidates;
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (!robots[r].is_disable() && !plans[r].empty()) {
            candidates.push_back(r);
        }
    }

    while (get_now() < end_time) {
        std::shuffle(candidates.begin(), candidates.end(), rnd.generator);
        bool improved = false;
        for (uint32_t r : candidates) {
            if (get_now() >= end_time) break;
            if (lns_try_replan(r, robots)) {
                improved = true;
            }
            lns_steps++;
        }
        if (!improved) break; // Reached local optima for all candidates
    }
}
