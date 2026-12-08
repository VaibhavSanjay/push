#pragma once

#include <planner/drhcr_push/drhcr_push.hpp>
#include <utils/randomizer.hpp>
#include <utils/time.hpp>

class DRHCRPushLNS : public DRHCRPush {
    Randomizer rnd;
    double cur_score = 0;
    uint32_t lns_steps = 0;
    
    // Compute total score (sum of heuristic distances at plan endpoints)
    double compute_score(const Robots &robots) const;
    
    // Check if new score is acceptable (lower or equal = better)
    bool consider(double old_score, double new_score) const;
    
    // Attempt to replan agent r and all agents displaced by push_plan.
    bool lns_try_replan(uint32_t r, const Robots &robots);
    
public:
    DRHCRPushLNS(uint32_t num_agents);
    
    void plan(Robots &robots, const TaskPool &task_pool, 
              uint32_t lookahead, TimePoint end_time, uint64_t seed);
    
    uint32_t get_lns_steps() const;
};
