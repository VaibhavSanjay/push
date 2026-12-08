#pragma once

#include <environment/answer.hpp>



#include <environment/robot.hpp>
#include <environment/task.hpp>
#include <planner/drhcr_push/drhcr_push.hpp>
#include <planner/drhcr_push/drhcr_push_lns.hpp>
#include <planner/drhcr/drhcr.hpp>
#include <scheduler/greedy/greedy_scheduler.hpp>
#include <utils/randomizer.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

class TestSystem {

    uint32_t timestep = 0;

    Robots robots;

    TaskPool task_pool;

    std::vector<uint32_t> finished_tasks;

    std::unique_ptr<GreedyScheduler> greedy_scheduler;

    Randomizer rnd;



    std::unique_ptr<DRHCRPush> drhcr_push_planner;

    std::unique_ptr<DRHCRPushLNS> drhcr_push_lns_planner;

    std::unique_ptr<DRHCR> drhcr_planner;

    std::vector<uint32_t> epibt_prev_operations;

    std::vector<uint32_t> endpoint_wait_remaining;
    std::vector<uint32_t> endpoint_wait_last_update;

    void build_random_agents();

    void update(Answer &answer);

    std::vector<uint32_t> get_schedule();

    std::vector<ActionType> get_actions();

public:
    TestSystem(Robots robots, TaskPool task_pool);

    Answer simulate(uint32_t steps_num);
};
