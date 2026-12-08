#pragma once

#include <cstdint>
#include <string>

enum class MapType : uint8_t {
    RANDOM,
    CITY,
    GAME,
    SORTATION,
    WAREHOUSE,
    WAREHOUSE2,
    SYMBIOTIC,
    DELIVERY,

    NUM
};

enum class PlannerType : uint8_t {
    PIBT,       // pibt
    EPIBT,      // epibt
    EPIBT_LNS,  // epibt + lns
    PEPIBT_LNS, // parallel epibt + lns
    DRHCR_PUSH,     // drhcr_push
    DRHCR_PUSH_LNS, // drhcr_push_lns
    DRHCR,          // drhcr

    NUM
};

enum class SchedulerType : uint8_t {
    CONST,
    GREEDY,

    NUM
};

enum class GraphGuidanceType : uint8_t {
    DISABLE,
    ENABLE,

    NUM
};

enum class PriorityType : uint8_t {
    CLOSE_GOAL,
    FAR_GOAL,

    NUM
};

// ==================================

std::string map_type_to_string(MapType type);

MapType string_to_map_type(const std::string &str);

std::string planner_type_to_string(PlannerType type);

PlannerType string_to_planner_type(const std::string &str);

std::string scheduler_type_to_string(SchedulerType type);

SchedulerType string_to_scheduler_type(const std::string &str);

std::string graph_guidance_type_to_string(GraphGuidanceType type);

GraphGuidanceType string_to_graph_guidance_type(const std::string &str);

std::string priority_type_to_string(PriorityType type);

PriorityType string_to_priority_type(const std::string &str);

// ==================================

MapType &get_map_type();

PlannerType &get_planner_type();

SchedulerType &get_scheduler_type();

GraphGuidanceType &get_graph_guidance_type();

uint32_t &get_step_time();

uint32_t &get_drhcr_w();

uint32_t &get_drhcr_k();

uint32_t &get_rhcr_w();

uint32_t &get_rhcr_k();

bool &get_alternate_endpoints();

PriorityType &get_priority_type();

uint32_t &get_drhcr_max_replan();

uint32_t &get_drhcr_max_displaced();

uint32_t &get_endpoint_wait();

int32_t &get_task_gap();

bool &get_store_agent_positions();
