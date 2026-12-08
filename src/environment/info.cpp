#include <environment/info.hpp>

#include <array>
#include <map>

// ==================================

std::string map_type_to_string(MapType type) {
    const static std::array<std::string, static_cast<uint32_t>(MapType::NUM)> map = {
            "RANDOM",
            "CITY",
            "GAME",
            "SORTATION",
            "WAREHOUSE",
            "WAREHOUSE2",
            "SYMBIOTIC",
            "DELIVERY",
    };
    return map.at(static_cast<uint32_t>(type));
}

MapType string_to_map_type(const std::string &str) {
    const static std::map<std::string, MapType> map = {
            {"RANDOM", MapType::RANDOM},
            {"CITY", MapType::CITY},
            {"GAME", MapType::GAME},
            {"SORTATION", MapType::SORTATION},
            {"WAREHOUSE", MapType::WAREHOUSE},
            {"WAREHOUSE2", MapType::WAREHOUSE2},
            {"SYMBIOTIC", MapType::SYMBIOTIC},
            {"DELIVERY", MapType::DELIVERY},
    };
    return map.at(str);
}

std::string planner_type_to_string(PlannerType type) {
    const static std::array<std::string, static_cast<uint32_t>(PlannerType::NUM)> map = {
            "PIBT",
            "EPIBT",
            "EPIBT_LNS",
            "PEPIBT_LNS",
            "DRHCR_PUSH",
            "DRHCR_PUSH_LNS",
            "DRHCR",
    };
    return map.at(static_cast<uint32_t>(type));
}

PlannerType string_to_planner_type(const std::string &str) {
    const static std::map<std::string, PlannerType> map = {
            {"PIBT", PlannerType::PIBT},
            {"EPIBT", PlannerType::EPIBT},
            {"EPIBT_LNS", PlannerType::EPIBT_LNS},
            {"PEPIBT_LNS", PlannerType::PEPIBT_LNS},
            {"DRHCR_PUSH", PlannerType::DRHCR_PUSH},
            {"DRHCR_PUSH_LNS", PlannerType::DRHCR_PUSH_LNS},
            {"DRHCR", PlannerType::DRHCR},
    };
    return map.at(str);
}

std::string scheduler_type_to_string(SchedulerType type) {
    const static std::array<std::string, static_cast<uint32_t>(SchedulerType::NUM)> map = {
            "CONST",
            "GREEDY",
    };
    return map.at(static_cast<uint32_t>(type));
}

SchedulerType string_to_scheduler_type(const std::string &str) {
    const static std::map<std::string, SchedulerType> map = {
            {"CONST", SchedulerType::CONST},
            {"GREEDY", SchedulerType::GREEDY},
    };
    return map.at(str);
}

std::string graph_guidance_type_to_string(GraphGuidanceType type) {
    const static std::array<std::string, static_cast<uint32_t>(GraphGuidanceType::NUM)> map = {
            "DISABLE",
            "ENABLE",
    };
    return map.at(static_cast<uint32_t>(type));
}

GraphGuidanceType string_to_graph_guidance_type(const std::string &str) {
    const static std::map<std::string, GraphGuidanceType> map = {
            {"DISABLE", GraphGuidanceType::DISABLE},
            {"ENABLE", GraphGuidanceType::ENABLE},
    };
    return map.at(str);
}


std::string priority_type_to_string(PriorityType type) {
    const static std::array<std::string, static_cast<uint32_t>(PriorityType::NUM)> map = {
            "CLOSE_GOAL",
            "FAR_GOAL",
    };
    return map.at(static_cast<uint32_t>(type));
}

PriorityType string_to_priority_type(const std::string &str) {
    const static std::map<std::string, PriorityType> map = {
            {"CLOSE_GOAL", PriorityType::CLOSE_GOAL},
            {"FAR_GOAL", PriorityType::FAR_GOAL},
    };
    return map.at(str);
}

// ==================================

MapType &get_map_type() {
    static MapType type = MapType::NUM;
    return type;
}

PlannerType &get_planner_type() {
    static PlannerType type = PlannerType::EPIBT;
    return type;
}

SchedulerType &get_scheduler_type() {
    static SchedulerType type = SchedulerType::CONST;
    return type;
}

GraphGuidanceType &get_graph_guidance_type() {
    static GraphGuidanceType type = GraphGuidanceType::DISABLE;
    return type;
}

uint32_t &get_step_time() {
    static uint32_t step_time = 0;
    return step_time;
}

uint32_t &get_drhcr_w() {
    static uint32_t drhcr_w = 20;
    return drhcr_w;
}

uint32_t &get_drhcr_k() {
    static uint32_t drhcr_k = 0;
    return drhcr_k;
}

PriorityType &get_priority_type() {
    static PriorityType type = PriorityType::CLOSE_GOAL;
    return type;
}

uint32_t &get_drhcr_max_replan() {
    static uint32_t val = 10;
    return val;
}

uint32_t &get_drhcr_max_displaced() {
    static uint32_t val = 3;
    return val;
}

uint32_t &get_endpoint_wait() {
    static uint32_t val = 0;
    return val;
}

int32_t &get_task_gap() {
    static int32_t val = -1;
    return val;
}

bool &get_store_agent_positions() {
    static bool val = false;
    return val;
}

