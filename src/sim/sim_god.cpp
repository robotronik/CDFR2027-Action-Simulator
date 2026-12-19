/*
 * God-mode command queue.
 *
 * The god API runs on its own thread and never touches the robot state
 * directly. It pushes commands into a small ring buffer; the main loop applies
 * them before stepping the match.
 */
#include "sim/sim_god.h"

#include <atomic>
#include <mutex>
#include <vector>

#include "Robot.hpp"
#include "defs/constante.h"
#include "sim/sim_arduino.h"

#define SIM_GOD_QUEUE_SIZE 64

static std::mutex g_godMutex;
static sim_god_cmd g_queue[SIM_GOD_QUEUE_SIZE];
static int g_head = 0;
static int g_count = 0;
static std::atomic<int> g_mode{SIM_GOD_RUN};
static std::atomic<bool> g_startRequest{false};

void sim_god_set_mode(int mode) {
    g_mode.store(mode);
}

void sim_god_reset(void) {
    std::lock_guard<std::mutex> lock(g_godMutex);
    g_head = 0;
    g_count = 0;
    g_mode.store(SIM_GOD_RUN);
    g_startRequest.store(false);
}

int sim_god_mode(void) {
    return g_mode.load();
}

void sim_god_request_start(void) {
    g_startRequest.store(true);
}

bool sim_god_take_start_request(void) {
    return g_startRequest.exchange(false);
}

bool sim_god_push(const sim_god_cmd& cmd) {
    std::lock_guard<std::mutex> lock(g_godMutex);
    if (g_count >= SIM_GOD_QUEUE_SIZE)
        return false;
    g_queue[(g_head + g_count) % SIM_GOD_QUEUE_SIZE] = cmd;
    ++g_count;
    return true;
}

static int sim_clamp_count(int value) {
    return value > 0 ? value : 0;
}

static void sim_god_set_stones(std::vector<StoneObject>& stones, const position_t& pos, int count,
                               bool vertical) {
    stones.clear();
    for (int i = 0; i < count; ++i) {
        StoneObject stone;
        stone.pos = pos;
        stone.heightLevel = vertical ? 0 : i;
        stone.vertical = vertical;
        stones.push_back(stone);
    }
}

static void sim_god_apply_one(Robot* robot, const sim_god_cmd& cmd) {
    switch (cmd.type) {
    case SIM_GOD_OPPONENT:
        robot->table.opponentPos.x = cmd.x;
        robot->table.opponentPos.y = cmd.y;
        robot->table.opponentPos.a = cmd.a;
        break;
    case SIM_GOD_SENSOR:
        sim_arduino_set_sensor(cmd.index, cmd.value != 0);
        break;
    case SIM_GOD_QUARRY:
        if (cmd.index >= 0 && cmd.index < QUARRY_ZONE_COUNT) {
            quarry_t& quarry = robot->table.quarry[cmd.index];
            sim_god_set_stones(quarry.stones, quarry.pos, sim_clamp_count(cmd.value), false);
        }
        break;
    case SIM_GOD_LOOSE:
        if (cmd.index >= 0 && cmd.index < 4) {
            std::vector<StoneObject>& loose = robot->table.looseStones;
            if (cmd.value <= 0) {
                if (cmd.index < static_cast<int>(loose.size()))
                    loose.erase(loose.begin() + cmd.index);
            } else {
                if (cmd.index > static_cast<int>(loose.size())) break;
                if (cmd.index == static_cast<int>(loose.size()))
                    loose.push_back(StoneObject{});
                StoneObject& stone = loose[cmd.index];
                stone.pos.x = cmd.x;
                stone.pos.y = cmd.y;
                stone.pos.a = cmd.a;
                stone.carrying = false;
            }
        }
        break;
    case SIM_GOD_WALL:
        if (cmd.index >= 0 && cmd.index < WALL_ZONE_COUNT) {
            wallZone_t& zone = robot->table.wallZone[cmd.index];
            sim_god_set_stones(zone.stones, zone.pos, sim_clamp_count(cmd.value), false);
        }
        break;
    case SIM_GOD_TOWER:
        if (cmd.index >= 0 && cmd.index < TOWER_ZONE_COUNT) {
            towerZone_t& zone = robot->table.towerZone[cmd.index];
            sim_god_set_stones(zone.stones, zone.pos, sim_clamp_count(cmd.value), true);
        }
        break;
    }
}

void sim_god_apply(Robot* robot) {
    if (robot == nullptr)
        return;
    std::lock_guard<std::mutex> lock(g_godMutex);
    while (g_count > 0) {
        const sim_god_cmd cmd = g_queue[g_head];
        g_head = (g_head + 1) % SIM_GOD_QUEUE_SIZE;
        --g_count;
        sim_god_apply_one(robot, cmd);
    }
}
