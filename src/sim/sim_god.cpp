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

#include "Robot.hpp"
#include "defs/constante.h"
#include "sim/sim_arduino.h"

#define SIM_GOD_QUEUE_SIZE 64
#define SIM_GOD_LOOSE_COUNT 4

static std::mutex g_godMutex;
static sim_god_cmd g_queue[SIM_GOD_QUEUE_SIZE];
static int g_head = 0;
static int g_count = 0;
static std::atomic<int> g_mode{SIM_GOD_RUN};

void sim_god_set_mode(int mode) {
    g_mode.store(mode);
}

int sim_god_mode(void) {
    return g_mode.load();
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
        if (cmd.index >= 0 && cmd.index < QUARRY_ZONE_COUNT)
            robot->table.quarry[cmd.index].stone_count = sim_clamp_count(cmd.value);
        break;
    case SIM_GOD_QUARRY_POS:
        if (cmd.index >= 0 && cmd.index < QUARRY_ZONE_COUNT) {
            position_t& pos = robot->table.quarry[cmd.index].pos;
            pos.x = cmd.x;
            pos.y = cmd.y;
            pos.a = cmd.a;
        }
        break;
    case SIM_GOD_LOOSE:
        if (cmd.index >= 0 && cmd.index < SIM_GOD_LOOSE_COUNT) {
            quarry_t& stone = robot->table.looseStones[cmd.index];
            stone.pos.x = cmd.x;
            stone.pos.y = cmd.y;
            stone.pos.a = cmd.a;
            stone.stone_count = sim_clamp_count(cmd.value);
            if (robot->table.looseStoneCount <= cmd.index)
                robot->table.looseStoneCount = cmd.index + 1;
        }
        break;
    case SIM_GOD_WALL:
        if (cmd.index >= 0 && cmd.index < WALL_ZONE_COUNT)
            robot->table.wallZone[cmd.index].stone_count = sim_clamp_count(cmd.value);
        break;
    case SIM_GOD_TOWER:
        if (cmd.index >= 0 && cmd.index < TOWER_ZONE_COUNT)
            robot->table.towerZone[cmd.index].stone_count = sim_clamp_count(cmd.value);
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
