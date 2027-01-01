/*
 * Native-plugin entry points for the Unity visualisation.
 *
 * The host calls sim_embed_step() once per 50 Hz fixed update on its main
 * thread, so no background thread or locking is needed inside the library.
 * Everything uses the simulator's global backend state (drive, stones,
 * scenario) which matches the standalone executable.
 */
#include "sim/sim_embed.h"

#include <math.h>
#include <string.h>

#include <string>
#include <vector>

#include "Robot.hpp"
#include "defs/constante.h"
#include "navigation/pathfind.hpp"
#include "sim/scenario.h"
#include "sim/sim_debug_sound.h"
#include "sim/sim_stones.h"
#include "sim/sim_utils.h"
#include "utils/debugSound.hpp"
#include "utils/logger.hpp"
#include "utils/json.hpp"
#include "utils/utils.h"

using json = nlohmann::json;

namespace {

constexpr int kMaxPathPoints = 256;
constexpr int kMaxObstacles = 32;
constexpr int kMaxCorners = 16;

struct EmbedObstacle {
    int kind;
    int corner_count;
    SimVec2 corners[kMaxCorners];
};

enum EmbedMode {
    EMBED_RUN = 0,
    EMBED_PAUSE = 1,
    EMBED_STOP = 2,
};

Robot* g_robot = nullptr;
int g_tick = 0;
bool g_finished = false;
bool g_stopped = false;
bool g_shutdown_announced = false;
int g_mode = EMBED_RUN;

SimPathPoint g_path[kMaxPathPoints];
int g_path_count = 0;
int g_path_found = 0;
double g_path_length = 0.0;
EmbedObstacle g_obstacles[kMaxObstacles];
int g_obstacle_count = 0;
int g_path_snapshot_tick = -1;

int obstacle_kind_from_name(const std::string& name) {
    if (name == "quarry") return 0;
    if (name == "loose") return 1;
    if (name == "wall") return 2;
    if (name == "tower") return 3;
    if (name == "corner") return 4;
    if (name == "opponent") return 5;
    return 2;
}

void refresh_path_snapshot() {
    g_path_count = 0;
    g_path_found = 0;
    g_path_length = 0.0;
    g_obstacle_count = 0;
    if (g_robot == nullptr) {
        g_path_snapshot_tick = g_tick;
        return;
    }

    json snapshot;
    to_json(snapshot, g_robot->pathfind);

    auto pathIt = snapshot.find("path");
    if (pathIt != snapshot.end() && pathIt->is_array()) {
        for (const auto& point : *pathIt) {
            if (g_path_count >= kMaxPathPoints) break;
            SimPathPoint p{};
            p.x = point.value("x", 0.0);
            p.y = point.value("y", 0.0);
            p.a = point.value("a", 0.0);
            g_path[g_path_count++] = p;
        }
    }
    g_path_found = (snapshot.value("found", false)) ? 1 : 0;
    g_path_length = snapshot.value("length_mm", 0.0);

    auto obstaclesIt = snapshot.find("obstacles");
    if (obstaclesIt != snapshot.end() && obstaclesIt->is_array()) {
        for (const auto& obstacle : *obstaclesIt) {
            if (g_obstacle_count >= kMaxObstacles) break;
            EmbedObstacle& out = g_obstacles[g_obstacle_count];
            memset(&out, 0, sizeof(out));
            out.kind = obstacle_kind_from_name(obstacle.value("kind", "wall"));
            auto cornersIt = obstacle.find("corners");
            if (cornersIt != obstacle.end() && cornersIt->is_array()) {
                for (const auto& corner : *cornersIt) {
                    if (out.corner_count >= kMaxCorners) break;
                    out.corners[out.corner_count].x = corner.value("x", 0.0);
                    out.corners[out.corner_count].y = corner.value("y", 0.0);
                    out.corner_count++;
                }
            }
            g_obstacle_count++;
        }
    }
    g_path_snapshot_tick = g_tick;
}

void ensure_path_snapshot() {
    if (g_path_snapshot_tick != g_tick)
        refresh_path_snapshot();
}

} // namespace

extern "C" int sim_embed_create(void) {
    if (g_robot != nullptr)
        sim_embed_destroy();

    sim_time_reset();
    sim_debug_sound_clear();
    g_shutdown_announced = false;

    g_robot = new Robot();
    g_robot->isTestMode = false;
    g_robot->isLidarEnabled = false;
    g_robot->isMatEnabled = false;
    g_robot->isCameraEnabled = true; /* simulated: ground-truth localisation */
    g_robot->isEmulatingI2C = true;

    if (!g_robot->startup()) {
        delete g_robot;
        g_robot = nullptr;
        return 0;
    }
    g_robot->colorTeam = static_cast<TeamColor>(sim_scenario_get_color());

    sim_scenario_init(g_robot);
    sim_stones_update_world(g_robot);

    g_tick = 0;
    g_finished = false;
    g_stopped = false;
    g_mode = EMBED_RUN;
    g_path_snapshot_tick = -1;
    ensure_path_snapshot();
    return 1;
}

extern "C" void sim_embed_destroy(void) {
    if (g_robot != nullptr) {
        /* Do not call shutdown(): it sleeps 1 s for the sound to finish. */
        delete g_robot;
        g_robot = nullptr;
    }
    g_tick = 0;
    g_finished = false;
    g_stopped = true;
    g_shutdown_announced = false;
    g_mode = EMBED_STOP;
    sim_debug_sound_clear();
    g_path_count = 0;
    g_path_found = 0;
    g_path_length = 0.0;
    g_obstacle_count = 0;
    g_path_snapshot_tick = -1;
}

extern "C" int sim_embed_step(void) {
    if (g_robot == nullptr)
        return 0;
    if (g_stopped || g_mode == EMBED_STOP) {
        g_stopped = true;
        return 0;
    }

    if (g_mode != EMBED_PAUSE) {
        sim_time_advance(LOOP_TIME_MS);
        sim_scenario_update(g_robot);
        if (g_robot->step()) {
            g_finished = true;
            g_stopped = true;
            /* The standalone program calls Robot::shutdown() after its loop
             * breaks; mirror its shutdown sound without its 1 s sleep. */
            if (!g_shutdown_announced) {
                debugSound::play("shutdown.wav");
                g_shutdown_announced = true;
            }
        }
    }
    sim_stones_update_world(g_robot);
    ++g_tick;
    return g_stopped ? 0 : 1;
}

extern "C" int sim_embed_start(void) {
    if (g_robot == nullptr || g_stopped || g_finished) {
        if (!sim_embed_create())
            return 0;
    }
    g_mode = EMBED_RUN;
    sim_scenario_request_start();
    return 1;
}

extern "C" int sim_embed_pause(void) {
    if (g_robot == nullptr || g_stopped)
        return 0;
    g_mode = EMBED_PAUSE;
    return 1;
}

extern "C" int sim_embed_stop(void) {
    if (g_robot == nullptr)
        return 0;
    if (!g_stopped && !g_shutdown_announced) {
        debugSound::play("shutdown.wav");
        g_shutdown_announced = true;
    }
    g_mode = EMBED_STOP;
    g_stopped = true;
    return 1;
}

extern "C" int sim_embed_set_opponent(double x, double y, double a) {
    if (g_robot == nullptr)
        return 0;
    g_robot->table.opponentPos.x = x;
    g_robot->table.opponentPos.y = y;
    g_robot->table.opponentPos.a = a;
    return 1;
}

extern "C" int sim_embed_set_robot_color(int color) {
    if (color < static_cast<int>(TeamColor::None) ||
        color > static_cast<int>(TeamColor::Yellow))
        return 0;
    if (g_robot == nullptr) {
        sim_scenario_set_color(color);
        return 1;
    }

    sim_scenario_set_color(color);
    if (static_cast<int>(g_robot->colorTeam) == color)
        return 1;

    const int state = static_cast<int>(g_robot->state());
    if (state == 3 /* Run */ || state == 4 /* Fin */)
        return 0;
    if (state == 0 /* Init */) {
        g_robot->requestColor(static_cast<TeamColor>(color));
        return 1;
    }

    /* Calibration/WaitStart/...: restart the setup so the robot calibrates on
     * the selected side, like flipping the robot's team switch before a match. */
    return sim_embed_create();
}

extern "C" int sim_embed_set_stone(int kind, int zone, int slot, double x, double y,
                                   double a) {
    if (g_robot == nullptr || slot < 0)
        return 0;
    StoneObject* stone = nullptr;
    switch (kind) {
    case SIM_STONE_KIND_LOOSE:
        if (slot < static_cast<int>(g_robot->table.looseStones.size()))
            stone = &g_robot->table.looseStones[slot];
        break;
    case SIM_STONE_KIND_WALL:
        if (zone >= 0 && zone < WALL_ZONE_COUNT &&
            slot < static_cast<int>(g_robot->table.wallZone[zone].stones.size()))
            stone = &g_robot->table.wallZone[zone].stones[slot];
        break;
    case SIM_STONE_KIND_TOWER:
        if (zone >= 0 && zone < TOWER_ZONE_COUNT &&
            slot < static_cast<int>(g_robot->table.towerZone[zone].stones.size()))
            stone = &g_robot->table.towerZone[zone].stones[slot];
        break;
    default:
        return 0;
    }
    if (stone == nullptr)
        return 0;
    stone->pos.x = x;
    stone->pos.y = y;
    stone->pos.a = a;
    return 1;
}

extern "C" int sim_embed_get_info(SimRobotInfo* out) {
    if (out == nullptr || g_robot == nullptr)
        return 0;
    SimRobotInfo info{};
    info.robot_x = g_robot->drive.position.x;
    info.robot_y = g_robot->drive.position.y;
    info.robot_a = g_robot->drive.position.a;
    info.target_x = g_robot->drive.target.x;
    info.target_y = g_robot->drive.target.y;
    info.target_a = g_robot->drive.target.a;
    info.vel_x = g_robot->drive.velocity.x;
    info.vel_y = g_robot->drive.velocity.y;
    info.vel_a = g_robot->drive.velocity.a;
    info.opponent_x = g_robot->table.opponentPos.x;
    info.opponent_y = g_robot->table.opponentPos.y;
    info.opponent_a = g_robot->table.opponentPos.a;
    info.elapsed_ms =
        g_robot->table.startTime == 0 ? 0.0 : static_cast<double>(_millis() - g_robot->table.startTime);
    info.state = static_cast<int>(g_robot->state());
    info.color_team = static_cast<int>(g_robot->colorTeam);
    info.mast_status = g_robot->mastStatus ? 1 : 0;
    info.calibration_age = g_robot->calibrationAge;
    info.mode = g_mode;
    info.tick = g_tick;
    info.finished = g_finished ? 1 : 0;
    *out = info;
    return 1;
}

extern "C" int sim_embed_get_stones(SimStone* out, int capacity) {
    if (g_robot == nullptr)
        return 0;
    const std::vector<SimStoneEntry> stones = sim_stones_snapshot();
    const int total = static_cast<int>(stones.size());
    if (out != nullptr && capacity > 0) {
        const int count = total < capacity ? total : capacity;
        for (int i = 0; i < count; ++i) {
            const SimStoneEntry& entry = stones[i];
            out[i].x = entry.stone.pos.x;
            out[i].y = entry.stone.pos.y;
            out[i].a = entry.stone.pos.a;
            out[i].heightLevel = entry.stone.heightLevel;
            out[i].vertical = entry.stone.vertical ? 1 : 0;
            out[i].carrying = entry.stone.carrying ? 1 : 0;
            out[i].kind = entry.kind;
            out[i].zone = entry.zone;
            out[i].slot = entry.slot;
        }
    }
    return total;
}

extern "C" int sim_embed_get_path(SimPathPoint* out, int capacity, int* found,
                                  double* length_mm) {
    if (g_robot == nullptr) {
        if (found != nullptr) *found = 0;
        if (length_mm != nullptr) *length_mm = 0.0;
        return 0;
    }
    ensure_path_snapshot();
    if (found != nullptr) *found = g_path_found;
    if (length_mm != nullptr) *length_mm = g_path_length;
    if (out != nullptr && capacity > 0) {
        const int count = g_path_count < capacity ? g_path_count : capacity;
        for (int i = 0; i < count; ++i)
            out[i] = g_path[i];
    }
    return g_path_count;
}

extern "C" int sim_embed_obstacle_count(void) {
    if (g_robot == nullptr)
        return 0;
    ensure_path_snapshot();
    return g_obstacle_count;
}

extern "C" int sim_embed_get_obstacle(int index, int* kind, SimVec2* corners,
                                      int max_corners) {
    if (g_robot == nullptr || index < 0)
        return 0;
    ensure_path_snapshot();
    if (index >= g_obstacle_count)
        return 0;
    const EmbedObstacle& obstacle = g_obstacles[index];
    if (kind != nullptr)
        *kind = obstacle.kind;
    if (corners != nullptr && max_corners > 0) {
        const int count = obstacle.corner_count < max_corners ? obstacle.corner_count : max_corners;
        for (int i = 0; i < count; ++i)
            corners[i] = obstacle.corners[i];
    }
    return obstacle.corner_count;
}

extern "C" const char* sim_embed_get_log(void) {
    static std::string log;
    log = log_main_get_screen();
    return log.c_str();
}

extern "C" int sim_embed_pop_sound(char* out, int capacity) {
    return sim_debug_sound_pop(out, capacity);
}
