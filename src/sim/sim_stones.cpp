#include "sim/sim_stones.h"

#include <math.h>

#include <mutex>

#include "Robot.hpp"
#include "defs/constante.h"

static std::mutex g_stonesMutex;
static std::vector<SimStoneEntry> g_stones;

double sim_stone_z_mm(const StoneObject& stone) {
    /* Flat stones stack as 110 mm cubes starting with their centre at 55 mm.
     * A stone standing on its edge is 320 mm tall, so its centre is at 160 mm. */
    const double base = stone.vertical ? 160.0 : 55.0;
    return base + stone.heightLevel * 110.0;
}

static double sim_normalize_angle(double angle) {
    while (angle > 180.0)
        angle -= 360.0;
    while (angle < -180.0)
        angle += 360.0;
    return angle;
}

void sim_stones_update_world(const Robot* robot) {
    if (robot == nullptr)
        return;

    std::vector<SimStoneEntry> stones;

    for (int i = 0; i < QUARRY_ZONE_COUNT; ++i) {
        const auto& zone = robot->table.quarry[i].stones;
        for (int slot = 0; slot < static_cast<int>(zone.size()); ++slot)
            stones.push_back(SimStoneEntry{zone[slot], SIM_STONE_KIND_QUARRY, i, slot});
    }
    for (int slot = 0; slot < static_cast<int>(robot->table.looseStones.size()); ++slot)
        stones.push_back(SimStoneEntry{robot->table.looseStones[slot], SIM_STONE_KIND_LOOSE, -1,
                                       slot});
    for (int i = 0; i < WALL_ZONE_COUNT; ++i) {
        const auto& zone = robot->table.wallZone[i].stones;
        for (int slot = 0; slot < static_cast<int>(zone.size()); ++slot)
            stones.push_back(SimStoneEntry{zone[slot], SIM_STONE_KIND_WALL, i, slot});
    }
    for (int i = 0; i < TOWER_ZONE_COUNT; ++i) {
        const auto& zone = robot->table.towerZone[i].stones;
        for (int slot = 0; slot < static_cast<int>(zone.size()); ++slot)
            stones.push_back(SimStoneEntry{zone[slot], SIM_STONE_KIND_TOWER, i, slot});
    }

    /* Carried stones live in the robot frame on an actuator face; resolve their
     * table pose from the robot pose and the gripper face offset. */
    const position_t& rp = robot->drive.position;
    const double ra = rp.a * M_PI / 180.0;
    const double rc = cos(ra);
    const double rs = sin(ra);

    for (int i = 0; i < GRIPPER_COUNT; ++i) {
        const ActuatorFace* face = robot->actuatorFaces[i];
        if (face == nullptr)
            continue;

        const position_t& g = GRIPPER_POSITION[i];
        const double ga = g.a * M_PI / 180.0;
        const double cx = g.x + STONE_CENTER_OFFSET_MM * cos(ga);
        const double cy = g.y + STONE_CENTER_OFFSET_MM * sin(ga);

        for (int k = 0; k < 3; ++k) {
            if (!face->stones[k].carrying)
                continue;
            StoneObject stone = face->stones[k];
            const double lx = cx + face->stoneOffsets[k].x;
            const double ly = cy + face->stoneOffsets[k].y;
            stone.pos.x = rp.x + lx * rc - ly * rs;
            stone.pos.y = rp.y + lx * rs + ly * rc;
            stone.pos.a = sim_normalize_angle(rp.a + g.a);
            stone.carrying = true;
            stones.push_back(SimStoneEntry{stone, SIM_STONE_KIND_CARRIED, i, k});
        }
    }

    std::lock_guard<std::mutex> lock(g_stonesMutex);
    g_stones.swap(stones);
}

std::vector<SimStoneEntry> sim_stones_snapshot() {
    std::lock_guard<std::mutex> lock(g_stonesMutex);
    return g_stones;
}
