/* Snapshot of every stone in the simulated world.
 *
 * The host reads this snapshot after each tick. Every entry is a StoneObject
 * (from the imported robot program) with its table pose already resolved,
 * including the stones currently carried by the robot, plus its container
 * identity so a host can match stones across ticks and write loose stone poses
 * back into the table state. */
#ifndef SIM_STONES_H
#define SIM_STONES_H

#include <vector>

#include "defs/structs.hpp"

class Robot;

enum SimStoneKind {
    SIM_STONE_KIND_QUARRY = 0,
    SIM_STONE_KIND_LOOSE = 1,
    SIM_STONE_KIND_WALL = 2,
    SIM_STONE_KIND_TOWER = 3,
    SIM_STONE_KIND_CARRIED = 4,
};

struct SimStoneEntry {
    StoneObject stone;
    int kind = SIM_STONE_KIND_QUARRY;
    int zone = -1; /* quarry/wall/tower index, gripper index for carried stones */
    int slot = 0;  /* index inside the container/gripper face */
};

/* Centre height of a stone in millimetres from its stacking level. */
double sim_stone_z_mm(const StoneObject& stone);

/* Refreshes the cached list of stones from the robot's table and grippers. */
void sim_stones_update_world(const Robot* robot);

/* Copy of the latest stone list, safe to call from another thread. */
std::vector<SimStoneEntry> sim_stones_snapshot();

#endif /* SIM_STONES_H */
