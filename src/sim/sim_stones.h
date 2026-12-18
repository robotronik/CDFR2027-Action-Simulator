/* Snapshot of every stone in the simulated world.
 *
 * The REST API reads this snapshot from its own thread while the main loop
 * mutates the table, so the main loop refreshes it once per tick. Every entry
 * is a StoneObject (from the imported robot program) with its table pose
 * already resolved, including the stones currently carried by the robot. */
#ifndef SIM_STONES_H
#define SIM_STONES_H

#include <vector>

#include "defs/structs.hpp"

class Robot;

/* Centre height of a stone in millimetres from its stacking level. */
double sim_stone_z_mm(const StoneObject& stone);

/* Refreshes the cached list of stones from the robot's table and grippers. */
void sim_stones_update_world(const Robot* robot);

/* Copy of the latest stone list, safe to call from another thread. */
std::vector<StoneObject> sim_stones_snapshot();

#endif /* SIM_STONES_H */
