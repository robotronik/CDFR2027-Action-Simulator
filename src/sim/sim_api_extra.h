/* Extra simulator-only REST routes, registered on the imported robot API. */
#ifndef SIM_API_EXTRA_H
#define SIM_API_EXTRA_H

#include <crow.h>

class Robot;

void sim_register_stone_routes(crow::SimpleApp& app, Robot& robot);

#endif /* SIM_API_EXTRA_H */
