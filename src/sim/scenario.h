/* Headless demo scenario driving the imported robot state machine. */
#ifndef SIM_SCENARIO_H
#define SIM_SCENARIO_H

class Robot;

void sim_scenario_init(Robot* robot);
void sim_scenario_update(Robot* robot);

#endif /* SIM_SCENARIO_H */
