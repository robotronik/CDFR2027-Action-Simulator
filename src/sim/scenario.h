/* Headless demo scenario driving the imported robot state machine. */
#ifndef SIM_SCENARIO_H
#define SIM_SCENARIO_H

class Robot;

void sim_scenario_init(Robot* robot);
void sim_scenario_update(Robot* robot);

/* Release the start latch on the next scenario update. */
void sim_scenario_request_start(void);

/* Team colour requested at boot (0 None, 1 Blue, 2 Yellow). */
void sim_scenario_set_color(int color);
int sim_scenario_get_color(void);

#endif /* SIM_SCENARIO_H */
