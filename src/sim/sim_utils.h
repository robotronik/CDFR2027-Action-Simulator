/* Simulated clock replacing the robot program's _millis() backend. */
#ifndef SIM_UTILS_H
#define SIM_UTILS_H

#ifdef __cplusplus
extern "C" {
#endif

void sim_time_reset(void);
void sim_time_advance(unsigned long ms);
unsigned long sim_millis(void);

#ifdef __cplusplus
}
#endif

#endif /* SIM_UTILS_H */
