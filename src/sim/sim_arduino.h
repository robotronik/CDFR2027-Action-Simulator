/* C-style access to the simulated Arduino for the scenario code. */
#ifndef SIM_ARDUINO_H
#define SIM_ARDUINO_H

#include <stdbool.h>

#define SIM_SENSOR_COUNT 16

#ifdef __cplusplus
extern "C" {
#endif

void sim_arduino_reset(void);
void sim_arduino_set_sensor(int sensor, bool value);
bool sim_arduino_sensor(int sensor);
bool sim_arduino_output(int id);

#ifdef __cplusplus
}
#endif

#endif /* SIM_ARDUINO_H */
