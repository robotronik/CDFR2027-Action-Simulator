/*
 * Headless match driven by the god interface:
 *   1. request the blue team colour,
 *   2. press the start button (simulated input) to reach calibration,
 *   3. wait in WaitStart for the god-mode Start button,
 *   4. release the start latch so the match can begin,
 *   5. run the normal action strategy until the match ends.
 */
#include "sim/scenario.h"

#include "Robot.hpp"
#include "defs/constante.h"
#include "sim/sim_arduino.h"
#include "sim/sim_god.h"
#include "utils/logger.hpp"
#include "utils/utils.h"

enum sim_scenario_phase {
    SIM_PHASE_BOOT = 0,
    SIM_PHASE_PRESS_START,
    SIM_PHASE_WAIT_START_STATE,
    SIM_PHASE_WAIT_INTERFACE,
    SIM_PHASE_RUN,
};

static enum sim_scenario_phase g_phase = SIM_PHASE_BOOT;
static unsigned long g_phaseStart = 0;
static bool g_scenarioDone = false;

void sim_scenario_init(Robot* robot) {
    (void)robot;
    g_phase = SIM_PHASE_BOOT;
    g_phaseStart = _millis();
    g_scenarioDone = false;
}

void sim_scenario_update(Robot* robot) {
    if (robot == nullptr || g_scenarioDone)
        return;

    const unsigned long now = _millis();

    switch (g_phase) {
    case SIM_PHASE_BOOT:
        if (now - g_phaseStart >= 200) {
            robot->requestColor(TeamColor::Blue);
            g_phase = SIM_PHASE_PRESS_START;
            g_phaseStart = now;
        }
        break;

    case SIM_PHASE_PRESS_START:
        sim_arduino_set_sensor(BUTTON_SENSOR_NUM, true);
        if (now - g_phaseStart >= 200) {
            sim_arduino_set_sensor(BUTTON_SENSOR_NUM, false);
            g_phase = SIM_PHASE_WAIT_START_STATE;
            g_phaseStart = now;
        }
        break;

    case SIM_PHASE_WAIT_START_STATE:
        if (robot->state() == RobotState::WaitStart) {
            LOG_GREEN_INFO("SIM: waiting for Start");
            g_phase = SIM_PHASE_WAIT_INTERFACE;
            g_phaseStart = now;
        }
        break;

    case SIM_PHASE_WAIT_INTERFACE:
        /* Calibration ran with the start latch inserted. The god-mode Start
         * button releases it, which is what starts the match. */
        if (sim_god_take_start_request()) {
            sim_arduino_set_sensor(LATCH_SENSOR_NUM, false);
            LOG_GREEN_INFO("SIM: start latch released, running the strategy");
            g_phase = SIM_PHASE_RUN;
            g_phaseStart = now;
        }
        break;

    case SIM_PHASE_RUN:
        if (robot->state() == RobotState::Fin) {
            /* The robot leaves Fin once the start latch is back in place. */
            sim_arduino_set_sensor(LATCH_SENSOR_NUM, true);
            LOG_GREEN_INFO("SIM: match over");
            g_scenarioDone = true;
        }
        break;
    }
}
