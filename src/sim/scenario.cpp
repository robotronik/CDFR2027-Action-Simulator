/*
 * Headless match driver:
 *   1. request the blue team colour,
 *   2. press the start button (simulated input) to reach calibration,
 *   3. wait in WaitStart for the host to request the start,
 *   4. release the start latch so the match can begin,
 *   5. run the normal action strategy until the match ends.
 */
#include "sim/scenario.h"

#include "Robot.hpp"
#include "defs/constante.h"
#include "sim/sim_arduino.h"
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
static int g_phaseTicks = 0;
static bool g_scenarioDone = false;
static bool g_startRequest = false;
static TeamColor g_teamColor = TeamColor::Blue;

/* Opponent starts opposite the robot: mirror of the blue START_POSITION. */
static position_t opponent_start_position() {
    if (g_teamColor == TeamColor::Yellow)
        return position_t{.x = 0.0, .y = 1250.0, .a = -90.0};
    return position_t{.x = 0.0, .y = -1250.0, .a = 90.0};
}

static void ensure_opponent_detected(Robot* robot) {
    if (robot == nullptr)
        return;
    /* The program resets opponentPos to OPPONENT_POS_UNKNOWN (x = 3000) on
     * calibration. Since the lidar is not simulated, keep the opponent visible
     * in its starting zone by default. Explicit host writes (x < 2000) are
     * left untouched. */
    if (robot->table.opponentPos.x >= 2000.0) {
        robot->table.opponentPos = opponent_start_position();
    }
}

void sim_scenario_set_color(int color) {
    if (color < static_cast<int>(TeamColor::None) ||
        color > static_cast<int>(TeamColor::Yellow))
        return;
    g_teamColor = static_cast<TeamColor>(color);
}

int sim_scenario_get_color(void) {
    return static_cast<int>(g_teamColor);
}

void sim_scenario_init(Robot* robot) {
    ensure_opponent_detected(robot);
    g_phase = SIM_PHASE_BOOT;
    g_phaseStart = _millis();
    g_phaseTicks = 0;
    g_scenarioDone = false;
    g_startRequest = false;
}

void sim_scenario_request_start(void) {
    g_startRequest = true;
}

void sim_scenario_update(Robot* robot) {
    if (robot == nullptr)
        return;
    ensure_opponent_detected(robot);
    if (g_scenarioDone)
        return;

    const unsigned long now = _millis();

    switch (g_phase) {
    case SIM_PHASE_BOOT:
        /* Count simulator ticks rather than wall time so a host hitch (Unity
         * fast-forwarding fixed updates) cannot skip the boot delay. */
        if (++g_phaseTicks >= 10) {
            robot->requestColor(g_teamColor);
            g_phase = SIM_PHASE_PRESS_START;
            g_phaseStart = now;
            g_phaseTicks = 0;
        }
        break;

    case SIM_PHASE_PRESS_START:
        /* Hold the button for 10 Robot::step() calls. The robot debounces over
         * five consecutive reads, so a wall-clock pulse can be missed when a
         * host frame skips several fixed updates. */
        sim_arduino_set_sensor(BUTTON_SENSOR_NUM, true);
        if (++g_phaseTicks >= 10) {
            sim_arduino_set_sensor(BUTTON_SENSOR_NUM, false);
            g_phase = SIM_PHASE_WAIT_START_STATE;
            g_phaseStart = now;
            g_phaseTicks = 0;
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
        /* Calibration ran with the start latch inserted. The host request
         * releases it, which is what starts the match. */
        if (g_startRequest) {
            g_startRequest = false;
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
