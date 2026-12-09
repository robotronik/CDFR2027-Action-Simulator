/*
 * Headless demo:
 *   1. request the blue team colour,
 *   2. press the start button (simulated input),
 *   3. skip camera calibration via manual mode (no camera in the simulator),
 *   4. drive a few waypoints through the real Navigation / DriveControl stack,
 *   5. stop the match and let the robot reach Fin.
 */
#include "sim/scenario.h"

#include "Robot.hpp"
#include "defs/constante.h"
#include "manual_mode.hpp"
#include "navigation/navigation.hpp"
#include "sim/sim_arduino.h"
#include "utils/logger.hpp"
#include "utils/utils.h"

enum sim_scenario_phase {
    SIM_PHASE_BOOT = 0,
    SIM_PHASE_PRESS_START,
    SIM_PHASE_ESCAPE_CALIBRATION,
    SIM_PHASE_DRIVE,
    SIM_PHASE_STOP,
};

static const position_t SIM_WAYPOINTS[] = {
    position_t{0.0, 1000.0, -90.0},
    position_t{600.0, 1000.0, 0.0},
    position_t{600.0, 600.0, 90.0},
    position_t{0.0, 600.0, 180.0},
};

#define SIM_WAYPOINT_COUNT ((int)(sizeof(SIM_WAYPOINTS) / sizeof(SIM_WAYPOINTS[0])))

static Robot* g_robot = nullptr;
static enum sim_scenario_phase g_phase = SIM_PHASE_BOOT;
static unsigned long g_phaseStart = 0;
static int g_waypoint = 0;
static bool g_scenarioDone = false;

static bool sim_drive_waypoints(void) {
    if (g_robot == nullptr)
        return true;

    const position_t target = SIM_WAYPOINTS[g_waypoint];
    const NavReturn ret = g_robot->navigation.goTo(target, false, false, true);
    if (ret == NavReturn::Done) {
        LOG_GREEN_INFO("SIM: waypoint ", g_waypoint, " reached");
        ++g_waypoint;
        if (g_waypoint >= SIM_WAYPOINT_COUNT)
            return true;
    }
    return false;
}

void sim_scenario_init(Robot* robot) {
    g_robot = robot;
    g_phase = SIM_PHASE_BOOT;
    g_phaseStart = _millis();
    g_waypoint = 0;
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
            g_phase = SIM_PHASE_ESCAPE_CALIBRATION;
            g_phaseStart = now;
        }
        break;

    case SIM_PHASE_ESCAPE_CALIBRATION:
        /* Calibration needs a camera fix, which the simulator does not provide. */
        manual_ctrl = true;
        if (robot->state() == RobotState::Manual) {
            LOG_GREEN_INFO("SIM: manual mode reached, starting waypoint drive");
            manual_currentFunc = sim_drive_waypoints;
            g_phase = SIM_PHASE_DRIVE;
            g_phaseStart = now;
        }
        break;

    case SIM_PHASE_DRIVE:
        if (manual_currentFunc == nullptr) {
            LOG_GREEN_INFO("SIM: waypoints done");
            manual_ctrl = false;
            robot->requestStop();
            g_phase = SIM_PHASE_STOP;
            g_phaseStart = now;
        }
        break;

    case SIM_PHASE_STOP:
        g_scenarioDone = true;
        break;
    }
}
