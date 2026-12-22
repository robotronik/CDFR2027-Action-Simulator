#include <signal.h>
#include <string.h>
#include <unistd.h>

#include <chrono>
#include <exception>
#include <memory>
#include <thread>

#include "Robot.hpp"
#include "defs/constante.h"
#ifdef SIM_HAS_API
#include "restAPI/restAPI.hpp"
#endif
#ifdef SIM_HAS_GOD
#include "sim/sim_god_api.h"
#endif
#include "sim/scenario.h"
#include "sim/sim_god.h"
#include "sim/sim_utils.h"
#include "utils/logger.hpp"
#include "utils/utils.h"

static volatile sig_atomic_t g_stopRequested = 0;

static unsigned long real_millis() {
    using namespace std::chrono;
    return static_cast<unsigned long>(
        duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count());
}

static void sim_on_signal(int) {
    g_stopRequested = 1;
}

static const char* sim_state_name(RobotState state) {
    switch (state) {
    case RobotState::Init: return "Init";
    case RobotState::Calibration: return "Calibration";
    case RobotState::WaitStart: return "WaitStart";
    case RobotState::Run: return "Run";
    case RobotState::Fin: return "Fin";
    case RobotState::Manual: return "Manual";
    case RobotState::Test: return "Test";
    default: return "Unknown";
    }
}

int main(int argc, char** argv) {
    bool enableApi = true;
    bool enableGod = true;
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--no-api") == 0)
            enableApi = false;
        else if (strcmp(argv[i], "--no-god") == 0)
            enableGod = false;
        else
            LOG_WARNING("SIM: ignoring unknown argument '", argv[i], "'");
    }

    signal(SIGINT, sim_on_signal);
    signal(SIGTERM, sim_on_signal);

    LOG_GREEN_INFO("CDFR2027 Action Simulator (headless)");

    sim_time_reset();

    Robot robot;
    robot.isTestMode = false;
    robot.isLidarEnabled = false;
    robot.isMatEnabled = false;
    robot.isCameraEnabled = true; /* simulated: ground-truth localisation */
    robot.isEmulatingI2C = true;

    if (!robot.startup()) {
        LOG_ERROR("SIM: startup failed");
        return 1;
    }

#ifdef SIM_HAS_API
    /* The REST API and its web UI run in their own thread, like on the real
     * robot. The pages read the same Robot state as the main loop. */
    std::unique_ptr<RestAPI> api;
    std::thread apiThread;
    if (enableApi) {
        LOG_GREEN_INFO("SIM: web UI on http://localhost:", SIM_API_PORT, "/ (table: /display)");
        api = std::make_unique<RestAPI>(robot);
        apiThread = std::thread([&api] {
            try {
                api->start();
            } catch (const std::exception& e) {
                LOG_ERROR("SIM: REST API stopped: ", e.what());
            }
        });
    }
#else
    (void)enableApi;
#endif

#ifdef SIM_HAS_GOD
    std::thread godThread;
    if (enableGod) {
        LOG_GREEN_INFO("SIM: god mode on http://127.0.0.1:", SIM_GOD_PORT, "/god");
        godThread = std::thread([&robot] {
            try {
                sim_god_api_start(&robot);
            } catch (const std::exception& e) {
                LOG_ERROR("SIM: god API stopped: ", e.what());
            }
        });
    } else {
        sim_god_request_start();
    }
#else
    (void)enableGod;
    sim_god_request_start();
#endif

    sim_scenario_init(&robot);

    unsigned long tick = 0;
    while (!g_stopRequested) {
        const unsigned long loopStart = real_millis();

        sim_god_apply(&robot);
        const int mode = sim_god_mode();
        if (mode == SIM_GOD_STOP)
            break;
        if (mode != SIM_GOD_PAUSE) {
            sim_time_advance(LOOP_TIME_MS);
            sim_scenario_update(&robot);
            if (robot.step())
                break;
        }

        if (tick % 25 == 0) {
            LOG_INFO("SIM tick=", tick,
                     " state=", sim_state_name(robot.state()),
                     " pos=(", robot.drive.position.x, ", ", robot.drive.position.y,
                     ", ", robot.drive.position.a, ")",
                     " vel=(", robot.drive.velocity.x, ", ", robot.drive.velocity.y,
                     ", ", robot.drive.velocity.a, ")");
        }

        ++tick;
        while (!g_stopRequested && real_millis() < loopStart + LOOP_TIME_MS)
            usleep(500);
    }

    LOG_INFO("SIM: stopping after ", tick, " ticks");

#ifdef SIM_HAS_API
    if (api) {
        api->stop();
        if (apiThread.joinable())
            apiThread.join();
    }
#endif
#ifdef SIM_HAS_GOD
    if (godThread.joinable()) {
        sim_god_api_stop();
        godThread.join();
    }
#endif

    robot.shutdown();
    return 0;
}
