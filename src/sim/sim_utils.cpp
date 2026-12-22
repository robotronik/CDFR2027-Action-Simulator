/* Simulated clock: the robot program asks _millis() for time, and in the
 * simulator that time advances one 20 ms tick per sim_embed_step() call. */
#include "sim/sim_utils.h"

#include <atomic>

#include "utils/utils.h"

namespace {

/* Non-zero so sentinel checks like table.startTime == 0 keep working. */
constexpr unsigned long SIM_TIME_BASE_MS = 1000;
std::atomic<unsigned long> g_sim_time_ms{SIM_TIME_BASE_MS};

} // namespace

extern "C" void sim_time_reset(void) {
    g_sim_time_ms.store(SIM_TIME_BASE_MS);
}

extern "C" void sim_time_advance(unsigned long ms) {
    g_sim_time_ms.fetch_add(ms);
}

extern "C" unsigned long sim_millis(void) {
    return g_sim_time_ms.load();
}

unsigned long _millis() {
    return sim_millis();
}
