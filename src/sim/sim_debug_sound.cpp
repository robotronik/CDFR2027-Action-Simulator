#include "utils/debugSound.hpp"

#include <string.h>

#include "sim/sim_debug_sound.h"
#include "utils/logger.hpp"

namespace {

constexpr int kMaxPendingSounds = 16;
constexpr int kMaxSoundName = 64;

char g_pending[kMaxPendingSounds][kMaxSoundName];
int g_head = 0;
int g_count = 0;

} // namespace

extern "C" void sim_debug_sound_clear(void) {
    g_head = 0;
    g_count = 0;
}

extern "C" int sim_debug_sound_pop(char* out, int capacity) {
    if (out == nullptr || capacity <= 0 || g_count == 0)
        return 0;
    const char* name = g_pending[g_head];
    const int length = static_cast<int>(strlen(name));
    if (length + 1 > capacity)
        return 0;
    memcpy(out, name, static_cast<size_t>(length) + 1);
    g_head = (g_head + 1) % kMaxPendingSounds;
    --g_count;
    return 1;
}

namespace debugSound {

void play(const char* name) {
    if (name == nullptr)
        return;
    LOG_DEBUG("SIM: sound '", name, "'");
    if (g_count >= kMaxPendingSounds)
        return;
    const int index = (g_head + g_count) % kMaxPendingSounds;
    strncpy(g_pending[index], name, kMaxSoundName - 1);
    g_pending[index][kMaxSoundName - 1] = '\0';
    ++g_count;
}

} // namespace debugSound
