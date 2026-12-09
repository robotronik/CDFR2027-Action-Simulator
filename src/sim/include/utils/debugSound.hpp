/* Simulator debug-sound stub: the imported robot logic calls play() on state
 * transitions; the simulator logs it instead of spawning an audio player. */
#pragma once

#include <string>

namespace debugSound {
void play(const std::string& name);
}
