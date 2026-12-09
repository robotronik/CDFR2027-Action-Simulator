#include "utils/debugSound.hpp"

#include "utils/logger.hpp"

namespace debugSound {

void play(const std::string& name) {
    LOG_DEBUG("SIM: sound '", name, "'");
}

} // namespace debugSound
