/*
 * Simulator logger: replaces the robot program's file logger so running in an
 * embedded host (Unity) never writes into the host executable's directory.
 * Messages still go to stdout and the last lines stay available for /logs.
 */
#include "utils/logger.hpp"

#include <deque>
#include <iostream>
#include <sstream>
#include <string>

namespace {

constexpr size_t MAX_LINES = 200;

struct SimLoggerState {
    bool bannerShown = false;
    std::deque<std::string> lines;
};

SimLoggerState& state() {
    static SimLoggerState s;
    return s;
}

std::string makeAnsiCode(std::optional<Color> color) {
    if (!color.has_value())
        return "\033[0m";
    return "\033[" + std::to_string(static_cast<int>(*color)) + "m";
}

void addLine(const std::string& line) {
    auto& s = state();
    s.lines.push_back(line);
    if (s.lines.size() > MAX_LINES)
        s.lines.pop_front();
}

} // namespace

void log_main(std::optional<Color> color, const std::string& message) {
    std::ostringstream formatted;
    if (color.has_value())
        formatted << makeAnsiCode(color) << message << "\033[0m" << std::endl;
    else
        formatted << message << std::endl;

    std::stringstream ss(message);
    std::string line;
    while (std::getline(ss, line))
        addLine(line);

    std::cout << formatted.str();
    std::cout.flush();
}

int log_main_get_id() {
    return 1;
}

std::string log_main_get_screen() {
    std::ostringstream result;
    for (const auto& line : state().lines)
        result << line << '\n';
    return result.str();
}
