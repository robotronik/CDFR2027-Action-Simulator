/*
 * Simulated mat client: same API as the real HTTP one, but there is no table,
 * no background thread and no network. The robot keeps running on default
 * table data.
 */
#include "mat/Mat.hpp"

#include "utils/logger.hpp"

const std::string Mat::MAT_OBJECTS_PATH = "/objects";

bool Mat::start() {
    LOG_INFO("SIM: mat is disabled");
    return true;
}

void Mat::stop() {
}

bool Mat::latest(MatTableData& data) {
    (void)data;
    return false;
}

bool Mat::fetchTable(MatTableData& data) {
    (void)data;
    return false;
}

bool Mat::ready() {
    return false;
}
