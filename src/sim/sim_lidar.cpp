/*
 * Simulated lidar driver: hardware-free backend plugged behind the real Lidar
 * class. The robot keeps isLidarEnabled = false by default; if it is enabled,
 * this driver opens successfully but produces no scans (a synthetic scan from
 * the scenario can be added here later).
 */
#include "lidar/LidarDriver.hpp"

#include <memory>

#include "utils/logger.hpp"

struct LidarDriver::Impl {};

LidarDriver::LidarDriver()
    : impl(std::make_unique<Impl>()) {
}

LidarDriver::~LidarDriver() = default;

bool LidarDriver::open() {
    LOG_INFO("SIM: lidar is disabled");
    return true;
}

void LidarDriver::close() {
}

void LidarDriver::logInfo() {
}

bool LidarDriver::startScan() {
    return true;
}

void LidarDriver::stop() {
}

bool LidarDriver::readScan(lidarScan_t& scan, int timeoutMs) {
    (void)timeoutMs;
    scan.count = 0;
    return false;
}
