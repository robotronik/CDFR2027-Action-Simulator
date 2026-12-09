/*
 * Simulated lidar: exposes the same class as the real driver, but never opens a
 * serial port and never produces a scan. Robot::isLidarEnabled stays false, so
 * the logic does not poll it.
 */
#include "lidar/Lidar.hpp"

#include "utils/logger.hpp"

Lidar::Lidar(Arduino& arduino)
    : arduino(arduino) {
}

Lidar::~Lidar() = default;

bool Lidar::setup(const char* serialPort, int baudrate) {
    (void)serialPort;
    (void)baudrate;
    LOG_WARNING("SIM: lidar is disabled");
    return false;
}

bool Lidar::getData() {
    count = 0;
    return false;
}

void Lidar::startSpin() {
    isSpinning = true;
}

void Lidar::stopSpin() {
    isSpinning = false;
}

void Lidar::Stop() {
    isSpinning = false;
}

void Lidar::Delete() {
}
