/*
 * Simulated camera: no device and no image, but a perfect localisation. The
 * "camera pose" is derived from the simulated drive's ground-truth pose, so
 * the imported calibration and navigation code sees a robot that always knows
 * where it is. The frame transforms are the real ones.
 */
#include "vision/Cam.hpp"

#include <math.h>

#include <vector>

#include "sim/sim_drive.h"
#include "sim/sim_stones.h"
#include "utils/logger.hpp"

static double sim_deg_to_rad(double deg) {
    return deg * M_PI / 180.0;
}

static double sim_normalize_angle(double angle) {
    while (angle > 180.0)
        angle -= 360.0;
    while (angle < -180.0)
        angle += 360.0;
    return angle;
}

position_t cameraToRobot(const position_t& cameraPose) {
    const double robotA = cameraPose.a - OFFSET_CAM_A;
    const double rad = sim_deg_to_rad(robotA);
    const double c = cos(rad);
    const double s = sin(rad);

    position_t robotPose = {0.0, 0.0, 0.0};
    robotPose.x = cameraPose.x - (OFFSET_CAM_X * c - OFFSET_CAM_Y * s);
    robotPose.y = cameraPose.y - (OFFSET_CAM_X * s + OFFSET_CAM_Y * c);
    robotPose.a = sim_normalize_angle(robotA);
    return robotPose;
}

position_t robotToCamera(const position_t& robotPose) {
    const double rad = sim_deg_to_rad(robotPose.a);
    const double c = cos(rad);
    const double s = sin(rad);

    position_t cameraPose = {0.0, 0.0, 0.0};
    cameraPose.x = robotPose.x + (OFFSET_CAM_X * c - OFFSET_CAM_Y * s);
    cameraPose.y = robotPose.y + (OFFSET_CAM_X * s + OFFSET_CAM_Y * c);
    cameraPose.a = sim_normalize_angle(robotPose.a + OFFSET_CAM_A);
    return cameraPose;
}

void Cam::init(int camNumber, const char* calibrationFilePath, const char* mapFilePath) {
    (void)camNumber;
    (void)calibrationFilePath;
    (void)mapFilePath;
    LOG_INFO("SIM: camera is disabled");
}

void Cam::start() {
}

void Cam::stop() {
}

void Cam::setPrior(const position_t& robotPose) {
    (void)robotPose;
}

bool Cam::getLocalisation(position_t& cameraPose) const {
    position_t robotPose = {0.0, 0.0, 0.0};
    sim_drive_pose(&robotPose.x, &robotPose.y, &robotPose.a);
    cameraPose = robotToCamera(robotPose);
    return true;
}

bool Cam::getPreview(std::vector<unsigned char>& jpeg) const {
    jpeg.clear();
    return false;
}

std::vector<GameElement> Cam::getGameElements(const position_t& cameraPose) const {
    (void)cameraPose;

    const std::vector<StoneObject> stones = sim_stones_snapshot();
    std::vector<GameElement> elements;
    elements.reserve(stones.size());
    for (const StoneObject& stone : stones) {
        GameElement element;
        element.x = stone.pos.x;
        element.y = stone.pos.y;
        element.z = sim_stone_z_mm(stone);
        element.roll = stone.vertical ? 90.0 : 0.0;
        element.pitch = 0.0;
        element.yaw = stone.pos.a;
        elements.push_back(element);
    }
    return elements;
}

bool Cam::getRawPreview(std::vector<unsigned char>& jpeg) const {
    jpeg.clear();
    return false;
}
