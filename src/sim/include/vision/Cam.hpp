/* Simulator camera: the API the imported logic uses, with no capture at all.
 * getLocalisation() reports the simulated drive's ground-truth pose, so the
 * normal calibration and navigation flow runs unmodified. */
#pragma once

#include <vector>

#include "drive_interface.h"

/* OpenCV's `uchar` alias, used by the imported REST API. */
typedef unsigned char uchar;

constexpr double OFFSET_CAM_X = 129.0;
constexpr double OFFSET_CAM_Y = 4.5;
constexpr double OFFSET_CAM_A = 0.0;

struct GameElement {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
};

position_t cameraToRobot(const position_t& cameraPose);
position_t robotToCamera(const position_t& robotPose);

class Cam {
    public:
        Cam() = default;
        ~Cam() = default;
        Cam(const Cam&) = delete;
        Cam& operator=(const Cam&) = delete;

        void init(int camNumber, const char* calibrationFilePath, const char* mapFilePath);
        void start();
        void stop();
        void setPrior(const position_t& robotPose);
        bool getLocalisation(position_t& cameraPose) const;
        bool getPreview(std::vector<unsigned char>& jpeg) const;
        bool getRawPreview(std::vector<unsigned char>& jpeg) const;

        /* No ArUco detection: the simulated camera sees no game element. */
        std::vector<GameElement> getGameElements(const position_t& cameraPose) const;

        void setExposureValue(float) {}
        void setContrast(float) {}
        void setBrightness(float) {}
        float getExposureValue() const { return 0.0f; }
        float getContrast() const { return 0.0f; }
        float getBrightness() const { return 0.0f; }
};
