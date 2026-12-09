/* Simulator Lidar: same shape as the real class, but nothing spins and
 * getData() always reports no scan. The robot keeps isLidarEnabled = false. */
#pragma once

#include "defs/structs.hpp"
#include "i2c/Arduino.hpp"

#define SIZEDATALIDAR 15000

class Lidar {
    public:
        explicit Lidar(Arduino& arduino);
        ~Lidar();

        lidarAnalize_t data[SIZEDATALIDAR];
        int count = 0;

        bool setup(const char* serialPort, int baudrate);
        bool getData();

        void startSpin();
        void stopSpin();

        void Stop();
        void Delete();

    private:
        bool isSpinning = false;
        Arduino& arduino;
};
