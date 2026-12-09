/* Simulator Lidar: same shape as the real class, but nothing spins and
 * getData() always reports no scan. The robot keeps isLidarEnabled = false. */
#pragma once

#include <unistd.h>

#include "defs/structs.hpp"
#include "i2c/Arduino.hpp"

#define SIZEDATALIDAR 15000

/* The real Lidar header provides this helper; Robot.cpp uses it at shutdown. */
static inline void delay(unsigned long ms) {
    while (ms >= 1000) {
        usleep(1000 * 1000);
        ms -= 1000;
    }
    if (ms != 0)
        usleep(ms * 1000);
}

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
