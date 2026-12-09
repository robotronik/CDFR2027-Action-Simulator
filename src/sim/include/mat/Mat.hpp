/* Simulator mat client: same interface as the real HTTP client, always empty. */
#pragma once

#include <string>

#include "mat/matTypes.hpp"

class Mat {
    public:
        static const std::string MAT_OBJECTS_PATH;

        Mat() = default;
        ~Mat() = default;
        Mat(const Mat&) = delete;
        Mat& operator=(const Mat&) = delete;

        bool start();
        void stop();
        bool latest(MatTableData& data);
        bool fetchTable(MatTableData& data);
        bool ready();
};
