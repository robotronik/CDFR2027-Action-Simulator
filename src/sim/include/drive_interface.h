/*
 * Simulator replacement for the drive board interface (drive_interface.h).
 *
 * The real header lives in CDFR2026-Program-DriveControl and is the contract
 * between the Raspberry Pi and the STM32 drive board. This copy keeps the same
 * names and types, but set_target() takes a packed position (what the imported
 * DriveControl code sends), and the implementation in sim_drive.cpp is a simple
 * kinematic simulation: no I2C, no hardware.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#define STRUCT_PACK __attribute__((__packed__))

/* Protocol version the simulated board reports. */
#define DRIVE_I2C_VERSION 0x03
#define DRIVE_I2C_ADRESS 42

typedef struct {
    bool is_error1;
    bool is_error2;
} status_t;

typedef struct {
    double x;
    double y;
    double a; /* millimetres and degrees */
} position_t;

typedef struct {
    float x;
    float y;
    float a;
} STRUCT_PACK packed_position_t;

typedef struct {
    packed_position_t pos;
    packed_position_t vel;
} STRUCT_PACK packed_motion_t;

typedef struct {
    double A;
    double B;
    double C;
} motor_t;

typedef struct {
    float A;
    float B;
    float C;
} STRUCT_PACK packed_motor_t;

class drive_interface {
    public:
        drive_interface();
        ~drive_interface();

        uint8_t get_version();

        void set_green_led(bool status);
        void set_red_led(bool status);

        packed_motion_t get_motion();
        void set_coordinates(packed_position_t pos);

        packed_position_t get_target();
        void set_target(packed_position_t pos);

        void disable();
        void enable();

        void calibrate_otos();

        packed_motor_t get_current();
        packed_motor_t get_speed();

        void set_brake_state(bool enable);
        void set_max_torque(double current);

        void set_linear_scalar(float scalar);
        float get_linear_scalar();

        void set_angular_scalar(float scalar);
        float get_angular_scalar();

        void set_offset(position_t offset);
        position_t get_offset();

        status_t get_status();
        bool get_slip();
};

inline position_t convertPackedToPosition(packed_position_t packedPos) {
    position_t pos;
    pos.x = packedPos.x;
    pos.y = packedPos.y;
    pos.a = packedPos.a;
    return pos;
}

inline packed_position_t convertPositionToPacked(position_t pos) {
    packed_position_t packedPos;
    packedPos.x = pos.x;
    packedPos.y = pos.y;
    packedPos.a = pos.a;
    return packedPos;
}
