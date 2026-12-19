/*
 * Simulated drive board.
 *
 * The imported DriveControl computes a target each control tick and calls
 * set_target(). This backend integrates the simulated robot towards that target
 * with speed and acceleration limits (linear and angular inertia), braking
 * harder than it accelerates so it settles on the target without overshooting,
 * and reports the resulting pose and velocity through get_motion(). No I2C, no
 * OTOS.
 */
#include "drive_interface.h"

#include <math.h>
#include <string.h>
#include <time.h>

#include "i2c/drive_interface_init.hpp"
#include "sim/sim_drive.h"
#include "utils/logger.hpp"

#define SIM_LINEAR_SPEED_MM_S 900.0
#define SIM_ANGULAR_SPEED_DEG_S 150.0
/* Maximum change of velocity per second: the robot's linear and angular
 * inertia. Braking may use a stronger limit than acceleration. */
#define SIM_LINEAR_ACCEL_MM_S2 3000.0
#define SIM_LINEAR_BRAKE_MM_S2 8000.0
#define SIM_ANGULAR_ACCEL_DEG_S2 500.0
#define SIM_ANGULAR_BRAKE_DEG_S2 1000.0
/* Approach gains and velocity damping: the desired velocity is a PD law on
 * the pose error, so the drive slows down to rest on the target without
 * oscillating around it. */
#define SIM_LINEAR_APPROACH_GAIN 10.0
#define SIM_LINEAR_DAMPING 0.25
#define SIM_ANGULAR_APPROACH_GAIN 12.5
#define SIM_ANGULAR_DAMPING 0.25
/* Braking (or a disabled drive) stops the robot faster than normal coasting. */
#define SIM_BRAKE_DECEL_FACTOR 4.0
#define SIM_MAX_DT_S 0.10

typedef struct {
        position_t position;
        position_t velocity;
        position_t target;
        position_t offset;
        double maxTorque;
        float linearScalar;
        float angularScalar;
        bool enabled;
        bool brake;
        bool greenLed;
        bool redLed;
        uint64_t lastUpdateMs;
} sim_drive_state_t;

static sim_drive_state_t g_drive;

static uint64_t sim_now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
}

static double sim_normalize_angle(double angle) {
    while (angle > 180.0)
        angle -= 360.0;
    while (angle < -180.0)
        angle += 360.0;
    return angle;
}

static double sim_clamp(double value, double limit) {
    if (value > limit)
        return limit;
    if (value < -limit)
        return -limit;
    return value;
}

extern "C" void sim_drive_pose(double* x, double* y, double* a) {
    if (x != nullptr)
        *x = g_drive.position.x;
    if (y != nullptr)
        *y = g_drive.position.y;
    if (a != nullptr)
        *a = g_drive.position.a;
}

extern "C" void sim_drive_reset(void) {
    memset(&g_drive, 0, sizeof(g_drive));
    g_drive.linearScalar = 1.0f;
    g_drive.angularScalar = 1.0f;
    g_drive.maxTorque = 10.0;
    g_drive.lastUpdateMs = sim_now_ms();
}

bool drive_interface_init(bool emulate) {
    (void)emulate;
    sim_drive_reset();
    LOG_INFO("SIM drive initialized");
    return true;
}

drive_interface::drive_interface() = default;
drive_interface::~drive_interface() = default;

uint8_t drive_interface::get_version() {
    return DRIVE_I2C_VERSION;
}

void drive_interface::set_green_led(bool status) {
    g_drive.greenLed = status;
}

void drive_interface::set_red_led(bool status) {
    g_drive.redLed = status;
}

packed_motion_t drive_interface::get_motion() {
    packed_motion_t motion;
    const uint64_t now = sim_now_ms();
    double dt = (double)(now - g_drive.lastUpdateMs) / 1000.0;
    g_drive.lastUpdateMs = now;

    if (dt < 0.0)
        dt = 0.0;
    if (dt > SIM_MAX_DT_S)
        dt = SIM_MAX_DT_S;

    if (dt > 0.0) {
        /* Driving towards the target; brake or disabled drives coast to rest. */
        const bool active = g_drive.enabled && !g_drive.brake;
        const double accelFactor = active ? 1.0 : SIM_BRAKE_DECEL_FACTOR;

        /* Velocity the drive should have right now: speed is proportional to
         * the error left, which brings the drive to rest on the target. */
        double desiredVx = 0.0;
        double desiredVy = 0.0;
        double desiredVa = 0.0;
        double distance = 0.0;
        double angleError = 0.0;

        if (active) {
            const double dx = g_drive.target.x - g_drive.position.x;
            const double dy = g_drive.target.y - g_drive.position.y;
            distance = sqrt(dx * dx + dy * dy);
            if (distance > 0.05) {
                desiredVx = SIM_LINEAR_APPROACH_GAIN * dx -
                            SIM_LINEAR_DAMPING * g_drive.velocity.x;
                desiredVy = SIM_LINEAR_APPROACH_GAIN * dy -
                            SIM_LINEAR_DAMPING * g_drive.velocity.y;
                const double desiredSpeed = sqrt(desiredVx * desiredVx + desiredVy * desiredVy);
                if (desiredSpeed > SIM_LINEAR_SPEED_MM_S) {
                    const double scale = SIM_LINEAR_SPEED_MM_S / desiredSpeed;
                    desiredVx *= scale;
                    desiredVy *= scale;
                }
            }

            angleError = sim_normalize_angle(g_drive.target.a - g_drive.position.a);
            if (fabs(angleError) > 0.05) {
                desiredVa = SIM_ANGULAR_APPROACH_GAIN * angleError -
                            SIM_ANGULAR_DAMPING * g_drive.velocity.a;
                desiredVa = sim_clamp(desiredVa, SIM_ANGULAR_SPEED_DEG_S);
            }
        }

        /* Ease the current velocity towards the desired one, bounded by the
         * acceleration limits. Slowing down or reversing may brake harder than
         * the normal acceleration limit. */
        const double currentLinearSpeed =
            sqrt(g_drive.velocity.x * g_drive.velocity.x +
                 g_drive.velocity.y * g_drive.velocity.y);
        const double desiredLinearSpeed = sqrt(desiredVx * desiredVx + desiredVy * desiredVy);
        const bool linearBraking =
            desiredLinearSpeed < currentLinearSpeed ||
            desiredVx * g_drive.velocity.x + desiredVy * g_drive.velocity.y < 0.0;
        const double maxLinearDelta =
            (linearBraking ? SIM_LINEAR_BRAKE_MM_S2 : SIM_LINEAR_ACCEL_MM_S2) * accelFactor * dt;
        double dvx = desiredVx - g_drive.velocity.x;
        double dvy = desiredVy - g_drive.velocity.y;
        const double dvLength = sqrt(dvx * dvx + dvy * dvy);
        if (dvLength > maxLinearDelta) {
            dvx *= maxLinearDelta / dvLength;
            dvy *= maxLinearDelta / dvLength;
        }
        g_drive.velocity.x += dvx;
        g_drive.velocity.y += dvy;

        const bool angularBraking =
            fabs(desiredVa) < fabs(g_drive.velocity.a) || desiredVa * g_drive.velocity.a < 0.0;
        const double maxAngularDelta =
            (angularBraking ? SIM_ANGULAR_BRAKE_DEG_S2 : SIM_ANGULAR_ACCEL_DEG_S2) * accelFactor * dt;
        g_drive.velocity.a += sim_clamp(desiredVa - g_drive.velocity.a, maxAngularDelta);

        /* Integrate the velocity into the pose. */
        g_drive.position.x += g_drive.velocity.x * dt;
        g_drive.position.y += g_drive.velocity.y * dt;
        g_drive.position.a += g_drive.velocity.a * dt;

        if (active) {
            const double dxAfter = g_drive.target.x - g_drive.position.x;
            const double dyAfter = g_drive.target.y - g_drive.position.y;
            const double distanceAfter = sqrt(dxAfter * dxAfter + dyAfter * dyAfter);
            const double speedAfter =
                sqrt(g_drive.velocity.x * g_drive.velocity.x +
                     g_drive.velocity.y * g_drive.velocity.y);
            if (distanceAfter <= 1.0 && speedAfter < 50.0) {
                g_drive.position.x = g_drive.target.x;
                g_drive.position.y = g_drive.target.y;
                g_drive.velocity.x = 0.0;
                g_drive.velocity.y = 0.0;
            }
            const double angleErrorAfter =
                sim_normalize_angle(g_drive.target.a - g_drive.position.a);
            if (fabs(angleErrorAfter) <= 0.2 && fabs(g_drive.velocity.a) < 5.0) {
                g_drive.position.a = g_drive.target.a;
                g_drive.velocity.a = 0.0;
            }
        }
        g_drive.position.a = sim_normalize_angle(g_drive.position.a);
    }

    motion.pos.x = (float)g_drive.position.x;
    motion.pos.y = (float)g_drive.position.y;
    motion.pos.a = (float)g_drive.position.a;
    motion.vel.x = (float)g_drive.velocity.x;
    motion.vel.y = (float)g_drive.velocity.y;
    motion.vel.a = (float)g_drive.velocity.a;
    return motion;
}

void drive_interface::set_coordinates(packed_position_t pos) {
    const position_t p = convertPackedToPosition(pos);
    g_drive.position = p;
    g_drive.velocity = position_t{0.0, 0.0, 0.0};
    g_drive.lastUpdateMs = sim_now_ms();
}

packed_position_t drive_interface::get_target() {
    return convertPositionToPacked(g_drive.target);
}

void drive_interface::set_target(packed_position_t pos) {
    g_drive.target = convertPackedToPosition(pos);
}

void drive_interface::disable() {
    /* Motors off: the robot keeps its momentum and coasts to a stop. */
    g_drive.enabled = false;
}

void drive_interface::enable() {
    g_drive.enabled = true;
    g_drive.lastUpdateMs = sim_now_ms();
}

void drive_interface::calibrate_otos() {
}

packed_motor_t drive_interface::get_current() {
    return packed_motor_t{0.0f, 0.0f, 0.0f};
}

packed_motor_t drive_interface::get_speed() {
    return packed_motor_t{0.0f, 0.0f, 0.0f};
}

void drive_interface::set_brake_state(bool enable) {
    g_drive.brake = enable;
}

void drive_interface::set_max_torque(double current) {
    g_drive.maxTorque = current;
}

void drive_interface::set_linear_scalar(float scalar) {
    g_drive.linearScalar = scalar;
}

float drive_interface::get_linear_scalar() {
    return g_drive.linearScalar;
}

void drive_interface::set_angular_scalar(float scalar) {
    g_drive.angularScalar = scalar;
}

float drive_interface::get_angular_scalar() {
    return g_drive.angularScalar;
}

void drive_interface::set_offset(position_t offset) {
    g_drive.offset = offset;
}

position_t drive_interface::get_offset() {
    return g_drive.offset;
}

status_t drive_interface::get_status() {
    return status_t{false, false};
}

bool drive_interface::get_slip() {
    return false;
}
