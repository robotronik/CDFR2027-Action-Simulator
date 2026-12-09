/*
 * Simulated Arduino board.
 *
 * The robot program talks to an Arduino over I2C. Here we implement the same
 * Arduino class in memory: sensor reads come from a small input table, servo
 * and stepper moves are applied instantly, and pump/electro writes are only
 * recorded. No I2C is ever opened.
 */
#include "i2c/Arduino.hpp"

#include <string.h>

#include "defs/constante.h"
#include "sim/sim_arduino.h"
#include "utils/logger.hpp"

#define SIM_SERVO_COUNT 32
#define SIM_STEPPER_COUNT 8
#define SIM_SENSOR_COUNT 16
#define SIM_OUTPUT_COUNT 32

typedef struct {
        bool initialized;
        bool servoPower;
        int servos[SIM_SERVO_COUNT];
        int32_t steppers[SIM_STEPPER_COUNT];
        bool stepperEnabled[SIM_STEPPER_COUNT];
        bool sensors[SIM_SENSOR_COUNT];
        bool outputs[SIM_OUTPUT_COUNT];
} sim_arduino_state_t;

static sim_arduino_state_t g_arduino;

static bool valid_index(int index, int count) {
    return index >= 0 && index < count;
}

extern "C" void sim_arduino_reset(void) {
    memset(&g_arduino, 0, sizeof(g_arduino));
    /* A real latch sensor reads high while the start latch is inserted. */
    g_arduino.sensors[LATCH_SENSOR_NUM] = true;
    g_arduino.servoPower = true;
}

extern "C" void sim_arduino_set_sensor(int sensor, bool value) {
    if (valid_index(sensor, SIM_SENSOR_COUNT))
        g_arduino.sensors[sensor] = value;
}

extern "C" bool sim_arduino_sensor(int sensor) {
    if (!valid_index(sensor, SIM_SENSOR_COUNT))
        return false;
    return g_arduino.sensors[sensor];
}

extern "C" bool sim_arduino_output(int id) {
    if (!valid_index(id, SIM_OUTPUT_COUNT))
        return false;
    return g_arduino.outputs[id];
}

bool Arduino::init() {
    sim_arduino_reset();
    g_arduino.initialized = true;
    /* The simulated link is always up. */
    i2cFile = 0;
    LOG_INFO("SIM Arduino initialized");
    return true;
}

void Arduino::setServoPower(bool power) {
    g_arduino.servoPower = power;
}

void Arduino::enableServos() {
    setServoPower(true);
}

void Arduino::disableServos() {
    setServoPower(false);
}

void Arduino::moveServo(int ServoID, int position) {
    moveServoSpeed(ServoID, position, 0);
}

void Arduino::moveServoSpeed(int ServoID, int position, int speed) {
    if (!valid_index(ServoID, SIM_SERVO_COUNT)) {
        LOG_WARNING("SIM: invalid servo id ", ServoID);
        return;
    }
    if (position < 0 || position > 270) {
        LOG_ERROR("SIM: servo position out of range");
        return;
    }
    g_arduino.servos[ServoID] = position;
    LOG_EXTENDED_DEBUG("SIM: servo ", ServoID, " -> ", position, " (speed ", speed, ")");
}

bool Arduino::getServo(int ServoID, int& position) {
    if (!valid_index(ServoID, SIM_SERVO_COUNT)) {
        position = 0;
        return false;
    }
    position = g_arduino.servos[ServoID];
    return true;
}

bool Arduino::readSensor(int SensorID, bool& value) {
    if (!valid_index(SensorID, SIM_SENSOR_COUNT)) {
        value = false;
        return false;
    }
    value = g_arduino.sensors[SensorID];
    return true;
}

bool Arduino::writeSensor(int SensorID, bool state) {
    if (!valid_index(SensorID, SIM_OUTPUT_COUNT)) {
        return false;
    }
    g_arduino.outputs[SensorID] = state;
    return true;
}

void Arduino::enableStepper(int StepperID) {
    if (valid_index(StepperID, SIM_STEPPER_COUNT))
        g_arduino.stepperEnabled[StepperID] = true;
}

void Arduino::disableStepper(int StepperID) {
    if (valid_index(StepperID, SIM_STEPPER_COUNT))
        g_arduino.stepperEnabled[StepperID] = false;
}

void Arduino::moveStepper(int32_t absPosition, int StepperID) {
    if (!valid_index(StepperID, SIM_STEPPER_COUNT))
        return;
    /* Instant move: enough to exercise action sequences. */
    g_arduino.steppers[StepperID] = absPosition;
}

void Arduino::setStepperSpeed(int StepperID, int speed) {
    (void)StepperID;
    (void)speed;
}

void Arduino::setStepper(int32_t absPosition, int StepperID) {
    if (valid_index(StepperID, SIM_STEPPER_COUNT))
        g_arduino.steppers[StepperID] = absPosition;
}

bool Arduino::getStepper(int32_t& absPosition, int StepperID) {
    if (!valid_index(StepperID, SIM_STEPPER_COUNT)) {
        absPosition = 0;
        return false;
    }
    absPosition = g_arduino.steppers[StepperID];
    return true;
}

void Arduino::RGB(int LED_ID, uint8_t mode, uint8_t r, uint8_t g, uint8_t b) {
    LOG_EXTENDED_DEBUG("SIM: RGB LED ", LED_ID, " mode ", mode, " color ", r, ",", g, ",", b);
}

void Arduino::RGB_Solid(uint8_t R, uint8_t G, uint8_t B, int LED_ID) {
    RGB(LED_ID, 0, R, G, B);
}

void Arduino::RGB_Blinking(uint8_t R, uint8_t G, uint8_t B, int LED_ID) {
    RGB(LED_ID, 1, R, G, B);
}

void Arduino::RGB_Rainbow(int LED_ID) {
    RGB(LED_ID, 2, 0, 0, 0);
}

void Arduino::SetLidarPWM(uint8_t val) {
    (void)val;
}

void Arduino::moveMotorDC(uint8_t speed, bool forward) {
    (void)speed;
    (void)forward;
}

void Arduino::stopMotorDC() {
}
