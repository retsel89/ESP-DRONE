//
// Created by lcastro on 7/7/25.
//


#ifndef DRONE_H
#define DRONE_H

#include <WiFi.h>
#include "IMU.h"
#include <PID.h>

#define PWM_FREQ 50
#define PWM_RES 16
#define COUNT_MIN 3277    // 1000 us
#define COUNT_MAX 6554    // 2000 us

constexpr int pinFL = 25;  // Front-Left
constexpr int pinFR = 27;  // Front-Right
constexpr int pinRL = 14;  // Rear-Left
constexpr int pinRR = 26;  // Rear-Right

#define IMU_ANGLES_QUEUE_SIZE 100
#define TELEMETRY_QUEUE_SIZE 100

constexpr float pwm_points[] = {1100.0f, 1200.0f, 1300.0f, 1400.0f, 1500.0f, 1600.0f, 1700.0f};
constexpr float fr_thrust[] = {19.0f, 48.0f, 80.0f, 110.0f, 139.0f, 172.0f, 210.0f};
constexpr float fl_thrust[] = {21.0f, 50.0f, 80.0f, 116.0f, 150.0f, 179.0f, 219.0f};
constexpr float rl_thrust[] = {18.0f, 45.0f, 67.0f, 94.0f, 127.0f, 150.0f, 193.0f};
constexpr float rr_thrust[] = {17.0f, 45.0f, 74.0f, 100.0f, 127.0f, 158.0f, 198.0f};


constexpr float SCALE_FACTOR_FR = 0.919f;
constexpr float SCALE_FACTOR_FL = 0.881f;
constexpr float SCALE_FACTOR_RL = 1.000f;
constexpr float SCALE_FACTOR_RR = 0.975f;

const uint8_t controllerAddress[] = {0xF4, 0x12, 0xFA, 0xE2, 0x3E, 0xE4};

typedef struct DroneControl {
    uint16_t throttle;
    float roll;
    float pitch;
    float yaw;
    int trimfl;
    int trimfr;
    int trimrl;
    int trimrr;
    bool esc_calibration;
    bool imu_calibration;
    float pitchKp;
    float pitchKi;
    float pitchKd;
    float rollKp;
    float rollKi;
    float rollKd;
    float yawKp;
    float yawKi;
    float yawKd;
} DroneControl;

typedef struct TelemetryData {
    float currentRoll;
    float currentPitch;
    float currentYaw;
    float outputRoll;
    float outputPitch;
    float outputYaw;
    uint16_t motorFL_us;
    uint16_t motorFR_us;
    uint16_t motorRL_us;
    uint16_t motorRR_us;
    bool inCalibrationMode;
} TelemetryData;


class Drone {
public:
    static auto getInstance() -> Drone&;
    Drone(const Drone&) = delete;
    Drone& operator=(const Drone&) = delete;

    void begin();
    void calibrateESCs() const;
    void setupPID();
    static void arm_esc();
    const DroneControl& getIncomingData() const { return incomingData; }
    bool getEscCalibration() const { return esc_calibration; }
private:
    Drone();

    QueueHandle_t imuAnglesQueue;
    QueueHandle_t telemetryQueue;
    IMUAngles_t receivedAngles;

    DroneControl incomingData;
    IMU imu;

    float setpointRoll;
    float setpointPitch;
    float setpointYaw;
    bool esc_calibration = false;

    float pitchKp, pitchKi, pitchKd;
    float rollKp, rollKi, rollKd;
    float yawKp, yawKi, yawKd;

    PID pitchPID;
    PID rollPID;
    PID yawPID;

    int trimFL, trimFR, trimRL, trimRR;

    float filteredRoll = 0;
    float filteredPitch = 0;

    bool isAutoTuning = false;

    static void onDataRecvCallback(const uint8_t *mac, const uint8_t *incoming, int len);
    static void telemetryTask(void *pvParameters);
    static void motorTask(void *pvParameters);
};



#endif //DRONE_H
