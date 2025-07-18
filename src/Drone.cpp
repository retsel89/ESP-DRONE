//
// Created by lcastro on 7/7/25.
//

#include "Drone.h"
#include <esp_now.h>
#include <Wire.h>

Drone* s_instance = nullptr;

Drone& Drone::getInstance() {
    if (s_instance == nullptr) {
        s_instance = new Drone();
    }
    return *s_instance;
}

auto usToCount = [](int us) -> uint32_t {
    return map(us, 1000, 2000, COUNT_MIN, COUNT_MAX);
};

void Drone::arm_esc(){
    ledcWrite(0, usToCount(2000));
    ledcWrite(1, usToCount(2000));
    ledcWrite(2, usToCount(2000));
    ledcWrite(3, usToCount(2000));

    delay(2500);

    ledcWrite(0, usToCount(1000));
    ledcWrite(1, usToCount(1000));
    ledcWrite(2, usToCount(1000));
    ledcWrite(3, usToCount(1000));
}

Drone::Drone() : imuAnglesQueue(nullptr), telemetryQueue(nullptr), receivedAngles(), incomingData(), setpointRoll(0),
                 setpointPitch(0),
                 setpointYaw(0), pitchKp(0),
                 pitchKi(0), pitchKd(0),
                 rollKp(0),
                 rollKi(0), rollKd(0),
                 yawKp(0),
                 yawKi(0), yawKd(0),
                 pitchPID(0.0, 0.0, 0.0, 500.0f, -100.0f, 100.0f),
                 rollPID(0.0, 0.0, 0.0, 500.0f, -100.0f, 100.0f),
                 yawPID(0.0, 0.0, 0.0, 500.0f, -100.0f, 100.0f), trimFL(0), trimFR(0), trimRL(0), trimRR(0)
{
}

void Drone::begin(){
    Serial.begin(115200);
    ledcSetup(0, PWM_FREQ, PWM_RES); ledcAttachPin(pinFL, 0);
    ledcSetup(1, PWM_FREQ, PWM_RES); ledcAttachPin(pinFR, 1);
    ledcSetup(2, PWM_FREQ, PWM_RES); ledcAttachPin(pinRL, 2);
    ledcSetup(3, PWM_FREQ, PWM_RES); ledcAttachPin(pinRR, 3);

    arm_esc();

    imuAnglesQueue = xQueueCreate(IMU_ANGLES_QUEUE_SIZE, sizeof(IMUAngles_t));
    telemetryQueue = xQueueCreate(TELEMETRY_QUEUE_SIZE, sizeof(TelemetryData));

    Wire.begin();
    delay(100);

    imu.setOutputQueue(imuAnglesQueue);
    imu.begin();

    WiFiClass::mode(WIFI_STA);
    WiFi.disconnect();

    if (esp_now_init() != ESP_OK) {
        Serial.println("Error initializing ESP-NOW");
        return;
    }

    esp_now_register_recv_cb(onDataRecvCallback);

    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, controllerAddress, 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        return;
    }

    setupPID();

    xTaskCreatePinnedToCore(
      IMU::imuTask,
      "IMU Task",
      4096,
      &imu,
      10,
      nullptr,
      1
    );

    xTaskCreatePinnedToCore(
      motorTask,
      "Motor Task",
      4096,
      this,
      10,
      nullptr,
      0
    );

    xTaskCreatePinnedToCore(
      telemetryTask,
      "Telemetry Task",
      4096,
      this,
      5,
      nullptr,
      1
    );

    Serial.println("Ready to flight");
}

void Drone::calibrateESCs() const
{
    uint32_t throttleCountFL = usToCount(incomingData.throttle + trimFL);
    uint32_t throttleCountFR = usToCount(incomingData.throttle + trimFR);
    uint32_t throttleCountRL = usToCount(incomingData.throttle + trimRL);
    uint32_t throttleCountRR = usToCount(incomingData.throttle + trimRR);

    ledcWrite(0, throttleCountFL); // Motor FL
    ledcWrite(1, throttleCountFR); // Motor FR
    ledcWrite(2, throttleCountRL); // Motor RL
    ledcWrite(3, throttleCountRR); // Motor RR

    // Serial.printf("FL: %u FR: %u  RL: %u  RR: %u\n", throttleCountFL, throttleCountFR, throttleCountRL, throttleCountRR);
}

void Drone::setupPID() {
    rollPID.setOutputLimits(-300, 300);
    pitchPID.setOutputLimits(-300, 300);
    yawPID.setOutputLimits(-300,300);

    rollPID.setOutputFilterAlpha(0.4f);
    pitchPID.setOutputFilterAlpha(0.4f);
    yawPID.setOutputFilterAlpha(0.4f);
}

[[noreturn]] void Drone::telemetryTask(void *pvParameters){
    auto drone = static_cast<Drone*>(pvParameters);
    TelemetryData tData;
    for (;;){
        if (xQueueReceive(drone->telemetryQueue, &tData, portMAX_DELAY) == pdPASS){
            esp_now_send(controllerAddress, reinterpret_cast<uint8_t*>(&tData), sizeof(TelemetryData));
        }
    }
}

void Drone::onDataRecvCallback(const uint8_t *mac, const uint8_t *incoming, int len) {
    Drone& drone = Drone::getInstance();
    if (len == sizeof(DroneControl)) {
        memcpy(&drone.incomingData, incoming, sizeof(drone.incomingData));

        if (drone.incomingData.imu_calibration) drone.imu.forceCalibrationAndSave();
        drone.esc_calibration = drone.incomingData.esc_calibration;

        drone.setpointPitch = drone.incomingData.pitch;
        drone.setpointYaw = drone.incomingData.yaw;

        drone.trimFL = drone.incomingData.trimfl;
        drone.trimFR = drone.incomingData.trimfr;
        drone.trimRL = drone.incomingData.trimrl;
        drone.trimRR = drone.incomingData.trimrr;
            drone.setpointRoll = drone.incomingData.roll;
            drone.setpointPitch = drone.incomingData.pitch;
            drone.setpointYaw = drone.incomingData.yaw;

            drone.pitchKp = drone.incomingData.pitchKp;
            drone.pitchKi = drone.incomingData.pitchKi;
            drone.pitchKd = drone.incomingData.pitchKd;

            drone.rollKp = drone.incomingData.rollKp;
            drone.rollKi = drone.incomingData.rollKi;
            drone.rollKd = drone.incomingData.rollKd;

            drone.yawKp = drone.incomingData.yawKp;
            drone.yawKi = drone.incomingData.yawKi;
            drone.yawKd = drone.incomingData.yawKd;

            drone.pitchPID.setTunings(drone.pitchKp, drone.pitchKi, drone.pitchKd);
            drone.rollPID.setTunings(drone.rollKp, drone.rollKi, drone.rollKd);
            drone.yawPID.setTunings(drone.yawKp, drone.yawKi, drone.yawKd);

        drone.trimFL = drone.incomingData.trimfl;
        drone.trimFR = drone.incomingData.trimfr;
        drone.trimRL = drone.incomingData.trimrl;
        drone.trimRR = drone.incomingData.trimrr;

    } else {
        Serial.printf("Expected size: %d, Received: %d\n", sizeof(DroneControl), len);
    }
}

[[noreturn]] void Drone::motorTask(void *pvParameters) {
    auto drone = static_cast<Drone*>(pvParameters);
    for (;;){
        if (drone->esc_calibration){
            drone->calibrateESCs();
        }else if (xQueueReceive(drone->imuAnglesQueue, &drone->receivedAngles, portMAX_DELAY) == pdPASS) {
            auto inputRoll = drone->receivedAngles.roll;
            auto inputPitch = drone->receivedAngles.pitch;
            auto inputYaw = drone->receivedAngles.yaw;

            // Serial.printf("Roll: %f  Pitch: %f  Yaw: %f\n", inputRoll, inputPitch, inputYaw);

            float outputRoll = drone->rollPID.calculate(drone->setpointRoll, inputRoll);
            float outputPitch = drone->pitchPID.calculate(drone->setpointPitch, inputPitch);
            float outputYaw = drone->yawPID.calculate(drone->setpointYaw, inputYaw);

            uint16_t base_throttle = drone->incomingData.throttle;

            const auto motorFL_unscaled = base_throttle - outputPitch - outputRoll /*+ outputYaw*/;
            const auto  motorFR_unscaled = base_throttle - outputPitch + outputRoll /*- outputYaw*/;
            const auto motorRL_unscaled = base_throttle + outputPitch - outputRoll /*- outputYaw*/;
            const auto motorRR_unscaled = base_throttle + outputPitch + outputRoll /*+ outputYaw*/;

            // motorFL_unscaled *= SCALE_FACTOR_FL;
            // motorFR_unscaled *= SCALE_FACTOR_FR;
            // motorRL_unscaled *= SCALE_FACTOR_RL;
            // motorRR_unscaled *= SCALE_FACTOR_RR;

            const auto motorFL_f = constrain(motorFL_unscaled, 1000.0f, 2000.0f);
            const auto motorFR_f = constrain(motorFR_unscaled, 1000.0f, 2000.0f);
            const auto motorRL_f = constrain(motorRL_unscaled, 1000.0f, 2000.0f);
            const auto motorRR_f = constrain(motorRR_unscaled, 1000.0f, 2000.0f);

            const auto motorFL = static_cast<uint16_t>(round(motorFL_f));
            const auto motorFR = static_cast<uint16_t>(round(motorFR_f));
            const auto motorRL = static_cast<uint16_t>(round(motorRL_f));
            const auto motorRR = static_cast<uint16_t>(round(motorRR_f));


            // Serial.printf("FL: %u  FR: %u  RL: %u  RR: %u\n", motorFL, motorFR, motorRL, motorRR);

            ledcWrite(0, usToCount(motorFL));
            ledcWrite(1, usToCount(motorFR));
            ledcWrite(2, usToCount(motorRL));
            ledcWrite(3, usToCount(motorRR));

            TelemetryData telemetryData;
            telemetryData.currentRoll = inputRoll;
            telemetryData.currentPitch = inputPitch;
            telemetryData.currentYaw = inputYaw;
            telemetryData.outputRoll = outputRoll;
            telemetryData.outputPitch = outputPitch;
            telemetryData.outputYaw = outputYaw;
            telemetryData.motorFL_us = motorFL;
            telemetryData.motorFR_us = motorFR;
            telemetryData.motorRL_us = motorRL;
            telemetryData.motorRR_us = motorRR;
            telemetryData.inCalibrationMode = drone->esc_calibration;

            xQueueSend(drone->telemetryQueue, &telemetryData, 0);
        }
    }
}