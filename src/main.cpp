#include <esp_now.h>
#include <Arduino.h>
#include <WiFi.h>
#include "IMU.h"
#include <PID.h>
#include <Wire.h>

#define PWM_FREQ 50
#define PWM_RES 16
#define COUNT_MIN 3277    // 1000 us
#define COUNT_MAX 6554    // 2000 us

constexpr int pinFL = 25;  // Front-Left
constexpr int pinFR = 27;  // Front-Right
constexpr int pinRL = 14;  // Rear-Left
constexpr int pinRR = 26;  // Rear-Right

uint8_t controllerAddress[] = {0xF4, 0x12, 0xFA, 0xE2, 0x3E, 0xE4};

#define IMU_ANGLES_QUEUE_SIZE 100
#define TELEMETRY_QUEUE_SIZE 100

const float pwm_points[] = {1100.0f, 1200.0f, 1300.0f, 1400.0f, 1500.0f, 1600.0f, 1700.0f};
const float fr_thrust[] = {19.0f, 48.0f, 80.0f, 110.0f, 139.0f, 172.0f, 210.0f};
const float fl_thrust[] = {21.0f, 50.0f, 80.0f, 116.0f, 150.0f, 179.0f, 219.0f};
const float rl_thrust[] = {18.0f, 45.0f, 67.0f, 94.0f, 127.0f, 150.0f, 193.0f};
const float rr_thrust[] = {17.0f, 45.0f, 74.0f, 100.0f, 127.0f, 158.0f, 198.0f};

const int NUM_POINTS = sizeof(pwm_points) / sizeof(pwm_points[0]);

const float SCALE_FACTOR_FR = 0.919f;
const float SCALE_FACTOR_FL = 0.881f;
const float SCALE_FACTOR_RL = 1.000f;
const float SCALE_FACTOR_RR = 0.975f;

QueueHandle_t imuAnglesQueue;
QueueHandle_t telemetryQueue;
IMUAngles_t receivedAngles;

// Estructura que debe coincidir exactamente con el emisor
typedef struct DroneControl {
    uint16_t throttle_us;  // 1000 - 2000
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

// Estructura de telemetría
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

DroneControl incomingData;
IMU imu;

float setpointRoll;
float setpointPitch;
float setpointYaw;
bool esc_calibration = false;

float pitchKp = 0.0;
float pitchKi = 0.0;
float pitchKd = 0.0;

float rollKp = 0.0;
float rollKi = 0.0;
float rollKd = 0.0;

float yawKp = 0.0;
float yawKi = 0.0;
float yawKd = 0.0;

PID rollPID(pitchKp, pitchKi, pitchKd, 500.0f, -100.0f, 100.0f);
PID pitchPID(rollKp, rollKi, rollKd, 500.0f, -100.0f, 100.0f);
PID yawPID(yawKp, yawKi, yawKd, 500.0f, -100.0f, 100.0f);

int trimFL = 0;
int trimFR = 0;
int trimRL = 0;
int trimRR = 0;

float filteredRoll = 0;
float filteredPitch = 0;

void calibrateESCs() {
    auto usToCount = [](int us) -> uint32_t {
        return map(us, 1000, 2000, COUNT_MIN, COUNT_MAX);
    };

    uint32_t throttleCountFL = usToCount(incomingData.throttle_us + trimFL);
    uint32_t throttleCountFR = usToCount(incomingData.throttle_us + trimFR);
    uint32_t throttleCountRL = usToCount(incomingData.throttle_us + trimRL);
    uint32_t throttleCountRR = usToCount(incomingData.throttle_us + trimRR);

    ledcWrite(0, throttleCountFL); // Motor FL
    ledcWrite(1, throttleCountFR); // Motor FR
    ledcWrite(2, throttleCountRL); // Motor RL
    ledcWrite(3, throttleCountRR); // Motor RR

    // Serial.printf("FL: %u  FR: %u  RL: %u  RR: %u\n", throttleCountFL, throttleCountFR, throttleCountRL, throttleCountRR);
}

void onDataRecv(const uint8_t *mac, const uint8_t *incoming, int len) {
    if (len == sizeof(DroneControl)) { // Verificar tamaño para evitar lecturas inválidas
        memcpy(&incomingData, incoming, sizeof(incomingData));

        if (incomingData.imu_calibration) imu.forceCalibrationAndSave();

        esc_calibration = incomingData.esc_calibration;
        setpointRoll = incomingData.roll;
        setpointPitch = incomingData.pitch;
        setpointYaw = incomingData.yaw;

        trimFL = incomingData.trimfl;
        trimFR = incomingData.trimfr;
        trimRL = incomingData.trimrl;
        trimRR = incomingData.trimrr;

        pitchKp = incomingData.pitchKp;
        pitchKi = incomingData.pitchKi;
        pitchKd = incomingData.pitchKd;

        rollKp = incomingData.rollKp;
        rollKi = incomingData.rollKi;
        rollKd = incomingData.rollKd;

        yawKp = incomingData.yawKp;
        yawKi = incomingData.yawKi;
        yawKd = incomingData.yawKd;

        rollPID.setTunings(pitchKp, pitchKi, pitchKd);
        pitchPID.setTunings(rollKp, rollKi, rollKd);
        yawPID.setTunings(yawKp, yawKi, yawKd);
    } else {
        Serial.printf("Tamaño de paquete de control incorrecto. Esperado: %d, Recibido: %d\n", sizeof(DroneControl), len);
    }
}

void setupPID() {
    rollPID.setOutputLimits(-300, 300);
    pitchPID.setOutputLimits(-300, 300);
    yawPID.setOutputLimits(-300,300);

    rollPID.setOutputFilterAlpha(0.4f);
    pitchPID.setOutputFilterAlpha(0.4f);
    yawPID.setOutputFilterAlpha(0.4f);
}

[[noreturn]] static void telemetryTask(void *pvParameters){
    TelemetryData tData;
    for (;;){
        if (xQueueReceive(telemetryQueue, &tData, portMAX_DELAY) == pdPASS){
            esp_now_send(controllerAddress, reinterpret_cast<uint8_t*>(&tData), sizeof(TelemetryData));
        }
    }
}

[[noreturn]] static void motorTask(void *pvParameters) {
    for (;;){
        if (esc_calibration){
            calibrateESCs();
        }  if (xQueueReceive(imuAnglesQueue, &receivedAngles, portMAX_DELAY) == pdPASS) {
            auto inputRoll = receivedAngles.roll;
            auto inputPitch = receivedAngles.pitch;
            auto inputYaw = receivedAngles.yaw;

            float outputRoll = rollPID.calculate(setpointRoll, inputRoll);
            float outputPitch = pitchPID.calculate(setpointPitch, inputPitch);
            float outputYaw = yawPID.calculate(setpointYaw, inputYaw);

            uint16_t base_throttle = incomingData.throttle_us;

            uint16_t motorFL = 0;
            uint16_t motorFR = 0;
            uint16_t motorRL = 0;
            uint16_t motorRR = 0;

            auto usToCount = [](int us) -> uint32_t {
                return map(us, 1000, 2000, COUNT_MIN, COUNT_MAX);
            };

            if (base_throttle > 1000 and base_throttle < 2000)
            {
                float motorFL_unscaled = base_throttle - outputPitch;// + outputRoll + outputYaw;
                float motorFR_unscaled = base_throttle - outputPitch;// - outputRoll - outputYaw;
                float motorRL_unscaled = base_throttle + outputPitch;// + outputRoll - outputYaw;
                float motorRR_unscaled = base_throttle + outputPitch;// - outputRoll + outputYaw;

                // motorFL_unscaled *= SCALE_FACTOR_FL;
                // motorFR_unscaled *= SCALE_FACTOR_FR;
                // motorRL_unscaled *= SCALE_FACTOR_RL;
                // motorRR_unscaled *= SCALE_FACTOR_RR;

                float motorFL_f = constrain(motorFL_unscaled, 1000.0f, 2000.0f);
                float motorFR_f = constrain(motorFR_unscaled, 1000.0f, 2000.0f);
                float motorRL_f = constrain(motorRL_unscaled, 1000.0f, 2000.0f);
                float motorRR_f = constrain(motorRR_unscaled, 1000.0f, 2000.0f);

                motorFL = static_cast<uint16_t>(round(motorFL_f));
                motorFR = static_cast<uint16_t>(round(motorFR_f));
                motorRL = static_cast<uint16_t>(round(motorRL_f));
                motorRR = static_cast<uint16_t>(round(motorRR_f));


                // Serial.printf("FL: %u  FR: %u  RL: %u  RR: %u\n", motorFL, motorFR, motorRL, motorRR);

                ledcWrite(0, usToCount(motorFL));
                ledcWrite(1, usToCount(motorFR));
                ledcWrite(2, usToCount(motorRL));
                ledcWrite(3, usToCount(motorRR));
            }else{
                ledcWrite(0, usToCount(500));
                ledcWrite(1, usToCount(500));
                ledcWrite(2, usToCount(500));
                ledcWrite(3, usToCount(500));
            }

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
            telemetryData.inCalibrationMode = esc_calibration;

            xQueueSend(telemetryQueue, &telemetryData, 0);
        }
    }
}

void setup() {
    Serial.begin(115200);

    ledcSetup(0, PWM_FREQ, PWM_RES); ledcAttachPin(pinFL, 0);
    ledcSetup(1, PWM_FREQ, PWM_RES); ledcAttachPin(pinFR, 1);
    ledcSetup(2, PWM_FREQ, PWM_RES); ledcAttachPin(pinRL, 2);
    ledcSetup(3, PWM_FREQ, PWM_RES); ledcAttachPin(pinRR, 3);

    imuAnglesQueue = xQueueCreate(IMU_ANGLES_QUEUE_SIZE, sizeof(IMUAngles_t));
    telemetryQueue = xQueueCreate(TELEMETRY_QUEUE_SIZE, sizeof(TelemetryData));

    imu.setOutputQueue(imuAnglesQueue);

    Wire.begin();
    delay(100);

    imu.begin();

    WiFiClass::mode(WIFI_STA);
    WiFi.disconnect();

    if (esp_now_init() != ESP_OK) {
        Serial.println("Error iniciando ESP-NOW");
        return;
    }

    esp_now_register_recv_cb(onDataRecv);

    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, controllerAddress, 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        Serial.println("Error añadiendo peer del controlador para telemetría.");
        return;
    }

    xTaskCreatePinnedToCore(
      IMU::imuTask,
      "IMU Task",
      4096,
      &imu,
      10,
      nullptr,
      1
    );

    setupPID();

    xTaskCreatePinnedToCore(
      motorTask,
      "Motor Task",
      4096,
      nullptr,
      10,
      nullptr,
      0
    );

    xTaskCreatePinnedToCore(
      telemetryTask,
      "telemetry Task",
      4096,
      nullptr,
      5,
      nullptr,
      1
    );

    Serial.println("Dron listo. Esperando comandos y enviando telemetría.");
}

void loop(){
   delay(1000);
}


//
// #include <Wire.h>
// #include <Arduino.h>
//
// void setup() {
//     Serial.begin(115200);
//     Wire.begin(); // Inicializa el I2C
//     Serial.println("\nI2C Scanner");
// }
//
// void loop() {
//     byte error, address;
//     int nDevices;
//
//     Serial.println("Scanning...");
//
//     nDevices = 0;
//     for(address = 1; address < 127; address++ ) {
//         // La llamada a Wire.endTransmission() devuelve 0 si el dispositivo responde
//         Wire.beginTransmission(address);
//         error = Wire.endTransmission();
//
//         if (error == 0) {
//             Serial.print("I2C device found at address 0x");
//             if (address<16) Serial.print("0");
//             Serial.print(address,HEX);
//             Serial.println("  !");
//             nDevices++;
//         }
//         else if (error==4) {
//             Serial.print("Unknow error at address 0x");
//             if (address<16) Serial.print("0");
//             Serial.println(address,HEX);
//         }
//     }
//     if (nDevices == 0) {
//         Serial.println("No I2C devices found\n");
//     }
//     else {
//         Serial.println("Done\n");
//     }
//     delay(5000); // Escanea cada 5 segundos
// }