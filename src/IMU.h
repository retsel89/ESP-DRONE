// IMU.h

#ifndef IMU_H
#define IMU_H

#include <Arduino.h>
#include <Preferences.h>
#include <freertos/queue.h>

#define ICM_ADDR  0x69
#define MPU_ADDR  0x68
#define MAG_ADDR  0x0C

#ifndef PI
#define PI 3.14159265358979323846f
#endif
#ifndef DEG_TO_RAD
#define DEG_TO_RAD 0.017453292519943295769236907684886f
#endif

const float global_mag_offset[3] = { -30.8941f, 119.78394f, -317.95593f };

const float global_mag_scale[3][3] = {
    { 0.01576443f,  0.00297338f,  0.00092735f },
    { 0.00297338f,  0.01711201f, -0.00121620f },
    { 0.00092735f, -0.00121620f,  0.01642155f }
};

typedef struct {
    float roll;
    float pitch;
    float yaw;
} IMUAngles_t;

class IMU {
public:
    IMU();

    bool begin();

    void getRollPitchYaw(float &roll, float &pitch, float &yaw);

    void forceCalibrationAndSave();

    static void imuTask(void *pvParameters);

    void setOutputQueue(QueueHandle_t queue) { _outputQueue = queue; }

    // Setters para los alphas de los filtros (opcional, podrías dejarlos fijos)
    void setAccelFilterAlpha(float alpha);
    void setGyroFilterAlpha(float alpha);
    void setAngleFilterAlpha(float alpha);


private:
    Preferences _preferences;
    const char* PREF_NAMESPACE = "imu_calib";
    bool calibrating = false;

    float accel_bias[3] = {0.0f, 0.0f, 0.0f};
    float gyro_bias[3] = {0.0f, 0.0f, 0.0f};
    float mag_min[3] = {0.0f, 0.0f, 0.0f}; // Para calibración soft-iron/hard-iron
    float mag_max[3] = {0.0f, 0.0f, 0.0f}; // Para calibración soft-iron/hard-iron

    // Quaternion para el EKF
    float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};

    unsigned long lastMicros = 0;

    QueueHandle_t _outputQueue = nullptr;

    // --- Filtros de paso bajo ---
    float _filtered_ax = 0.0f;
    float _filtered_ay = 0.0f;
    float _filtered_az = 0.0f;
    float _filtered_gx = 0.0f;
    float _filtered_gy = 0.0f;
    float _filtered_gz = 0.0f;

    // Factores alpha para los filtros de las lecturas de los sensores
    float _accel_filter_alpha = 1.0f;
    float _gyro_filter_alpha = 1.0f;

    // Valores filtrados de los ángulos finales (después del EKF)
    float _filtered_roll = 0.0f;
    float _filtered_pitch = 0.0f;
    float _filtered_yaw = 0.0f;

    // Factor alpha para el filtro de los ángulos finales
    float _angle_filter_alpha = 0.5f;


    uint8_t readByte(uint8_t addr, uint8_t reg);
    int16_t readWord(uint8_t addr, uint8_t reg);
    void writeByte(uint8_t addr, uint8_t reg, uint8_t data);

    bool readMagnetometer(int16_t &mx, int16_t &my, int16_t &mz);
    void readRawSensorData(int16_t &axRaw, int16_t &ayRaw, int16_t &azRaw,
                           int16_t &gxRaw, int16_t &gyRaw, int16_t &gzRaw,
                           int16_t &mxRaw, int16_t &myRaw, int16_t &mzRaw);

    void calibrateGyro();
    void calibrateAccel();

    void applyMagCalibration(int16_t raw[3], float calibrated[3]);

    bool saveCalibration();
    bool loadCalibration();

    void normalize(float &x, float &y, float &z);
    void quaternionToEuler(const float q_in[4], float &roll, float &pitch, float &yaw);

    void updateEKF(float gx, float gy, float gz,
                   float ax, float ay, float az,
                   float mx, float my, float mz,
                   float dt);

    void runUpdate();
};

#endif // IMU_H