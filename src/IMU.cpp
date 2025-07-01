// IMU.cpp

#include "IMU.h"
#include <Wire.h> // Necesario para la comunicación I2C

IMU::IMU() {
    // Inicializar los valores filtrados a 0 en el constructor
    _filtered_ax = 0.0f;
    _filtered_ay = 0.0f;
    _filtered_az = 0.0f;
    _filtered_gx = 0.0f;
    _filtered_gy = 0.0f;
    _filtered_gz = 0.0f;
    _filtered_roll = 0.0f;
    _filtered_pitch = 0.0f;
    _filtered_yaw = 0.0f;

    // Los alphas ya tienen valores por defecto en el .h, pero podrían inicializarse aquí también.
}

uint8_t IMU::readByte(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, static_cast<uint8_t>(1));
  return Wire.available() ? Wire.read() : 0;
}

int16_t IMU::readWord(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, static_cast<uint8_t>(2));
  if (Wire.available() < 2) return 0;
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return static_cast<int16_t>((hi << 8) | lo);
}

void IMU::writeByte(uint8_t addr, uint8_t reg, uint8_t data) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission();
}

bool IMU::readMagnetometer(int16_t &mx, int16_t &my, int16_t &mz) {
  // Check Data Ready status (DRDY bit 0x01 in ST1 register)
  if (!(readByte(MAG_ADDR, 0x02) & 0x01)) return false;

  Wire.beginTransmission(MAG_ADDR);
  Wire.write(0x03); // Start reading from HXL (0x03)
  Wire.endTransmission(false);
  Wire.requestFrom(MAG_ADDR, 7); // Request 7 bytes (HXL, HXH, HYL, HYH, HZL, HZH, ST2)

  if (Wire.available() < 7) return false;

  uint8_t xL = Wire.read(), xH = Wire.read();
  uint8_t yL = Wire.read(), yH = Wire.read();
  uint8_t zL = Wire.read(), zH = Wire.read();
  Wire.read(); // Read ST2 register to clear data ready bit

  mx = static_cast<int16_t>((xH << 8) | xL);
  my = static_cast<int16_t>((yH << 8) | yL);
  mz = static_cast<int16_t>((zH << 8) | zL);
  return true;
}

void IMU::readRawSensorData(int16_t &axRaw, int16_t &ayRaw, int16_t &azRaw,
                                  int16_t &gxRaw, int16_t &gyRaw, int16_t &gzRaw,
                                  int16_t &mxRaw, int16_t &myRaw, int16_t &mzRaw) {
    axRaw = readWord(ICM_ADDR, 0x3B); // ACCEL_XOUT_H
    ayRaw = readWord(ICM_ADDR, 0x3D); // ACCEL_YOUT_H
    azRaw = readWord(ICM_ADDR, 0x3F); // ACCEL_ZOUT_H
    gxRaw = readWord(ICM_ADDR, 0x43); // GYRO_XOUT_H
    gyRaw = readWord(ICM_ADDR, 0x45); // GYRO_YOUT_H
    gzRaw = readWord(ICM_ADDR, 0x47); // GYRO_ZOUT_H
    readMagnetometer(mxRaw, myRaw, mzRaw);
}

void IMU::calibrateGyro() {
  Serial.println("Calibrando Giroscopio...");
  long sum[3] = {0, 0, 0};
  constexpr int samples = 1500;
  for (int i = 0; i < samples; ++i) {
    sum[0] += readWord(ICM_ADDR, 0x43);
    sum[1] += readWord(ICM_ADDR, 0x45);
    sum[2] += readWord(ICM_ADDR, 0x47);
    delay(2);
  }
  gyro_bias[0] = sum[0] / static_cast<float>(samples) / 131.0f; // Scale to deg/s
  gyro_bias[1] = sum[1] / static_cast<float>(samples) / 131.0f;
  gyro_bias[2] = sum[2] / static_cast<float>(samples) / 131.0f;

  Serial.printf("Sesgo del Giroscopio: %.4f, %.4f, %.4f\n", gyro_bias[0], gyro_bias[1], gyro_bias[2]);
  Serial.println("Giroscopio Calibrado.");
}

void IMU::calibrateAccel() {
  Serial.println("Calibrando Acelerómetro...");
  long sum_ax = 0, sum_ay = 0, sum_az = 0;
  constexpr int samples = 1000;
  for (int i = 0; i < samples; ++i) {
      sum_ax += readWord(ICM_ADDR, 0x3B);
      sum_ay += readWord(ICM_ADDR, 0x3D);
      sum_az += readWord(ICM_ADDR, 0x3F);
      delay(2);
  }
  accel_bias[0] = (sum_ax / static_cast<float>(samples)) / 16384.0f; // Scale to G
  accel_bias[1] = (sum_ay / static_cast<float>(samples)) / 16384.0f;
  accel_bias[2] = (sum_az / static_cast<float>(samples)) / 16384.0f - 1.0f; // Subtract 1G for Z-axis

  Serial.printf("Sesgo del Acelerómetro: %.4f, %.4f, %.4f\n", accel_bias[0], accel_bias[1], accel_bias[2]);
  Serial.println("Acelerómetro Calibrado.");
}

// Guarda los valores de calibración en la memoria flash (Preferences)
bool IMU::saveCalibration() {
    _preferences.begin(PREF_NAMESPACE, false); // Abre las preferencias en modo lectura/escritura
    bool success = true;
    if (!_preferences.putBytes("accel_bias", accel_bias, sizeof(accel_bias))) success = false;
    if (!_preferences.putBytes("gyro_bias", gyro_bias, sizeof(gyro_bias))) success = false;
    if (!_preferences.putBytes("mag_min", mag_min, sizeof(mag_min))) success = false;
    if (!_preferences.putBytes("mag_max", mag_max, sizeof(mag_max))) success = false;
    _preferences.end();
    if (success) {
        Serial.println("Calibracion guardada en la memoria flash.");
    } else {
        Serial.println("Error al guardar la calibracion en la memoria flash.");
    }
    return success;
}

void IMU::applyMagCalibration(int16_t raw[3], float calibrated[3]) {
    float centered[3];
    // Usa las constantes globales para el offset y la escala del magnetómetro
    for (int i = 0; i < 3; ++i)
        centered[i] = static_cast<float>(raw[i]) - global_mag_offset[i];

    for (int i = 0; i < 3; ++i) {
        calibrated[i] = 0.0f;
        for (int j = 0; j < 3; ++j)
            calibrated[i] += global_mag_scale[i][j] * centered[j];
    }
}

bool IMU::loadCalibration() {
    _preferences.begin(PREF_NAMESPACE, true);
    bool success = true;
    if (_preferences.getBytes("accel_bias", accel_bias, sizeof(accel_bias)) != sizeof(accel_bias)) success = false;
    if (_preferences.getBytes("gyro_bias", gyro_bias, sizeof(gyro_bias)) != sizeof(gyro_bias)) success = false;
    if (_preferences.getBytes("mag_min", mag_min, sizeof(mag_min)) != sizeof(mag_min)) success = false;
    if (_preferences.getBytes("mag_max", mag_max, sizeof(mag_max)) != sizeof(mag_max)) success = false;
    _preferences.end(); // Cierra las preferencias

    if (success) {
        Serial.println("Calibracion cargada de la memoria flash.");
        Serial.printf("Accel bias: %.4f, %.4f, %.4f\n", accel_bias[0], accel_bias[1], accel_bias[2]);
        Serial.printf("Gyro bias: %.4f, %.4f, %.4f\n", gyro_bias[0], gyro_bias[1], gyro_bias[2]);
        Serial.printf("Mag min: %.4f, %.4f, %.4f\n", mag_min[0], mag_min[1], mag_min[2]);
        Serial.printf("Mag max: %.4f, %.4f, %.4f\n", mag_max[0], mag_max[1], mag_max[2]);
    } else {
        Serial.println("No se encontraron datos de calibracion en la memoria flash o estan incompletos.");
    }
    return success;
}

void IMU::normalize(float &x, float &y, float &z) {
  float norm = sqrt(x * x + y * y + z * z);
  if (norm == 0.0f) return;
  x /= norm; y /= norm; z /= norm;
}

void IMU::quaternionToEuler(const float q_in[4], float &roll, float &pitch, float &yaw) {
  float q0 = q_in[0], q1 = q_in[1], q2 = q_in[2], q3 = q_in[3];

  // Roll (x-axis rotation)
  float sinr_cosp = 2 * (q0 * q1 + q2 * q3);
  float cosr_cosp = 1 - 2 * (q1 * q1 + q2 * q2);
  roll = atan2(sinr_cosp, cosr_cosp) * 180.0f / PI;

  // Pitch (y-axis rotation)
  float sinp = 2 * (q0 * q2 - q3 * q1);
  // Limitar el argumento a asin para evitar NaN debido a errores de punto flotante
  pitch = (sinp >= 1.0f - 1e-6f) ? 90.0f : ((sinp <= -1.0f + 1e-6f) ? -90.0f : asin(sinp) * 180.0f / PI);

  // Yaw (z-axis rotation)
  float siny_cosp = 2 * (q0 * q3 + q1 * q2);
  float cosy_cosp = 1 - 2 * (q2 * q2 + q3 * q3);
  yaw = atan2(siny_cosp, cosy_cosp) * 180.0f / PI;
}

void IMU::updateEKF(float gx, float gy, float gz,
                          float ax, float ay, float az,
                          float mx, float my, float mz,
                          float dt) {
  // Normalizar los vectores del acelerómetro y magnetómetro antes de usarlos
  normalize(ax, ay, az);
  normalize(mx, my, mz);

  float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];

  // Derivadas de los cuaterniones del giroscopio
  float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
  float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
  float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

  constexpr float beta = 0.1f; // Tasa de convergencia del filtro (ajustable para Madgwick)

  // Corrección de la gravedad (parte del acelerómetro)
  float predicted_gravity_x = 2.0f * (q1 * q3 - q0 * q2);
  float predicted_gravity_y = 2.0f * (q0 * q1 + q2 * q3);
  float predicted_gravity_z = 1.0f - 2.0f * (q1 * q1 + q2 * q2);

  float f_accel_x = predicted_gravity_x - ax;
  float f_accel_y = predicted_gravity_y - ay;
  float f_accel_z = predicted_gravity_z - az;

  float s0 = -2.0f * q2 * f_accel_x + 2.0f * q1 * f_accel_y + 2.0f * q0 * f_accel_z;
  float s1 = 2.0f * q3 * f_accel_x + 2.0f * q0 * f_accel_y - 4.0f * q1 * f_accel_z;
  float s2 = -2.0f * q0 * f_accel_x + 2.0f * q3 * f_accel_y - 4.0f * q2 * f_accel_z;
  float s3 = 2.0f * q1 * f_accel_x + 2.0f * q2 * f_accel_y + 2.0f * q3 * f_accel_z;

  float norm_s = sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
  if (norm_s != 0.0f) {
      s0 /= norm_s;
      s1 /= norm_s;
      s2 /= norm_s;
      s3 /= norm_s;
  }

  qDot0 -= beta * s0;
  qDot1 -= beta * s1;
  qDot2 -= beta * s2;
  qDot3 -= beta * s3;

  // Integrar para actualizar los cuaterniones
  q0 += qDot0 * dt;
  q1 += qDot1 * dt;
  q2 += qDot2 * dt;
  q3 += qDot3 * dt;

  // Normalizar los cuaterniones
  float norm_q = sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  if (norm_q != 0.0f) {
      q[0] = q0 / norm_q;
      q[1] = q1 / norm_q;
      q[2] = q2 / norm_q;
      q[3] = q3 / norm_q;
  } else {
      q[0] = 1.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 0.0f; // Reset si la normalización falla
  }

  // NOTA IMPORTANTE: Esta implementación de updateEKF (que se parece mucho al filtro Madgwick)
  // actualmente SOLO usa giroscopio y acelerómetro para la estimación de la orientación.
  // La información del magnetómetro (mx, my, mz) se normaliza, pero NO se usa en la actualización
  // de los cuaterniones 'q'. Para una estimación de Yaw sin deriva, necesitarías integrar
  // la corrección del magnetómetro en este filtro. Si tu dron deriva en Yaw, esta es la razón.
}

bool IMU::begin() {
  writeByte(ICM_ADDR, 0x6B, 0x00);
  writeByte(ICM_ADDR, 0x19, 0x04);
  writeByte(ICM_ADDR, 0x1A, 0x03);
  writeByte(ICM_ADDR, 0x1B, 0x00);
  writeByte(ICM_ADDR, 0x1C, 0x00);
  writeByte(ICM_ADDR, 0x1D, 0x03);

  writeByte(MPU_ADDR, 0x37, 0x02); // Set bypass mode (MPU-9250 specific)
  delay(10);

  writeByte(MAG_ADDR, 0x0A, 0x16);

  if (!loadCalibration()) {
      Serial.println("Realizando calibracion inicial...");
      calibrateGyro();
      calibrateAccel();
      saveCalibration();
  }

  lastMicros = micros();
  return true;
}

void IMU::getRollPitchYaw(float &roll, float &pitch, float &yaw) {
    quaternionToEuler(q, roll, pitch, yaw);
}

void IMU::forceCalibrationAndSave() {
    Serial.println("Iniciando recalibracion forzada...");
    calibrating = true;
    calibrateGyro();
    calibrateAccel();
    saveCalibration();
    Serial.println("Recalibracion y guardado completados.");
    calibrating = false;
}

void IMU::runUpdate() {
    unsigned long now = micros();
    float dt = (now - lastMicros) / 1e6f;
    lastMicros = now;

    int16_t axRaw, ayRaw, azRaw;
    int16_t gxRaw, gyRaw, gzRaw;
    int16_t mxRaw, myRaw, mzRaw;

    readRawSensorData(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw, mxRaw, myRaw, mzRaw);

    // Aplicar sesgos y escalar a unidades estándar (g para aceleración, rad/s para giro)
    float ax = axRaw / 16384.0f - accel_bias[0]; // 16384 LSB/g para +/-2g
    float ay = ayRaw / 16384.0f - accel_bias[1];
    float az = azRaw / 16384.0f - accel_bias[2];

    float gx = (gxRaw / 131.0f - gyro_bias[0]) * DEG_TO_RAD; // 131 LSB/deg/s para +/-250 deg/s
    float gy = (gyRaw / 131.0f - gyro_bias[1]) * DEG_TO_RAD;
    float gz = (gzRaw / 131.0f - gyro_bias[2]) * DEG_TO_RAD;

    // === Aplicar filtro de paso bajo exponencial a las lecturas escaladas de acelerómetro ===
    _filtered_ax = _accel_filter_alpha * ax + (1.0f - _accel_filter_alpha) * _filtered_ax;
    _filtered_ay = _accel_filter_alpha * ay + (1.0f - _accel_filter_alpha) * _filtered_ay;
    _filtered_az = _accel_filter_alpha * az + (1.0f - _accel_filter_alpha) * _filtered_az;

    // === Aplicar filtro de paso bajo exponencial a las lecturas escaladas de giroscopio ===
    _filtered_gx = _gyro_filter_alpha * gx + (1.0f - _gyro_filter_alpha) * _filtered_gx;
    _filtered_gy = _gyro_filter_alpha * gy + (1.0f - _gyro_filter_alpha) * _filtered_gy;
    _filtered_gz = _gyro_filter_alpha * gz + (1.0f - _gyro_filter_alpha) * _filtered_gz;

    // === Magnetómetro calibrado con matriz completa ===
    int16_t raw_mag[3] = { mxRaw, myRaw, mzRaw };
    float calibrated_mag[3];
    applyMagCalibration(raw_mag, calibrated_mag);

    float mx = calibrated_mag[0];
    float my = calibrated_mag[1];
    float mz = calibrated_mag[2];

    // Actualizar EKF con los valores FILTRADOS de Gyro y Accel
    updateEKF(_filtered_gx, _filtered_gy, _filtered_gz,
              _filtered_ax, _filtered_ay, _filtered_az,
              mx, my, mz, dt);
}

void IMU::imuTask(void *pvParameters) {
    IMU* imu = static_cast<IMU*>(pvParameters);

    IMUAngles_t anglesToSend;

    float current_roll, current_pitch, current_yaw; // Variables para los ángulos crudos del EKF

    for (;;) {
        if (!imu->calibrating){
            imu->runUpdate();

            // Obtener los ángulos Euler del EKF (cuaterniones)
            imu->quaternionToEuler(imu->q, current_roll, current_pitch, current_yaw);

            // === Aplicar filtro de paso bajo exponencial a los ángulos finales de Roll, Pitch, Yaw ===
            imu->_filtered_roll = imu->_angle_filter_alpha * current_roll + (1.0f - imu->_angle_filter_alpha) * imu->_filtered_roll;
            imu->_filtered_pitch = imu->_angle_filter_alpha * current_pitch + (1.0f - imu->_angle_filter_alpha) * imu->_filtered_pitch;
            imu->_filtered_yaw = imu->_angle_filter_alpha * current_yaw + (1.0f - imu->_angle_filter_alpha) * imu->_filtered_yaw;

            // Asignar los ángulos FILTRADOS para enviar por la cola
            anglesToSend.roll = imu->_filtered_roll;
            anglesToSend.pitch = imu->_filtered_pitch;
            anglesToSend.yaw = imu->_filtered_yaw;

            if (imu->_outputQueue != nullptr) {
                if (xQueueSend(imu->_outputQueue, &anglesToSend, 0) != pdPASS) {
                    // Serial.println("Error: Full queue");
                }
            }
            // Serial.printf("Filtrado: R:%.2f, P:%.2f, Y:%.2f\n", imu->_filtered_roll, imu->_filtered_pitch, imu->_filtered_yaw);
        }
        //5ms means ~200Hz
        vTaskDelay(5 / portTICK_PERIOD_MS);
    }
}

void IMU::setAccelFilterAlpha(float alpha) {
    _accel_filter_alpha = constrain(alpha, 0.0f, 1.0f);
}

void IMU::setGyroFilterAlpha(float alpha) {
    _gyro_filter_alpha = constrain(alpha, 0.0f, 1.0f);
}

void IMU::setAngleFilterAlpha(float alpha) {
    _angle_filter_alpha = constrain(alpha, 0.0f, 1.0f);
}