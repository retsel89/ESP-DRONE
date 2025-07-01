//
// Created by lcastro on 6/27/25.
//

#include "PID.h"
#include <Arduino.h>

PID::PID(float Kp, float Ki, float Kd,
                             float integral_limit,
                             float output_min, float output_max) {
    setTunings(Kp, Ki, Kd);
    setIntegralLimit(integral_limit);
    setOutputLimits(output_min, output_max);
    setDerivativeFilterAlpha(0.7f); // Valor por defecto para drones a 200Hz (ajustable)

    // Inicializar variables de estado
    _last_error = 0;
    _integral_sum = 0;
    _last_input = 0;
    _filtered_derivative = 0;
    _last_time = micros();
    _output = 0;

    _filtered_output_value = 0;
    setOutputFilterAlpha(0.5f);
}

void PID::setTunings(float Kp, float Ki, float Kd) {
    _Kp = Kp;
    _Ki = Ki;
    _Kd = Kd;
}

// Configura el límite de acumulación para el término integral (anti-windup)
void PID::setIntegralLimit(float limit) {
    _integral_limit = fabs(limit);
    _integral_sum = constrain(_integral_sum, -_integral_limit, _integral_limit);
}

void PID::setOutputLimits(float min, float max) {
    _output_min = min;
    _output_max = max;
    // Asegurarse de que la salida mínima sea menor que la máxima
    if (_output_min > _output_max) {
        float temp = _output_min;
        _output_min = _output_max;
        _output_max = temp;
    }
}

// Configura el factor alfa para el filtro de bajo paso en el término derivativo
// Un valor más alto (cercano a 1) significa menos filtrado (más reactivo al ruido)
// Un valor más bajo (cercano a 0) significa más filtrado (más suave, pero puede añadir retardo)
void PID::setDerivativeFilterAlpha(float alpha) {
    _derivative_filter_alpha = constrain(alpha, 0.0f, 1.0f);
}

void PID::setOutputFilterAlpha(float alpha) {
    _output_filter_alpha = constrain(alpha, 0.0f, 1.0f);
}

// Calcula la salida del PID y la filtra antes de retornar
float PID::calculate(float setpoint, float input) {
    unsigned long now = micros();
    float dt = (float)(now - _last_time) / 1000000.0f;
    _last_time = now;

    if (dt == 0.0f) {
        return _output;
    }

    float error = setpoint - input;
    float p_term = _Kp * error;

    _integral_sum += error * dt;
    _integral_sum = constrain(_integral_sum, -_integral_limit, _integral_limit);
    float i_term = _Ki * _integral_sum;

    float derivative = (input - _last_input) / dt;
    _filtered_derivative = _derivative_filter_alpha * derivative + (1.0f - _derivative_filter_alpha) * _filtered_derivative;
    float d_term = -_Kd * _filtered_derivative;

    // Sumar todos los términos para obtener la salida RAW del PID
    float raw_pid_output = p_term + i_term + d_term;

    // Aplicar filtro de paso bajo a la salida RAW del PID
    // _output ahora almacenará la salida final filtrada
    _output = _output_filter_alpha * raw_pid_output + (1.0f - _output_filter_alpha) * _output;


    // Limitar la salida final del PID (que ahora ya está filtrada)
    _output = constrain(_output, _output_min, _output_max);

    _last_input = input;

    return _output; // Retorna la salida filtrada
}

// Reinicia el término integral (CRÍTICO al armar/desarmar el dron)
void PID::resetIntegral() {
    _integral_sum = 0;
    _last_error = 0; // También es bueno reiniciar el error anterior para el D-term
    _last_input = 0;
    _filtered_derivative = 0; // Reiniciar también el filtro
    _output = 0; // Reiniciar la salida
}