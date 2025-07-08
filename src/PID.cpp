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
    setDerivativeFilterAlpha(0.7f);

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

void PID::setIntegralLimit(float limit) {
    _integral_limit = fabs(limit);
    _integral_sum = constrain(_integral_sum, -_integral_limit, _integral_limit);
}

void PID::setOutputLimits(float min, float max) {
    _output_min = min;
    _output_max = max;
    if (_output_min > _output_max) {
        float temp = _output_min;
        _output_min = _output_max;
        _output_max = temp;
    }
}

void PID::setDerivativeFilterAlpha(float alpha) {
    _derivative_filter_alpha = constrain(alpha, 0.0f, 1.0f);
}

void PID::setOutputFilterAlpha(float alpha) {
    _output_filter_alpha = constrain(alpha, 0.0f, 1.0f);
}

float PID::calculate(float setpoint, float input) {
    unsigned long now = micros();
    float dt = static_cast<float>(now - _last_time) / 1000000.0f;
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
    float raw_pid_output = p_term + i_term + d_term;
    _output = _output_filter_alpha * raw_pid_output + (1.0f - _output_filter_alpha) * _output;
    _output = constrain(_output, _output_min, _output_max);
    _last_input = input;
    return _output;
}

void PID::resetIntegral() {
    _integral_sum = 0;
    _last_error = 0;
    _last_input = 0;
    _filtered_derivative = 0;
    _output = 0;
}