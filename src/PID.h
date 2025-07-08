//
// Created by lcastro on 6/27/25.
//

#ifndef PID_H
#define PID_H



#ifndef PID_h
#define PID_h

#include <Arduino.h> // Para float, etc.

class PID {
public:
    PID(float Kp = 0.0f, float Ki = 0.0f, float Kd = 0.0f,
                  float integral_limit = 500.0f,
                  float output_min = -400.0f, float output_max = 400.0f);

    void setTunings(float Kp, float Ki, float Kd);
    void setIntegralLimit(float limit);
    void setOutputLimits(float min, float max);
    void setDerivativeFilterAlpha(float alpha);
    float calculate(float setpoint, float input);

    void resetIntegral();

    float getKp() const { return _Kp; }
    float getKi() const { return _Ki; }
    float getKd() const { return _Kd; }
    float getIntegralSum() const { return _integral_sum; } // Para depuración

    float getFilteredOutput(float rawOutput);
    void setOutputFilterAlpha(float alpha);

private:
    float _Kp{}, _Ki{}, _Kd{};
    float _integral_limit{};
    float _output_min{}, _output_max{};

    float _last_error;
    float _integral_sum;
    unsigned long _last_time;

    float _last_input;
    float _derivative_filter_alpha{};
    float _filtered_derivative;

    float _filtered_output_value;
    float _output_filter_alpha{};

    float _output;
};

#endif


#endif //PID_H
