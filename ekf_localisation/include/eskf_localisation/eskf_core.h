#ifndef ESKF_CORE_H
#define ESKF_CORE_H

#include "eskf_types.h"

void eskf_init(EskfFilter *filter);

void eskf_compute_process_jacobians(EskfFilter *filter, EskfInput *input, double dt);

void eskf_predict_state(EskfFilter *filter, EskfInput *input, double dt);

void eskf_predict_covariance(EskfFilter *filter);

void eskf_compute_measurement_jacobians(EskfFilter *filter);

void eskf_compute_kalman_gain(EskfFilter *filter);

void eskf_update_state(EskfFilter *filter, EskfMeasurement *measurement);

void eskf_update_covariance(EskfFilter *filter);
#endif