#ifndef TYPES_H
#define TYPES_H

#define state_size 10
#define input_size 6
#define process_noise_size 6
#define meas_size 10
#define meas_noise_size 10

typedef struct
{
    double x[state_size];
} EskfState;

typedef struct
{
    double u[input_size];
} EskfInput;

typedef struct
{
    double y[meas_size];
} EskfMeasurement;

typedef struct
{
    EskfState state;

    double P[state_size][state_size];
    double Q[process_noise_size][process_noise_size];
    double R[meas_size][meas_size];

    double F[state_size][state_size];
    double L[state_size][process_noise_size];

    double H[meas_size][state_size];
    double M[meas_size][meas_noise_size];

    double S[meas_size][meas_size];
    double K[state_size][meas_size];

    double innovation[meas_size];

    int initialized;
} EskfFilter;

#endif