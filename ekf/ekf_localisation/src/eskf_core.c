#include "eskf_localisation/eskf_core.h"
#include <math.h>

#define g 9.81

static void norm_quaternion(double q[4]);

static void convert_quaternion(const double q[4], double R[3][3]);

void eskf_init(EskfFilter *filter)
{
    if (filter == 0)
    {
        return;
    }

    for (int i = 0; i < state_size; i++)
    {
        filter->state.x[i] = 0.0;
        for (int j = 0; j < state_size; j++)
        {
            filter->P[i][j] = 0.0;
        }
    }

    for (int i = 0; i < process_noise_size; i++)
    {
        for (int j = 0; j < process_noise_size; j++)
        {
            filter->Q[i][j] = 0.0;
        }
    }

    for (int i = 0; i < meas_size; i++)
    {
        for (int j = 0; j < meas_size; j++)
        {
            filter->R[i][j] = 0.0;
        }
    }

    filter->state.x[9] = 1.0;

    for (int i = 0; i < state_size; i++)
    {
        filter->P[i][i] = 1.0;
    }

    for (int i = 0; i < process_noise_size; i++)
    {
        filter->Q[i][i] = 0.10;
    }


    filter->R[0][0] = 0.01;
    filter->R[1][1] = 0.01;
    filter->R[2][2] = 0.05;

    filter->R[3][3] = 0.10;
    filter->R[4][4] = 0.10;
    filter->R[5][5] = 0.20;

    filter->R[6][6] = 0.10;
    filter->R[7][7] = 0.10;
    filter->R[8][8] = 0.10;
    filter->R[9][9] = 0.10;

    filter->initialized = 1;
}

static void accel_quaternion_jacobian(double qx, double qy, double qz, double qw, double ax_body, double ay_body, double az_body, double da_dq[3][4])
{
    da_dq[0][0] = 2.0 * qy * ay_body + 2.0 * qz * az_body;
    da_dq[0][1] = -4.0 * qy * ax_body + 2.0 * qx * ay_body + 2.0 * qw * az_body;
    da_dq[0][2] = -4.0 * qz * ax_body - 2.0 * qw * ay_body + 2.0 * qx * az_body;
    da_dq[0][3] = -2.0 * qz * ay_body + 2.0 * qy * az_body;

    da_dq[1][0] = 2.0 * qy * ax_body - 4.0 * qx * ay_body - 2.0 * qw * az_body;
    da_dq[1][1] = 2.0 * qx * ax_body + 2.0 * qz * az_body;
    da_dq[1][2] = 2.0 * qw * ax_body - 4.0 * qz * ay_body + 2.0 * qy * az_body;
    da_dq[1][3] = 2.0 * qz * ax_body - 2.0 * qx * az_body;

    da_dq[2][0] = 2.0 * qz * ax_body + 2.0 * qw * ay_body - 4.0 * qx * az_body;
    da_dq[2][1] = -2.0 * qw * ax_body + 2.0 * qz * ay_body - 4.0 * qy * az_body;
    da_dq[2][2] = 2.0 * qx * ax_body + 2.0 * qy * ay_body;
    da_dq[2][3] = -2.0 * qy * ax_body + 2.0 * qx * ay_body;
}

void eskf_compute_process_jacobians(EskfFilter *filter, EskfInput *input, double dt)
{
    if (filter == 0 || input == 0)
    {
        return;
    }

    for (int i = 0; i < state_size; i++)
    {
        for (int j = 0; j < state_size; j++)
        {
            filter->F[i][j] = 0.0;
        }
    }

    for (int i = 0; i < state_size; i++)
    {
        for (int j = 0; j < process_noise_size; j++)
        {
            filter->L[i][j] = 0.0;
        }
    }

    for (int i = 0; i < state_size; i++)
    {
        filter->F[i][i] = 1.0;
    }

    filter->F[0][3] = dt;
    filter->F[1][4] = dt;
    filter->F[2][5] = dt;

    double q_nominal[4] = {filter->state.x[6], filter->state.x[7], filter->state.x[8], filter->state.x[9]};

    norm_quaternion(q_nominal);

    double qx = q_nominal[0];
    double qy = q_nominal[1];
    double qz = q_nominal[2];
    double qw = q_nominal[3];

    double ax_body = input->u[3];
    double ay_body = input->u[4];
    double az_body = input->u[5];

    double da_dq[3][4];

    accel_quaternion_jacobian(qx, qy, qz, qw, ax_body, ay_body, az_body, da_dq);

    for (int axis = 0; axis < 3; axis++)
    {
        for (int q_index = 0; q_index < 4; q_index++)
        {
            filter->F[axis][6 + q_index] = 0.5 * da_dq[axis][q_index] * dt * dt;
            filter->F[3 + axis][6 + q_index] = da_dq[axis][q_index] * dt;
        }
    }

    double R_nominal[3][3];
    convert_quaternion(q_nominal, R_nominal);

    for (int world_axis = 0; world_axis < 3; world_axis++)
    {
        for (int body_axis = 0; body_axis < 3; body_axis++)
        {
            int accel_noise_col = 3 + body_axis;
            filter->L[world_axis][accel_noise_col] = 0.5 * R_nominal[world_axis][body_axis] * dt * dt;
            filter->L[3 + world_axis][accel_noise_col] = R_nominal[world_axis][body_axis] * dt;
        }
    }

    filter->L[6][0] = 0.5 * dt;
    filter->L[7][1] = 0.5 * dt;
    filter->L[8][2] = 0.5 * dt;
}

void eskf_predict_state(EskfFilter *filter, EskfInput *input, double dt)
{
    if (filter == 0 || input == 0)
    {
        return;
    }

    double px = filter->state.x[0];
    double py = filter->state.x[1];
    double pz = filter->state.x[2];

    double vx = filter->state.x[3];
    double vy = filter->state.x[4];
    double vz = filter->state.x[5];

    double qx = filter->state.x[6];
    double qy = filter->state.x[7];
    double qz = filter->state.x[8];
    double qw = filter->state.x[9];

    double wx = input->u[0];
    double wy = input->u[1];
    double wz = input->u[2];

    double ax_body = input->u[3];
    double ay_body = input->u[4];
    double az_body = input->u[5];

    double qx_dot = 0.5 * (qw * wx + qy * wz - qz * wy);
    double qy_dot = 0.5 * (qw * wy + qz * wx - qx * wz);
    double qz_dot = 0.5 * (qw * wz + qx * wy - qy * wx);
    double qw_dot = -0.5 * (qx * wx + qy * wy + qz * wz);

    qx += qx_dot * dt;
    qy += qy_dot * dt;
    qz += qz_dot * dt;
    qw += qw_dot * dt;

    double q[4] = {qx, qy, qz, qw};
    norm_quaternion(q);

    qx = q[0];
    qy = q[1];
    qz = q[2];
    qw = q[3];

    double R[3][3];
    convert_quaternion(q, R);

    double ax_world = R[0][0] * ax_body + R[0][1] * ay_body + R[0][2] * az_body;
    double ay_world = R[1][0] * ax_body + R[1][1] * ay_body + R[1][2] * az_body;
    double az_world = R[2][0] * ax_body + R[2][1] * ay_body + R[2][2] * az_body;

    az_world -= g;

    px += vx * dt + 0.5 * ax_world * dt * dt;
    py += vy * dt + 0.5 * ay_world * dt * dt;
    pz += vz * dt + 0.5 * az_world * dt * dt;

    vx += ax_world * dt;
    vy += ay_world * dt;
    vz += az_world * dt;

    filter->state.x[0] = px;
    filter->state.x[1] = py;
    filter->state.x[2] = pz;

    filter->state.x[3] = vx;
    filter->state.x[4] = vy;
    filter->state.x[5] = vz;

    filter->state.x[6] = qx;
    filter->state.x[7] = qy;
    filter->state.x[8] = qz;
    filter->state.x[9] = qw;
}

void eskf_predict_covariance(EskfFilter *filter)
{
    if (filter == 0)
    {
        return;
    }

    double P_new[state_size][state_size] = {0};

    for (int i = 0; i < state_size; i++)
    {
        for (int j = 0; j < state_size; j++)
        {
            for (int k = 0; k < state_size; k++)
            {
                for (int l = 0; l < state_size; l++)
                {
                    P_new[i][j] += filter->F[i][k] * filter->P[k][l] * filter->F[j][l];
                }
            }
        }
    }

    for (int i = 0; i < state_size; i++)
    {
        for (int j = 0; j < state_size; j++)
        {
            for (int k = 0; k < process_noise_size; k++)
            {
                for (int l = 0; l < process_noise_size; l++)
                {
                    P_new[i][j] += filter->L[i][k] * filter->Q[k][l] * filter->L[j][l];
                }
            }
        }
    }

    for (int i = 0; i < state_size; i++)
    {
        for (int j = 0; j < state_size; j++)
        {
            filter->P[i][j] = P_new[i][j];
        }
    }
}

static void norm_quaternion(double q[4])
{
    double norm = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);

    if (norm == 0.0)
    {
        return;
    }

    q[0] /= norm;
    q[1] /= norm;
    q[2] /= norm;
    q[3] /= norm;
}

static void convert_quaternion(const double q[4], double R[3][3])
{
    double qx = q[0];
    double qy = q[1];
    double qz = q[2];
    double qw = q[3];

    R[0][0] = 1.0 - 2.0 * (qy * qy + qz * qz);
    R[0][1] = 2.0 * (qx * qy - qz * qw);
    R[0][2] = 2.0 * (qx * qz + qy * qw);

    R[1][0] = 2.0 * (qx * qy + qz * qw);
    R[1][1] = 1.0 - 2.0 * (qx * qx + qz * qz);
    R[1][2] = 2.0 * (qy * qz - qx * qw);

    R[2][0] = 2.0 * (qx * qz - qy * qw);
    R[2][1] = 2.0 * (qy * qz + qx * qw);
    R[2][2] = 1.0 - 2.0 * (qx * qx + qy * qy);
}

void eskf_compute_measurement_jacobians(EskfFilter *filter)
{
    if (filter == 0)
    {
        return;
    }

    for (int i = 0; i < meas_size; i++)
    {
        for (int j = 0; j < state_size; j++)
        {
            filter->H[i][j] = 0.0;
        }
    }

    for (int i = 0; i < meas_size; i++)
    {
        for (int j = 0; j < meas_noise_size; j++)
        {
            filter->M[i][j] = 0.0;
        }
    }

    for (int i = 0; i < meas_size; i++)
    {
        filter->H[i][i] = 1.0;
    }

    for (int i = 0; i < meas_size; i++)
    {
        filter->M[i][i] = 1.0;
    }
}

static int invert_matrix(double A[meas_size][meas_size], double A_inv[meas_size][meas_size])
{
    double aug[meas_size][2 * meas_size];

    for (int i = 0; i < meas_size; i++)
    {
        for (int j = 0; j < meas_size; j++)
        {
            aug[i][j] = A[i][j];
            aug[i][j + meas_size] = (i == j) ? 1.0 : 0.0;
        }
    }

    for (int i = 0; i < meas_size; i++)
    {
        double pivot = aug[i][i];

        if (fabs(pivot) < 1e-12)
        {
            return 0;
        }

        for (int j = 0; j < 2 * meas_size; j++)
        {
            aug[i][j] /= pivot;
        }

        for (int k = 0; k < meas_size; k++)
        {
            if (k == i)
            {
                continue;
            }

            double factor = aug[k][i];

            for (int j = 0; j < 2 * meas_size; j++)
            {
                aug[k][j] -= factor * aug[i][j];
            }
        }
    }

    for (int i = 0; i < meas_size; i++)
    {
        for (int j = 0; j < meas_size; j++)
        {
            A_inv[i][j] = aug[i][j + meas_size];
        }
    }

    return 1;
}

void eskf_compute_kalman_gain(EskfFilter *filter)
{
    if (filter == 0)
    {
        return;
    }

    double S_inv[meas_size][meas_size];

    for (int i = 0; i < meas_size; i++)
    {
        for (int j = 0; j < meas_size; j++)
        {
            filter->S[i][j] = filter->P[i][j] + filter->R[i][j];
        }
    }

    if (!invert_matrix(filter->S, S_inv))
    {
        return;
    }

    for (int i = 0; i < state_size; i++)
    {
        for (int j = 0; j < meas_size; j++)
        {
            filter->K[i][j] = 0.0;

            for (int k = 0; k < meas_size; k++)
            {
                filter->K[i][j] += filter->P[i][k] * S_inv[k][j];
            }
        }
    }
}

void eskf_update_state(EskfFilter *filter, EskfMeasurement *measurement)
{
    if (filter == 0 || measurement == 0)
    {
        return;
    }

    for (int i = 0; i < meas_size; i++)
    {
        filter->innovation[i] = measurement->y[i] - filter->state.x[i];
    }

    double corrected_state[state_size];
    for (int i = 0; i < state_size; i++)
    {
        corrected_state[i] = filter->state.x[i];
        for (int j = 0; j < meas_size; j++)
        {
            corrected_state[i] += filter->K[i][j] * filter->innovation[j];
        }
    }

    for (int i = 0; i < state_size; i++)
    {
        filter->state.x[i] = corrected_state[i];
    }
    
    double q[4] = {filter->state.x[6], filter->state.x[7], filter->state.x[8], filter->state.x[9]
    };

    norm_quaternion(q);

    filter->state.x[6] = q[0];
    filter->state.x[7] = q[1];
    filter->state.x[8] = q[2];
    filter->state.x[9] = q[3];
}

void eskf_update_covariance(EskfFilter *filter)
{
    if (filter == 0)
    {
        return;
    }

    double I_minus_KH[state_size][state_size] = {0};

    for (int i = 0; i < state_size; i++)
    {
        I_minus_KH[i][i] = 1.0;
    }

    for (int i = 0; i < state_size; i++)
    {
        for (int j = 0; j < state_size; j++)
        {
            for (int k = 0; k < meas_size; k++)
            {
                I_minus_KH[i][j] -= filter->K[i][k] * filter->H[k][j];
            }
        }
    }

    double P_new[state_size][state_size] = {0};

    for (int i = 0; i < state_size; i++)
    {
        for (int j = 0; j < state_size; j++)
        {
            for (int k = 0; k < state_size; k++)
            {
                for (int l = 0; l < state_size; l++)
                {
                    P_new[i][j] += I_minus_KH[i][k] * filter->P[k][l] * I_minus_KH[j][l];
                }
            }
        }
    }

    for (int i = 0; i < state_size; i++)
    {
        for (int j = 0; j < state_size; j++)
        {
            for (int k = 0; k < meas_size; k++)
            {
                for (int l = 0; l < meas_size; l++)
                {
                    P_new[i][j] +=filter->K[i][k] * filter->R[k][l] * filter->K[j][l];
                }
            }
        }
    }

    for (int i = 0; i < state_size; i++)
    {
        for (int j = 0; j < state_size; j++)
        {
            filter->P[i][j] = P_new[i][j];
        }
    }
}
