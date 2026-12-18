/*
 * mpu.c
 *
 *  Created on: Nov 26, 2026
 *      Author: Galaxy no Lax
 */

#include <math.h>
#include "mpu.h"

#define RAD_TO_DEG 57.295779513082320876798154814105

#define WHO_AM_I_REG 0x75
#define PWR_MGMT_1_REG 0x6B
#define SMPLRT_DIV_REG 0x19
#define ACCEL_CONFIG_REG 0x1C
#define ACCEL_XOUT_H_REG 0x3B
#define TEMP_OUT_H_REG 0x41
#define GYRO_CONFIG_REG 0x1B
#define GYRO_XOUT_H_REG 0x43

// Calib setup
#define ACCEL_LSB_PER_G 16384.0 // acc +-2g
#define GYRO_LSB_PER_DPS 131.0 // gyr +- 250*/s
const double Accel_Z_corrector = 14418.0;
#define CALIB_WARMUP             20			// wait 20 first cycle for better data
#define CALIB_MAX_GYRO_PP_DPS    5.0		// peak to peak movement accpet
#define CALIB_MAX_GYRO_OFF_DPS   40.0		// check if any axis got greater forces
#define CALIB_G_MIN              0.85		// idle gyr when stable
#define CALIB_G_MAX              1.15		// idle gyr when stable
#define CALIB_MIN_AZ_G           0.70		// z axis upwards

// Setup MPU6050
#define MPU6050_ADDR 0xD0
const uint16_t i2c_timeout = 100;


uint32_t timer;

MPU6050_calib_t MPU6050_Cal = {0};

Kalman_t KalmanX = {
        .Q_angle = 0.001f,
        .Q_bias = 0.003f,
        .R_measure = 0.03f
};

Kalman_t KalmanY = {
        .Q_angle = 0.001f,
        .Q_bias = 0.003f,
        .R_measure = 0.03f,
};


uint8_t MPU6050_Init(I2C_HandleTypeDef *I2Cx) {
    uint8_t check;
    uint8_t Data;

    // check device ID WHO_AM_I

    HAL_I2C_Mem_Read(I2Cx, MPU6050_ADDR, WHO_AM_I_REG, 1, &check, 1, i2c_timeout);

    if (check == 104)  // 0x68 will be returned by the sensor if everything goes well
    {
        // power management register 0X6B we should write all 0's to wake the sensor up
        Data = 0;
        HAL_I2C_Mem_Write(I2Cx, MPU6050_ADDR, PWR_MGMT_1_REG, 1, &Data, 1, i2c_timeout);

        // Set DATA RATE of 1KHz by writing SMPLRT_DIV register
        Data = 0x07;
        HAL_I2C_Mem_Write(I2Cx, MPU6050_ADDR, SMPLRT_DIV_REG, 1, &Data, 1, i2c_timeout);

        // 2g
        Data = 0x00;
        HAL_I2C_Mem_Write(I2Cx, MPU6050_ADDR, ACCEL_CONFIG_REG, 1, &Data, 1, i2c_timeout);

        // 250*/s
        Data = 0x00;
        HAL_I2C_Mem_Write(I2Cx, MPU6050_ADDR, GYRO_CONFIG_REG, 1, &Data, 1, i2c_timeout);
        return 0;
    }
    return 1;
}


uint8_t MPU6050_Calibrate(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct, uint16_t samples)
{
    if (I2Cx == NULL || DataStruct == NULL || samples < 50)
        return MPU6050_CALIB_BAD_DATA;
    uint8_t buf[14];
    double sum[6] = {0};
    int16_t vmin[3] = {32767, 32767, 32767};
    int16_t vmax[3] = {-32768, -32768, -32768};
    uint16_t n = 0;
    MPU6050_Cal.valid = 0;
    for (uint16_t i = 0; i < samples + CALIB_WARMUP; i++)
    {
        if (HAL_I2C_Mem_Read(I2Cx, MPU6050_ADDR, ACCEL_XOUT_H_REG, 1,
                             buf, 14, 10) != HAL_OK)
            return MPU6050_CALIB_I2C_ERR;
        if (i >= CALIB_WARMUP)
        {
            int16_t c_ax = (int16_t)(buf[0]  << 8 | buf[1]);
            int16_t c_ay = (int16_t)(buf[2]  << 8 | buf[3]);
            int16_t c_az = (int16_t)(buf[4]  << 8 | buf[5]);
            int16_t c_gx = (int16_t)(buf[8]  << 8 | buf[9]);
            int16_t c_gy = (int16_t)(buf[10] << 8 | buf[11]);
            int16_t c_gz = (int16_t)(buf[12] << 8 | buf[13]);
            sum[0] += c_ax; sum[1] += c_ay; sum[2] += c_az;
            sum[3] += c_gx; sum[4] += c_gy; sum[5] += c_gz;
            int16_t g[3] = {c_gx, c_gy, c_gz};
            for (int k = 0; k < 3; k++)
            {
                if (g[k] < vmin[k]) vmin[k] = g[k];
                if (g[k] > vmax[k]) vmax[k] = g[k];
            }
            n++;
        }
        HAL_Delay(2);
    }
    // Check if car stable
    for (int k = 0; k < 3; k++)
    {
        if ((vmax[k] - vmin[k]) > CALIB_MAX_GYRO_PP_DPS * GYRO_LSB_PER_DPS)
            return MPU6050_CALIB_MOVING;
    }

    double m[6];
    for (int k = 0; k < 6; k++)
        m[k] = sum[k] / (double)n;

    // Does data good
    for (int k = 3; k < 6; k++)
    {
        if (fabs(m[k]) > CALIB_MAX_GYRO_OFF_DPS * GYRO_LSB_PER_DPS)
            return MPU6050_CALIB_BAD_DATA;
    }

    /* 3) Do lon gia toc phai gan 1 g */
    double mag = sqrt(m[0]*m[0] + m[1]*m[1] + m[2]*m[2]) / ACCEL_LSB_PER_G;
    if (mag < CALIB_G_MIN || mag > CALIB_G_MAX)
        return MPU6050_CALIB_BAD_DATA;

    /* Giu nguyen goc (0, 0, 0) cua MPU: khong tru offset accel, chi calib Gyro */
        MPU6050_Cal.c_ax = 0.0;
        MPU6050_Cal.c_ay = 0.0;
        MPU6050_Cal.c_az = 0.0;
        MPU6050_Cal.c_gx = m[3];
        MPU6050_Cal.c_gy = m[4];
        MPU6050_Cal.c_gz = m[5];
        MPU6050_Cal.valid = 1;

        /* Khoi tao Kalman theo dung goc thuc te luc calib */
        double init_roll_sqrt = sqrt(m[0] * m[0] + m[2] * m[2]);
        double init_roll = (init_roll_sqrt != 0.0)
                           ? (atan(m[1] / init_roll_sqrt) * RAD_TO_DEG)
                           : 0.0;
        double init_pitch = atan2(-m[0], m[2]) * RAD_TO_DEG;

        KalmanX.angle = init_roll;
        KalmanX.bias  = 0.0;
        KalmanX.P[0][0] = KalmanX.P[0][1] = 0.0;
        KalmanX.P[1][0] = KalmanX.P[1][1] = 0.0;

        KalmanY.angle = init_pitch;
        KalmanY.bias  = 0.0;
        KalmanY.P[0][0] = KalmanY.P[0][1] = 0.0;
        KalmanY.P[1][0] = KalmanY.P[1][1] = 0.0;

        DataStruct->KalmanAngleX = init_roll;
        DataStruct->KalmanAngleY = init_pitch;
    timer = HAL_GetTick();
    return MPU6050_CALIB_OK;
}

void MPU6050_Read_Accel(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct) {
    uint8_t Rec_Data[6];

    // Read 6 BYTES of data starting from ACCEL_XOUT_H register

    HAL_I2C_Mem_Read(I2Cx, MPU6050_ADDR, ACCEL_XOUT_H_REG, 1, Rec_Data, 6, i2c_timeout);

    DataStruct->Accel_X_RAW = (int16_t) (Rec_Data[0] << 8 | Rec_Data[1]);
    DataStruct->Accel_Y_RAW = (int16_t) (Rec_Data[2] << 8 | Rec_Data[3]);
    DataStruct->Accel_Z_RAW = (int16_t) (Rec_Data[4] << 8 | Rec_Data[5]);

    /*** convert the RAW values into acceleration in 'g'
         we have to divide according to the Full scale value set in FS_SEL
         I have configured FS_SEL = 0. So I am dividing by 16384.0
         for more details check ACCEL_CONFIG Register              ****/

    DataStruct->Ax = DataStruct->Accel_X_RAW / ACCEL_LSB_PER_G;
    DataStruct->Ay = DataStruct->Accel_Y_RAW / ACCEL_LSB_PER_G;
    DataStruct->Az = DataStruct->Accel_Z_RAW / Accel_Z_corrector;
}


void MPU6050_Read_Gyro(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct) {
    uint8_t Rec_Data[6];

    // Read 6 BYTES of data starting from GYRO_XOUT_H register

    HAL_I2C_Mem_Read(I2Cx, MPU6050_ADDR, GYRO_XOUT_H_REG, 1, Rec_Data, 6, i2c_timeout);

    DataStruct->Gyro_X_RAW = (int16_t) (Rec_Data[0] << 8 | Rec_Data[1]);
    DataStruct->Gyro_Y_RAW = (int16_t) (Rec_Data[2] << 8 | Rec_Data[3]);
    DataStruct->Gyro_Z_RAW = (int16_t) (Rec_Data[4] << 8 | Rec_Data[5]);

    /*** convert the RAW values into dps (�/s)
         we have to divide according to the Full scale value set in FS_SEL
         I have configured FS_SEL = 0. So I am dividing by 131.0
         for more details check GYRO_CONFIG Register              ****/

    DataStruct->Gx = DataStruct->Gyro_X_RAW / GYRO_LSB_PER_DPS;
    DataStruct->Gy = DataStruct->Gyro_Y_RAW / GYRO_LSB_PER_DPS;
    DataStruct->Gz = DataStruct->Gyro_Z_RAW / GYRO_LSB_PER_DPS;
}

void MPU6050_Read_Temp(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct) {
    uint8_t Rec_Data[2];
    int16_t temp;

    // Read 2 BYTES of data starting from TEMP_OUT_H_REG register

    HAL_I2C_Mem_Read(I2Cx, MPU6050_ADDR, TEMP_OUT_H_REG, 1, Rec_Data, 2, i2c_timeout);

    temp = (int16_t) (Rec_Data[0] << 8 | Rec_Data[1]);
    DataStruct->Temperature = (float) ((int16_t) temp / (float) 340.0 + (float) 36.53);
}

void MPU6050_Read_All(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct, double dt) {
    uint8_t Rec_Data[14];
    int16_t temp;

    // Read 14 BYTES of data starting from ACCEL_XOUT_H register

    HAL_I2C_Mem_Read(I2Cx, MPU6050_ADDR, ACCEL_XOUT_H_REG, 1, Rec_Data, 14, i2c_timeout);

    DataStruct->Accel_X_RAW = (int16_t) (Rec_Data[0] << 8 | Rec_Data[1]);
    DataStruct->Accel_Y_RAW = (int16_t) (Rec_Data[2] << 8 | Rec_Data[3]);
    DataStruct->Accel_Z_RAW = (int16_t) (Rec_Data[4] << 8 | Rec_Data[5]);
    temp = (int16_t) (Rec_Data[6] << 8 | Rec_Data[7]);
    DataStruct->Gyro_X_RAW = (int16_t) (Rec_Data[8] << 8 | Rec_Data[9]);
    DataStruct->Gyro_Y_RAW = (int16_t) (Rec_Data[10] << 8 | Rec_Data[11]);
    DataStruct->Gyro_Z_RAW = (int16_t) (Rec_Data[12] << 8 | Rec_Data[13]);
    // Raw - offset
    double axc = DataStruct->Accel_X_RAW - MPU6050_Cal.c_ax;
    double ayc = DataStruct->Accel_Y_RAW - MPU6050_Cal.c_ay;
    double azc = DataStruct->Accel_Z_RAW - MPU6050_Cal.c_az;
    double gxc = DataStruct->Gyro_X_RAW - MPU6050_Cal.c_gx;
    double gyc = DataStruct->Gyro_Y_RAW - MPU6050_Cal.c_gy;
    double gzc = DataStruct->Gyro_Z_RAW - MPU6050_Cal.c_gz;

    DataStruct->Ax = axc / ACCEL_LSB_PER_G;
    DataStruct->Ay = ayc / ACCEL_LSB_PER_G;
    DataStruct->Az = azc / ACCEL_LSB_PER_G;
    DataStruct->Temperature = (float) ((int16_t) temp / (float) 340.0 + (float) 36.53);
    DataStruct->Gx = gxc / GYRO_LSB_PER_DPS;
    DataStruct->Gy = gyc / GYRO_LSB_PER_DPS;
    DataStruct->Gz = gzc / GYRO_LSB_PER_DPS;


    // Kalman angle solve
    if (dt <= 0.0 || dt > 0.1)
        return;
    double roll;
    double roll_sqrt = sqrt(axc * axc + azc * azc);
        if (roll_sqrt != 0.0) {
            roll = atan(ayc / roll_sqrt) * RAD_TO_DEG;
        } else {
            roll = 0.0;
        }
    double pitch = atan2(-axc, azc) * RAD_TO_DEG;
        if ((pitch < -90 && DataStruct->KalmanAngleY > 90) || (pitch > 90 && DataStruct->KalmanAngleY < -90)) {
            KalmanY.angle = pitch;
            DataStruct->KalmanAngleY = pitch;
        } else {
            DataStruct->KalmanAngleY = Kalman_getAngle(&KalmanY, pitch, DataStruct->Gy, dt);
        }
     if (fabs(DataStruct->KalmanAngleY) > 90)  DataStruct->Gx = -DataStruct->Gx;

     DataStruct->KalmanAngleX = Kalman_getAngle(&KalmanX, roll, DataStruct->Gx, dt);

}

double Kalman_getAngle(Kalman_t *Kalman, double newAngle, double newRate, double dt) {
    double rate = newRate - Kalman->bias;
    Kalman->angle += dt * rate;

    Kalman->P[0][0] += dt * (dt * Kalman->P[1][1] - Kalman->P[0][1] - Kalman->P[1][0] + Kalman->Q_angle);
    Kalman->P[0][1] -= dt * Kalman->P[1][1];
    Kalman->P[1][0] -= dt * Kalman->P[1][1];
    Kalman->P[1][1] += Kalman->Q_bias * dt;

    double S = Kalman->P[0][0] + Kalman->R_measure;
    double K[2];
    K[0] = Kalman->P[0][0] / S;
    K[1] = Kalman->P[1][0] / S;

    double y = newAngle - Kalman->angle;
    Kalman->angle += K[0] * y;
    Kalman->bias += K[1] * y;

    double P00_temp = Kalman->P[0][0];
    double P01_temp = Kalman->P[0][1];

    Kalman->P[0][0] -= K[0] * P00_temp;
    Kalman->P[0][1] -= K[0] * P01_temp;
    Kalman->P[1][0] -= K[1] * P00_temp;
    Kalman->P[1][1] -= K[1] * P01_temp;

    return Kalman->angle;
};
