/*
 * mpu.h
 *
 *  Created on: Nov 26, 2026
 *      Author: Galaxy no Lax
 */

#ifndef INC_MPU_H_
#define INC_MPU_H_

#include <stdint.h>
#include "stm32f4xx_hal.h"


// MPU6050 structure
typedef struct {

    int16_t Accel_X_RAW;
    int16_t Accel_Y_RAW;
    int16_t Accel_Z_RAW;
    double Ax;
    double Ay;
    double Az;

    int16_t Gyro_X_RAW;
    int16_t Gyro_Y_RAW;
    int16_t Gyro_Z_RAW;
    double Gx;
    double Gy;
    double Gz;

    float Temperature;

    double KalmanAngleX;
    double KalmanAngleY;
} MPU6050_t;

typedef struct{
	double c_ax, c_ay, c_az;
	double c_gx, c_gy, c_gz;
	uint8_t valid;
} MPU6050_calib_t;

extern MPU6050_calib_t MPU6050_Cal;
#define MPU6050_CALIB_OK           0 // oke
#define MPU6050_CALIB_I2C_ERR      1	// wiring problem
#define MPU6050_CALIB_MOVING       2	// mpu not stable
#define MPU6050_CALIB_BAD_DATA     3	// data problem
#define MPU6050_CALIB_NOT_UPRIGHT  4	// not at the right pose:)))

// Kalman structure
typedef struct {
    double Q_angle;
    double Q_bias;
    double R_measure;
    double angle;
    double bias;
    double P[2][2];
} Kalman_t;


uint8_t MPU6050_Init(I2C_HandleTypeDef *I2Cx);

void MPU6050_Read_Accel(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct);

void MPU6050_Read_Gyro(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct);

void MPU6050_Read_Temp(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct);

void MPU6050_Read_All(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct, double dt);

double Kalman_getAngle(Kalman_t *Kalman, double newAngle, double newRate, double dt);

// calib samples to get avag Gc_x = Gr_x - Offset ( avag of these samples)
uint8_t MPU6050_Calibrate(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct, uint16_t samples);

#endif /* INC_MPU_H_ */
