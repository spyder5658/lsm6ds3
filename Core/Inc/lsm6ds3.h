
#ifndef LSM6DS3_H_
#define LSM6DS3_H_

#include <stdbool.h>

#define SA0 0


#if SA0==1
#define LSM6DS3_I2C_SLAVE_ADD_WR 0xD6     //SA0 = 1
#define LSM6DS3_I2C_SLAVE_ADD_RD 0xD7     //SA0 = 1

#else

#define LSM6DS3_I2C_SLAVE_ADD_WR 0xD4     //SA0 = 0
#define LSM6DS3_I2C_SLAVE_ADD_RD 0xD5     //SA0 = 0

#endif



#define LSM6DS3_WHO_AM_I  0x0F
#define LSM6DS3_WHO_AM_I_VAL 0b01101001


#define LSM6DS3_CTRL_REG1_XL 0x10
#define LSM6DS3_CTRL_REG2_G 0x11

#define LSM6DS3_OUT_X_L_XL 0x28
#define LSM6DS3_OUT_X_H_XL 0x29

#define LSM6DS3_OUT_Y_L_XL 0x2A
#define LSM6DS3_OUT_Y_H_XL 0x2B

#define LSM6DS3_OUT_Z_L_XL 0x2C
#define LSM6DS3_OUT_Z_H_XL 0x2D


#define LSM6DS3_OUT_X_L_G 0x22
#define LSM6DS3_OUT_X_H_G 0x23

#define LSM6DS3_OUT_Y_L_G 0x24
#define LSM6DS3_OUT_Y_H_G 0x25

#define LSM6DS3_OUT_Z_L_G 0x26
#define LSM6DS3_OUT_Z_H_G 0x27

#define LSM6DS3_OUT_TEMP_L 0x20
#define LSM6DS3_OUT_TEMP_H 0x21

bool lsm6ds3_init(void);
void lsm6ds3_get_accel(float a[3]);
bool lsm6ds3_get_gyro(float g[3]);
bool lsm6ds3_get_temperature(float *t);
void power_down(void);



#endif // lsm6ds3.h
