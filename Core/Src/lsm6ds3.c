#include "lsm6ds3.h"
#include "stm32f4xx_hal.h"
#include <inttypes.h>

extern I2C_HandleTypeDef hi2c1;

static float LSM6DS3_ReadAccel_X(void);
static float LSM6DS3_ReadAccel_Y(void);
static float LSM6DS3_ReadAccel_Z(void);

static float LSM6DS3_ReadGyro_X();
static float LSM6DS3_ReadGyro_Y();
static float LSM6DS3_ReadGyro_Z();


bool lsm6ds3_get_temperature(float *t)
{
    uint8_t temp_raw[2];
    int16_t raw;

    if (HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_RD, LSM6DS3_OUT_TEMP_L,I2C_MEMADD_SIZE_8BIT, temp_raw, 2, HAL_MAX_DELAY) != HAL_OK) {
        return false; 
    }

    raw = (int16_t)(temp_raw[1] << 8 | temp_raw[0]);
    *t = 25.0f + ((float)raw / 16.0f);

    return true;
}


void lsm6ds3_get_accel(float a[3])
{
    a[0] = LSM6DS3_ReadAccel_X();
    a[1] = LSM6DS3_ReadAccel_Y();
    a[2] = LSM6DS3_ReadAccel_Z();
   
}

bool lsm6ds3_get_gyro(float g[3])
{
    g[0] = LSM6DS3_ReadGyro_X();
    g[1] = LSM6DS3_ReadGyro_Y();
    g[2] = LSM6DS3_ReadGyro_Z();

}


bool lsm6ds3_init_gyro(void)
{
    uint8_t data = 0;
       /* Configure gyroscope: ODR = 416 Hz, FS = 2000 dps => CTRL2_G = 0x6C */
    uint8_t config_ctrl2_g=0; 
    config_ctrl2_g = 0x6C; 
    HAL_I2C_Mem_Write(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_WR, LSM6DS3_CTRL_REG2_G, 1, &config_ctrl2_g, 1, HAL_MAX_DELAY);
    

     HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_RD, LSM6DS3_CTRL_REG2_G, 1, &data, 1, HAL_MAX_DELAY);
    if(data !=0x6C){
        return false;
    }
    // printf("value of crtl_g:%02X\r\n",data);
    return true;
}

bool lsm6ds3_init_accel(void)
{
    uint8_t data = 0;
    /*Configure accelerometer: ODR = 416 Hz, FS = ±2 g => CTRL1_XL = 0x60 */
    uint8_t config_ctrl1_accel = 0x60; 
    HAL_I2C_Mem_Write(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_WR, LSM6DS3_CTRL_REG1_XL, 1, &config_ctrl1_accel, 1, HAL_MAX_DELAY);
    

     HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_RD, LSM6DS3_CTRL_REG1_XL, 1, &data, 1, HAL_MAX_DELAY);
    if(data !=0x60){
        return false;
    }
    // printf("value of crtl_accel:%02X\r\n",data);

    return true;
}


bool lsm6ds3_init(void)
{
   uint8_t data=0;
    // Check WHO_AM_I register
  HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_RD, LSM6DS3_WHO_AM_I, 1, &data, 1, HAL_MAX_DELAY);
  if (data == LSM6DS3_WHO_AM_I_VAL) 
  {
    if(lsm6ds3_init_accel() && lsm6ds3_init_gyro())
    {
    // printf("id:%02X\r\n",data);
      return true;
    }
  }
  return false;
}

void power_down(void)
{
  uint8_t power_down = 0x00;
  // Disable Gyro
  HAL_I2C_Mem_Write(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_WR, LSM6DS3_CTRL_REG2_G, 1, &power_down, 1, HAL_MAX_DELAY);

// Disable Accelerometer
  HAL_I2C_Mem_Write(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_WR, LSM6DS3_CTRL_REG1_XL, 1, &power_down, 1, HAL_MAX_DELAY);


}



/*====================== Accelerometer Value Reading============================*/
static float LSM6DS3_ReadAccel_X(void) {
    uint8_t Out_X_XL_L = 0;
    uint8_t Out_X_XL_H = 0;
    int16_t Raw_X = 0;
    float Acceleration_X = 0;

    HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_RD, LSM6DS3_OUT_X_L_XL, I2C_MEMADD_SIZE_8BIT, &Out_X_XL_L, 1, HAL_MAX_DELAY);
    HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_RD, LSM6DS3_OUT_X_H_XL, I2C_MEMADD_SIZE_8BIT, &Out_X_XL_H, 1, HAL_MAX_DELAY);

    Raw_X = ((Out_X_XL_H << 8) | Out_X_XL_L);
    Acceleration_X = (float)Raw_X*0.061f;
    // Acceleration_X = (float)Raw_X;
    return (Acceleration_X);
}
static float LSM6DS3_ReadAccel_Y(void) {
    uint8_t Out_Y_XL_L = 0;
	  uint8_t Out_Y_XL_H = 0;
    int16_t Raw_Y = 0;
    float Acceleration_Y = 0;

    HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_RD, LSM6DS3_OUT_Y_L_XL, I2C_MEMADD_SIZE_8BIT, &Out_Y_XL_L, 1, HAL_MAX_DELAY);
    HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_RD, LSM6DS3_OUT_Y_H_XL, I2C_MEMADD_SIZE_8BIT, &Out_Y_XL_H, 1, HAL_MAX_DELAY);

    Raw_Y = ((Out_Y_XL_H << 8) | Out_Y_XL_L);
    Acceleration_Y = (float)Raw_Y*0.061f;
    return (Acceleration_Y);
}

static float LSM6DS3_ReadAccel_Z(void) {
    uint8_t Out_Z_XL_L = 0;
	  uint8_t Out_Z_XL_H = 0;
    int16_t Raw_Z = 0;
    float Acceleration_Z = 0;

    HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_RD, LSM6DS3_OUT_Z_L_XL, I2C_MEMADD_SIZE_8BIT, &Out_Z_XL_L, 1, HAL_MAX_DELAY);
    HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_RD, LSM6DS3_OUT_Z_H_XL, I2C_MEMADD_SIZE_8BIT, &Out_Z_XL_H, 1, HAL_MAX_DELAY);

    Raw_Z = ((Out_Z_XL_H << 8) | Out_Z_XL_L);
    Acceleration_Z = (float)Raw_Z*0.061f;
    return (Acceleration_Z);
}



/*====================== Gyroscope Value Reading============================*/

static float LSM6DS3_ReadGyro_X() {
    uint8_t Out_X_G_L = 0;
	  uint8_t Out_X_G_H = 0;
    int16_t Raw_X = 0;
    float Gyro_X = 0;

    HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_RD, LSM6DS3_OUT_X_L_G, I2C_MEMADD_SIZE_8BIT, &Out_X_G_L, 1, HAL_MAX_DELAY);
    HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_RD, LSM6DS3_OUT_X_H_G, I2C_MEMADD_SIZE_8BIT, &Out_X_G_H, 1, HAL_MAX_DELAY);
    Raw_X = ((Out_X_G_H<<8)| Out_X_G_L);
    Gyro_X = (float)Raw_X*0.07f;
    return (Gyro_X);
}
static float LSM6DS3_ReadGyro_Y() {
    uint8_t Out_Y_G_L = 0;
	  uint8_t Out_Y_G_H = 0;
    int16_t Raw_Y = 0;
    float Gyro_Y = 0;

    HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_RD, LSM6DS3_OUT_Y_L_G, I2C_MEMADD_SIZE_8BIT, &Out_Y_G_L, 1, HAL_MAX_DELAY);
    HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_RD, LSM6DS3_OUT_Y_H_G, I2C_MEMADD_SIZE_8BIT, &Out_Y_G_H, 1, HAL_MAX_DELAY);
    Raw_Y = ((Out_Y_G_H<<8)| Out_Y_G_L);
    Gyro_Y = (float)Raw_Y*0.07f;
    return (Gyro_Y+3);
}
static float LSM6DS3_ReadGyro_Z() {
    uint8_t Out_Z_G_L = 0;
	  uint8_t Out_Z_G_H = 0;
    int16_t Raw_Z = 0;
    float Gyro_Z = 0;

    HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_RD, LSM6DS3_OUT_Z_L_G, I2C_MEMADD_SIZE_8BIT, &Out_Z_G_L, 1, HAL_MAX_DELAY);
    HAL_I2C_Mem_Read(&hi2c1, LSM6DS3_I2C_SLAVE_ADD_RD, LSM6DS3_OUT_Z_H_G, I2C_MEMADD_SIZE_8BIT, &Out_Z_G_H, 1, HAL_MAX_DELAY);
    Raw_Z = ((Out_Z_G_H<<8)| Out_Z_G_L);
    Gyro_Z = (float)Raw_Z*0.07f;
    return (Gyro_Z+3);
}
