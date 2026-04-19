#include <stdint.h>
#include "I2C.h"
#include "MPU6050.h"
#include "myTimers.h"

int16_t Accel_X_RAW = 0;
int16_t Accel_Y_RAW = 0;
int16_t Accel_Z_RAW = 0;

int16_t Gyro_X_RAW = 0;
int16_t Gyro_Y_RAW = 0;
int16_t Gyro_Z_RAW = 0;

float Temp = 0;
MPU6050_Accel_t AccData;
MPU6050_Gyro_t GyroData;

MPU6050_Status MPU6050_Init (void)
{
	uint8_t check;
	uint8_t Data;

	// functions are non blocking = must wait (while) before calling the next one
	//In order to initialise the sensor, we will first check if the sensor is responding by reading the “WHO_AM_I (0x75)” Register
	while(I2C_Mem_Read_IT(&hi2c1, MPU6050_ADDR, WHO_AM_I_REG, 1, &check, 1) != Bare_OK); // register 0x75

	if (check == 0x70) //check == 0x70) // check == 0x70 doesn't work ?? // 0x70 will be returned by the sensor if everything goes well (function is non blocking = wait for the result)
	{
		/* Power management register 0X6B we should write all 0's to wake the sensor up. We will reset this register to 0. In doing so, we will :
	 	Select the internal clock source of 8 MHz / The Temperature sensor will be enabled / The CYCLE between sleep mode and wakeup will be dis-abled /
	 	The SLEEP mode will be disabled / Also we are not performing the RESET */
		Data = 0x00;
		while(I2C_Mem_Write_IT(&hi2c1, MPU6050_ADDR, PWR_MGMT_1_REG, 1, &Data, 1) != Bare_OK); // register 0x6B
		// or use the getter function : while(GetState_I2C(&hi2c1) != I2C_STATE_READY);

		/* As the formula says Sample Rate = Gyroscope Output Rate / (1 + SMPLRT_DIV). We will keep the DLPF disabled,
		so the Gyroscope Output Rate will remain 8KHz. To get the sample rate of 1KHz, we will set the SMPLRT_DIV value to 7 */
		Data = 0x07;
		while(I2C_Mem_Write_IT(&hi2c1, MPU6050_ADDR, SMPLRT_DIV_REG, 1, &Data, 1) != Bare_OK); // register 0x19 / Set DATA RATE of 1KHz by writing SMPLRT_DIV register

		/* The “CONFIG (0x1A)” Register can be used to configure the DLPF. Since this register is reset to 0 by default,
		the DLPF is disabled and the gyroscope output rate is set to 8KHz. */

		Data = 0x00;  // XG_ST=0,YG_ST=0,ZG_ST=0, FS_SEL=0 -> ± 250 ̐/s
		while(I2C_Mem_Write_IT(&hi2c1, MPU6050_ADDR, GYRO_CONFIG_REG, 1, &Data, 1)!= Bare_OK); // register 0x1B / Set Gyroscopic configuration in GYRO_CONFIG Register

		Data = 0x00;  // XA_ST=0,YA_ST=0,ZA_ST=0, FS_SEL=0 -> ± 2g
		while(I2C_Mem_Write_IT(&hi2c1, MPU6050_ADDR, ACCEL_CONFIG_REG, 1, &Data, 1)!= Bare_OK); 	// register 0x1C / Set accelerometer configuration in ACCEL_CONFIG Register

		/* Writing (0x00) to both of these registers would set the Full scale range of ± 2g in ACCEL_CONFIG Register
		and a Full scale range of ± 250 °/s in GYRO_CONFIG Register along with Self-test disabled */
		return MPU6050_OK;
	}
	else
		return MPU6050_ERROR;
}

MPU6050_Accel_t MPU6050_Read_Accel (void)
{
	uint8_t Rec_Data[6];

	// We can read 1 BYTE from each Register separately or just read all 6 bytes of data in a burst, all together starting from ACCEL_XOUT_H(0x3B) Register.
	while(I2C_Mem_Read_IT(&hi2c1, MPU6050_ADDR, ACCEL_XOUT_H_REG, 1, Rec_Data, 6) != Bare_OK); // Read 6 bytes starting from 0x3B register, these values will be stored in the Rec_Data buffer.

	/* The ACCEL_XOUT_H (0x3B) register stores the higher Byte for the acceleration data along X-Axis and Lower Byte is stored in ACCEL_XOUT_L Register.
	So we need to combine these 2 bytes into a 16 bit integer value. We are shifting the higher 8 bits to the left and than adding the result with the lower 8 bits
	*/
	Accel_X_RAW = (int16_t)(Rec_Data[0] << 8 | Rec_Data [1]);
	Accel_Y_RAW = (int16_t)(Rec_Data[2] << 8 | Rec_Data [3]);
	Accel_Z_RAW = (int16_t)(Rec_Data[4] << 8 | Rec_Data [5]);

	/*** convert the RAW values into acceleration in 'g'
	     we have to divide according to the Full scale value set in AFS_SEL (ACCEL_CONFIG register)
	     I have configured FS_SEL = 0. So I am dividing by 16384.0
	     for more details check ACCEL_CONFIG Register              ****/

	AccData.Ax = (float)Accel_X_RAW/16384.0;
	AccData.Ay = (float)Accel_Y_RAW/16384.0;
	AccData.Az = (float)Accel_Z_RAW/16384.0;

	return AccData;
}

MPU6050_Gyro_t MPU6050_Read_Gyro (void)
{
	uint8_t Rec_Data[6];

	// Read 6 BYTES of data starting from GYRO_XOUT_H register
	while(I2C_Mem_Read_IT(&hi2c1, MPU6050_ADDR, GYRO_XOUT_H_REG, 1, Rec_Data, 6) != Bare_OK);
	//NBdelay_ms(5);
	Gyro_X_RAW = (int16_t)(Rec_Data[0] << 8 | Rec_Data [1]);
	Gyro_Y_RAW = (int16_t)(Rec_Data[2] << 8 | Rec_Data [3]);
	Gyro_Z_RAW = (int16_t)(Rec_Data[4] << 8 | Rec_Data [5]);

	/*** convert the RAW values into dps (ｰ/s)
	     we have to divide according to the Full scale value set in FS_SEL
	     I have configured FS_SEL = 0. So I am dividing by 131.0
	     for more details check GYRO_CONFIG Register              ****/

	GyroData.Gx = (float)Gyro_X_RAW/131.0;
	GyroData.Gy = (float)Gyro_Y_RAW/131.0;
	GyroData.Gz = (float)Gyro_Z_RAW/131.0;

	return GyroData;
}

float MPU6050_Read_Temp (void)
{
	uint8_t Rec_Data[2];

	// Read 6 BYTES of data starting from GYRO_XOUT_H register
	while(I2C_Mem_Read_IT(&hi2c1, MPU6050_ADDR, TEMP_OUT_H_REG, 1, Rec_Data, 2) != Bare_OK);
	int16_t TempRaw = (int16_t)((int16_t)(Rec_Data[0]) << 8) | Rec_Data[1];

	// Temperature in degrees C = (TEMP_OUT Register Value as a signed quantity)/340 + 36.53 (Note that the math in the equation is in decimal)
	Temp = ((float)TempRaw / 334 + 21.0);

	return Temp;
}



