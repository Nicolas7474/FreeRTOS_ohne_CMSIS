

#define MPU6050_ADDR 	0x68 // Device address

#define SMPLRT_DIV_REG 	0x19 // This register specifies the divider from the gyroscope output rate used to generate the Sample Rate for the MPU-6050
#define GYRO_CONFIG_REG  0x1B // This register is used to trigger gyroscope self-test and configure the gyroscopes’ full scale range
#define ACCEL_CONFIG_REG  0x1C // Used to trigger accelerometer self test & configure the accelerometer fs range. Also configures the Digital High Pass Filter (DHPF)
#define ACCEL_XOUT_H_REG  0x3B // GYRO_XOUT 16-bit 2’s complement value.Stores the most recent X axis gyroscope measurement
#define TEMP_OUT_H_REG  0x41 // TEMP_OUT 16-bit signed value. Stores the most recent temperature sensor measurement: T(C) = (TEMP_OUT Register Value as a signed quantity)/340 + 36.53
#define GYRO_XOUT_H_REG  0x43 // GYRO_XOUT 16-bit 2’s complement value. Stores the most recent X axis gyroscope measurement
#define PWR_MGMT_1_REG  0x6B // configure the power mode and clock source. Also provides a bit for resetting the entire device, and a bit for disabling the temp sensor
#define WHO_AM_I_REG  0x75 // This register is used to verify the identity of the device

typedef struct {
	float Ax;
	float Ay;
	float Az;
} MPU6050_Accel_t;

typedef struct {
	float Gx;
	float Gy;
	float Gz;
} MPU6050_Gyro_t;

// Return values of functions
typedef enum {
	 MPU6050_OK,
	 MPU6050_ERROR
} MPU6050_Status;


extern float Temp;
extern MPU6050_Accel_t AccData;
extern MPU6050_Gyro_t GyroData;

MPU6050_Status MPU6050_Init (void);

MPU6050_Accel_t MPU6050_Read_Accel (void);

MPU6050_Gyro_t MPU6050_Read_Gyro (void);

float MPU6050_Read_Temp (void);
