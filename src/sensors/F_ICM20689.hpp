#pragma once

#ifndef _F_ICM20689_H_
#define _F_ICM20689_H_

#include "../IMUBase.hpp"
#include "../IMUUtils.hpp"
/*

	ICM20689 REGISTERS

*/
#define ICM20689_SELF_TEST_X_GYRO 0x00
#define ICM20689_SELF_TEST_Y_GYRO 0x01
#define ICM20689_SELF_TEST_Z_GYRO 0x02

// #define ICM20689_X_FINE_GAIN      0x03 // [7:0] fine gain
// #define ICM20689_Y_FINE_GAIN      0x04
// #define ICM20689_Z_FINE_GAIN      0x05
// #define ICM20689_XA_OFFSET_H      0x06 // User-defined trim values for accelerometer
// #define ICM20689_XA_OFFSET_L_TC   0x07
// #define ICM20689_YA_OFFSET_H      0x08
// #define ICM20689_YA_OFFSET_L_TC   0x09
// #define ICM20689_ZA_OFFSET_H      0x0A
// #define ICM20689_ZA_OFFSET_L_TC   0x0B

#define ICM20689_SELF_TEST_X_ACCEL 0x0D
#define ICM20689_SELF_TEST_Y_ACCEL 0x0E
#define ICM20689_SELF_TEST_Z_ACCEL 0x0F

#define ICM20689_XG_OFFSET_H      0x13  // User-defined trim values for gyroscope
#define ICM20689_XG_OFFSET_L      0x14
#define ICM20689_YG_OFFSET_H      0x15
#define ICM20689_YG_OFFSET_L      0x16
#define ICM20689_ZG_OFFSET_H      0x17
#define ICM20689_ZG_OFFSET_L      0x18
#define ICM20689_SMPLRT_DIV       0x19
#define ICM20689_MPU_CONFIG       0x1A
#define ICM20689_GYRO_CONFIG      0x1B
#define ICM20689_ACCEL_CONFIG     0x1C
#define ICM20689_ACCEL_CONFIG2    0x1D
#define ICM20689_LP_MODE_CFG      0x1E

#define ICM20689_ACCEL_WOM_X_THR  0x20  
#define ICM20689_ACCEL_WOM_Y_THR  0x21 
#define ICM20689_ACCEL_WOM_Z_THR  0x22 

#define ICM20689_FIFO_EN          0x23
#define ICM20689_FSYNC_INT		  0x36
#define ICM20689_INT_PIN_CFG      0x37
#define ICM20689_INT_ENABLE       0x38
#define ICM20689_DMP_INT_STATUS   0x39  // Check DMP interrupt
#define ICM20689_INT_STATUS       0x3A
#define ICM20689_ACCEL_XOUT_H     0x3B
#define ICM20689_ACCEL_XOUT_L     0x3C
#define ICM20689_ACCEL_YOUT_H     0x3D
#define ICM20689_ACCEL_YOUT_L     0x3E
#define ICM20689_ACCEL_ZOUT_H     0x3F
#define ICM20689_ACCEL_ZOUT_L     0x40
#define ICM20689_TEMP_OUT_H       0x41
#define ICM20689_TEMP_OUT_L       0x42
#define ICM20689_GYRO_XOUT_H      0x43
#define ICM20689_GYRO_XOUT_L      0x44
#define ICM20689_GYRO_YOUT_H      0x45
#define ICM20689_GYRO_YOUT_L      0x46
#define ICM20689_GYRO_ZOUT_H      0x47
#define ICM20689_GYRO_ZOUT_L      0x48
#define ICM20689_SIGNAL_PATH_RESET   0x68
#define ICM20689_ACCEL_INTEL_CTRL 0x69
#define ICM20689_USER_CTRL        0x6A  // Bit 7 enable DMP, bit 3 reset DMP
#define ICM20689_PWR_MGMT_1       0x6B // Device defaults to the SLEEP mode
#define ICM20689_PWR_MGMT_2       0x6C
#define ICM20689_FIFO_COUNTH      0x72
#define ICM20689_FIFO_COUNTL      0x73
#define ICM20689_FIFO_R_W         0x74
#define ICM20689_WHO_AM_I_ICM20689 0x75 // Should return 0x98
#define ICM20689_WHOAMI_DEFAULT_VALUE 0x98
#define ICM20689_XA_OFFSET_H      0x77
#define ICM20689_XA_OFFSET_L      0x78
#define ICM20689_YA_OFFSET_H      0x7A
#define ICM20689_YA_OFFSET_L      0x7B
#define ICM20689_ZA_OFFSET_H      0x7D
#define ICM20689_ZA_OFFSET_L      0x7E
#define ICM20689_DEFAULT_ADDRESS 0x68

class ICM20689 : public IMUBase {
public:
	explicit ICM20689(TwoWire& wire = Wire) : wire(wire) {};

	// Inherited via IMUBase
	int init(calData cal, uint8_t address = ICM20689_DEFAULT_ADDRESS) override;

	void update() override;
	void getAccel(AccelData* out) override;
	void getGyro(GyroData* out) override;
	void getMag(MagData* out) override {};
	void getQuat(Quaternion* out) override {};
	float getTemp() override { return temperature; };

	int setGyroRange(int range) override;
	int setAccelRange(int range) override;
	int setIMUGeometry(int index) override { if (index < 0 || index > 7) return -1; geometryIndex = index; return 0; };

	int setAccelODR(int odr_hz) override;
	int setGyroODR(int odr_hz) override;
	int getAccelODR() override { return currentODR; }
	int getGyroODR() override { return currentODR; }

	int setAccelLPF(int lpf_hz) override;
	int setGyroLPF(int lpf_hz) override;
	int getAccelLPF() override { return currentAccelLPF; }
	int getGyroLPF() override { return currentGyroLPF; }

	void calibrateAccelGyro(calData* cal) override;
	virtual void calibrateMag(calData* cal) override {};

	bool hasMagnetometer() override {
		return false;
	}
	bool hasTemperature() override {
		return true;
	}
	bool hasQuatOutput() override {
		return false;
	}

	String IMUName() override {
		return "ICM-20689";
	}
	String IMUType() override {
		return "ICM20689";
	}
	String IMUManufacturer() override {
		return "InvenSense";
	}

private:
	float aRes = 16.0 / 32768.0;			//ares value for full range (16g) readings
	float gRes = 2000.0 / 32768.0;			//gres value for full range (2000dps) readings
	int geometryIndex = 0;

	int currentODR = 1000;
	int currentAccelLPF = 41;
	int currentGyroLPF = 42;

	float temperature = 0.f;
	AccelData accel = { 0 };
	GyroData gyro = { 0 };

	calData calibration;
	uint8_t IMUAddress;

	TwoWire& wire;

	bool dataAvailable(){ return (readByteI2C(wire, IMUAddress, ICM20689_INT_STATUS) & 0x01);}
};
#endif /* _F_ICM20689_H_ */
