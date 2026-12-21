#pragma once

#ifndef _F_HMC5883L_H_
#define _F_HMC5883L_H_

#include "../IMUBase.hpp"
#include "../IMUUtils.hpp"
/*

	HMC5883L REGISTERS

*/

#define HMC5883L_CFGA		0x00
#define HMC5883L_CFGB		0x01
#define HMC5883L_MODE		0x02
#define HMC5883L_X_MSB		0x03
#define HMC5883L_X_LSB		0x04
#define HMC5883L_Z_MSB		0x05
#define HMC5883L_Z_LSB      0x06
#define HMC5883L_Y_MSB		0x07
#define HMC5883L_Y_LSB      0x08
#define HMC5883L_STATUS     0x09
#define HMC5883L_IDA		0x0A
#define HMC5883L_IDB		0x0B
#define HMC5883L_IDC		0x0C

#define HMC5883L_WHOAMI_VALUE	0x33
#define HMC5883L_OVERFLOW	(-4096)		// output of an axis whose measurement over- or underflowed the ADC
#define HMC5883L_DEFAULT_ADDRESS 0x1E

class HMC5883L : public IMUBase {
public:
	explicit HMC5883L(TwoWire& wire = Wire) : wire(wire) {};

	// Inherited via IMUBase
	int init(calData cal, uint8_t address = HMC5883L_DEFAULT_ADDRESS) override;

	void update() override;
	void getAccel(AccelData* out) override {};
	void getGyro(GyroData* out) override {};
	void getMag(MagData* out) override;
	void getQuat(Quaternion* out) override {};
	float getTemp() override { return -1; };

	void calibrateAccelGyro(calData* cal) override {};
	void calibrateMag(calData* cal) override;
	int setGyroRange(int range) override { return -1; };
	int setAccelRange(int range) override { return -1; };
	int setIMUGeometry(int index) override { if (index < 0 || index > 7) return -1; geometryIndex = index; return 0; };

	int setMagODR(int odr_hz) override;
	int getMagODR() override { return currentMagODR; }

	bool hasMagnetometer() override {
		return true;
	}
	bool hasTemperature() override {
		return false;
	}
	bool hasQuatOutput() override {
		return false;
	}

	String IMUName() override {
		return "HMC5883L";
	}
	String IMUType() override {
		return "HMC5883L";
	}
	String IMUManufacturer() override {
		return "Honeywell";
	}

private:
	float mRes = 100.f / 230.f;				//uT/LSB at gain GN=111: 230 LSB/Gauss (+-8.1 Ga range)
	int geometryIndex = 0;
	int currentMagODR = 75;
	MagData mag = { 0 };

	calData calibration;
	uint8_t IMUAddress;

	TwoWire& wire;
};
#endif /* _F_HMC5883L_H_ */
