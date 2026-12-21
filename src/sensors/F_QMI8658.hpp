#pragma once

#ifndef _F_QMI8658_H_
#define _F_QMI8658_H_

#include "../IMUBase.hpp"
#include "../IMUUtils.hpp"
/*

	QMI8658 REGISTERS

*/
#define QMI8658_RESET 0x60
#define QMI8658_GZ_H 0x40
#define QMI8658_GZ_L 0x3F
#define QMI8658_GY_H 0x3E
#define QMI8658_GY_L 0x3D
#define QMI8658_GX_H 0x3C
#define QMI8658_GX_L 0x3B
#define QMI8658_AZ_H 0x3A
#define QMI8658_AZ_L 0x39
#define QMI8658_AY_H 0x38
#define QMI8658_AY_L 0x37
#define QMI8658_AX_H 0x36
#define QMI8658_AX_L 0x35
#define QMI8658_TEMP_H 0x34
#define QMI8658_TEMP_L 0x33
#define QMI8658_TIMESTAMP_HIGH 0x32
#define QMI8658_TIMESTAMP_MID 0x31
#define QMI8658_TIMESTAMP_LOW	0x30
#define QMI8658_STATUS1 0x2F
#define QMI8658_STATUS0 0x2E
#define QMI8658_STATUSINT 0x2D
#define QMI8658_I2CM_STATUS 0x2C
#define QMI8658_FIFO_DATA 0x17
#define QMI8658_FIFO_STATUS 0x16
#define QMI8658_FIFO_SMPL_CNT 0x15
#define QMI8658_FIFO_CTRL 0x14
#define QMI8658_FIFO_WTM_TH 0x13
#define QMI8658_CAL4_H 0x12
#define QMI8658_CAL4_L 0x11
#define QMI8658_CAL3_H 0x10
#define QMI8658_CAL3_L 0x0F
#define QMI8658_CAL2_H 0x0E
#define QMI8658_CAL2_L 0x0D
#define QMI8658_CAL1_H 0x0C
#define QMI8658_CAL1_L 0x0B
#define QMI8658_CTRL9 0x0A
#define QMI8658_CTRL8 0x09
#define QMI8658_CTRL7 0x08
#define QMI8658_CTRL6 0x07
#define QMI8658_CTRL5 0x06
#define QMI8658_CTRL4 0x05
#define QMI8658_CTRL3 0x04
#define QMI8658_CTRL2 0x03
#define QMI8658_CTRL1 0x02
#define QMI8658_REVISION_ID 0x01
#define QMI8658_WHO_AM_I 0x00
#define QMI8658_WHO_AM_I_DEFAULT_VALUE 0x05
#define QMI8658A_REVISION_ID 0x7C		// REVISION_ID of the QMI8658A
#define QMI8658_COD_STATUS 0x46
#define QMI8658_CTRL_CMD_ACK 0x00
#define QMI8658_CTRL_CMD_ON_DEMAND_CALIBRATION 0xA2
#define QMI8658_DEFAULT_ADDRESS 0x6B

class QMI8658 : public IMUBase {
public:
	explicit QMI8658(TwoWire& wire = Wire) : wire(wire) {};

	// Inherited via IMUBase
	int init(calData cal, uint8_t address = QMI8658_DEFAULT_ADDRESS) override;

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
	int getAccelODR() override { return currentAccelODR; }
	int getGyroODR() override { return currentGyroODR; }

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
		return "QMI-8658";
	}
	String IMUType() override {
		return "QMI8658";
	}
	String IMUManufacturer() override {
		return "QST";
	}

private:
	float aRes = 16.0 / 32768.0;			//ares value for full range (16g) readings
	float gRes = 2000.0 / 32768.0;			//gres value for full range (2000dps) readings
	int geometryIndex = 0;
	bool isQMI8658A = false;		// REVISION_ID 0x7C: has Calibration-On-Demand, real ODRs differ from nominal
	int runCOD();

	int currentAccelODR = 500;
	int currentGyroODR = 500;
	int currentAccelLPF = 70;
	int currentGyroLPF = 70;

	float temperature = 0.f;
	AccelData accel = { 0 };
	GyroData gyro = { 0 };
	int16_t prevRawAccel[3] = { 0, 0, 0 }, prevRawGyro[3] = { 0, 0, 0 };	// last raw samples, for isNewSample()
	bool accelCountedByChange = false, gyroCountedByChange = false;
	uint32_t lastNewAccel = 0, lastNewGyro = 0;

	calData calibration;
	uint8_t IMUAddress;

	TwoWire& wire;

	bool dataAvailable(){ return (readByteI2C(wire, IMUAddress, QMI8658_STATUS0) & 0x03);}
};
#endif /* _F_QMI8658_H_ */