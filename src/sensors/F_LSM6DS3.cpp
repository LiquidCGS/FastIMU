#include "F_LSM6DS3.hpp"

//Original code: https://github.com/hideakitai/MPU9250/blob/master/MPU9250.h

int LSM6DS3::init(calData cal, uint8_t address)
{
	//initialize address variable and calibration data.
	IMUAddress = address;

	if (cal.valid == false)
	{
		calibration = { 0 };
	}
	else
	{
		calibration = cal;
	}

	uint8_t IMUWhoAmI = checkReady(IMUAddress, 100);
	if (!(IMUWhoAmI == LSM6DS3_WHOAMI_DEFAULT_VALUE)) {
		if (!(IMUWhoAmI == LSM6DS3TR_C_WHOAMI_DEFAULT_VALUE)) {
			return -1;
		}
	}
	isTRC = (IMUWhoAmI == LSM6DS3TR_C_WHOAMI_DEFAULT_VALUE);
	tRes = isTRC ? 256.f : 16.f;

	// reset device
	writeByteI2C(wire, IMUAddress, LSM6DS3_CTRL3_C, 0x01);   // Toggle softreset
	while (!checkReady(IMUAddress, 100));			// wait for reset
	writeByteI2C(wire, IMUAddress, LSM6DS3_CTRL3_C, 0x44);	// BDU + IF_INC: output registers are not updated in the middle of a read (no half-old, half-new samples)

	setAccelODR(104);
	setAccelRange(16);
	setGyroODR(104);
	setGyroRange(2000);
	setAccelLPF(0);
	currentGyroLPF = 0;		// the reset turned the gyro LPF off
	return 0;
}

void LSM6DS3::update() {
	uint8_t status = readByteI2C(wire, IMUAddress, LSM6DS3_STATUS_REG);
	bool accelReady = status & 0x01;  // XLDA
	bool gyroReady  = status & 0x02;  // GDA
	if (!accelReady && !gyroReady) return;

	int16_t IMUCount[6];

	// Read only the data whose ready flag was set: a sample that arrives after the status read is then
	// left for the next update(), still flagged, instead of being read without its flag and never counted.
	// rawData keeps the other sensor's last sample.
	if (gyroReady) readBytesI2C(wire, IMUAddress, LSM6DS3_OUT_TEMP_L, accelReady ? 14 : 8, &rawData[0]);	// temp, gyro (and accel)
	else          readBytesI2C(wire, IMUAddress, LSM6DS3_OUTX_L_XL, 6, &rawData[8]);	// accel only

	uint32_t now = micros();
	if (accelReady) accel.timestamp = now;
	if (gyroReady)  gyro.timestamp  = now;

	IMUCount[0] = ((int16_t)rawData[3] << 8) | rawData[2];		  // Turn the MSB and LSB into a signed 16-bit value
	IMUCount[1] = ((int16_t)rawData[5] << 8) | rawData[4];
	IMUCount[2] = ((int16_t)rawData[7] << 8) | rawData[6];
	IMUCount[3] = ((int16_t)rawData[9] << 8) | rawData[8];
	IMUCount[4] = ((int16_t)rawData[11] << 8) | rawData[10];
	IMUCount[5] = ((int16_t)rawData[13] << 8) | rawData[12];

	float ax, ay, az, gx, gy, gz;

	// Module frame: the chip turned 90 degrees about Z so the header edge matches the other modules.
	// Accel and gyro must use the same rotation: x = -chipY, y = chipX, z = chipZ.
	// Calculate the accel value into actual g's per second
	ay = ((float)IMUCount[3] * aRes - calibration.accelBias[0]);
	ax = -((float)IMUCount[4] * aRes - calibration.accelBias[1]);
	az = ((float)IMUCount[5] * aRes - calibration.accelBias[2]);

	// Calculate the gyro value into actual degrees per second
	gy = ((float)IMUCount[0] * gRes - calibration.gyroBias[0]);
	gx = -((float)IMUCount[1] * gRes - calibration.gyroBias[1]);
	gz = ((float)IMUCount[2] * gRes - calibration.gyroBias[2]);

	int16_t temp = (int16_t)(((uint16_t)rawData[1] << 8) | rawData[0]);	// cast after combining so the sign bit is kept
	temperature = ((float)temp / tRes) + 25.f;

	float aArr[3] = {ax, ay, az};
	float gArr[3] = {gx, gy, gz};
	const int8_t* gm = GEO_MAP[geometryIndex];
	accel.accelX = applyGeo(gm[0], aArr);
	accel.accelY = applyGeo(gm[1], aArr);
	accel.accelZ = applyGeo(gm[2], aArr);
	gyro.gyroX   = applyGeo(gm[0], gArr);
	gyro.gyroY   = applyGeo(gm[1], gArr);
	gyro.gyroZ   = applyGeo(gm[2], gArr);
}

void LSM6DS3::getAccel(AccelData* out)
{
	memcpy(out, &accel, sizeof(accel));
}
void LSM6DS3::getGyro(GyroData* out)
{
	memcpy(out, &gyro, sizeof(gyro));
}

int LSM6DS3::setAccelRange(int range) {
	uint8_t c;
	if (range == 16) {
		aRes = 16.f / 32768.f;
		c = 0x04;  // FS_XL = 01 at bits[3:2]
	}
	else if (range == 8) {
		aRes = 8.f / 32768.f;
		c = 0x0C;  // FS_XL = 11 at bits[3:2]
	}
	else if (range == 4) {
		aRes = 4.f / 32768.f;
		c = 0x08;  // FS_XL = 10 at bits[3:2]
	}
	else if (range == 2) {
		aRes = 2.f / 32768.f;
		c = 0x00;  // FS_XL = 00 at bits[3:2]
	}
	else {
		return -1;
	}
	rmwByteI2C(wire, IMUAddress, LSM6DS3_CTRL1_XL, 0x0C, c);
	return 0;
}

int LSM6DS3::setGyroRange(int range) {
	uint8_t c;
	if (range == 2000) {
		gRes = 0.070f;		// 0.070 dps/LSB (2000 dps full scale, datasheet G_So)
		c = 0x0C;  // FS_G = 11 at bits[3:2], FS_125 = 0
	}
	else if (range == 1000) {
		gRes = 0.035f;		// 0.035 dps/LSB (1000 dps full scale, datasheet G_So)
		c = 0x08;  // FS_G = 10 at bits[3:2]
	}
	else if (range == 500) {
		gRes = 0.0175f;		// 0.0175 dps/LSB (500 dps full scale, datasheet G_So)
		c = 0x04;  // FS_G = 01 at bits[3:2]
	}
	else if (range == 250){
		gRes = 0.00875f;		// 0.00875 dps/LSB (250 dps full scale, datasheet G_So)
		c = 0x00;  // FS_G = 00 at bits[3:2]
	}
	else {
		return -1;
	}
	rmwByteI2C(wire, IMUAddress, LSM6DS3_CTRL2_G, 0x0E, c);
	return 0;
}

void LSM6DS3::calibrateAccelGyro(calData* cal)
{
	uint8_t data[12];
	uint16_t packet_count = 256;
	float gyro_bias[3] = { 0, 0, 0 }, accel_bias[3] = { 0, 0, 0 };

	float  gyrosensitivity = 0.00875f;		// dps/LSB at 250 dps full scale (datasheet G_So: 8.75 mdps/LSB)
	float  accelsensitivity = 2.f / 32768.f;

	// reset device
	writeByteI2C(wire, IMUAddress, LSM6DS3_CTRL3_C, 0x01);
	delay(100);
	writeByteI2C(wire, IMUAddress, LSM6DS3_CTRL3_C, 0x44);	// BDU + IF_INC: output registers are not updated in the middle of a read (no half-old, half-new samples)

	// 104 Hz ODR, ±2g accel, ±250dps gyro
	setAccelODR(104);
	setAccelRange(2);
	setGyroODR(104);
	setGyroRange(250);
	delay(200);

	for (int i = 0; i < packet_count; i++)
	{
		int16_t accel_temp[3] = { 0, 0, 0 }, gyro_temp[3] = { 0, 0, 0 };

		// Wait for fresh data on both sensors
		while (!(readByteI2C(wire, IMUAddress, LSM6DS3_STATUS_REG) & 0x03)) {}

		readBytesI2C(wire, IMUAddress, LSM6DS3_OUTX_L_G, 12, &data[0]);

		gyro_temp[0] = ((int16_t)data[1] << 8) | data[0];
		gyro_temp[1] = ((int16_t)data[3] << 8) | data[2];
		gyro_temp[2] = ((int16_t)data[5] << 8) | data[4];

		accel_temp[0] = ((int16_t)data[7] << 8) | data[6];
		accel_temp[1] = ((int16_t)data[9] << 8) | data[8];
		accel_temp[2] = ((int16_t)data[11] << 8) | data[10];

		accel_bias[0] += accel_temp[0] * accelsensitivity;
		accel_bias[1] += accel_temp[1] * accelsensitivity;
		accel_bias[2] += accel_temp[2] * accelsensitivity;

		gyro_bias[0] += gyro_temp[0] * gyrosensitivity;
		gyro_bias[1] += gyro_temp[1] * gyrosensitivity;
		gyro_bias[2] += gyro_temp[2] * gyrosensitivity;
	}

	accel_bias[0] /= packet_count; // Normalize sums to get average count biases
	accel_bias[1] /= packet_count;
	accel_bias[2] /= packet_count;

	gyro_bias[0] /= packet_count;
	gyro_bias[1] /= packet_count;
	gyro_bias[2] /= packet_count;

	// Biases are in chip axes; output x = -chipY and y = chipX, so a vertical output x (geometries 4 and 6)
	// is chip Y and a vertical output y (geometries 5 and 7) is chip X.
	switch (geometryIndex) {
	case 0:
	case 1:
	case 2:
	case 3:
		if (accel_bias[2] > 0.f) {
			accel_bias[2] -= 1.f; // Remove gravity from the z-axis accelerometer bias calculation
		}
		else {
			accel_bias[2] += 1.f;
		}
		break;
	case 4:
	case 6:
		if (accel_bias[1] > 0.f) {
			accel_bias[1] -= 1.f; // Remove gravity from the z-axis accelerometer bias calculation
		}
		else {
			accel_bias[1] += 1.f;
		}
		break;
	case 5:
	case 7:
		if (accel_bias[0] > 0.f) {
			accel_bias[0] -= 1.f; // Remove gravity from the z-axis accelerometer bias calculation
		}
		else {
			accel_bias[0] += 1.f;
		}
		break;
	}
	// Output scaled accelerometer biases for display in the main program
	cal->accelBias[0] = (float)accel_bias[0];
	cal->accelBias[1] = (float)accel_bias[1];
	cal->accelBias[2] = (float)accel_bias[2];
	// Output scaled gyro biases for display in the main program
	cal->gyroBias[0] = (float)gyro_bias[0];
	cal->gyroBias[1] = (float)gyro_bias[1];
	cal->gyroBias[2] = (float)gyro_bias[2];
	cal->valid = true;
}

// ODR encoding in bits[7:4]: 0x1=13Hz, 0x2=26Hz, 0x3=52Hz, 0x4=104Hz, 0x5=208Hz, 0x6=416Hz, 0x7=833Hz, 0x8=1666Hz
static const int LSM6DS3_ODR_TABLE[] = {13, 26, 52, 104, 208, 416, 833, 1666};
static const uint8_t LSM6DS3_ODR_REG[] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80};

// Accel filter: cutoff = ODR / divider, for the settings listed at setAccelLPF.
static const int LSM6DS3TRC_ACCEL_LPF_DIV[] = {2, 4, 9, 50, 100, 400};

// LSM6DS3TR-C overall gyro bandwidth in Hz (AN5130 Table 11), one row per entry of LSM6DS3_ODR_TABLE.
// Column 0: LPF1 off (LPF1_SEL_G = 0, only the ODR-dependent LPF2); columns 1-4: LPF1 on with FTYPE = 00, 01, 10, 11.
// Up to 208 Hz ODR, LPF2 sets the bandwidth whatever LPF1 does.
static const int LSM6DS3TRC_GYRO_LPF_BW[8][5] = {
	{   4,   4,   4,   4,   4 },	// 12.5 Hz
	{   8,   8,   8,   8,   8 },	// 26 Hz
	{  17,  17,  17,  17,  17 },	// 52 Hz
	{  33,  33,  33,  33,  33 },	// 104 Hz
	{  67,  67,  67,  67,  67 },	// 208 Hz
	{ 137, 138, 131, 121, 138 },	// 416 Hz
	{ 312, 245, 195, 155, 293 },	// 833 Hz
	{ 988, 315, 224, 168, 505 },	// 1666 Hz
};

// Accel cutoff of a filter setting; at least 1 Hz, because 0 means disabled.
static int LSM6DS3TRC_accelBandwidth(int odr, int setting) {
	int bw = odr / LSM6DS3TRC_ACCEL_LPF_DIV[setting];
	return bw ? bw : 1;
}

int LSM6DS3::setAccelODR(int odr_hz) {
	if (odr_hz <= 0) return -1;
	int actual = nearestHigherODR(LSM6DS3_ODR_TABLE, 8, odr_hz);
	int idx = 0;
	while (LSM6DS3_ODR_TABLE[idx] != actual) idx++;
	rmwByteI2C(wire, IMUAddress, LSM6DS3_CTRL1_XL, 0xF0, LSM6DS3_ODR_REG[idx]);
	currentAccelODR = actual;
	if (isTRC && currentAccelLPF) currentAccelLPF = LSM6DS3TRC_accelBandwidth(actual, accelLPFSetting);	// same filter, new cutoff
	return actual;
}

int LSM6DS3::setGyroODR(int odr_hz) {
	if (odr_hz <= 0) return -1;
	int actual = nearestHigherODR(LSM6DS3_ODR_TABLE, 8, odr_hz);
	int idx = 0;
	while (LSM6DS3_ODR_TABLE[idx] != actual) idx++;
	rmwByteI2C(wire, IMUAddress, LSM6DS3_CTRL2_G, 0xF0, LSM6DS3_ODR_REG[idx]);
	currentGyroODR = actual;
	if (currentGyroLPF) currentGyroLPF = LSM6DS3TRC_GYRO_LPF_BW[idx][gyroLPFSetting];	// same filter, new cutoff
	return actual;
}

// LSM6DS3 (WHOAMI 0x69): analog anti-aliasing filter BW_XL[1:0] in CTRL1_XL (00: 400, 01: 200, 10: 100, 11: 50 Hz).
// BW_XL only applies with XL_BW_SCAL_ODR (CTRL4_C bit 7) = 1; with 0 the bandwidth follows the ODR instead.
static const int LSM6DS3_ACCEL_LPF_TABLE[] = {50, 100, 200, 400};
static const uint8_t LSM6DS3_ACCEL_LPF_CFG[] = {3, 2, 1, 0};

// LSM6DS3TR-C (WHOAMI 0x6A) has the LSM6DSL filter chain instead (see F_LSM6DSL.cpp).
// Accel digital filter, low-pass path (AN5130 Table 9). Bandwidth = ODR / divider:
// LPF1 alone gives ODR/2 (LPF1_BW_SEL = 0, reset default) or ODR/4 (LPF1_BW_SEL = 1);
// LPF2 (LPF2_XL_EN = 1) gives ODR/9, ODR/50, ODR/100 or ODR/400 through HPCF_XL[1:0].
static const uint8_t LSM6DS3TRC_ACCEL_LPF_CTRL1[] = {0x00, 0x02, 0x00, 0x00, 0x00, 0x00};	// LPF1_BW_SEL (bit 1)
static const uint8_t LSM6DS3TRC_ACCEL_LPF_CTRL8[] = {0x00, 0x00, 0xC0, 0x80, 0xA0, 0xE0};	// LPF2_XL_EN (bit 7) | HPCF_XL (bits 6:5)

int LSM6DS3::setAccelLPF(int lpf_hz) {
	if (!isTRC) {
		int idx = 3;	// 400 Hz: the widest setting, used for "disabled"
		if (lpf_hz != 0) {
			int actual = nearestVal(LSM6DS3_ACCEL_LPF_TABLE, 4, lpf_hz);
			idx = 0;
			while (LSM6DS3_ACCEL_LPF_TABLE[idx] != actual) idx++;
		}
		rmwByteI2C(wire, IMUAddress, LSM6DS3_CTRL1_XL, 0x03, LSM6DS3_ACCEL_LPF_CFG[idx]);
		rmwByteI2C(wire, IMUAddress, LSM6DS3_CTRL4_C, 0x80, 0x80);	// XL_BW_SCAL_ODR = 1: use BW_XL
		currentAccelLPF = lpf_hz ? LSM6DS3_ACCEL_LPF_TABLE[idx] : 0;
		return currentAccelLPF;
	}
	int best = 0;	// ODR/2: the widest setting, used for "disabled"
	if (lpf_hz != 0) {
		int best_dist = abs(currentAccelODR / LSM6DS3TRC_ACCEL_LPF_DIV[0] - lpf_hz);
		for (int i = 1; i < 6; i++) {
			int d = abs(currentAccelODR / LSM6DS3TRC_ACCEL_LPF_DIV[i] - lpf_hz);
			if (d < best_dist) { best_dist = d; best = i; }
		}
	}
	// CTRL1_XL: LPF1_BW_SEL, BW0_XL = 0 (analog anti-aliasing bandwidth follows the ODR)
	rmwByteI2C(wire, IMUAddress, LSM6DS3_CTRL1_XL, 0x03, LSM6DS3TRC_ACCEL_LPF_CTRL1[best]);
	// CTRL8_XL: LPF2_XL_EN, HPCF_XL, INPUT_COMPOSITE = 0 (low latency), HP_SLOPE_XL_EN = 0 (low-pass path)
	rmwByteI2C(wire, IMUAddress, LSM6DS3_CTRL8_XL, 0xEC, LSM6DS3TRC_ACCEL_LPF_CTRL8[best]);
	accelLPFSetting = (uint8_t)best;
	currentAccelLPF = lpf_hz ? LSM6DS3TRC_accelBandwidth(currentAccelODR, best) : 0;
	return currentAccelLPF;
}

int LSM6DS3::setGyroLPF(int lpf_hz) {
	if (!isTRC) return -1;	// the original LSM6DS3 has no configurable gyro LPF (CTRL4_C bit 1 and CTRL6_C[3:0] must stay 0)
	int row = 0;
	while (row < 7 && LSM6DS3_ODR_TABLE[row] != currentGyroODR) row++;
	int best = 0;	// LPF1 off, used for "disabled"; on ties the earlier column (fewer filters) wins
	if (lpf_hz != 0) {
		int best_dist = abs(LSM6DS3TRC_GYRO_LPF_BW[row][0] - lpf_hz);
		for (int i = 1; i < 5; i++) {
			int d = abs(LSM6DS3TRC_GYRO_LPF_BW[row][i] - lpf_hz);
			if (d < best_dist) { best_dist = d; best = i; }
		}
	}
	if (best == 0) {
		rmwByteI2C(wire, IMUAddress, LSM6DS3_CTRL4_C, 0x02, 0x00);		// LPF1_SEL_G = 0
	} else {
		rmwByteI2C(wire, IMUAddress, LSM6DS3_CTRL6_C, 0x03, (uint8_t)(best - 1));	// FTYPE[1:0]
		rmwByteI2C(wire, IMUAddress, LSM6DS3_CTRL4_C, 0x02, 0x02);		// LPF1_SEL_G = 1
	}
	gyroLPFSetting = (uint8_t)best;
	currentGyroLPF = lpf_hz ? LSM6DS3TRC_GYRO_LPF_BW[row][best] : 0;
	return currentGyroLPF;
}
