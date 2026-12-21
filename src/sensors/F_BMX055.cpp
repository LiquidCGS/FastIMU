#include "F_BMX055.hpp"

int BMX055::init(calData cal, uint8_t address)
{
	//initialize address variable and calibration data.
	uint8_t magAddress;

	if (address == 0x18 || address == 0x68 || address == 0x10) {
		AccelAddress = 0x18;
		GyroAddress = 0x68;
		magAddress = 0x10;
	}
	else if (address == 0x19 || address == 0x69 || address == 0x13) {
		AccelAddress = 0x19;
		GyroAddress = 0x69;
		magAddress = 0x13;
	}
	else {
		return -1;
	}

	loadCalibration(calibration, cal);

	if (!(readByteI2C(wire, AccelAddress, BMX055_ACCD_CHIPID) == BMX055_ACCEL_ID)) {
		return -2;
	}
	if (!(readByteI2C(wire, GyroAddress, BMX055_GYR_CHIP_ID) == BMX055_GYRO_ID)) {
		return -3;
	}

	// Reset sensor.
	writeByteI2C(wire, AccelAddress, BMX055_BGW_SOFTRESET, 0xB6);
	writeByteI2C(wire, GyroAddress, BMX055_GYR_BGW_SOFTRESET, 0xB6);
	delay(100);

	// Set accelerometer range and ODR
	setAccelRange(16);
	setAccelODR(125);

	// Enter normal mode
	writeByteI2C(wire, AccelAddress, BMX055_PMU_LPW, 0x00);

	// Set Gyro range and ODR
	setGyroRange(2000);
	setGyroODR(400);
	setGyroLPF(47);

	// Enter normal mode
	writeByteI2C(wire, GyroAddress, BMX055_GYR_LPM1, 0x00);

	// Magnetometer: powered up from suspend (where its chip ID reads 0x00), checked, reset,
	// trim-loaded and started in normal mode at 30 Hz by the BMM150 driver.
	if (mag.init(cal, magAddress)) {
		return -4;
	}

	// Override BMM150's regular preset (9/15) with more repetitions for lower noise:
	// XY = 1 + 2*0x0E = 29, Z = 1 + 0x32 = 51. Max ODR with these is ~32 Hz, so 30 Hz still fits.
	writeByteI2C(wire, magAddress, BMX055_MAG_REP_CTRL_XY, 0x0E);
	writeByteI2C(wire, magAddress, BMX055_MAG_REP_CTRL_Z, 0x32);

	delay (100);
	return 0;
}

void BMX055::update()
{
	uint8_t rawDataAccel[7];
	uint8_t rawDataGyro[6];

	// Always burst-read LSB+MSB: reading an LSB on its own locks the matching MSB (shadowing)
	// until that MSB is read, which would tear the next sample.
	readBytesI2C(wire, AccelAddress, BMX055_ACCD_X_LSB, 7, &rawDataAccel[0]);
	readBytesI2C(wire, GyroAddress, BMX055_GYR_RATE_X_LSB, 6, &rawDataGyro[0]);
	uint32_t now = micros();

	const int8_t* gm = GEO_MAP[geometryIndex];

	// new_data_x (ACCD_X_LSB bit 0) is set when the accel registers were updated since the last read.
	if (rawDataAccel[0] & 0x01) {
		accel.timestamp = now;
		int16_t AccelCount[3];
		AccelCount[0] = (int16_t)((rawDataAccel[1] << 8) | (rawDataAccel[0] & 0xF0)) >> 4;
		AccelCount[1] = (int16_t)((rawDataAccel[3] << 8) | (rawDataAccel[2] & 0xF0)) >> 4;
		AccelCount[2] = (int16_t)((rawDataAccel[5] << 8) | (rawDataAccel[4] & 0xF0)) >> 4;
		temperature = (float)(int8_t)rawDataAccel[6] * 0.5f + 23.f;	// ACCD_TEMP: 8-bit two's complement, 0.5 K/LSB, 0x00 = 23 degC

		float aArr[3] = {
			AccelCount[0] * aRes - calibration.accelBias[0],
			AccelCount[1] * aRes - calibration.accelBias[1],
			AccelCount[2] * aRes - calibration.accelBias[2]
		};
		accel.accelX = applyGeo(gm[0], aArr);
		accel.accelY = applyGeo(gm[1], aArr);
		accel.accelZ = applyGeo(gm[2], aArr);
	}

	// The gyro's new-data status (GYR 0x0A data_int) self-clears 280-400 us after each sample,
	// too short to poll reliably, so a new gyro sample is detected by a change in the raw data.
	int16_t GyroCount[3];
	GyroCount[0] = (int16_t)((rawDataGyro[1] << 8) | rawDataGyro[0]);
	GyroCount[1] = (int16_t)((rawDataGyro[3] << 8) | rawDataGyro[2]);
	GyroCount[2] = (int16_t)((rawDataGyro[5] << 8) | rawDataGyro[4]);
	if (GyroCount[0] != prevRawGyro[0] || GyroCount[1] != prevRawGyro[1] || GyroCount[2] != prevRawGyro[2]) {
		prevRawGyro[0] = GyroCount[0];
		prevRawGyro[1] = GyroCount[1];
		prevRawGyro[2] = GyroCount[2];
		gyro.timestamp = now;

		float gArr[3] = {
			GyroCount[0] * gRes - calibration.gyroBias[0],
			GyroCount[1] * gRes - calibration.gyroBias[1],
			GyroCount[2] * gRes - calibration.gyroBias[2]
		};
		gyro.gyroX = applyGeo(gm[0], gArr);
		gyro.gyroY = applyGeo(gm[1], gArr);
		gyro.gyroZ = applyGeo(gm[2], gArr);
	}

	// The BMM150 driver gives (raw x, -raw y, -raw z). In this package the die sits turned: accel x = -raw y,
	// accel y = raw x, accel z = raw z (BMX055 datasheet, figure 41).
	mag.update();
	MagData m;
	mag.getMag(&m);
	if (m.timestamp != magData.timestamp) {
		float mArr[3] = { m.magY, m.magX, -m.magZ };
		magData.magX = applyGeo(gm[0], mArr);
		magData.magY = applyGeo(gm[1], mArr);
		magData.magZ = applyGeo(gm[2], mArr);
		magData.timestamp = m.timestamp;
	}
}

void BMX055::getAccel(AccelData* out) 
{
	memcpy(out, &accel, sizeof(accel));
}
void BMX055::getGyro(GyroData* out) 
{
	memcpy(out, &gyro, sizeof(gyro));
}
void BMX055::getMag(MagData* out)
{
	memcpy(out, &magData, sizeof(magData));
}

int BMX055::setAccelRange(int range) {
	uint8_t c;
	if (range == 16) {
		aRes = 16.f / 2048.f;			//ares value for full range (16g) readings
		c = 0b1100;
	}
	else if (range == 8) {
		aRes = 8.f / 2048.f;			//ares value for range (8g) readings
		c = 0b1000;
	}
	else if (range == 4) {
		aRes = 4.f / 2048.f;			//ares value for range (4g) readings
		c = 0b0101;
	}
	else if (range == 2) {
		aRes = 2.f / 2048.f;			//ares value for range (2g) readings
		c = 0b0011;
	}
	else {
		return -1;
	}
	rmwByteI2C(wire, AccelAddress, BMX055_PMU_RANGE, 0b00001111, c); // Write new BMI055_PMU_RANGE register value
	return 0;
}

int BMX055::setGyroRange(int range) {
	uint8_t c;
	if (range == 2000) {
		gRes = 2000.f / 32768.f;			//ares value for full range (2000dps) readings
		c = 0b000;
	}
	else if (range == 1000) {
		gRes = 1000.f / 32768.f;			//ares value for range (1000dps) readings
		c = 0b001;
	}
	else if (range == 500) {
		gRes = 500.f / 32768.f;			//ares value for range (500dps) readings
		c = 0b010;
	}
	else if (range == 250) {
		gRes = 250.f / 32768.f;			//ares value for range (250dps) readings
		c = 0b011;
	}
	else if (range == 125) {
		gRes = 125.f / 32768.f;			//ares value for range (125dps) readings
		c = 0b100;
	}
	else {
		return -1;
	}
	rmwByteI2C(wire, GyroAddress, BMX055_GYR_RANGE, 0b00000111, c); // Write new BMX055_GYR_RANGE register value
	return 0;
}

void BMX055::calibrateAccelGyro(calData* cal) 
{
	uint8_t data[12]; // data array to hold accelerometer and gyro x, y, z, data
	uint16_t packet_count = 64; // How many sets of full gyro and accelerometer data for averaging;
	float gyro_bias[3] = { 0, 0, 0 }, accel_bias[3] = { 0, 0, 0 };

	float  gyrosensitivity = 125.f / 32768.f;			//gres value for full range (2000dps) readings (16 bit)
	float  accelsensitivity = 2.f / 2048.f;				//ares value for full range (16g) readings (12 bit)

	// Reset sensor.
	writeByteI2C(wire, AccelAddress, BMX055_BGW_SOFTRESET, 0xB6);
	writeByteI2C(wire, GyroAddress, BMX055_GYR_BGW_SOFTRESET, 0xB6);
	delay(100);
	// Set accelerometer range and ODR
	setAccelRange(2);
	setAccelODR(250);
	// Enter normal mode
	writeByteI2C(wire, AccelAddress, BMX055_PMU_LPW, 0x00);
	// Set Gyro range and ODR
	setGyroRange(125);
	setGyroODR(400);
	setGyroLPF(47);
	// Enter normal mode
	writeByteI2C(wire, GyroAddress, BMX055_GYR_LPM1, 0x00);
	delay(10);

	for (int i = 0; i < packet_count; i++)
	{
		int16_t accel_temp[3] = { 0, 0, 0 }, gyro_temp[3] = { 0, 0, 0 };

		readBytesI2C(wire, AccelAddress, BMX055_ACCD_X_LSB, 6, &data[0]);       // Read the 7 raw accelerometer data registers into data array
		readBytesI2C(wire, GyroAddress, BMX055_GYR_RATE_X_LSB, 6, &data[6]);   // Read the 6 raw gyroscope data registers into data array

		accel_temp[0] = (int16_t)((data[1] << 8) | (data[0] & 0xF0)) >> 4;  // Form signed 16-bit integer for each sample
		accel_temp[1] = (int16_t)((data[3] << 8) | (data[2] & 0xF0)) >> 4;
		accel_temp[2] = (int16_t)((data[5] << 8) | (data[4] & 0xF0)) >> 4;

		gyro_temp[0] = (data[7] << 8) | (data[6]);
		gyro_temp[1] = (data[9] << 8) | (data[8]);
		gyro_temp[2] = (data[11] << 8) | (data[10]);


		accel_bias[0] += accel_temp[0] * accelsensitivity; // Sum individual signed 16-bit biases to get accumulated biases
		accel_bias[1] += accel_temp[1] * accelsensitivity;
		accel_bias[2] += accel_temp[2] * accelsensitivity;

		gyro_bias[0] += gyro_temp[0] * gyrosensitivity;
		gyro_bias[1] += gyro_temp[1] * gyrosensitivity;
		gyro_bias[2] += gyro_temp[2] * gyrosensitivity;

		delay(20);
	}

	accel_bias[0] /= packet_count; // Normalize sums to get average count biases
	accel_bias[1] /= packet_count;
	accel_bias[2] /= packet_count;

	gyro_bias[0] /= packet_count;
	gyro_bias[1] /= packet_count;
	gyro_bias[2] /= packet_count;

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
		if (accel_bias[0] > 0.f) {
			accel_bias[0] -= 1.f; // Remove gravity from the z-axis accelerometer bias calculation
		}
		else {
			accel_bias[0] += 1.f;
		}
		break;
	case 5:
	case 7:
		if (accel_bias[1] > 0.f) {
			accel_bias[1] -= 1.f; // Remove gravity from the z-axis accelerometer bias calculation
		}
		else {
			accel_bias[1] += 1.f;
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

void BMX055::calibrateMag(calData* cal)
{
	mag.calibrateMag(cal);	// BMM150 routine: trim-compensated readings, biases in uT
}

// Accel ODR = 2 * bandwidth. PMU_BW values 0x08-0x0F give BW 7.81-1000 Hz.
static const int BMX055_ACCEL_ODR_TABLE[] = {15, 31, 62, 125, 250, 500, 1000, 2000};
static const uint8_t BMX055_ACCEL_BW_REG[] = {0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F};

// Gyro: distinct ODR values with highest available bandwidth for each (datasheet GYR 0x10 table).
// 0x07 = 100 Hz/32 Hz BW, 0x06 = 200 Hz/64 Hz, 0x03 = 400 Hz/47 Hz, 0x02 = 1000 Hz/116 Hz.
static const int BMX055_GYRO_ODR_TABLE[] = {100, 200, 400, 1000};
static const uint8_t BMX055_GYRO_BW_REG[] = {0x07, 0x06, 0x03, 0x02};

int BMX055::setAccelODR(int odr_hz) {
	if (odr_hz <= 0) return -1;
	int actual = nearestHigherODR(BMX055_ACCEL_ODR_TABLE, 8, odr_hz);
	int idx = 0;
	while (BMX055_ACCEL_ODR_TABLE[idx] != actual) idx++;
	rmwByteI2C(wire, AccelAddress, BMX055_PMU_BW, 0b00011111, BMX055_ACCEL_BW_REG[idx]);
	currentAccelODR = actual;
	return actual;
}

static const int BMX055_GYRO_BW_ODR[]  = {2000, 2000, 1000,  400, 200, 100, 200, 100};
static const int BMX055_GYRO_BW_HZ[]   = { 523,  230,  116,   47,  23,  12,  64,  32};
static const uint8_t BMX055_GYRO_BW_REG2[] = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07};

int BMX055::setGyroODR(int odr_hz) {
	if (odr_hz <= 0) return -1;
	int actual = nearestHigherODR(BMX055_GYRO_ODR_TABLE, 4, odr_hz);
	int idx = 0;
	while (BMX055_GYRO_ODR_TABLE[idx] != actual) idx++;
	rmwByteI2C(wire, GyroAddress, BMX055_GYR_BW, 0b00001111, BMX055_GYRO_BW_REG[idx]);
	currentGyroODR = actual;
	if (currentGyroLPF) currentGyroLPF = BMX055_GYRO_BW_HZ[BMX055_GYRO_BW_REG[idx]];	// the register just written also selects this bandwidth (the widest at this ODR)
	return actual;
}

int BMX055::setGyroLPF(int lpf_hz) {
	int best_bw = -1;
	uint8_t best_reg = 0;
	int best_score = 0x7FFFFFFF;
	for (int i = 0; i < 8; i++) {
		if (BMX055_GYRO_BW_ODR[i] != currentGyroODR) continue;
		int d = (lpf_hz == 0) ? -BMX055_GYRO_BW_HZ[i] : abs(BMX055_GYRO_BW_HZ[i] - lpf_hz);
		if (best_bw < 0 || d < best_score) { best_score = d; best_bw = BMX055_GYRO_BW_HZ[i]; best_reg = BMX055_GYRO_BW_REG2[i]; }
	}
	if (best_bw < 0) return -1;
	rmwByteI2C(wire, GyroAddress, BMX055_GYR_BW, 0x0F, best_reg);
	currentGyroLPF = (lpf_hz == 0) ? 0 : best_bw;
	return currentGyroLPF;
}
