#include "F_ICM20948.hpp"

int ICM20948::init(calData cal, uint8_t address)
{
	IMUAddress = address;

	loadCalibration(calibration, cal);

	selectBank(0);
	if (readByteI2C(wire, IMUAddress, ICM20948_WHO_AM_I) != ICM20948_WHOAMI_DEFAULT_VALUE) {
		return -1;
	}

	// Reset
	writeByteI2C(wire, IMUAddress, ICM20948_PWR_MGMT_1, 0x80);
	delay(100);

	// Wake up
	writeByteI2C(wire, IMUAddress, ICM20948_PWR_MGMT_1, 0x01);
	writeByteI2C(wire, IMUAddress, ICM20948_PWR_MGMT_2, 0x00); // Enable accel and gyro
	delay(200);

	setGyroODR(1125);
	setGyroRange(2000);
	setGyroLPF(152);
	setAccelODR(1125);
	setAccelRange(16);
	setAccelLPF(111);
	// Enable I2C master
	writeByteI2C(wire, IMUAddress, ICM20948_USER_CTRL, 0x20);
	selectBank(3);
	writeByteI2C(wire, IMUAddress, ICM20948_I2C_MST_CTRL, 0x07);  // 345.6 kHz clock
	selectBank(0);
	delay(10);

	// Soft-reset AK09916
	writeAK(AK09916_CNTL3, 0x01);
	delay(100);

	bool found = false;
	for (int i = 0; i < 10 && !found; i++) {
		if (readAK(AK09916_WIA2) == 0x09) {
			found = true;
		} else {
			writeByteI2C(wire, IMUAddress, ICM20948_USER_CTRL, 0x02);  // I2C_MST_RST
			delay(10);
			writeByteI2C(wire, IMUAddress, ICM20948_USER_CTRL, 0x20);  // I2C_MST_EN
			delay(10);
		}
	}
	if (!found) return -2;

	// Configure SLV0 to automatically burst-read 9 bytes from AK09916 ST1 each cycle
	// (ST1 + HXL..HZH + TMPS + ST2 — reading ST2 clears AK09916's measurement buffer)
	selectBank(3);
	writeByteI2C(wire, IMUAddress, ICM20948_I2C_SLV0_ADDR, 0x80 | AK09916_ADDRESS);
	writeByteI2C(wire, IMUAddress, ICM20948_I2C_SLV0_REG,  AK09916_ST1);
	writeByteI2C(wire, IMUAddress, ICM20948_I2C_SLV0_CTRL, 0x89);  // EN + 9 bytes
	// Update EXT_SLV_SENS_DATA only once the whole burst has arrived, so a host read never sees half a sample
	writeByteI2C(wire, IMUAddress, ICM20948_I2C_MST_DELAY_CTRL, 0x80);  // DELAY_ES_SHADOW
	selectBank(0);
	delay(10);

	magInitialized = true;
	setMagODR(100);		// 100 Hz continuous, with the I2C master rate to match
	return 0;
}


void ICM20948::update()
{
	// DATA_RDY follows the gyro ODR only; the accel registers refresh at the accel's own rate. When the accel is
	// the faster one, also poll for its samples from 3/4 of an accel period after the last one.
	bool gyroReady = readByteI2C(wire, IMUAddress, ICM20948_DATA_RDY_STATUS) & 0x01;
	bool accelDue = accelDiv < gyroDiv && (uint32_t)(micros() - lastAccelSample) >= accelPeriodUs - accelPeriodUs / 4;
	if (!gyroReady && !accelDue) { return; }

	// Read 23 bytes: ACCEL(6) + GYRO(6) + TEMP(2) + EXT_SLV_SENS_DATA(9: ST1 + HXL..HZH + TMPS + ST2)
	// rawData[14] = AK09916 ST1 (bit 0 = DRDY), rawData[15..20] = HXL..HZH, rawData[22] = ST2 (bit 3 = HOFL)
	uint8_t rawData[23] = {0};
	readBytesI2C(wire, IMUAddress, ICM20948_ACCEL_XOUT_H, 23, &rawData[0]);

	uint32_t now = micros();
	if (gyroReady) gyro.timestamp = now;

	int16_t rawAccel[3], rawGyro[3], rawTemp;
	rawAccel[0] = ((int16_t)rawData[0]  << 8) | rawData[1];
	rawAccel[1] = ((int16_t)rawData[2]  << 8) | rawData[3];
	rawAccel[2] = ((int16_t)rawData[4]  << 8) | rawData[5];
	rawGyro[0]  = ((int16_t)rawData[6]  << 8) | rawData[7];
	rawGyro[1]  = ((int16_t)rawData[8]  << 8) | rawData[9];
	rawGyro[2]  = ((int16_t)rawData[10] << 8) | rawData[11];
	rawTemp     = ((int16_t)rawData[12] << 8) | rawData[13];

	// New accel sample: with equal dividers there is one per gyro sample, even when the value repeats (it does under
	// heavy filtering). Otherwise the registers must have changed, or 1.5 accel periods have passed (a repeated value).
	bool accelChanged = rawAccel[0] != prevRawAccel[0] || rawAccel[1] != prevRawAccel[1] || rawAccel[2] != prevRawAccel[2];
	bool accelNew = accelDiv == gyroDiv ? gyroReady
		: accelChanged || (uint32_t)(now - lastAccelSample) >= accelPeriodUs + accelPeriodUs / 2;
	if (accelChanged) {
		prevRawAccel[0] = rawAccel[0];
		prevRawAccel[1] = rawAccel[1];
		prevRawAccel[2] = rawAccel[2];
	}
	if (accelNew) {
		accel.timestamp = now;
		lastAccelSample = now;
	}

	temperature = (float)rawTemp / 333.87f + 21.0f;

	float ax = (float)rawAccel[0] * aRes - calibration.accelBias[0];
	float ay = (float)rawAccel[1] * aRes - calibration.accelBias[1];
	float az = (float)rawAccel[2] * aRes - calibration.accelBias[2];

	float gx = (float)rawGyro[0] * gRes - calibration.gyroBias[0];
	float gy = (float)rawGyro[1] * gRes - calibration.gyroBias[1];
	float gz = (float)rawGyro[2] * gRes - calibration.gyroBias[2];

	const int8_t* gm = GEO_MAP[geometryIndex];

	// Detect new AK09916 data by comparing raw bytes rather than ST1.DRDY. Overflowed samples (HOFL) are skipped.
	if (magInitialized && !(rawData[22] & 0x08)) {
		int16_t mc[3];
		mc[0] = (int16_t)((rawData[16] << 8) | rawData[15]);
		mc[1] = (int16_t)((rawData[18] << 8) | rawData[17]);
		mc[2] = (int16_t)((rawData[20] << 8) | rawData[19]);
		if (mc[0] != prevRawMag[0] || mc[1] != prevRawMag[1] || mc[2] != prevRawMag[2]) {
			prevRawMag[0] = mc[0]; prevRawMag[1] = mc[1]; prevRawMag[2] = mc[2];
			mag.timestamp = now;

			// AK09916 axes in the ICM20948 frame: x = mag X, y = -mag Y, z = -mag Z (checked against the gyro on hardware),
			// then apply geometry
			float mArr[3];
			mArr[0] = ((float)mc[0] * mRes - calibration.magBias[0]) * calibration.magScale[0];
			mArr[1] = -((float)mc[1] * mRes - calibration.magBias[1]) * calibration.magScale[1];
			mArr[2] = -((float)mc[2] * mRes - calibration.magBias[2]) * calibration.magScale[2];
			mag.magX = applyGeo(gm[0], mArr);
			mag.magY = applyGeo(gm[1], mArr);
			mag.magZ = applyGeo(gm[2], mArr);
		}
	}

	if (accelNew) {
		float aArr[3] = {ax, ay, az};
		accel.accelX = applyGeo(gm[0], aArr);
		accel.accelY = applyGeo(gm[1], aArr);
		accel.accelZ = applyGeo(gm[2], aArr);
	}
	if (gyroReady) {
		float gArr[3] = {gx, gy, gz};
		gyro.gyroX   = applyGeo(gm[0], gArr);
		gyro.gyroY   = applyGeo(gm[1], gArr);
		gyro.gyroZ   = applyGeo(gm[2], gArr);
	}
}

void ICM20948::getAccel(AccelData* out)
{
	memcpy(out, &accel, sizeof(accel));
}

void ICM20948::getGyro(GyroData* out)
{
	memcpy(out, &gyro, sizeof(gyro));
}

void ICM20948::getMag(MagData* out)
{
	memcpy(out, &mag, sizeof(mag));
}

int ICM20948::setAccelRange(int range)
{
	uint8_t fsSel;
	if (range == 16) {
		aRes = 16.f / 32768.f;
		fsSel = 0x03;
	}
	else if (range == 8) {
		aRes = 8.f / 32768.f;
		fsSel = 0x02;
	}
	else if (range == 4) {
		aRes = 4.f / 32768.f;
		fsSel = 0x01;
	}
	else if (range == 2) {
		aRes = 2.f / 32768.f;
		fsSel = 0x00;
	}
	else {
		return -1;
	}
	selectBank(2);
	rmwByteI2C(wire, IMUAddress, ICM20948_ACCEL_CONFIG, 0x06, fsSel << 1);
	selectBank(0);
	return 0;
}

int ICM20948::setGyroRange(int range)
{
	uint8_t fsSel;
	if (range == 2000) {
		gRes = 2000.f / 32768.f;
		fsSel = 0x03;
	}
	else if (range == 1000) {
		gRes = 1000.f / 32768.f;
		fsSel = 0x02;
	}
	else if (range == 500) {
		gRes = 500.f / 32768.f;
		fsSel = 0x01;
	}
	else if (range == 250) {
		gRes = 250.f / 32768.f;
		fsSel = 0x00;
	}
	else {
		return -1;
	}
	selectBank(2);
	rmwByteI2C(wire, IMUAddress, ICM20948_GYRO_CONFIG_1, 0x06, fsSel << 1);
	selectBank(0);
	return 0;
}

void ICM20948::calibrateAccelGyro(calData* cal)
{
	int32_t gyro_bias[3] = { 0, 0, 0 }, accel_bias[3] = { 0, 0, 0 };

	// Reset
	selectBank(0);
	writeByteI2C(wire, IMUAddress, ICM20948_PWR_MGMT_1, 0x80);
	delay(100);

	// Wake up
	writeByteI2C(wire, IMUAddress, ICM20948_PWR_MGMT_1, 0x01);
	writeByteI2C(wire, IMUAddress, ICM20948_PWR_MGMT_2, 0x00);
	delay(200);

	// 250 dps and 2g for maximum sensitivity
	setGyroODR(1125);
	setGyroRange(250);
	setGyroLPF(197);
	setAccelODR(1125);
	setAccelRange(2);
	setAccelLPF(246);
	delay(100);

	// Collect 1000 samples directly from output registers
	const int NUM_SAMPLES = 1000;
	uint8_t rawData[12];
	for (int ii = 0; ii < NUM_SAMPLES; ii++)
	{
		readBytesI2C(wire, IMUAddress, ICM20948_ACCEL_XOUT_H, 12, rawData);
		accel_bias[0] += (int16_t)((rawData[0]  << 8) | rawData[1]);
		accel_bias[1] += (int16_t)((rawData[2]  << 8) | rawData[3]);
		accel_bias[2] += (int16_t)((rawData[4]  << 8) | rawData[5]);
		gyro_bias[0]  += (int16_t)((rawData[6]  << 8) | rawData[7]);
		gyro_bias[1]  += (int16_t)((rawData[8]  << 8) | rawData[9]);
		gyro_bias[2]  += (int16_t)((rawData[10] << 8) | rawData[11]);
		delay(1);
	}
	accel_bias[0] /= NUM_SAMPLES;
	accel_bias[1] /= NUM_SAMPLES;
	accel_bias[2] /= NUM_SAMPLES;
	gyro_bias[0]  /= NUM_SAMPLES;
	gyro_bias[1]  /= NUM_SAMPLES;
	gyro_bias[2]  /= NUM_SAMPLES;

	// Remove gravity from the axis pointing up
	const int32_t accelsensitivity = 16384; // LSB/g at 2g
	switch (geometryIndex) {
	case 0: case 1: case 2: case 3:
		if (accel_bias[2] > 0L) accel_bias[2] -= accelsensitivity;
		else                     accel_bias[2] += accelsensitivity;
		break;
	case 4: case 6:
		if (accel_bias[0] > 0L) accel_bias[0] -= accelsensitivity;
		else                     accel_bias[0] += accelsensitivity;
		break;
	case 5: case 7:
		if (accel_bias[1] > 0L) accel_bias[1] -= accelsensitivity;
		else                     accel_bias[1] += accelsensitivity;
		break;
	}

	cal->accelBias[0] = (float)accel_bias[0] / 16384.f;
	cal->accelBias[1] = (float)accel_bias[1] / 16384.f;
	cal->accelBias[2] = (float)accel_bias[2] / 16384.f;
	cal->gyroBias[0]  = (float)gyro_bias[0]  / 131.f;
	cal->gyroBias[1]  = (float)gyro_bias[1]  / 131.f;
	cal->gyroBias[2]  = (float)gyro_bias[2]  / 131.f;
	cal->valid = true;
}

void ICM20948::calibrateMag(calData* cal)
{
	int32_t mag_bias[3] = { 0, 0, 0 }, mag_scale[3] = { 0, 0, 0 };
	int16_t mag_max[3] = { -32767, -32767, -32767 }, mag_min[3] = { 32767, 32767, 32767 }, mag_temp[3] = { 0, 0, 0 };

	// ~15 seconds at 100 Hz
	for (uint16_t ii = 0; ii < 1500; ii++) {
		uint8_t rawData[9] = {0};
		// SLV0 burst-reads the AK09916 starting at ST1, so EXT_SLV_SENS_DATA_00 holds ST1 and
		// HXL..HZH (little-endian) follow in 01..06 and ST2 in 08 -- the same layout update() uses.
		readBytesI2C(wire, IMUAddress, ICM20948_EXT_SLV_SENS_DATA_00, 9, rawData);
		mag_temp[0] = (int16_t)((rawData[2] << 8) | rawData[1]);
		mag_temp[1] = (int16_t)((rawData[4] << 8) | rawData[3]);
		mag_temp[2] = (int16_t)((rawData[6] << 8) | rawData[5]);
		for (int jj = 0; jj < 3 && !(rawData[8] & 0x08); jj++) {	// skip overflowed samples (ST2 HOFL)
			if (mag_temp[jj] > mag_max[jj]) mag_max[jj] = mag_temp[jj];
			if (mag_temp[jj] < mag_min[jj]) mag_min[jj] = mag_temp[jj];
		}
		delay(12);
	}

	mag_bias[0] = (mag_max[0] + mag_min[0]) / 2;
	mag_bias[1] = (mag_max[1] + mag_min[1]) / 2;
	mag_bias[2] = (mag_max[2] + mag_min[2]) / 2;

	cal->magBias[0] = (float)mag_bias[0] * mRes;
	cal->magBias[1] = (float)mag_bias[1] * mRes;
	cal->magBias[2] = (float)mag_bias[2] * mRes;

	mag_scale[0] = (mag_max[0] - mag_min[0]) / 2;
	mag_scale[1] = (mag_max[1] - mag_min[1]) / 2;
	mag_scale[2] = (mag_max[2] - mag_min[2]) / 2;

	float avg_rad = (mag_scale[0] + mag_scale[1] + mag_scale[2]) / 3.0f;

	cal->magScale[0] = avg_rad / (float)mag_scale[0];
	cal->magScale[1] = avg_rad / (float)mag_scale[1];
	cal->magScale[2] = avg_rad / (float)mag_scale[2];

	cal->valid = true;
}

// Gyro and accel both run from a 1125 Hz base (datasheet table 16; the GYRO_SMPLRT_DIV text says 1.1 kHz, but
// the chip gives the same rate as the accel for the same divider), so equal requests get equal dividers.
int ICM20948::setGyroODR(int odr_hz) {
	if (odr_hz <= 0) return -1;
	uint8_t div = (uint8_t)constrain(1125 / odr_hz - 1, 0, 255);
	selectBank(2);
	writeByteI2C(wire, IMUAddress, ICM20948_GYRO_SMPLRT_DIV, div);
	selectBank(0);
	gyroDiv = div;
	currentGyroODR = 1125 / ((int)div + 1);
	return currentGyroODR;
}

int ICM20948::setAccelODR(int odr_hz) {
	if (odr_hz <= 0) return -1;
	uint16_t div = (uint16_t)constrain(1125 / odr_hz - 1, 0, 2047);
	selectBank(2);
	writeByteI2C(wire, IMUAddress, ICM20948_ACCEL_SMPLRT_DIV_1, (uint8_t)(div >> 8));
	writeByteI2C(wire, IMUAddress, ICM20948_ACCEL_SMPLRT_DIV_2, (uint8_t)(div & 0xFF));
	selectBank(0);
	accelDiv = div;
	accelPeriodUs = ((uint32_t)div + 1) * 1000000UL / 1125;
	currentAccelODR = 1125 / ((int)div + 1);
	return currentAccelODR;
}

// AK09916 inside ICM20948 uses the same CNTL2 continuous mode codes as AK09918
static const int ICM20948_MAG_ODR_TABLE[] = {10, 20, 50, 100};
static const uint8_t ICM20948_MAG_ODR_MODE[] = {0x02, 0x04, 0x06, 0x08};

// DLPF settings with FCHOICE = 1 (datasheet tables 16 and 18). FCHOICE = 0 would bypass the DLPF but also run the
// sensor at 9 kHz (gyro) / 4.5 kHz (accel) regardless of the sample rate dividers, so "disabled" uses DLPFCFG 7,
// the widest setting that keeps setGyroODR / setAccelODR in effect.
static const int ICM20948_GYRO_LPF_TABLE[] = {6, 12, 24, 51, 120, 152, 197, 361};
static const uint8_t ICM20948_GYRO_LPF_CFG[] = {6, 5, 4, 3, 2, 1, 0, 7};
static const int ICM20948_ACCEL_LPF_TABLE[] = {6, 12, 24, 50, 111, 246, 473};
static const uint8_t ICM20948_ACCEL_LPF_CFG[] = {6, 5, 4, 3, 2, 1, 7};

int ICM20948::setGyroLPF(int lpf_hz) {
	if (lpf_hz == 0) {
		selectBank(2);
		rmwByteI2C(wire, IMUAddress, ICM20948_GYRO_CONFIG_1, 0x39, (7 << 3) | 0x01);	// DLPFCFG 7 (361 Hz), FCHOICE = 1
		selectBank(0);
		currentGyroLPF = 0;
		return 0;
	}
	int actual = nearestVal(ICM20948_GYRO_LPF_TABLE, 8, lpf_hz);
	int idx = 0;
	while (ICM20948_GYRO_LPF_TABLE[idx] != actual) idx++;
	selectBank(2);
	rmwByteI2C(wire, IMUAddress, ICM20948_GYRO_CONFIG_1, 0x39, (ICM20948_GYRO_LPF_CFG[idx] << 3) | 0x01);
	selectBank(0);
	currentGyroLPF = actual;
	return actual;
}

int ICM20948::setAccelLPF(int lpf_hz) {
	if (lpf_hz == 0) {
		selectBank(2);
		rmwByteI2C(wire, IMUAddress, ICM20948_ACCEL_CONFIG, 0x39, (7 << 3) | 0x01);	// DLPFCFG 7 (473 Hz), FCHOICE = 1
		selectBank(0);
		currentAccelLPF = 0;
		return 0;
	}
	int actual = nearestVal(ICM20948_ACCEL_LPF_TABLE, 7, lpf_hz);
	int idx = 0;
	while (ICM20948_ACCEL_LPF_TABLE[idx] != actual) idx++;
	selectBank(2);
	rmwByteI2C(wire, IMUAddress, ICM20948_ACCEL_CONFIG, 0x39, (ICM20948_ACCEL_LPF_CFG[idx] << 3) | 0x01);
	selectBank(0);
	currentAccelLPF = actual;
	return actual;
}

// I2C master rate (1.1 kHz / 2^n) for each mode: the slowest that still reads every sample. The master polls the
// AK09916 at this rate even while the gyro runs, and the AK09916 discards any measurement that finishes while it is
// being read; at the default 1.1 kHz that loses about a fifth of the samples.
static const uint8_t ICM20948_MAG_MST_ODR[] = {6, 5, 4, 3};	// 17.2, 34.4, 68.8, 137.5 Hz

int ICM20948::setMagODR(int odr_hz) {
	if (odr_hz <= 0) return -1;
	if (!magInitialized) return -1;
	int actual = nearestHigherODR(ICM20948_MAG_ODR_TABLE, 4, odr_hz);
	int idx = 0;
	while (ICM20948_MAG_ODR_TABLE[idx] != actual) idx++;
	// SLV4 transfers also run at the master rate: go full speed for the mode change
	selectBank(3);
	writeByteI2C(wire, IMUAddress, ICM20948_I2C_MST_ODR_CONFIG, 0);
	selectBank(0);
	writeAK(AK09916_CNTL2, 0x00); // power down before mode change
	delay(10);
	writeAK(AK09916_CNTL2, ICM20948_MAG_ODR_MODE[idx]);
	delay(10);
	selectBank(3);
	writeByteI2C(wire, IMUAddress, ICM20948_I2C_MST_ODR_CONFIG, ICM20948_MAG_MST_ODR[idx]);
	selectBank(0);
	currentMagODR = actual;
	return actual;
}

void ICM20948::writeAK(uint8_t reg, uint8_t val) {
	selectBank(3);
	writeByteI2C(wire, IMUAddress, ICM20948_I2C_SLV4_ADDR, AK09916_ADDRESS);
	writeByteI2C(wire, IMUAddress, ICM20948_I2C_SLV4_DO,   val);
	writeByteI2C(wire, IMUAddress, ICM20948_I2C_SLV4_REG,  reg);
	writeByteI2C(wire, IMUAddress, ICM20948_I2C_SLV4_CTRL, 0x80);
	uint32_t t = millis();
	while ((readByteI2C(wire, IMUAddress, ICM20948_I2C_SLV4_CTRL) & 0x80) && (millis() - t < 100)) {}
	selectBank(0);
}

uint8_t ICM20948::readAK(uint8_t reg) {
	selectBank(3);
	writeByteI2C(wire, IMUAddress, ICM20948_I2C_SLV4_ADDR, 0x80 | AK09916_ADDRESS);
	writeByteI2C(wire, IMUAddress, ICM20948_I2C_SLV4_REG,  reg);
	writeByteI2C(wire, IMUAddress, ICM20948_I2C_SLV4_CTRL, 0x80);
	uint32_t t = millis();
	while ((readByteI2C(wire, IMUAddress, ICM20948_I2C_SLV4_CTRL) & 0x80) && (millis() - t < 100)) {}
	uint8_t result = readByteI2C(wire, IMUAddress, ICM20948_I2C_SLV4_DI);
	selectBank(0);
	return result;
}
