#include "F_QMI8658.hpp"

//Original code: https://github.com/hideakitai/MPU9250/blob/master/MPU9250.h

int QMI8658::init(calData cal, uint8_t address)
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

	if (!(readByteI2C(wire, IMUAddress, QMI8658_WHO_AM_I) == QMI8658_WHO_AM_I_DEFAULT_VALUE)) {
		return -1;
	}
	isQMI8658A = readByteI2C(wire, IMUAddress, QMI8658_REVISION_ID) == QMI8658A_REVISION_ID;

	// reset device
	writeByteI2C(wire, IMUAddress, QMI8658_RESET, 0xFF);	    // Toggle softreset
	delay(100);										// wait for reset
	
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL1, 0x40);		// Enable auto increment

	setAccelODR(500);
	setAccelRange(16);
	setGyroODR(500);
	setGyroRange(2000);
	setAccelLPF(70);
	setGyroLPF(70);

	if (isQMI8658A) runCOD();	// gyro X/Y gain calibration; the soft reset above dropped the last one
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, 0x03);	    // Start up accelerometer and gyro, disable sync
	delay(100);								    	//wait until they're done starting up...

	return 0;
}

// A sample is new if its ready flag was seen or its data changed. If its flag still turns up on the next read
// with the data unchanged, it is the sample already counted from the change, not a second one. A read can also
// straddle a sample (some axes old, some new), so the next read changes again with no new sample behind it;
// samples cannot come faster than the ODR, so a change within half a sample period of the last one is ignored.
static bool isNewSample(bool ready, const int16_t* raw, int16_t* last, bool& countedByChange,
                        uint32_t& lastNew, uint32_t now, int odr) {
	bool changed = raw[0] != last[0] || raw[1] != last[1] || raw[2] != last[2];
	last[0] = raw[0]; last[1] = raw[1]; last[2] = raw[2];
	bool fresh = changed || (ready && !countedByChange);
	countedByChange = changed && !ready;
	if (fresh && (uint32_t)(now - lastNew) < 500000UL / (uint32_t)odr) fresh = false;
	if (fresh) lastNew = now;
	return fresh;
}

void QMI8658::update() {
	uint8_t status = readByteI2C(wire, IMUAddress, QMI8658_STATUS0);
	bool accelReady = status & 0x01;
	bool gyroReady  = status & 0x02;
	if (!accelReady && !gyroReady) return;

	int16_t IMUCount[6];                                          // used to read all 16 bytes at once from the accel/gyro

	// STATUS0 is not a sticky "unread data" flag on this chip: reading it clears both bits, and a slower
	// sensor's bit is overwritten at the faster sensor's next sample (on the bench, a 56 Hz accel showed its
	// flag for only 21 samples/s next to a 4000 Hz gyro). So both sensors are read whenever either flag is set,
	// and a sensor's sample also counts as new when its data changed: see isNewSample().
	uint8_t rawData[12];
	readBytesI2C(wire, IMUAddress, QMI8658_AX_L, 12, &rawData[0]);

	IMUCount[0] = ((int16_t)rawData[1] << 8) | rawData[0];		  // Turn the MSB and LSB into a signed 16-bit value
	IMUCount[1] = ((int16_t)rawData[3] << 8) | rawData[2];
	IMUCount[2] = ((int16_t)rawData[5] << 8) | rawData[4];
	IMUCount[3] = ((int16_t)rawData[7] << 8) | rawData[6];
	IMUCount[4] = ((int16_t)rawData[9] << 8) | rawData[8];
	IMUCount[5] = ((int16_t)rawData[11] << 8) | rawData[10];

	uint32_t now = micros();
	if (isNewSample(accelReady, &IMUCount[0], prevRawAccel, accelCountedByChange, lastNewAccel, now, currentAccelODR)) accel.timestamp = now;
	if (isNewSample(gyroReady, &IMUCount[3], prevRawGyro, gyroCountedByChange, lastNewGyro, now, currentGyroODR))     gyro.timestamp  = now;

	float ax, ay, az, gx, gy, gz;

	// Calculate the accel value into actual g's per second
	ax = (float)IMUCount[0] * aRes - calibration.accelBias[0];
	ay = (float)IMUCount[1] * aRes - calibration.accelBias[1];
	az = (float)IMUCount[2] * aRes - calibration.accelBias[2];

	// Calculate the gyro value into actual degrees per second
	gx = (float)IMUCount[3] * gRes - calibration.gyroBias[0];
	gy = (float)IMUCount[4] * gRes - calibration.gyroBias[1];
	gz = (float)IMUCount[5] * gRes - calibration.gyroBias[2];

	float aArr[3] = {ax, ay, az};
	float gArr[3] = {gx, gy, gz};
	const int8_t* gm = GEO_MAP[geometryIndex];
	accel.accelX = applyGeo(gm[0], aArr);
	accel.accelY = applyGeo(gm[1], aArr);
	accel.accelZ = applyGeo(gm[2], aArr);
	gyro.gyroX   = applyGeo(gm[0], gArr);
	gyro.gyroY   = applyGeo(gm[1], gArr);
	gyro.gyroZ   = applyGeo(gm[2], gArr);

	uint8_t buf[2];
	readBytesI2C(wire, IMUAddress, QMI8658_TEMP_L, 2, &buf[0]);
	int16_t rawTemp = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);	// signed, 256 LSB/degC
	temperature = (float)rawTemp / 256.f;
}

void QMI8658::getAccel(AccelData* out)
{
	memcpy(out, &accel, sizeof(accel));
}
void QMI8658::getGyro(GyroData* out)
{
	memcpy(out, &gyro, sizeof(gyro));
}

int QMI8658::setAccelRange(int range) {
	uint8_t c;
	if (range == 16) {
		aRes = 16.f / 32768.f;
		c = 0x30;  // aFS = 011 at bits[6:4]
	}
	else if (range == 8) {
		aRes = 8.f / 32768.f;
		c = 0x20;  // aFS = 010 at bits[6:4]
	}
	else if (range == 4) {
		aRes = 4.f / 32768.f;
		c = 0x10;  // aFS = 001 at bits[6:4]
	}
	else if (range == 2) {
		aRes = 2.f / 32768.f;
		c = 0x00;  // aFS = 000 at bits[6:4]
	}
	else {
		return -1;
	}
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, 0x00);
	rmwByteI2C(wire, IMUAddress, QMI8658_CTRL2, 0x70, c);
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, 0x03);
	return 0;
}

int QMI8658::setGyroRange(int range) {
	uint8_t c;
	if (range == 2048 || range == 2000) {
		gRes = 2048.f / 32768.f;
		c = 0x70;  // gFS = 111 at bits[6:4]
	}
	else if (range == 1024 || range == 1000) {
		gRes = 1024.f / 32768.f;
		c = 0x60;  // gFS = 110 at bits[6:4]
	}
	else if (range == 512 || range == 500) {
		gRes = 512.f / 32768.f;
		c = 0x50;  // gFS = 101 at bits[6:4]
	}
	else if (range == 256 || range == 250){
		gRes = 256.f / 32768.f;
		c = 0x40;  // gFS = 100 at bits[6:4]
	}
	else if (range == 128 || range == 125){
		gRes = 128.f / 32768.f;
		c = 0x30;  // gFS = 011 at bits[6:4]
	}
	else {
		return -1;
	}
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, 0x00);
	rmwByteI2C(wire, IMUAddress, QMI8658_CTRL3, 0x70, c);
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, 0x03);
	return 0;
}

void QMI8658::calibrateAccelGyro(calData* cal)
{
	uint8_t data[12];
	uint16_t packet_count = 256; // How many sets of full gyro and accelerometer data for averaging;
	float gyro_bias[3] = { 0, 0, 0 }, accel_bias[3] = { 0, 0, 0 };

	float  gyrosensitivity = 128.f / 32768.f;			
	float  accelsensitivity = 2.f / 32768.f;

	// reset device
	writeByteI2C(wire, IMUAddress, QMI8658_RESET, 0xFF);	    // Toggle softreset
	delay(100);										// wait for reset
	
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL1, 0x40);		// Enable auto increment

	setAccelODR(500);
	setAccelRange(2);
	setGyroODR(500);
	setGyroRange(128);
	setAccelLPF(70);
	setGyroLPF(70);

	if (isQMI8658A) runCOD();	// gyro X/Y gain calibration; the soft reset above dropped the last one
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, 0x03);	    // Start up accelerometer and gyro, disable sync
	delay(100);								    	//wait until they're done starting up...

	for (int i = 0; i < packet_count; i++)
	{
		int16_t accel_temp[3] = { 0, 0, 0 }, gyro_temp[3] = { 0, 0, 0 };

		readBytesI2C(wire, IMUAddress, QMI8658_AX_L, 12, &data[0]);    // Read the 12 raw data registers into data array

		accel_temp[0] = ((int16_t)data[1] << 8) | data[0];		  // Turn the MSB and LSB into a signed 16-bit value
		accel_temp[1] = ((int16_t)data[3] << 8) | data[2];
		accel_temp[2] = ((int16_t)data[5] << 8) | data[4];

		gyro_temp[0] = ((int16_t)data[7] << 8) | data[6];
		gyro_temp[1] = ((int16_t)data[9] << 8) | data[8];
		gyro_temp[2] = ((int16_t)data[11] << 8) | data[10];


		accel_bias[0] += accel_temp[0]; // Sum individual signed 16-bit biases to get accumulated biases
		accel_bias[1] += accel_temp[1];
		accel_bias[2] += accel_temp[2];
		
		gyro_bias[0] += gyro_temp[0];
		gyro_bias[1] += gyro_temp[1];
		gyro_bias[2] += gyro_temp[2];
		delay(20);
	}
	
	accel_bias[0] /= packet_count; // Normalize sums to get average count biases
	accel_bias[1] /= packet_count;
	accel_bias[2] /= packet_count;

	accel_bias[0] *= accelsensitivity;
	accel_bias[1] *= accelsensitivity;
	accel_bias[2] *= accelsensitivity;

	gyro_bias[0] /= packet_count;
	gyro_bias[1] /= packet_count;
	gyro_bias[2] /= packet_count;
	
	gyro_bias[0] *= gyrosensitivity;
	gyro_bias[1] *= gyrosensitivity;
	gyro_bias[2] *= gyrosensitivity;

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

// QMI8658 ODR encoding: lower code = higher rate (0x00=8000Hz … 0x07=62Hz).
static const int QMI8658_ODR_TABLE[] = {62, 125, 250, 500, 1000, 2000, 4000, 8000};
static const uint8_t QMI8658_ODR_REG[] = {0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x00};
// QMI8658A datasheet: with accel and gyro both on (the driver always runs both) the real rates are 0.8968x the
// nominal ones (7174.4, 3587.2, 1793.6, 896.8, 448.4, 224.2, 112.1, 56.05 Hz). The setters keep choosing by nominal
// rate but report the real one.
static const int QMI8658A_ODR_REAL[] = {56, 112, 224, 448, 897, 1794, 3587, 7174};

// CTRL5: gLPF_MODE bits 6:5, gLPF_EN bit 4, aLPF_MODE bits 2:1, aLPF_EN bit 0.
// LPF mode 00/01/10/11 = 2.62% / 3.59% / 5.32% / 14.0% of ODR (same for accel and gyro).
static const float QMI8658_LPF_FACTORS[] = {0.0262f, 0.0359f, 0.0532f, 0.140f};

int QMI8658::setAccelODR(int odr_hz) {
	if (odr_hz <= 0) return -1;
	int actual = nearestHigherODR(QMI8658_ODR_TABLE, 8, odr_hz);
	int idx = 0;
	while (QMI8658_ODR_TABLE[idx] != actual) idx++;
	uint8_t ctrl7 = readByteI2C(wire, IMUAddress, QMI8658_CTRL7);
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, 0x00);
	rmwByteI2C(wire, IMUAddress, QMI8658_CTRL2, 0x0F, QMI8658_ODR_REG[idx]);
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, ctrl7);
	currentAccelODR = isQMI8658A ? QMI8658A_ODR_REAL[idx] : actual;
	if (currentAccelLPF) currentAccelLPF = (int)(QMI8658_LPF_FACTORS[(readByteI2C(wire, IMUAddress, QMI8658_CTRL5) >> 1) & 0x03] * currentAccelODR);	// same filter mode, new cutoff
	return currentAccelODR;
}

int QMI8658::setGyroODR(int odr_hz) {
	if (odr_hz <= 0) return -1;
	int actual = nearestHigherODR(QMI8658_ODR_TABLE, 8, odr_hz);
	int idx = 0;
	while (QMI8658_ODR_TABLE[idx] != actual) idx++;
	uint8_t ctrl7 = readByteI2C(wire, IMUAddress, QMI8658_CTRL7);
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, 0x00);
	rmwByteI2C(wire, IMUAddress, QMI8658_CTRL3, 0x0F, QMI8658_ODR_REG[idx]);
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, ctrl7);
	currentGyroODR = isQMI8658A ? QMI8658A_ODR_REAL[idx] : actual;
	if (currentGyroLPF) currentGyroLPF = (int)(QMI8658_LPF_FACTORS[(readByteI2C(wire, IMUAddress, QMI8658_CTRL5) >> 5) & 0x03] * currentGyroODR);	// same filter mode, new cutoff
	return currentGyroODR;
}

static int QMI8658_nearestLPFMode(int odr_hz, int lpf_hz, int* bw_out) {
	int best_idx = 0;
	int best_bw = (int)(QMI8658_LPF_FACTORS[0] * odr_hz);
	int best_dist = abs(best_bw - lpf_hz);
	for (int i = 1; i < 4; i++) {
		int bw = (int)(QMI8658_LPF_FACTORS[i] * odr_hz);
		int d = abs(bw - lpf_hz);
		if (d < best_dist) { best_dist = d; best_bw = bw; best_idx = i; }
	}
	*bw_out = best_bw;
	return best_idx;
}

int QMI8658::setAccelLPF(int lpf_hz) {
	uint8_t ctrl7 = readByteI2C(wire, IMUAddress, QMI8658_CTRL7);
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, 0x00);
	if (lpf_hz == 0) {
		rmwByteI2C(wire, IMUAddress, QMI8658_CTRL5, 0x07, 0x00);
		writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, ctrl7);
		currentAccelLPF = 0;
		return 0;
	}
	int bw;
	int mode = QMI8658_nearestLPFMode(currentAccelODR, lpf_hz, &bw);
	rmwByteI2C(wire, IMUAddress, QMI8658_CTRL5, 0x07, ((uint8_t)mode << 1) | 0x01);
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, ctrl7);
	currentAccelLPF = bw;
	return bw;
}

int QMI8658::setGyroLPF(int lpf_hz) {
	uint8_t ctrl7 = readByteI2C(wire, IMUAddress, QMI8658_CTRL7);
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, 0x00);
	if (lpf_hz == 0) {
		rmwByteI2C(wire, IMUAddress, QMI8658_CTRL5, 0x70, 0x00);
		writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, ctrl7);
		currentGyroLPF = 0;
		return 0;
	}
	int bw;
	int mode = QMI8658_nearestLPFMode(currentGyroODR, lpf_hz, &bw);
	rmwByteI2C(wire, IMUAddress, QMI8658_CTRL5, 0x70, ((uint8_t)mode << 5) | 0x10);
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, ctrl7);
	currentGyroLPF = bw;
	return bw;
}

// Calibration-On-Demand (QMI8658A datasheet section 14): recalibrates the gyro X and Y gain. The sensors must be
// off and the device still; it takes about 1.5 s. A soft or power-on reset drops the result, and on failure the
// chip keeps its default gains. Returns COD_STATUS (0 = success, other bits = failure reasons) or -1 on timeout.
int QMI8658::runCOD() {
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL7, 0x00);
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL9, QMI8658_CTRL_CMD_ON_DEMAND_CALIBRATION);
	uint32_t t0 = millis();
	while (!(readByteI2C(wire, IMUAddress, QMI8658_STATUSINT) & 0x80)) {	// CTRL9 CmdDone
		if (millis() - t0 > 3000) { writeByteI2C(wire, IMUAddress, QMI8658_CTRL9, QMI8658_CTRL_CMD_ACK); return -1; }
		delay(10);
	}
	writeByteI2C(wire, IMUAddress, QMI8658_CTRL9, QMI8658_CTRL_CMD_ACK);
	t0 = millis();
	while ((readByteI2C(wire, IMUAddress, QMI8658_STATUSINT) & 0x80) && millis() - t0 < 100) {}
	return readByteI2C(wire, IMUAddress, QMI8658_COD_STATUS);
}
