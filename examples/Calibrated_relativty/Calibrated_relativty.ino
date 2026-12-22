#include "FastIMU.h"
#include "Madgwick.h"
#include "EEPROM.h"
#include <Wire.h>
#if defined(ARDUINO_ARCH_RP2040) // nRF52840 should also work, but has no EEPROM
  #define TinyUSB
  #include "Adafruit_TinyUSB.h"
#else
  #include "HID.h"
#endif
//This example is for use with the Relativty steamvr driver. it outputs a rotation quaternion over HID that the driver can interpret as HMD rotation.

#define IMU_ADDRESS 0x68    //Change to the address of the IMU
ICM20948 IMU;                //Change to the name of any supported IMU!

#define IMU_GEOMETRY 0		  //Change to your current IMU geomtery (check docs for a reference pic).

// Currently supported IMUS: MPU9255 MPU9250 MPU6886 MPU6500 MPU6050 ICM20689 ICM20690 ICM20948 BMI055 BMX055 BMI160 LSM6DS3 LSM6DSL QMI8658

#define FILTER_MAX_BETA 0.15
#define FILTER_MIN_BETA 0.015
#define FILTER_MAX_SPEED 175.f    //turn speed where beta reaches its maximum, in dps
#define FILTER_SMOOTHING 0.057f   //how long beta takes to follow the turn speed, in seconds

#define ODR 250     //highest sample rate, in hz. A Pro Micro can process a bit under 300
#define GYRO_LPF 100   //filter cutoffs, in hz. Lower is smoother, but adds delay
#define ACCEL_LPF 45

calData calib = { 0 };  //Calibration data
AccelData IMUAccel;    //Sensor data
GyroData IMUGyro;
MagData IMUMag;

GyroData GyroVel;   //smoothed angular velocity, used for the filter beta

Madgwick filter;
bool flag;

static const uint8_t _hidReportDescriptor[] PROGMEM = {

  0x06, 0x03, 0x00,         // USAGE_PAGE (vendor defined)
  0x09, 0x00,         // USAGE (Undefined)
  0xa1, 0x01,         // COLLECTION (Application)
  0x15, 0x00,         //   LOGICAL_MINIMUM (0)
  0x26, 0xff, 0x00,   //   LOGICAL_MAXIMUM (255)
  0x85, 0x01,         //   REPORT_ID (1)
  0x75, 0x08,         //   REPORT_SIZE (16)

  0x95, 0x3f,         //   REPORT_COUNT (1)

  0x09, 0x00,         //   USAGE (Undefined)
  0x81, 0x02,         //   INPUT (Data,Var,Abs) - to the host
  0xc0

};
float quat[4];

#ifdef TinyUSB
  Adafruit_USBD_HID TinyUSB_HID(_hidReportDescriptor, sizeof(_hidReportDescriptor), HID_ITF_PROTOCOL_NONE, 2, false);
#endif

//Sensors round up to the next rate they support, so this asks for less until they run at ODR or slower.
void setRates() {
  for (int odr = ODR; IMU.setAccelODR(odr) > ODR; odr -= 25);
  for (int odr = ODR; IMU.setGyroODR(odr) > ODR; odr -= 25);
  IMU.setMagODR(ODR);
  IMU.setAccelLPF(ACCEL_LPF);
  IMU.setGyroLPF(GYRO_LPF);
}

//Restarts the filter and settles it on the current orientation, with a high gain.
//Needed before use, and after any long pause without filter updates (like a calibration).
void warmUpFilter() {
  filter.begin(2.f);
  for (int i = 0; i < 1000; i++) {
    IMU.update();
    IMU.getAccel(&IMUAccel);
    IMU.getGyro(&IMUGyro);
    if (IMU.hasMagnetometer()) {
      IMU.getMag(&IMUMag);
      filter.update(IMUGyro.gyroX, IMUGyro.gyroY, IMUGyro.gyroZ, IMUAccel.accelX, IMUAccel.accelY, IMUAccel.accelZ, IMUMag.magX, IMUMag.magY, IMUMag.magZ);
    }
    else {
      filter.updateIMU(IMUGyro.gyroX, IMUGyro.gyroY, IMUGyro.gyroZ, IMUAccel.accelX, IMUAccel.accelY, IMUAccel.accelZ);
    }
  }
}

void setup() {
  Wire.begin();
  Wire.setClock(400000); //400khz clock

  int calStatus = 0;
  Serial.begin(9600);

  #ifdef TinyUSB
      TinyUSB_HID.begin();
      while( !TinyUSBDevice.mounted() ) delay(1);
  #else
      static HIDSubDescriptor node (_hidReportDescriptor, sizeof(_hidReportDescriptor));
      HID().AppendDescriptor(&node);
  #endif
  
  EEPROM.get(100, calStatus);
  if (calStatus == 99) {
    EEPROM.get(200, calib);
  }
  IMU.setIMUGeometry(IMU_GEOMETRY);
  int err = IMU.init(calib, IMU_ADDRESS);
  if (err != 0) {
    while(!Serial){
      ;
    }
    Serial.print("e:");
    Serial.println(err);
    while (true) {
      ;
    }
  }

  warmUpFilter();
  setRates();
}

void printVector(const char* name, const float* v) {
  Serial.println(name);
  for (int i = 0; i < 3; i++) Serial.println(v[i]);
}

void loop() {
  if (Serial.dtr()) {
    if (!flag) {
      Serial.println(F("Calibrate? (y/n)"));
    }
    flag = true;
    if (Serial.read() == 'y') {
      calib = { 0 };                    //this looks important
      IMU.init(calib, IMU_ADDRESS);
      Serial.println(F("Keep IMU still on a level surface."));
      delay(6000);
      IMU.calibrateAccelGyro(&calib);
      IMU.init(calib, IMU_ADDRESS);
      Serial.println(F("Done!"));
      if (IMU.hasMagnetometer()) {
        delay(1000);
        Serial.println(F("MagCal: Move IMU in figure 8 until done!"));
        delay(5000);
        IMU.calibrateMag(&calib);
        IMU.init(calib, IMU_ADDRESS);   //apply the new magnetometer calibration
      }
      Serial.println(F("Done!"));
      printVector("A", calib.accelBias);
      printVector("G", calib.gyroBias);
      if (IMU.hasMagnetometer()) {
        printVector("MB", calib.magBias);
        printVector("MS", calib.magScale);
      }
      Serial.println(F("Saved Calibration!"));
      EEPROM.put(200, calib);
      EEPROM.put(100, 99);
      delay(1000);
      setRates();
      warmUpFilter();
    }
  }
  static uint32_t lastAccelTs = 0;
  static uint32_t lastGyroTs  = 0;
  static uint32_t lastMagTs   = 0;

  IMU.update();
  IMU.getAccel(&IMUAccel);
  IMU.getGyro(&IMUGyro);

  bool newAccel = (IMUAccel.timestamp != lastAccelTs);
  bool newGyro  = (IMUGyro.timestamp  != lastGyroTs);

  if (newAccel && newGyro) {
    lastAccelTs = IMUAccel.timestamp;
    lastGyroTs  = IMUGyro.timestamp;

    float Av = GyroVel.gyroX * GyroVel.gyroX + GyroVel.gyroY * GyroVel.gyroY + GyroVel.gyroZ * GyroVel.gyroZ;
    Av /= FILTER_MAX_SPEED * FILTER_MAX_SPEED;
    if (Av > 1.f) Av = 1.f;
    filter.changeBeta(Av * (FILTER_MAX_BETA - FILTER_MIN_BETA) + FILTER_MIN_BETA);

    if (IMU.hasMagnetometer()) {
      IMU.getMag(&IMUMag);
      if (IMUMag.timestamp != lastMagTs) {
        lastMagTs = IMUMag.timestamp;
        filter.update(IMUGyro.gyroX, IMUGyro.gyroY, IMUGyro.gyroZ, IMUAccel.accelX, IMUAccel.accelY, IMUAccel.accelZ, IMUMag.magX, IMUMag.magY, IMUMag.magZ);
      } else {
        filter.updateIMU(IMUGyro.gyroX, IMUGyro.gyroY, IMUGyro.gyroZ, IMUAccel.accelX, IMUAccel.accelY, IMUAccel.accelZ);
      }
    } else {
      filter.updateIMU(IMUGyro.gyroX, IMUGyro.gyroY, IMUGyro.gyroZ, IMUAccel.accelX, IMUAccel.accelY, IMUAccel.accelZ);
    }

    //based on elapsed time, so it behaves the same at any update rate
    float follow = filter.delta_t / (FILTER_SMOOTHING + filter.delta_t);
    GyroVel.gyroX += (IMUGyro.gyroX - GyroVel.gyroX) * follow;
    GyroVel.gyroY += (IMUGyro.gyroY - GyroVel.gyroY) * follow;
    GyroVel.gyroZ += (IMUGyro.gyroZ - GyroVel.gyroZ) * follow;
  }

  quat[0] = filter.getQuatW();
  quat[1] = filter.getQuatY();
  quat[2] = filter.getQuatZ();
  quat[3] = filter.getQuatX();

  #ifdef TinyUSB
      void const * tmp;
      tmp = quat; 
      TinyUSB_HID.sendReport(1, tmp, 63);
  #else
      HID().SendReport(1, quat, 63);
  #endif
}