#include "FastIMU.h"
#include "HID.h"
#include "EEPROM.h"
#include <Wire.h>

//This example is for use with the HadesVR steamvr driver. it outputs the calibrated sensor data over HID, the driver turns it into HMD rotation.

#define IMU_ADDRESS 0x68    //Change to the address of the IMU
MPU6050 IMU;                //Change to the name of any supported IMU
#define IMU_GEOMETRY 0		//Change to your current IMU geometry (check docs for a reference pic).

#define ODR 500             //Highest sample rate, in hz. A Pro Micro can send about 500 packets per second
#define GYRO_LPF 100        //Filter cutoffs, in hz. Lower is smoother, but adds delay
#define ACCEL_LPF 45

// Currently supported IMUS: MPU9255 MPU9250 MPU6886 MPU6500 MPU6050 ICM20689 ICM20690 ICM20948 BMI055 BMX055 BMI160 LSM6DS3 LSM6DSL QMI8658

calData calib = { 0 };  //Calibration data
AccelData IMUAccel;    //Sensor data
GyroData IMUGyro;
MagData IMUMag;

struct __attribute__((packed)) HMDRAWPacket
{
  uint8_t  PacketID;

  int16_t AccX;
  int16_t AccY;
  int16_t AccZ;

  int16_t GyroX;
  int16_t GyroY;
  int16_t GyroZ;

  int16_t MagX;
  int16_t MagY;
  int16_t MagZ;

  uint16_t HMDData;

  //New in packet type 4, everything above is the same as in type 3.
  //Time of each sensor's last new sample in microseconds, it wraps around to 0 every ~71 minutes.
  uint32_t AccTimestamp;
  uint32_t GyroTimestamp;
  uint32_t MagTimestamp;

  uint8_t Padding[30];
};
static_assert(sizeof(HMDRAWPacket) == 63, "has to match the size of the HID report");
static HMDRAWPacket HMDRawData;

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

//Sensors round up to the next rate they support, so this asks for less until they run at ODR or slower.
//IMU.init() resets all of this, so it has to be called after it.
void setRates() {
  for (int odr = ODR; IMU.setAccelODR(odr) > ODR; odr -= 25);
  for (int odr = ODR; IMU.setGyroODR(odr) > ODR; odr -= 25);
  IMU.setMagODR(ODR);
  IMU.setAccelLPF(ACCEL_LPF);
  IMU.setGyroLPF(GYRO_LPF);
}

void setup() {
  Wire.begin();
  Wire.setClock(400000); //400khz clock

  int calStatus = 0;
  Serial.begin(9600);
  static HIDSubDescriptor node (_hidReportDescriptor, sizeof(_hidReportDescriptor));
  HID().AppendDescriptor(&node);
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
    Serial.print("Error initializing IMU! e:");
    Serial.println(err);
    while (true) {
      ;
    }
  }
  setRates();
  HMDRawData.PacketID = 4;    //raw sensor data with timestamps
}

//Values past what the packet can hold are capped, instead of wrapping around to the opposite sign.
int16_t toInt16(float value) {
  return (int16_t)constrain(value, -32768.f, 32767.f);
}

void loop() {
  if (Serial.dtr()) {
    if (!flag) {
      Serial.println("Serial monitor open, do you want to enter calibration mode? (y/n)");
    }
    flag = true;
    if (Serial.read() == 'y') {
      calib = { 0 };                    //this looks important
      IMU.init(calib, IMU_ADDRESS);
      Serial.println("Calibrating IMU... Keep headset still on a flat and level surface...");
      delay(10000);
      IMU.calibrateAccelGyro(&calib);
      IMU.init(calib, IMU_ADDRESS);
      Serial.println("Accelerometer and Gyroscope calibrated!");
      if (IMU.hasMagnetometer()) {
        delay(1000);
        Serial.println("Magnetometer calibration: move IMU in figure 8 pattern until done.");
        delay(5000);
        IMU.calibrateMag(&calib);
        IMU.init(calib, IMU_ADDRESS);   //apply the new magnetometer calibration
        Serial.println("Magnetic calibration done!");
      }
      setRates();
      Serial.println("IMU Calibration complete!");
      Serial.println("Accel biases X/Y/Z: ");
      Serial.print(calib.accelBias[0]);
      Serial.print(", ");
      Serial.print(calib.accelBias[1]);
      Serial.print(", ");
      Serial.println(calib.accelBias[2]);
      Serial.println("Gyro biases X/Y/Z: ");
      Serial.print(calib.gyroBias[0]);
      Serial.print(", ");
      Serial.print(calib.gyroBias[1]);
      Serial.print(", ");
      Serial.println(calib.gyroBias[2]);
      if (IMU.hasMagnetometer()) {
        Serial.println("Mag biases X/Y/Z: ");
        Serial.print(calib.magBias[0]);
        Serial.print(", ");
        Serial.print(calib.magBias[1]);
        Serial.print(", ");
        Serial.println(calib.magBias[2]);
        Serial.println("Mag Scale X/Y/Z: ");
        Serial.print(calib.magScale[0]);
        Serial.print(", ");
        Serial.print(calib.magScale[1]);
        Serial.print(", ");
        Serial.println(calib.magScale[2]);
      }
      Serial.println("Saving Calibration values to EEPROM!");
      EEPROM.put(200, calib);
      EEPROM.put(100, 99);
      delay(1000);
      Serial.println("You can now close the Serial monitor.");
      delay(5000);
    }
  }
  IMU.update();
  IMU.getAccel(&IMUAccel);
  IMU.getGyro(&IMUGyro);

  if (IMU.hasMagnetometer()) {
    IMU.getMag(&IMUMag);
    // Mag data is in uT;
    HMDRawData.MagX = toInt16(IMUMag.magX * 50);
    HMDRawData.MagY = toInt16(IMUMag.magY * 50);
    HMDRawData.MagZ = toInt16(IMUMag.magZ * 50);
  }
  else {
    IMUMag.magX = 0;
	IMUMag.magY = 0;
	IMUMag.magZ = 0;
  }
  
  HMDRawData.AccX = toInt16(IMUAccel.accelX * 2048);
  HMDRawData.AccY = toInt16(IMUAccel.accelY * 2048);
  HMDRawData.AccZ = toInt16(IMUAccel.accelZ * 2048);

  HMDRawData.GyroX = toInt16(IMUGyro.gyroX * 16);
  HMDRawData.GyroY = toInt16(IMUGyro.gyroY * 16);
  HMDRawData.GyroZ = toInt16(IMUGyro.gyroZ * 16);
	
  HMDRawData.AccTimestamp = IMUAccel.timestamp;
  HMDRawData.GyroTimestamp = IMUGyro.timestamp;
  HMDRawData.MagTimestamp = IMUMag.timestamp;   //stays at 0 without a magnetometer

  HID().SendReport(1, &HMDRawData, sizeof(HMDRawData));
}
