#include <Wire.h>

#define ICM_ADDR 0x68

#define REG_BANK_SEL 0x7F
#define PWR_MGMT_1 0x06
#define ACCEL_XOUT_H 0x2D
#define GYRO_XOUT_H 0x33

const int SDA_PIN = 8;
const int SCL_PIN = 9;

// Use only in testing 
float roll_acc = 0.0f;
float roll_gyro = 0.0f;
unsigned long prev_time_us = 0;
bool first_run = true;

// Структура што чува состојба за една оска
struct KalmanFilter {
  float angle = 0.0f; // Тековен проценет агол
  float bias  = 0.0f; // Тековно проценето отстапување (дрифт) на жироскопот
  float P[2][2] = {{0.0f, 0.0f}, {0.0f, 0.0f}}; // Матрица на несигурност

  // Параметри за подесување
  float Q_angle   = 0.001f;
  float Q_bias    = 0.003f;
  float R_measure = 0.03f;

  float update(float accAngle, float gyroRate, float dt) {
    // 1. PREDICT (Предвидување со жироскоп)
    angle += (gyroRate - bias) * dt;

    P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
    P[0][1] -= dt * P[1][1];
    P[1][0] -= dt * P[1][1];
    P[1][1] += Q_bias * dt;

    // 2. UPDATE (Корекција со акцелерометар)
    float S  = P[0][0] + R_measure;
    float K0 = P[0][0] / S;
    float K1 = P[1][0] / S;

    float diff = accAngle - angle;

    angle += K0 * diff;
    bias  += K1 * diff;

    float P00_temp = P[0][0];
    float P01_temp = P[0][1];
    P[0][0] -= K0 * P00_temp;
    P[0][1] -= K0 * P01_temp;
    P[1][0] -= K1 * P00_temp;
    P[1][1] -= K1 * P01_temp;

    return angle;
  }
};

KalmanFilter kalmanRoll;
KalmanFilter kalmanPitch;

void writeToReg(uint8_t bank, uint8_t reg, uint8_t val)
{
  Wire.beginTransmission(ICM_ADDR);
  Wire.write(REG_BANK_SEL);
  Wire.write(bank << 4);
  Wire.endTransmission();

  Wire.beginTransmission(ICM_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

void read_accel_data(int16_t &accel_xout, int16_t &accel_yout, int16_t &accel_zout)
{
  Wire.beginTransmission(ICM_ADDR);
  Wire.write(ACCEL_XOUT_H);
  Wire.endTransmission(false);

  Wire.requestFrom(ICM_ADDR, (uint8_t)6);

  if (Wire.available() == 6)
  {
    uint8_t xh = Wire.read();
    uint8_t xl = Wire.read();
    uint8_t yh = Wire.read();
    uint8_t yl = Wire.read();
    uint8_t zh = Wire.read();
    uint8_t zl = Wire.read();

    accel_xout = (xh << 8) | xl;
    accel_yout = (yh << 8) | yl;
    accel_zout = (zh << 8) | zl;
  }
}

void read_gyro_data(int16_t &gyro_xout, int16_t &gyro_yout, int16_t &gyro_zout)
{
  Wire.beginTransmission(ICM_ADDR);
  Wire.write(GYRO_XOUT_H);
  Wire.endTransmission(false);

  Wire.requestFrom(ICM_ADDR, (uint8_t)6);

  if (Wire.available() == 6)
  {
    uint8_t xh = Wire.read();
    uint8_t xl = Wire.read();
    uint8_t yh = Wire.read();
    uint8_t yl = Wire.read();
    uint8_t zh = Wire.read();
    uint8_t zl = Wire.read();

    gyro_xout = (xh << 8) | xl;
    gyro_yout = (yh << 8) | yl;
    gyro_zout = (zh << 8) | zl;
  }
}

void setup() {
  Serial.begin(115200);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  delay(50);

  writeToReg(0, PWR_MGMT_1, 0x01);

  delay(100);
}

void loop() {
  int16_t rawX, rawY, rawZ;
  read_accel_data(rawX, rawY, rawZ);
  
  float acl_X = rawX / 16384.0f;
  float acl_Y = rawY / 16384.0f;
  float acl_Z = rawZ / 16384.0f;

  read_gyro_data(rawX, rawY, rawZ);
  float gy_X = rawX / 131.0f;
  float gy_Y = rawY / 131.0f;
  float gy_Z = rawZ / 131.0f;

  // Use in testing for errors of the sensors
  unsigned long current_time_us = micros();
  float dt = (current_time_us - prev_time_us) / 1000000.0f;
  prev_time_us = current_time_us;

  if (dt <= 0.0f || dt > 0.5f) dt = 0.01f;

  float roll_acc = atan2(acl_Y, acl_Z) * (180 / 3.141592654f);
  float pitch_acc = atan2(-acl_X, sqrt(acl_Y * acl_Y + acl_Z * acl_Z)) * (180 / 3.141592654f);

  if (first_run)
  {
    roll_gyro = roll_acc;
    first_run = false;
  }else
  {
    roll_gyro += gy_X * dt;
  }

  float roll_kalman  = kalmanRoll.update(roll_acc, gy_X, dt);
  float pitch_kalman = kalmanPitch.update(pitch_acc, gy_Y, dt);


  // Display Gyro and Accelerometer data over time
  // Accel disp
  /*Serial.print("AccX:"); Serial.print(acl_X, 3); Serial.print(", ");
  Serial.print("AccY:"); Serial.print(acl_Y,3); Serial.print(", ");
  Serial.print("AccZ:"); Serial.print(acl_Z,3); Serial.print(", ");*/
  Serial.print("Accel_roll:"); Serial.print(roll_acc,3);Serial.print(", ");

  // Gyro disp
  /*Serial.print("GyroX:"); Serial.print(gy_X,3); Serial.print(", ");
  Serial.print("GyroY:"); Serial.print(gy_Y,3); Serial.print(", ");
  Serial.print("GyroZ:"); Serial.print(gy_Z,3); Serial.print(", ");*/
  Serial.print("Gyro_roll:"); Serial.print(roll_gyro, 3); Serial.print(", ");
  Serial.print("Kalman_roll:"); Serial.println(roll_kalman, 3);

  delay(10);


}