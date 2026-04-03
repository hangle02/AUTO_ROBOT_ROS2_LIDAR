#include <Arduino.h>
#include <Wire.h>
#include "PCF8574.h"

/* ================================================================ */
/* CẤU HÌNH PHẦN CỨNG                                              */
/* ================================================================ */

/* ---------- PCF8574 ---------- */
#define I2C_SDA 21
#define I2C_SCL 22
PCF8574 pcf8574(0x20);

/* ---------- MPU6500 RAW CONFIG (Không dùng thư viện) ---------- */
#define MPU_ADDR 0x68
#define SMPLRT_DIV 0x19
#define CONFIG 0x1A      // DLPF Config
#define GYRO_CONFIG 0x1B // Gyro Range Config
#define PWR_MGMT_1 0x6B  // Power Management
#define GYRO_ZOUT_H 0x47 // Thanh ghi dữ liệu trục Z

/* ---------- Hardware Pins ---------- */
//#define BUZZER_PIN 25

// Encoders
#define leftENCA 27
#define leftENCB 26
#define rightENCA 14
#define rightENCB 13

// Motor Driver
#define LeftEN 18
#define RightEN 4
#define leftForward 16
#define leftBackward P7
#define rightForward P6
#define rightBackward P5

/* ---------- Robot Parameters ---------- */
const float R_WHEEL = 0.0325f;   // Bán kính bánh xe (m)
const float WHEEL_BASE = 0.26f;  // Khoảng cách giữa 2 bánh (m)
const int   PPR = 990;           // Xung/vòng
const float METERS_PER_TICK = (2.0f * PI * R_WHEEL) / (float)PPR;

/* ---------- Global Variables ---------- */
// IMU
float gyroZ_offset = 0.0;

// Time
unsigned long last_odom_time = 0;
// Tần suất vòng lặp điều khiển (50Hz)
const long CONTROL_RATE_HZ = 50; 

// Encoders
volatile long leftEncoderCount = 0;
volatile long rightEncoderCount = 0;

// Odometry State
float x = 0.0f, y = 0.0f, theta = 0.0f;

// PID State
float desiredSpeedL = 0.0, currentSpeedL = 0.0;
float desiredSpeedR = 0.0, currentSpeedR = 0.0;
float integralLeft = 0, prevErrorLeft = 0;
float integralRight = 0, prevErrorRight = 0;
// Tuning PID (Bạn có thể chỉnh lại nếu cần)
float Kp = 1000.0, Ki = 995.0, Kd = 12.0; 

// Buzzer State
unsigned long buzzerOffTime = 0;
bool isBuzzing = false;

// Timer Interrupt
hw_timer_t * timer = NULL;
volatile bool should_run_control = false;

/* ================================================================ */
/* CÁC HÀM XỬ LÝ NGẮT & MOTOR                                       */
/* ================================================================ */

void IRAM_ATTR updateLeftEncoder() {
  if (digitalRead(leftENCB) != digitalRead(leftENCA)) leftEncoderCount++;
  else leftEncoderCount--;
}
void IRAM_ATTR updateRightEncoder() {
  if (digitalRead(rightENCB) != digitalRead(rightENCA)) rightEncoderCount++;
  else rightEncoderCount--;
}

void runLEFT(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) { digitalWrite(leftForward, HIGH); pcf8574.digitalWrite(leftBackward, LOW); }
  else if (speed < 0) { digitalWrite(leftForward, LOW); pcf8574.digitalWrite(leftBackward, HIGH); }
  else { digitalWrite(leftForward, LOW); pcf8574.digitalWrite(leftBackward, LOW); }
  analogWrite(LeftEN, abs(speed));
}

void runRIGHT(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) { pcf8574.digitalWrite(rightForward, HIGH); pcf8574.digitalWrite(rightBackward, LOW); }
  else if (speed < 0) { pcf8574.digitalWrite(rightForward, LOW); pcf8574.digitalWrite(rightBackward, HIGH); }
  else { pcf8574.digitalWrite(rightForward, LOW); pcf8574.digitalWrite(rightBackward, LOW); }
  analogWrite(RightEN, abs(speed));
}

void stopMotor(){ 
  runLEFT(0); 
  runRIGHT(0); 
}

/* ================================================================ */
/* HÀM XỬ LÝ MPU6500 (RAW I2C)                                      */
/* ================================================================ */

void writeMPU(byte reg, byte data) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission();
}

void initMPU6500() {
  // 1. Reset và Đánh thức
  writeMPU(PWR_MGMT_1, 0x00); 
  delay(100);
  
  // 2. Cài đặt bộ lọc nhiễu (DLPF) ~20Hz
  writeMPU(CONFIG, 0x04); 
  
  // 3. Cài đặt dải đo Gyro +/- 500 deg/s
  writeMPU(GYRO_CONFIG, 0x08); 
}

float readRawGyroZ() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(GYRO_ZOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 2, true);
  
  int16_t raw_z = Wire.read() << 8 | Wire.read();
  
  // Chuyển đổi Raw -> Độ/giây (với range 500dps, LSB = 65.5)
  return (float)raw_z / 65.5; 
}

/* ================================================================ */
/* LOGIC ĐIỀU KHIỂN CHÍNH                                           */
/* ================================================================ */

float computePID(float target, float current, float dt, float &integral, float &prevErr) {
  float error = target - current;
  float derivative = (error - prevErr) / dt;
  prevErr = error;
  
  float output = (Kp * error) + (Ki * integral) + (Kd * derivative);
  
  // Anti-windup
  if (output >= -255 && output <= 255) {
    integral += error * dt;
  }
  return output;
}

float wrapToPi(float ang) {
  while (ang > PI) ang -= 2*PI;
  while (ang <= -PI) ang += 2*PI;
  return ang;
}

// Hàm cập nhật Odometry (Fusion: Encoder Distance + IMU Angle)
void updateOdometry(long dL, long dR, float dt) {
  // 1. Tính quãng đường trung bình (Vị trí) từ Encoder
  float distL = dL * METERS_PER_TICK;
  float distR = dR * METERS_PER_TICK;
  float distC = (distL + distR) / 2.0;

  // 2. Tính góc quay từ IMU
  float gyro_z_deg = readRawGyroZ() - gyroZ_offset;
  
  // Lọc nhiễu tĩnh (Deadzone)
  if (abs(gyro_z_deg) < 0.5) gyro_z_deg = 0;

  // Đổi sang Radian/s
  float omega_rad = gyro_z_deg * (PI / 180.0);

  // Tính góc thay đổi (dTheta = omega * dt)
  // [LƯU Ý]: Nếu map bị quay ngược, thêm dấu (-) vào trước omega_rad
  float dTheta = omega_rad * dt; 
  
  // 3. Cập nhật vị trí toàn cục
  theta = wrapToPi(theta + dTheta);
  x += distC * cos(theta);
  y += distC * sin(theta);
}

// Gửi dữ liệu Odom lên Intel Joule
void sendOdometry() {
  // Vận tốc tuyến tính thực tế
  float linear_vel = (currentSpeedL + currentSpeedR) / 2.0;
  
  // Vận tốc góc thực tế (lấy từ IMU cho chính xác)
  float raw_gyro = readRawGyroZ() - gyroZ_offset;
  if (abs(raw_gyro) < 0.5) raw_gyro = 0;
  float angular_vel = raw_gyro * (PI / 180.0);
  
  // Format: Odom:x,y,theta,v,w
  Serial.print("Odom:");
  Serial.print(x, 4); Serial.print(",");
  Serial.print(y, 4); Serial.print(",");
  Serial.print(theta, 4); Serial.print(",");
  Serial.print(linear_vel, 4); Serial.print(",");
  Serial.println(angular_vel, 4);
}

// Nhận lệnh từ Intel Joule (Cmd:v,w hoặc Cmd:BEEP)
void handleSerialCommand() {
  static String input_string = "";
  while (Serial.available()) {
    char in_char = Serial.read();
    input_string += in_char;
    if (in_char == '\n') {
      if (input_string.startsWith("Cmd:")) {
        String data = input_string.substring(4);
        
       /* // 1. Xử lý lệnh Còi (BEEP)
        if (data.startsWith("BEEP")) {
            digitalWrite(BUZZER_PIN, HIGH);
            buzzerOffTime = millis() + 1500; // Kêu 1.5 giây
            isBuzzing = true;
            input_string = ""; 
            return; 
        }*/
        
        // 2. Xử lý lệnh Vận tốc (v, w)
        int sep = data.indexOf(',');
        if (sep != -1) {
          float lx = data.substring(0, sep).toFloat();
          float az = data.substring(sep + 1).toFloat();
          
          // Inverse Kinematics
          desiredSpeedL = lx - (az * WHEEL_BASE / 2.0);
          desiredSpeedR = lx + (az * WHEEL_BASE / 2.0);
        }
      }
      input_string = "";
    }
  }
}

// Vòng lặp điều khiển chính (Chạy định kỳ theo Timer)
void controlLoop() {
  unsigned long now = micros();
  float dt = (now - last_odom_time) / 1000000.0;
  last_odom_time = now;
  
  // Bảo vệ chia cho 0
  if (dt <= 0 || dt > 0.1) return;

  long dL, dR;
  noInterrupts();
  dL = leftEncoderCount; dR = rightEncoderCount;
  leftEncoderCount = 0; rightEncoderCount = 0;
  interrupts();

  updateOdometry(dL, dR, dt);

  currentSpeedL = (dL * METERS_PER_TICK) / dt;
  currentSpeedR = (dR * METERS_PER_TICK) / dt;

  float pwmL = computePID(desiredSpeedL, currentSpeedL, dt, integralLeft, prevErrorLeft);
  float pwmR = computePID(desiredSpeedR, currentSpeedR, dt, integralRight, prevErrorRight);

  runLEFT((int)pwmL);
  runRIGHT((int)pwmR);

  sendOdometry();
}

void IRAM_ATTR onTimer() {
  should_run_control = true;
}

/* ================================================================ */
/* SETUP & LOOP                                                     */
/* ================================================================ */

void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_SDA, I2C_SCL);

  // --- Buzzer ---
  //pinMode(BUZZER_PIN, OUTPUT); 
  //digitalWrite(BUZZER_PIN, LOW);

  // --- MPU6500 INIT (RAW) ---
  // Kiểm tra kết nối thô
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) {
    // Nếu không thấy IMU, báo lỗi nhưng không treo máy để robot vẫn chạy được bằng Encoder
    // (Hoặc bạn có thể chọn while(1) để dừng luôn)
  } else {
    initMPU6500();
    
    // --- CALIBRATION ---
    // Đo sai số tĩnh. Cần để yên robot 3 giây.
    //digitalWrite(BUZZER_PIN, HIGH); delay(100); digitalWrite(BUZZER_PIN, LOW);
    float sum = 0;
    for(int i=0; i<2000; i++) {
      sum += readRawGyroZ();
      delay(1);
    }
    gyroZ_offset = sum / 2000.0;
    //digitalWrite(BUZZER_PIN, HIGH); delay(200); digitalWrite(BUZZER_PIN, LOW);
  }

  // --- Pins & Motors ---
  pinMode(leftENCA, INPUT_PULLUP); pinMode(leftENCB, INPUT_PULLUP);
  pinMode(rightENCA, INPUT_PULLUP); pinMode(rightENCB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(leftENCA), updateLeftEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(rightENCA), updateRightEncoder, CHANGE);

  pinMode(LeftEN, OUTPUT); pinMode(RightEN, OUTPUT);
  pinMode(leftForward, OUTPUT);
  pcf8574.pinMode(leftBackward, OUTPUT);
  pcf8574.pinMode(rightForward, OUTPUT);
  pcf8574.pinMode(rightBackward, OUTPUT);
  pcf8574.begin();
  stopMotor();

  // --- Timer ---
  last_odom_time = micros();
  timer = timerBegin(0, 80, true);
  timerAttachInterrupt(timer, &onTimer, true);
  timerAlarmWrite(timer, 1000000 / CONTROL_RATE_HZ, true);
  timerAlarmEnable(timer);
}

void loop() {
  // 1. Nhận lệnh từ ROS
  handleSerialCommand();
  
  // 2. Xử lý còi tự tắt
  /*if (isBuzzing && millis() > buzzerOffTime) {
    digitalWrite(BUZZER_PIN, LOW);
    isBuzzing = false;
  }*/
  
  // 3. Chạy vòng lặp điều khiển
  if (should_run_control) {
    should_run_control = false;
    controlLoop();
  }
}