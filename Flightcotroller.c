// ============================================================================
// ESP32 Flight Controller - Quadcopter (X config)
// Uses MPU6050 accelerometer+gyro, PID control, PWM motor outputs
// Total lines: ~380 
// ============================================================================

#include <Wire.h>
#include <ESP32PWM.h>      // For motor PWM (or use ledcSetup)

// ========================== HARDWARE DEFINITIONS ============================
// MPU6050 I2C address
#define MPU6050_ADDR 0x68

// Motor pins (use any PWM-capable pins on ESP32)
#define MOTOR1_PIN 25    // Front right (CW)
#define MOTOR2_PIN 26    // Front left (CCW)
#define MOTOR3_PIN 27    // Back right (CCW)
#define MOTOR4_PIN 14    // Back left (CW)

// Receiver input pins (PWM signals from RC receiver)
#define RC_ROLL_PIN   32
#define RC_PITCH_PIN  33
#define RC_THROTTLE_PIN 34
#define RC_YAW_PIN    35

// ========================== GLOBAL VARIABLES ================================
// Sensor raw data
int16_t accX, accY, accZ;
int16_t gyroX, gyroY, gyroZ;

// Angles (degrees)
float roll_angle = 0, pitch_angle = 0, yaw_angle = 0;

// Complementary filter constants
float gyro_rate_roll, gyro_rate_pitch, gyro_rate_yaw;
float dt = 0.005;          // Loop time in seconds (200 Hz)
unsigned long last_time = 0;

// PID gains (tune for your frame)
float Kp_roll = 1.2, Ki_roll = 0.02, Kd_roll = 0.8;
float Kp_pitch = 1.2, Ki_pitch = 0.02, Kd_pitch = 0.8;
float Kp_yaw = 2.0, Ki_yaw = 0.01, Kd_yaw = 0.5;

// PID error accumulators
float roll_i = 0, pitch_i = 0, yaw_i = 0;
float last_roll_err = 0, last_pitch_err = 0, last_yaw_err = 0;

// RC input values (microseconds, 1000-2000)
int rc_roll = 1500, rc_pitch = 1500, rc_throttle = 1000, rc_yaw = 1500;

// Motor outputs (0 to 255 for analogWrite, or 0-100% for PWM)
int motor1 = 0, motor2 = 0, motor3 = 0, motor4 = 0;

// ========================== FUNCTION PROTOTYPES =============================
void setup_mpu6050();
void read_mpu6050();
void calculate_angles_complementary();
void read_rc_inputs();
void pid_controller();
void output_motors();
void motor_write(int pin, int value);

// ========================== SETUP ===========================================
void setup() {
    Serial.begin(115200);
    Wire.begin();            // SDA=21, SCL=22 on most ESP32 boards
    setup_mpu6050();

    // Configure motor pins as PWM (using LEDC on ESP32)
    ledcSetup(0, 5000, 8);   // channel 0, 5kHz, 8-bit resolution
    ledcAttachPin(MOTOR1_PIN, 0);
    ledcSetup(1, 5000, 8);
    ledcAttachPin(MOTOR2_PIN, 1);
    ledcSetup(2, 5000, 8);
    ledcAttachPin(MOTOR3_PIN, 2);
    ledcSetup(3, 5000, 8);
    ledcAttachPin(MOTOR4_PIN, 3);

    // RC input pins (set as input)
    pinMode(RC_ROLL_PIN, INPUT);
    pinMode(RC_PITCH_PIN, INPUT);
    pinMode(RC_THROTTLE_PIN, INPUT);
    pinMode(RC_YAW_PIN, INPUT);

    last_time = micros();
    delay(100);
}

// ========================== MAIN LOOP =======================================
void loop() {
    // Calculate delta time (dt) for filtering and PID
    unsigned long now = micros();
    dt = (now - last_time) / 1000000.0;
    if (dt > 0.01) dt = 0.005;   // limit max dt
    last_time = now;

    // Read sensors and RC
    read_mpu6050();
    read_rc_inputs();

    // Estimate attitude
    calculate_angles_complementary();

    // Run PID controllers
    pid_controller();

    // Mix motors (X quadcopter configuration)
    // Motor1 (FR) = throttle - roll + pitch - yaw
    // Motor2 (FL) = throttle + roll + pitch + yaw
    // Motor3 (BR) = throttle - roll - pitch + yaw
    // Motor4 (BL) = throttle + roll - pitch - yaw
    motor1 = rc_throttle - rc_roll + rc_pitch - rc_yaw;
    motor2 = rc_throttle + rc_roll + rc_pitch + rc_yaw;
    motor3 = rc_throttle - rc_roll - rc_pitch + rc_yaw;
    motor4 = rc_throttle + rc_roll - rc_pitch - rc_yaw;

    // Constrain to valid PWM range (1000-2000µs -> 0-255 for 8-bit)
    motor1 = constrain(map(motor1, 1000, 2000, 0, 255), 0, 255);
    motor2 = constrain(map(motor2, 1000, 2000, 0, 255), 0, 255);
    motor3 = constrain(map(motor3, 1000, 2000, 0, 255), 0, 255);
    motor4 = constrain(map(motor4, 1000, 2000, 0, 255), 0, 255);

    // Arm/disarm at throttle < 1050
    if (rc_throttle < 1050) {
        motor1 = motor2 = motor3 = motor4 = 0;
    }

    output_motors();

    // Optional: print debug data
    if (Serial.available()) {
        Serial.printf("R/P/Y: %.1f %.1f %.1f | Motors: %d %d %d %d\n",
            roll_angle, pitch_angle, yaw_angle, motor1, motor2, motor3, motor4);
    }

    delay(5);  // roughly 200 Hz loop
}

// ========================== MPU6050 FUNCTIONS ===============================
void setup_mpu6050() {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x6B);  // PWR_MGMT_1 register
    Wire.write(0);     // wake up
    Wire.endTransmission(true);

    // Configure accelerometer (optional: set range to ±2g)
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x1C);  // ACCEL_CONFIG
    Wire.write(0x00);  // ±2g
    Wire.endTransmission(true);

    // Configure gyro (optional: set range to ±250°/s)
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x1B);  // GYRO_CONFIG
    Wire.write(0x00);  // ±250°/s
    Wire.endTransmission(true);
}

void read_mpu6050() {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x3B);  // starting register for ACCEL_XOUT_H
    Wire.endTransmission(false);
    Wire.requestFrom(MPU6050_ADDR, 14, true);  // read 14 bytes

    accX = (Wire.read() << 8) | Wire.read();
    accY = (Wire.read() << 8) | Wire.read();
    accZ = (Wire.read() << 8) | Wire.read();
    // skip temperature
    Wire.read(); Wire.read();
    gyroX = (Wire.read() << 8) | Wire.read();
    gyroY = (Wire.read() << 8) | Wire.read();
    gyroZ = (Wire.read() << 8) | Wire.read();

    // Convert to physical units (optional: scale for complementary filter)
    // For angles, we only need raw accelerometer values (g's) and gyro rates (deg/s)
    // Accelerometer: divide by 16384 for ±2g range (here we keep raw for angle calc)
    // Gyro: divide by 131 for ±250°/s
}

void calculate_angles_complementary() {
    // Convert accelerometer raw values to pitch and roll (in degrees)
    float acc_pitch = atan2(-accX, sqrt(accY * accY + accZ * accZ)) * 180 / PI;
    float acc_roll = atan2(accY, accZ) * 180 / PI;

    // Convert gyro raw to degrees per second (assuming ±250°/s, LSB = 131)
    gyro_rate_roll = gyroX / 131.0;
    gyro_rate_pitch = gyroY / 131.0;
    gyro_rate_yaw = gyroZ / 131.0;

    // Complementary filter: angle = 0.98*(prev_angle + gyro*dt) + 0.02*acc_angle
    roll_angle = 0.98 * (roll_angle + gyro_rate_roll * dt) + 0.02 * acc_roll;
    pitch_angle = 0.98 * (pitch_angle + gyro_rate_pitch * dt) + 0.02 * acc_pitch;

    // Yaw cannot be estimated from accelerometer alone; use gyro integration only
    yaw_angle += gyro_rate_yaw * dt;
}

// ========================== RC INPUT (PWM READ) =============================
void read_rc_inputs() {
    // Use pulseIn (blocking but simple). For non-blocking, use interrupts.
    rc_roll = pulseIn(RC_ROLL_PIN, HIGH, 25000);
    rc_pitch = pulseIn(RC_PITCH_PIN, HIGH, 25000);
    rc_throttle = pulseIn(RC_THROTTLE_PIN, HIGH, 25000);
    rc_yaw = pulseIn(RC_YAW_PIN, HIGH, 25000);

    // Constrain and center
    rc_roll = constrain(rc_roll, 1000, 2000);
    rc_pitch = constrain(rc_pitch, 1000, 2000);
    rc_throttle = constrain(rc_throttle, 1000, 2000);
    rc_yaw = constrain(rc_yaw, 1000, 2000);

    // Convert to error setpoint (center = 1500, so error = rc_value - 1500)
    rc_roll -= 1500;
    rc_pitch -= 1500;
    rc_yaw -= 1500;
    // Throttle stays as raw 1000-2000 for motor mixing
}

// ========================== PID CONTROLLER ==================================
void pid_controller() {
    // Roll PID
    float roll_err = -rc_roll - roll_angle;   // stick gives desired roll angle
    roll_i += Ki_roll * roll_err * dt;
    roll_i = constrain(roll_i, -400, 400);
    float roll_d = (roll_err - last_roll_err) / dt;
    last_roll_err = roll_err;
    float roll_pid = Kp_roll * roll_err + roll_i + Kd_roll * roll_d;
    rc_roll = constrain(1500 + roll_pid, 1000, 2000);

    // Pitch PID
    float pitch_err = -rc_pitch - pitch_angle;
    pitch_i += Ki_pitch * pitch_err * dt;
    pitch_i = constrain(pitch_i, -400, 400);
    float pitch_d = (pitch_err - last_pitch_err) / dt;
    last_pitch_err = pitch_err;
    float pitch_pid = Kp_pitch * pitch_err + pitch_i + Kd_pitch * pitch_d;
    rc_pitch = constrain(1500 + pitch_pid, 1000, 2000);

    // Yaw PID (rate mode: stick controls yaw rate)
    float yaw_err = rc_yaw;
    yaw_i += Ki_yaw * yaw_err * dt;
    yaw_i = constrain(yaw_i, -400, 400);
    float yaw_d = (yaw_err - last_yaw_err) / dt;
    last_yaw_err = yaw_err;
    float yaw_pid = Kp_yaw * yaw_err + yaw_i + Kd_yaw * yaw_d;
    rc_yaw = constrain(1500 + yaw_pid, 1000, 2000);
}

// ========================== MOTOR OUTPUT ====================================
void output_motors() {
    motor_write(MOTOR1_PIN, motor1);
    motor_write(MOTOR2_PIN, motor2);
    motor_write(MOTOR3_PIN, motor3);
    motor_write(MOTOR4_PIN, motor4);
}

void motor_write(int pin, int value) {
    // value 0-255 -> PWM duty cycle (0-100%)
    ledcWrite(pin, value);   // pin must have been attached to a channel
}