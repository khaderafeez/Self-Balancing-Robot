/*****************************************************************
 * Author: Afeez
 * 
 * This code is for a self-balancing robot that uses an MPU6050
 * sensor to determine its orientation and a PID controller to
 * maintain balance. The robot's motors are driven by an L298N
 * motor driver.
 *****************************************************************/

// Include necessary libraries
#include "I2Cdev.h" // Library for I2C communication
#include <PID_v1.h> // Library for PID controller
#include "MPU6050_6Axis_MotionApps20.h" // Library for MPU6050 sensor

// Create an MPU6050 object
MPU6050 mpu;

// MPU control and status variables
bool dmpReady = false;  // Flag to indicate if the DMP (Digital Motion Processor) is ready
uint8_t mpuIntStatus;   // Holds the interrupt status byte from the MPU
uint8_t devStatus;      // Return status after each device operation (0 = success, !0 = error)
uint16_t packetSize;    // Expected DMP packet size (default is 42 bytes)
uint16_t fifoCount;     // Count of all bytes currently in the FIFO (First In, First Out) buffer
uint8_t fifoBuffer[64]; // FIFO storage buffer

// Orientation and motion variables
Quaternion q;           // [w, x, y, z] Quaternion container
VectorFloat gravity;    // [x, y, z] Gravity vector
float ypr[3];           // [yaw, pitch, roll] Yaw, pitch, and roll container

/********* Tune these 4 values for your BOT *********/
double setpoint = 182; // Set the value when the bot is perpendicular to the ground
double Kp = 15; // Proportional gain for the PID controller
double Kd = 0.9; // Derivative gain for the PID controller
double Ki = 140; // Integral gain for the PID controller
/****************************************************/

double input, output; // Variables for the PID controller

// Create a PID controller object
PID pid(&input, &output, &setpoint, Kp, Ki, Kd, DIRECT);

// Interrupt flag for MPU
volatile bool mpuInterrupt = false; // Indicates whether the MPU interrupt pin has gone high

// Interrupt service routine for the MPU
void dmpDataReady()
{
    mpuInterrupt = true;
}

// Setup function runs once when the Arduino starts
void setup() {
  // Initialize serial communication
  Serial.begin(115200);

  // Initialize the MPU6050 sensor
  Serial.println(F("Initializing I2C devices..."));
  mpu.initialize();

  // Verify the connection to the MPU6050
  Serial.println(F("Testing device connections..."));
  Serial.println(mpu.testConnection() ? F("MPU6050 connection successful") : F("MPU6050 connection failed"));

  // Load and configure the DMP
  devStatus = mpu.dmpInitialize();

  // Set the gyro offsets
  mpu.setXGyroOffset(-479);
  mpu.setYGyroOffset(84);
  mpu.setZGyroOffset(15);
  mpu.setZAccelOffset(1638);

  // Check if the DMP initialized successfully
  if (devStatus == 0)
  {
    // Turn on the DMP
    Serial.println(F("Enabling DMP..."));
    mpu.setDMPEnabled(true);

    // Enable the Arduino interrupt for the MPU
    Serial.println(F("Enabling interrupt detection (Arduino external interrupt 0)..."));
    attachInterrupt(0, dmpDataReady, RISING);
    mpuIntStatus = mpu.getIntStatus();

    // Set the DMP ready flag
    Serial.println(F("DMP ready! Waiting for first interrupt..."));
    dmpReady = true;

    // Get the expected DMP packet size
    packetSize = mpu.dmpGetFIFOPacketSize();

    // Setup the PID controller
    pid.SetMode(AUTOMATIC);
    pid.SetSampleTime(10);
    pid.SetOutputLimits(-255, 255);
  }
  else
  {
    // Print an error message if the DMP initialization failed
    Serial.print(F("DMP Initialization failed (code "));
    Serial.print(devStatus);
    Serial.println(F(")"));
  }

  // Initialize the motor output pins
  pinMode(6, OUTPUT);
  pinMode(9, OUTPUT);
  pinMode(10, OUTPUT);
  pinMode(11, OUTPUT);

  // Turn off both motors by default
  analogWrite(6, LOW);
  analogWrite(9, LOW);
  analogWrite(10, LOW);
  analogWrite(11, LOW);
}

// Loop function runs repeatedly
void loop() {
  // If the DMP is not ready, do nothing
  if (!dmpReady) return;

  // Wait for the MPU interrupt or for extra packets to be available
  while (!mpuInterrupt && fifoCount < packetSize)
  {
    // Perform PID calculations and output to motors
    pid.Compute();

    // Print the input and output values to the serial monitor for debugging
    Serial.print(input); Serial.print(" =>"); Serial.println(output);

    // If the bot is falling
    if (input > 150 && input < 200) {
      if (output > 0) // Falling towards the front
        Forward(); // Rotate the wheels forward
      else if (output < 0) // Falling towards the back
        Reverse(); // Rotate the wheels backward
    }
    else // If the bot is not falling
      Stop(); // Hold the wheels still
  }

  // Reset the interrupt flag and get the interrupt status
  mpuInterrupt = false;
  mpuIntStatus = mpu.getIntStatus();

  // Get the current FIFO count
  fifoCount = mpu.getFIFOCount();

  // Check for FIFO overflow
  if ((mpuIntStatus & 0x10) || fifoCount == 1024)
  {
    // Reset the FIFO to continue cleanly
    mpu.resetFIFO();
    Serial.println(F("FIFO overflow!"));
  }
  // Check for DMP data ready interrupt
  else if (mpuIntStatus & 0x02)
  {
    // Wait for the correct available data length
    while (fifoCount < packetSize) fifoCount = mpu.getFIFOCount();

    // Read a packet from the FIFO
    mpu.getFIFOBytes(fifoBuffer, packetSize);

    // Track the FIFO count
    fifoCount -= packetSize;

    // Get the quaternion, gravity, and yaw/pitch/roll values
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

    // Calculate the input for the PID controller
    input = ypr[1] * 180 / M_PI + 180;
  }
}

// Function to rotate the wheels forward
void Forward()
{
  analogWrite(6, output);
  analogWrite(9, 0);
  analogWrite(10, output);
  analogWrite(11, 0);
  Serial.print("F"); // Debugging information
}

// Function to rotate the wheels backward
void Reverse()
{
  analogWrite(6, 0);
  analogWrite(9, output * -1);
  analogWrite(10, 0);
  analogWrite(11, output * -1);
  Serial.print("R"); // Debugging information
}

// Function to stop both wheels
void Stop()
{
  analogWrite(6, 0);
  analogWrite(9, 0);
  analogWrite(10, 0);
  analogWrite(11, 0);
  Serial.print("S"); // Debugging information
}
