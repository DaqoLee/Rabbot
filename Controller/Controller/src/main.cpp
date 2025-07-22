

#if 1

#include "Arduino.h"
#include "DendoStepper.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "TB67H450.h"
#include "main.h"
#include "ShellFunc.h"
#include <ESP32Encoder.h>
#include <Wire.h>
#include "MT6701.h"
#include "TMC2300.h"
#include "ESP32CAN.h"
#include <QMI8658.h>
#include <TFT_eSPI.h>
#include <TFT_eWidget.h>           // Widget library
#include "Free_Fonts.h" // Include the header file attached to this sketch

// Motion detection variables
float accelThreshold = 2.0;  // m/s² threshold for motion detection
bool motionDetected = false;
unsigned long lastMotionTime = 0;

// Calibration variables
float accelOffsetX = 0, accelOffsetY = 0, accelOffsetZ = 0;
float gyroOffsetX = 0, gyroOffsetY = 0, gyroOffsetZ = 0;
bool calibrated = false;

// Filter variables (simple low-pass filter)
float filteredAccelX = 0, filteredAccelY = 0, filteredAccelZ = 0;
float filteredGyroX = 0, filteredGyroY = 0, filteredGyroZ = 0;
const float alpha = 0.1; // Filter coefficient (0-1, lower = more filtering)
TFT_eSPI tft = TFT_eSPI();

SMS_STS sms_sts;
QMI8658 imu;
void CAN_RX_Task(void *pvParameters);//void *pvParameters

void task(void*p){
    while(1){

      vTaskDelay(1500);
    }
}

PIDController<float> posPID(1, 0, 0);
PIDController<float> velPID(0.5, 0, 0);
void performCalibration() {
    Serial.println("\n?? Starting calibration...");
    Serial.println("Place the sensor on a flat, stable surface.");
    Serial.println("Calibration will start in 3 seconds...");
    
    for (int i = 3; i > 0; i--) {
        Serial.print(i);
        Serial.println("...");
        delay(1000);
    }
    
    Serial.println("?? Collecting calibration data...");
    
    const int numSamples = 1000;
    float accelSumX = 0, accelSumY = 0, accelSumZ = 0;
    float gyroSumX = 0, gyroSumY = 0, gyroSumZ = 0;
    int validSamples = 0;
    
    for (int i = 0; i < numSamples; i++) {
        QMI8658_Data data;
        if (imu.readSensorData(data)) {
            accelSumX += data.accelX;
            accelSumY += data.accelY;
            accelSumZ += data.accelZ;
            
            gyroSumX += data.gyroX;
            gyroSumY += data.gyroY;
            gyroSumZ += data.gyroZ;
            
            validSamples++;
        }
        
        if (i % 100 == 0) {
            Serial.print(".");
        }
        
        delay(10);
    }
    
    if (validSamples > 0) {
        // Calculate offsets
        accelOffsetX = accelSumX / validSamples;
        accelOffsetY = accelSumY / validSamples;
        accelOffsetZ = (accelSumZ / validSamples) - 9.81; // Remove gravity
        
        gyroOffsetX = gyroSumX / validSamples;
        gyroOffsetY = gyroSumY / validSamples;
        gyroOffsetZ = gyroSumZ / validSamples;
        
        calibrated = true;
        
        Serial.println("\n? Calibration complete!");
        Serial.print("Accel offsets: ");
        Serial.print(accelOffsetX, 3); Serial.print(", ");
        Serial.print(accelOffsetY, 3); Serial.print(", ");
        Serial.println(accelOffsetZ, 3);
        
        Serial.print("Gyro offsets: ");
        Serial.print(gyroOffsetX, 3); Serial.print(", ");
        Serial.print(gyroOffsetY, 3); Serial.print(", ");
        Serial.println(gyroOffsetZ, 3);
        
        Serial.println("?? Type 'cal' to recalibrate anytime.");
    } else {
        Serial.println("\n? Calibration failed! No valid samples collected.");
    }
}

void calculateOrientation(float ax, float ay, float az, 
                         float gx, float gy, float gz,
                         float &roll, float &pitch, float &yaw) {
    // Calculate roll and pitch from accelerometer
    roll = atan2(ay, sqrt(ax * ax + az * az)) * 180.0 / M_PI;
    pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / M_PI;
    
    // Simple yaw integration from gyroscope (not accurate for long term)
    static float yawIntegrated = 0;
    static unsigned long lastTime = 0;
    
    unsigned long currentTime = millis();
    if (lastTime > 0) {
        float dt = (currentTime - lastTime) / 1000.0; // Convert to seconds
        yawIntegrated += gz * dt;
    }
    lastTime = currentTime;
    
    yaw = yawIntegrated;
    
    // Keep yaw in range [-180, 180]
    while (yaw > 180) yaw -= 360;
    while (yaw < -180) yaw += 360;
}

void checkMotion(float accelMag, float gyroMag) {
    // Check if current acceleration deviates significantly from gravity
    float accelDeviation = abs(accelMag - 9.81);
    
    if (accelDeviation > accelThreshold || gyroMag > 10.0) {
        if (!motionDetected) {
            Serial.println("\n?? Motion detected!");
        }
        motionDetected = true;
        lastMotionTime = millis();
    } else {
        // No motion for 2 seconds
        if (motionDetected && (millis() - lastMotionTime > 2000)) {
            Serial.println("?? Motion stopped.");
            motionDetected = false;
        }
    }
}


void setup() {


    // ESP32Can.CANInit(GPIO_NUM_4, GPIO_NUM_5, ESP32CAN_SPEED_1MBPS);
    // delay(10);
    // Serial.begin(115200);
    // Serial.setTxTimeoutMs(0);
    // shell.attach(Serial);

    // shellInit();

    // // posPID.setOutputBounds(-500, 500);
    // posPID.setMaxIntegralCumulation(2000);
    // velPID.setOutputBounds(-100, 100);
    // velPID.setMaxIntegralCumulation(2000);
    // delay(2000);

    // runVelocity(0x101,0);
    // runVelocity(0x102,0);


    // Serial.println("?? Initializing sensor...");
    // bool success = imu.begin(1, 2, 0x6b);

    // if (!success) {
    //     Serial.println("? Failed to initialize QMI8658!");
    //     Serial.println("Please check:");
    //     Serial.println("- Wiring connections (SDA=6, SCL=7)");
    //     Serial.println("- Power supply (3.3V)");
    //     Serial.println("- I2C address");
    //     while (1) {
    //         Serial.println("? Retrying in 5 seconds...");
    //         delay(5000);
    //     }
    // }

    // Serial.println("? QMI8658 initialized successfully!");
    // Serial.print("WHO_AM_I: 0x");
    // Serial.println(imu.getWhoAmI(), HEX);

    // // Configure sensor
    // Serial.println("\n?? Configuring sensor...");
    // imu.setAccelRange(QMI8658_ACCEL_RANGE_8G);
    // imu.setAccelODR(QMI8658_ACCEL_ODR_1000HZ);
    // imu.setGyroRange(QMI8658_GYRO_RANGE_512DPS);
    // imu.setGyroODR(QMI8658_GYRO_ODR_1000HZ);
    
    // // Set units
    // imu.setAccelUnit_mps2(true);  // m/s²
    // imu.setGyroUnit_rads(false);  // degrees per second
    
    // // Enable sensors
    // imu.enableSensors(QMI8658_ENABLE_ACCEL | QMI8658_ENABLE_GYRO);
    
    // Serial.println("? Configuration complete!");
    
    // // Perform calibration
    // performCalibration();
    // delay(100); // Allow sensor to stabilize
    // Serial.println("Initialisation Complete");


    pinMode(BL, OUTPUT);
    digitalWrite(BL, HIGH);

    // pinMode(SPI_CS1, OUTPUT);
    // digitalWrite(SPI_CS1, LOW);

    // pinMode(SPI_CS2, OUTPUT);
    // digitalWrite(SPI_CS2, LOW);

    tft.begin();
    tft.setRotation(1);
    tft.fillScreen(TFT_YELLOW);
    tft.setFreeFont(FF18);
    tft.setSwapBytes(true); // We need to swap the colour bytes (endianess)


    // xTaskCreatePinnedToCore(CAN_RX_Task, "CAN", 8192, NULL, 1, NULL, 0);
    // xTaskCreate(task,"stepper",4096,NULL,10,NULL);

}


float speed = 0;
float roll, pitch, yaw;

float gyroX;
float gyroY;
float gyroZ;
void loop() {
 
    // shell.executeIfInput();
//     QMI8658_Data data;

//     if (imu.readSensorData(data)) {
//         // Apply calibration offsets
//         float accelX = data.accelX - accelOffsetX;
//         float accelY = data.accelY - accelOffsetY;
//         float accelZ = data.accelZ - accelOffsetZ;
        
//         gyroX = data.gyroX - gyroOffsetX;
//         gyroY = data.gyroY - gyroOffsetY;
//         gyroZ = data.gyroZ - gyroOffsetZ;
    
//         // Apply low-pass filter
//         filteredAccelX = alpha * accelX + (1 - alpha) * filteredAccelX;
//         filteredAccelY = alpha * accelY + (1 - alpha) * filteredAccelY;
//         filteredAccelZ = alpha * accelZ + (1 - alpha) * filteredAccelZ;
        
//         filteredGyroX = alpha * gyroX + (1 - alpha) * filteredGyroX;
//         filteredGyroY = alpha * gyroY + (1 - alpha) * filteredGyroY;
//         filteredGyroZ = alpha * gyroZ + (1 - alpha) * filteredGyroZ;
        
//         // Calculate orientation (roll, pitch, yaw)
      
//         calculateOrientation(filteredAccelX, filteredAccelY, filteredAccelZ,
//                            filteredGyroX, filteredGyroY, filteredGyroZ,
//                            roll, pitch, yaw);
        
//         // Motion detection
//         float accelMagnitude = sqrt(accelX*accelX + accelY*accelY + accelZ*accelZ);
//         float gyroMagnitude = sqrt(gyroX*gyroX + gyroY*gyroY + gyroZ*gyroZ);
        
//         checkMotion(accelMagnitude, gyroMagnitude);
//         // Serial.println(data.accelX, 6);
        
//         // Print results
//         // Serial.print(millis());
//         // Serial.print("\t");
//         // Serial.print(motionDetected ? "YES" : "NO");
//         // Serial.print("\t");
//         // Serial.print(roll, 1);
//         // Serial.print("\t");
//         // Serial.print(pitch, 1);
//         // Serial.print("\t");
//         // Serial.print(yaw, 1);
//         // Serial.print("\t");
//         // Serial.print(accelMagnitude, 2);
//         // Serial.print("\t");
//         // Serial.print(gyroMagnitude, 2);
//         // Serial.print("\t");
//         // Serial.println(data.temperature, 1);
        
//         // Check for calibration command
//         // if (Serial.available()) {
//         //     String command = Serial.readString();
//         //     command.trim();
//         //     if (command == "cal" || command == "calibrate") {
//         //         Serial.println("\n?? Recalibrating...");
//         //         performCalibration();
//         //     }
//         // }
//     }
// //    speed = (int)(posPID.tick(pitch, 0)*100); 

//     speed = (velPID.tick(gyroX,(posPID.tick(roll, 0))));
    
//     Serial.printf("d=: %f, %f, %f, %f \n",gyroX, roll, speed, gyroOffsetX);
//     runVelocity(0X101,-speed*100);
//     runVelocity(0X102,speed*100);

    // tft.setCursor(15, 10);
    // tft.setTextFont(2);
    // tft.setTextSize(1);
    // tft.setTextColor(TFT_GREEN, TFT_BLACK);
    // tft.printf("A");
    delay(20 );

}


void runVelocity(uint32_t id, int16_t volocity)
{
    
    twai_message_t tx_frame;

    tx_frame.extd = 0; /* CAN ID is standard 11bit, for 29bit set to 1*/
    tx_frame.rtr = 0;
    tx_frame.data_length_code = 8; /* send 8 bytes of data */
    tx_frame.identifier = id;

    /* assemble the 8 bytes of data */
    tx_frame.data[0] = volocity >> 8;
    tx_frame.data[1] = volocity & 0XFF;
    tx_frame.data[2] = 0x00;
    tx_frame.data[3] = 0x00;
    tx_frame.data[4] = 0x00;
    tx_frame.data[5] = 0x00;
    tx_frame.data[6] = 0x00;
    tx_frame.data[7] = 0x00;

    ESP32Can.CANWriteFrame(&tx_frame); /* send the CAN message */

}



void CAN_RX_Task(void *pvParameters)//void *pvParameters
{
  twai_message_t rx_frame;
  while (1)
  {

    if (ESP32Can.CANReadFrame(&rx_frame) == ESP32CAN_OK)
    {
       Serial.println(0);
      if (rx_frame.identifier == 0x123)
      {
        // uint16_t Microseconds = (rx_frame.data[0] << 8) | (rx_frame.data[1]);
        //  Serial.println(123);

      }
           
    }
  }
}


#endif

#if 0
/*
  QMI8658 Basic Example - Enhanced with Flexible Units & Precision
  
  This example demonstrates the enhanced QMI8658 library with flexible
  unit selection and precision control.
  
  New Features:
  - Choose between mg or m/s² for accelerometer
  - Choose between dps or rad/s for gyroscope  
  - Set decimal precision (2, 4, 6 digits)
  - Alternative reading functions for specific units
  
  Connections for RP2040:
  - VCC to 3.3V
  - GND to GND  
  - SDA to pin 6
  - SCL to pin 7
  
  Author: [Your Name]
  Date: [Date]
*/

#include <QMI8658.h>
#include <WiFi.h>

String ssid =     "Redmi_8B3F";
String password = "asdfghjkl";
// Create QMI8658 instance
QMI8658 imu;

void setup() {
    Serial.begin(115200);
    delay(1000); // Wait for serial to stabilize
    
    Serial.println("?? QMI8658 Enhanced Library - Flexible Units & Precision");
    Serial.println("========================================================");
    

    // WiFi.mode(WIFI_STA);
    // WiFi.begin(ssid.c_str(), password.c_str());
    // while (!WiFi.isConnected())
    // {
    //   delay(500);
    //   Serial.print(".");
    // }

    // Serial.println("Connected");
    // Serial.print("IP Address:");
    // Serial.println(WiFi.localIP());

    // Initialize the sensor with pins 6,7 (uses Wire1 automatically on RP2040)
    Serial.println("?? Initializing sensor...");
    bool success = imu.begin(1, 2, 0x6b);
    
    if (!success) {
        Serial.println("? Failed to initialize QMI8658!");
        Serial.println("Please check:");
        Serial.println("- Wiring connections (SDA=6, SCL=7)");
        Serial.println("- Power supply (3.3V)");
        Serial.println("- I2C address");
        while (1) {
            Serial.println("? Retrying in 5 seconds...");
            delay(5000);
        }
    }
    
    Serial.println("? QMI8658 initialized successfully!");
    Serial.print("WHO_AM_I: 0x");
    Serial.println(imu.getWhoAmI(), HEX);
    
    // Configure sensor settings
    Serial.println("\n?? Configuring sensor...");
    
    // Set accelerometer range (±8g)
    imu.setAccelRange(QMI8658_ACCEL_RANGE_8G);
    
    // Set accelerometer output data rate (1000Hz)
    imu.setAccelODR(QMI8658_ACCEL_ODR_1000HZ);
    
    // Set gyroscope range (±512dps)
    imu.setGyroRange(QMI8658_GYRO_RANGE_512DPS);
    
    // Set gyroscope output data rate (1000Hz)
    imu.setGyroODR(QMI8658_GYRO_ODR_1000HZ);
    
    // ? NEW: Configure units and precision
    Serial.println("\n?? Setting units and precision...");
    
    // Set units (DEFAULT: mg for accel, dps for gyro - matches most IMU displays)
    imu.setAccelUnit_mg(true);      // Use mg (like your screen: ACC_X = -965.82)
    imu.setGyroUnit_dps(true);      // Use dps (degrees per second)
    imu.setDisplayPrecision(6);     // 6 decimal places (like your screen)
    
    // Alternative ways to set units:
    // imu.setAccelUnit_mps2(true);  // Would use m/s² instead of mg
    // imu.setGyroUnit_rads(true);   // Would use rad/s instead of dps
    // imu.setDisplayPrecision(QMI8658_PRECISION_4); // 4 decimal places
    
    // Enable sensors
    imu.enableSensors(QMI8658_ENABLE_ACCEL | QMI8658_ENABLE_GYRO);
    
    Serial.println("? Configuration complete!");
    
    // Show current settings
    Serial.println("\n?? Current Settings:");
    Serial.print("   Accelerometer unit: ");
    Serial.println(imu.isAccelUnit_mg() ? "mg" : "m/s²");
    Serial.print("   Gyroscope unit: ");
    Serial.println(imu.isGyroUnit_dps() ? "dps" : "rad/s");
    Serial.print("   Display precision: ");
    Serial.print(imu.getDisplayPrecision());
    Serial.println(" decimal places");
    
    Serial.println("\n?? Starting sensor readings...");
    Serial.println("Time(ms)\tAcc_X(mg)\tAcc_Y(mg)\tAcc_Z(mg)\tGyro_X(dps)\tGyro_Y(dps)\tGyro_Z(dps)\tTemp(°C)");
    Serial.println("-----------------------------------------------------------------------------------------");
    
    delay(100); // Allow sensor to stabilize
}

void loop() {
    // Method 1: Read all sensor data at once (recommended)
    QMI8658_Data sensorData;
    
    if (imu.readSensorData(sensorData)) {
        Serial.print(millis());
        Serial.print("\t");
        Serial.print(sensorData.accelX, 6);
        Serial.print("\t");
        Serial.print(sensorData.accelY, 6);
        Serial.print("\t");
        Serial.print(sensorData.accelZ, 6);
        Serial.print("\t");
        Serial.print(sensorData.gyroX, 6);
        Serial.print("\t");
        Serial.print(sensorData.gyroY, 6);
        Serial.print("\t");
        Serial.print(sensorData.gyroZ, 6);
        Serial.print("\t");
        Serial.println(sensorData.temperature, 1);
    } else {
        Serial.println("? Failed to read sensor data!");
    }
    
    /* 
    // Method 2: Read sensors individually with specific units
    float ax, ay, az;
    float gx, gy, gz;
    float temp;
    
    // Read with default configured units
    if (imu.readAccel(ax, ay, az) && imu.readGyro(gx, gy, gz) && imu.readTemp(temp)) {
        Serial.print("?? Accel (mg): ");
        Serial.print(ax, 6); Serial.print(", ");
        Serial.print(ay, 6); Serial.print(", ");
        Serial.print(az, 6);
        
        Serial.print(" | Gyro (dps): ");
        Serial.print(gx, 6); Serial.print(", ");
        Serial.print(gy, 6); Serial.print(", ");
        Serial.print(gz, 6);
        
        Serial.print(" | ??? Temp: ");
        Serial.print(temp, 1);
        Serial.println("°C");
    }
    
    // Method 3: Read with specific units (if supported by your library)
    // Example: Force read in m/s² even if default is mg
    // if (imu.readAccel_mps2(ax, ay, az)) {
    //     Serial.print("Accel in m/s²: ");
    //     Serial.print(ax, 6); Serial.print(", ");
    //     Serial.print(ay, 6); Serial.print(", ");
    //     Serial.println(az, 6);
    // }
    */
    
    delay(50); // Read at 10Hz
}

#endif


#if 0

/**
 *
 * @license MIT License
 *
 * Copyright (c) 2024 lewis he
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 *
 * @file      QMI8658_PedometerExample.ino
 * @author    Lewis He (lewishe@outlook.com)
 * @date      2024-09-26
 *
 */
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include "SensorQMI8658.hpp"
#ifdef ARDUINO_T_BEAM_S3_SUPREME
#include <XPowersAXP2101.tpp>   //PMU Library https://github.com/lewisxhe/XPowersLib.git
#endif


#define USE_I2C              //Using the I2C interface

#ifdef USE_I2C
#ifndef SENSOR_SDA
#define SENSOR_SDA  1
#endif

#ifndef SENSOR_SCL
#define SENSOR_SCL  2
#endif

#else   /* SPI interface */

#ifndef SPI_MOSI
#define SPI_MOSI   (35)
#endif

#ifndef SPI_SCK
#define SPI_SCK    (36)
#endif

#ifndef SPI_MISO
#define SPI_MISO   (37)
#endif

#endif  /* USE_I2C*/

#ifndef IMU_CS
#define IMU_CS      34      // IMU CS PIN
#endif

#ifndef IMU_IRQ
#define IMU_IRQ     33      // IMU INT PIN
#endif

#ifndef OLED_SDA
#define OLED_SDA    22      // Display Wire SDA Pin
#endif

#ifndef OLED_SCL
#define OLED_SCL    21      // Display Wire SCL Pin
#endif

SensorQMI8658 qmi;

IMUdata acc;
IMUdata gyr;


void beginPower()
{
    // T_BEAM_S3_SUPREME The PMU voltage needs to be turned on to use the sensor
#if defined(ARDUINO_T_BEAM_S3_SUPREME)
    XPowersAXP2101 power;
    power.begin(Wire1, AXP2101_SLAVE_ADDRESS, 42, 41);
    power.disableALDO1();
    power.disableALDO2();
    delay(250);
    power.setALDO1Voltage(3300); power.enableALDO1();
    power.setALDO2Voltage(3300); power.enableALDO2();
#endif
}


void setup()
{
    Serial.begin(115200);
    while (!Serial);

    beginPower();

    bool ret = false;
#ifdef USE_I2C
    ret = qmi.begin(Wire, QMI8658_L_SLAVE_ADDRESS, SENSOR_SDA, SENSOR_SCL);
#else
#if defined(SPI_MOSI) && defined(SPI_SCK) && defined(SPI_MISO)
    ret = qmi.begin(SPI, IMU_CS, SPI_MOSI, SPI_MISO, SPI_SCK);
#else
    ret = qmi.begin(SPI, IMU_CS);
#endif
#endif

    if (!ret) {
        Serial.println("Failed to find QMI8658 - check your wiring!");
        while (1) {
            delay(1000);
        }
    }

    /* Get chip id*/
    Serial.print("Device ID:");
    Serial.println(qmi.getChipID(), HEX);


    if (qmi.selfTestAccel()) {
        Serial.println("Accelerometer self-test successful");
    } else {
        Serial.println("Accelerometer self-test failed!");
    }

    if (qmi.selfTestGyro()) {
        Serial.println("Gyroscope self-test successful");
    } else {
        Serial.println("Gyroscope self-test failed!");
    }


    qmi.configAccelerometer(
        /*
         * ACC_RANGE_2G
         * ACC_RANGE_4G
         * ACC_RANGE_8G
         * ACC_RANGE_16G
         * */
        SensorQMI8658::ACC_RANGE_4G,
        /*
         * ACC_ODR_1000H
         * ACC_ODR_500Hz
         * ACC_ODR_250Hz
         * ACC_ODR_125Hz
         * ACC_ODR_62_5Hz
         * ACC_ODR_31_25Hz
         * ACC_ODR_LOWPOWER_128Hz
         * ACC_ODR_LOWPOWER_21Hz
         * ACC_ODR_LOWPOWER_11Hz
         * ACC_ODR_LOWPOWER_3H
        * */
        SensorQMI8658::ACC_ODR_1000Hz,
        /*
        *  LPF_MODE_0     //2.66% of ODR
        *  LPF_MODE_1     //3.63% of ODR
        *  LPF_MODE_2     //5.39% of ODR
        *  LPF_MODE_3     //13.37% of ODR
        *  LPF_OFF        // OFF Low-Pass Fitter
        * */
        SensorQMI8658::LPF_MODE_0);




    qmi.configGyroscope(
        /*
        * GYR_RANGE_16DPS
        * GYR_RANGE_32DPS
        * GYR_RANGE_64DPS
        * GYR_RANGE_128DPS
        * GYR_RANGE_256DPS
        * GYR_RANGE_512DPS
        * GYR_RANGE_1024DPS
        * */
        SensorQMI8658::GYR_RANGE_64DPS,
        /*
         * GYR_ODR_7174_4Hz
         * GYR_ODR_3587_2Hz
         * GYR_ODR_1793_6Hz
         * GYR_ODR_896_8Hz
         * GYR_ODR_448_4Hz
         * GYR_ODR_224_2Hz
         * GYR_ODR_112_1Hz
         * GYR_ODR_56_05Hz
         * GYR_ODR_28_025H
         * */
        SensorQMI8658::GYR_ODR_896_8Hz,
        /*
        *  LPF_MODE_0     //2.66% of ODR
        *  LPF_MODE_1     //3.63% of ODR
        *  LPF_MODE_2     //5.39% of ODR
        *  LPF_MODE_3     //13.37% of ODR
        *  LPF_OFF        // OFF Low-Pass Fitter
        * */
        SensorQMI8658::LPF_MODE_3);




    /*
    * If both the accelerometer and gyroscope sensors are turned on at the same time,
    * the output frequency will be based on the gyroscope output frequency.
    * The example configuration is 896.8HZ output frequency,
    * so the acceleration output frequency is also limited to 896.8HZ
    * */
    qmi.enableGyroscope();
    qmi.enableAccelerometer();

    // Print register configuration information
    qmi.dumpCtrlRegister();



#if IMU_IRQ > 0
// If you want to enable interrupts, then turn on the interrupt enable
    qmi.enableINT(SensorQMI8658::INTERRUPT_PIN_1, true);
    qmi.enableINT(SensorQMI8658::INTERRUPT_PIN_2, false);
#endif

    Serial.println("Read data now...");

}


void loop()
{
    // When the interrupt pin is passed in through setPin,
    // the GPIO will be read to see if the data is ready.
    if (qmi.getDataReady()) {

        // Serial.print("Timestamp:");
        // Serial.print(qmi.getTimestamp());

        // if (qmi.getAccelerometer(acc.x, acc.y, acc.z)) {

        //     // Print to serial plotter
        //     Serial.print("ACCEL.x:"); Serial.print(acc.x); Serial.print(",");
        //     Serial.print("ACCEL.y:"); Serial.print(acc.y); Serial.print(",");
        //     Serial.print("ACCEL.z:"); Serial.print(acc.z); Serial.println();

        //     /*
        //     m2/s to mg
        //     Serial.print(" ACCEL.x:"); Serial.print(acc.x * 1000); Serial.println(" mg");
        //     Serial.print(",ACCEL.y:"); Serial.print(acc.y * 1000); Serial.println(" mg");
        //     Serial.print(",ACCEL.z:"); Serial.print(acc.z * 1000); Serial.println(" mg");
        //     */

        // }

        if (qmi.getGyroscope(gyr.x, gyr.y, gyr.z)) {


            // Print to serial plotter
            Serial.print("GYRO.x:"); Serial.print(gyr.x); Serial.print(",");
            Serial.print("GYRO.y:"); Serial.print(gyr.y); Serial.print(",");
            Serial.print("GYRO.z:"); Serial.print(gyr.z); Serial.println();


            // Serial.print(" GYRO.x:"); Serial.print(gyr.x); Serial.println(" degrees/sec");
            // Serial.print(",GYRO.y:"); Serial.print(gyr.y); Serial.println(" degrees/sec");
            // Serial.print(",GYRO.z:"); Serial.print(gyr.z); Serial.println(" degrees/sec");

        }

        // Serial.print("Temperature:");
        // Serial.print(qmi.getTemperature_C());
        // Serial.println(" degrees C");

    }
     delay(10);
}

#endif
