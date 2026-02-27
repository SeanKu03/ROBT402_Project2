#ifndef IMU_SENSOR_H
#define IMU_SENSOR_H

#include "I2CDevice.h"
#include <cmath>
#include <chrono>

class IMUSensor {
private:
    I2CDevice accelGyro;
    I2CDevice mag;

    // Madgwick filter quaternion
    float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
    float beta = 0.1f; 

    std::chrono::steady_clock::time_point lastUpdate;

    int16_t read16(I2CDevice& device, unsigned char regLow, unsigned char regHigh) {
        int low = device.readRegister(regLow);
        int high = device.readRegister(regHigh);
        return (int16_t)((high << 8) | low);
    }

public:
    // Address 0x6B for LSM6DS33, 0x1E for LIS3MDL [cite: 219]
    IMUSensor() : accelGyro(1, 0x6b), mag(1, 0x1e) {
        lastUpdate = std::chrono::steady_clock::now();
    }

    void initialize() {
        // LSM6DS33 Accelerometer & Gyro
        accelGyro.writeRegister(0x10, 0x20); // Accel: 26Hz, +/- 2g 
        accelGyro.writeRegister(0x11, 0x24); // Gyro: 26Hz, +/- 500 dps 
        
        // LIS3MDL Magnetometer
        mag.writeRegister(0x20, 0x1C); // CTRL_REG1: 5Hz Output [cite: 295, 300]
        mag.writeRegister(0x21, 0x00); // CTRL_REG2: +/- 4 gauss [cite: 295, 300]
        mag.writeRegister(0x22, 0x00); // CTRL_REG3: Continuous conversion mode
        
        std::cout << "9-Axis IMU Hardware Initialized to Project Specs." << std::endl;
    }

    void readRawData(float &ax, float &ay, float &az, 
                     float &gx, float &gy, float &gz, 
                     float &mx, float &my, float &mz) {
                         
        // Read Gyro (Starts at 0x22) [cite: 287]
        int16_t raw_gx = read16(accelGyro, 0x22, 0x23);
        int16_t raw_gy = read16(accelGyro, 0x24, 0x25);
        int16_t raw_gz = read16(accelGyro, 0x26, 0x27);

        // Read Accel (Starts at 0x28)
        int16_t raw_ax = read16(accelGyro, 0x28, 0x29);
        int16_t raw_ay = read16(accelGyro, 0x2A, 0x2B);
        int16_t raw_az = read16(accelGyro, 0x2C, 0x2D);

        // Read Mag (LIS3MDL starts at 0x28)
        int16_t raw_mx = read16(mag, 0x28, 0x29);
        int16_t raw_my = read16(mag, 0x2A, 0x2B);
        int16_t raw_mz = read16(mag, 0x2C, 0x2D);

        // Scaling factors
        ax = raw_ax * 0.000061f; 
        ay = raw_ay * 0.000061f; 
        az = raw_az * 0.000061f;
        
        float gyroScale = 0.0175f * (M_PI / 180.0f);
        gx = raw_gx * gyroScale; 
        gy = raw_gy * gyroScale; 
        gz = raw_gz * gyroScale;

        mx = raw_mx * 0.000146f; 
        my = raw_my * 0.000146f; 
        mz = raw_mz * 0.000146f;
    }

    // 6-DOF Madgwick Algorithm (using Accel and Gyro only for the visualization)
    void updateMadgwick(float gx, float gy, float gz, float ax, float ay, float az) {
        auto now = std::chrono::steady_clock::now();
        std::chrono::duration<float> fs = now - lastUpdate;
        float dt = fs.count();
        lastUpdate = now;

        float recipNorm;
        float s0, s1, s2, s3;
        float qDot1, qDot2, qDot3, qDot4;
        float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2 ,_8q1, _8q2, q0q0, q1q1, q2q2, q3q3;

        qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
        qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
        qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
        qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

        if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
            recipNorm = 1.0f / std::sqrt(ax * ax + ay * ay + az * az);
            ax *= recipNorm; ay *= recipNorm; az *= recipNorm;

            _2q0 = 2.0f * q0; _2q1 = 2.0f * q1; _2q2 = 2.0f * q2; _2q3 = 2.0f * q3;
            _4q0 = 4.0f * q0; _4q1 = 4.0f * q1; _4q2 = 4.0f * q2; _8q1 = 8.0f * q1; _8q2 = 8.0f * q2;
            q0q0 = q0 * q0; q1q1 = q1 * q1; q2q2 = q2 * q2; q3q3 = q3 * q3;

            s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
            s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
            s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
            s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;
            
            recipNorm = 1.0f / std::sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
            s0 *= recipNorm; s1 *= recipNorm; s2 *= recipNorm; s3 *= recipNorm;

            qDot1 -= beta * s0; qDot2 -= beta * s1; qDot3 -= beta * s2; qDot4 -= beta * s3;
        }

        q0 += qDot1 * dt; q1 += qDot2 * dt; q2 += qDot3 * dt; q3 += qDot4 * dt;

        recipNorm = 1.0f / std::sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        q0 *= recipNorm; q1 *= recipNorm; q2 *= recipNorm; q3 *= recipNorm;
    }

    void getQuaternion(double &w, double &x, double &y, double &z) {
        w = q0; x = q1; y = q2; z = q3;
    }
};

#endif
