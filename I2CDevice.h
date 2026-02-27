#ifndef I2C_DEVICE_H
#define I2C_DEVICE_H

#include <iostream>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>

class I2CDevice {
private:
    int file;
    int bus;
    int deviceAddress;

public:
    I2CDevice(int bus, int address) : bus(bus), deviceAddress(address) {
        char filename[20];
        snprintf(filename, 19, "/dev/i2c-%d", bus);
        file = open(filename, O_RDWR);
        if (file < 0) {
            std::cerr << "Failed to open the I2C bus." << std::endl;
        }
        if (ioctl(file, I2C_SLAVE, deviceAddress) < 0) {
            std::cerr << "Failed to acquire bus access and/or talk to slave." << std::endl;
        }
    }

    ~I2CDevice() {
        if (file >= 0) close(file);
    }

    void writeRegister(unsigned char reg, unsigned char value) {
        unsigned char buffer[2] = {reg, value};
        if (write(file, buffer, 2) != 2) {
            std::cerr << "Failed to write to the I2C bus." << std::endl;
        }
    }

    int readRegister(unsigned char reg) {
        if (write(file, &reg, 1) != 1) {
            return -1;
        }
        unsigned char buffer[1];
        if (read(file, buffer, 1) != 1) {
            return -1;
        }
        return buffer[0];
    }
};

#endif
