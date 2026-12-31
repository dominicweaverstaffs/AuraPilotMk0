#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <ICM42688.h>
#include <MadgwickAHRS.h>
#include <PlaneState.h>

#define IMU_CS_PIN PA4

class IMU {
public:
    void begin(uint32_t filterFrequency = 100); //Default to 100Hz filter frequency

    void update() {IMURead();} //Public update function that calls the private IMURead function
private:
    ICM42688 *icm42688;
    Madgwick filter;

    SPIClass &spi = SPI;
    int csPin;
    unsigned long spiFreq = 80000000; // requested 80 MHz; the core clamps to the nearest SPI1 prescaler. TODO: drop to <= 24 MHz (ICM-42688-P datasheet max)

    void IMURead();
};