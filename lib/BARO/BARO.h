// BARO.h
#pragma once
#include <SPI.h>
#include <Arduino.h>
#include <PlaneState.h>

#define BARO_CS_PIN PC13

class BARO {
public:
    void begin(SPIClass &spiRef);
    void update();

    bool _serialDebug = false;

private:
    SPIClass *spi = nullptr;  // pointer instead of reference
    int csPin;

    int16_t c0, c1;
    int32_t c00, c10, c01, c11, c20, c21, c30;
    float tempScale, pressureScale;

    bool coefficientsRead = false;

    const uint8_t REG_PSR_B2     = 0x00;
    const uint8_t REG_TMP_B2     = 0x03;
    const uint8_t REG_COEF_START = 0x10;
    const uint8_t REG_PRS_CFG    = 0x06;
    const uint8_t REG_TMP_CFG    = 0x07;
    const uint8_t REG_MEAS_CFG   = 0x08;
    const uint8_t REG_CFG_REG    = 0x09;
    const uint8_t REG_COEF_SRCE  = 0x28;

    void readCoefficients();
    void readRegisters(uint8_t reg, uint8_t *buf, size_t len);
    uint8_t readRegister(uint8_t reg);
    void writeRegister(uint8_t reg, uint8_t val);
    static const int32_t oversample_scalefactor[];
    int32_t signExtend24(uint32_t val);

    void serialDebug(String input);
};