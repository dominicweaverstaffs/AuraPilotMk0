// BARO.cpp
#include "BARO.h"
#include <math.h>

using namespace Aura;

void BARO::begin(SPIClass &spiRef) {
    spi   = &spiRef;          // store pointer
    csPin = BARO_CS_PIN;
    pinMode(csPin, OUTPUT);
    digitalWrite(csPin, HIGH);
    readCoefficients();
    writeRegister(REG_MEAS_CFG, 0x07);
    delay(50);
}

void BARO::update() {
    if (!coefficientsRead) return;

    uint8_t buf[3];

    readRegisters(REG_TMP_B2, buf, 3);
    uint32_t rawT_raw = ((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | buf[2];
    int32_t rawT = signExtend24(rawT_raw);

    readRegisters(REG_PSR_B2, buf, 3);
    uint32_t rawP_raw = ((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | buf[2];
    int32_t rawP = signExtend24(rawP_raw);

    float scaledT = rawT / tempScale;
    float scaledP = rawP / pressureScale;

    planeState.barometer.temperature = scaledT * c1 + c0 / 2.0f;
    planeState.barometer.pressure    = c00 + scaledP * (c10 + scaledP * (c20 + scaledP * c30))
                                       + scaledT * (c01 + scaledP * (c11 + scaledP * c21));
    planeState.barometer.timestamp   = millis();

    if (planeState.barometer.pressure > 0.0f && !isnan(planeState.barometer.pressure))
        planeState.barometer.height = 44330.77f * (1.0f - powf(planeState.barometer.pressure / 101325.0f, 0.1903f));
    else
        planeState.barometer.height = 0.0f;

}

void BARO::readCoefficients() {
    writeRegister(0x0C, 0x89);
    delay(50);

    while (!(readRegister(REG_MEAS_CFG) & 0x40)) delay(1);
    while (!(readRegister(REG_MEAS_CFG) & 0x80)) delay(1);

    uint8_t coefBuf[18];
    readRegisters(REG_COEF_START, coefBuf, sizeof(coefBuf));

    c0 = ((uint16_t)coefBuf[0] << 4) | (((uint16_t)coefBuf[1] >> 4) & 0x0F);
    if (c0 & 0x0800) c0 -= 0x1000;

    c1 = (((uint16_t)coefBuf[1] & 0x0F) << 8) | coefBuf[2];
    if (c1 & 0x0800) c1 -= 0x1000;

    c00 = ((uint32_t)coefBuf[3] << 12) | ((uint32_t)coefBuf[4] << 4) |
          (((uint32_t)coefBuf[5] >> 4) & 0x0F);
    if (c00 & 0x080000) c00 -= 0x100000;

    c10 = (((uint32_t)coefBuf[5] & 0x0F) << 16) | ((uint32_t)coefBuf[6] << 8) |
          (uint32_t)coefBuf[7];
    if (c10 & 0x080000) c10 -= 0x100000;

    c01 = ((uint16_t)coefBuf[8]  << 8) | (uint16_t)coefBuf[9];
    if (c01 & 0x8000) c01 -= 0x10000;

    c11 = ((uint16_t)coefBuf[10] << 8) | (uint16_t)coefBuf[11];
    if (c11 & 0x8000) c11 -= 0x10000;

    c20 = ((uint16_t)coefBuf[12] << 8) | (uint16_t)coefBuf[13];
    if (c20 & 0x8000) c20 -= 0x10000;

    c21 = ((uint16_t)coefBuf[14] << 8) | (uint16_t)coefBuf[15];
    if (c21 & 0x8000) c21 -= 0x10000;

    c30 = ((uint16_t)coefBuf[16] << 8) | (uint16_t)coefBuf[17];
    if (c30 & 0x8000) c30 -= 0x10000;

    uint8_t coefSrce    = readRegister(REG_COEF_SRCE);
    uint8_t tmpCoefSrce = (coefSrce & 0x80) >> 7;

    const uint8_t oversample_setting = 4;
    writeRegister(REG_PRS_CFG, (6 << 4) | oversample_setting);
    writeRegister(REG_TMP_CFG, (6 << 4) | oversample_setting | (tmpCoefSrce << 7));
    writeRegister(REG_CFG_REG, 0x0C);
    writeRegister(REG_MEAS_CFG, 0x07);

    tempScale     = oversample_scalefactor[oversample_setting];
    pressureScale = oversample_scalefactor[oversample_setting];

    coefficientsRead = true;
    delay(100);
    Serial.println("DPS310 initialised");

    serialDebug("c0= " + String(c0));
    serialDebug("c1= " + String(c1));
    serialDebug("tempScale=" + String(tempScale));
}

int32_t BARO::signExtend24(uint32_t val) {
    if (val & 0x800000) return (int32_t)(val | 0xFF000000);
    return (int32_t)val;
}

void BARO::readRegisters(uint8_t reg, uint8_t *buf, size_t len) {
    spi->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
    digitalWrite(csPin, LOW);
    spi->transfer(reg | 0x80);
    for (size_t i = 0; i < len; i++) buf[i] = spi->transfer(0x00);
    digitalWrite(csPin, HIGH);
    spi->endTransaction();
}

uint8_t BARO::readRegister(uint8_t reg) {
    spi->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
    digitalWrite(csPin, LOW);
    spi->transfer(reg | 0x80);
    uint8_t v = spi->transfer(0x00);
    digitalWrite(csPin, HIGH);
    spi->endTransaction();
    return v;
}

void BARO::writeRegister(uint8_t reg, uint8_t val) {
    spi->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
    digitalWrite(csPin, LOW);
    spi->transfer(reg & 0x7F);
    spi->transfer(val);
    digitalWrite(csPin, HIGH);
    spi->endTransaction();
}

const int32_t BARO::oversample_scalefactor[] = {
    524288, 1572864, 3670016, 7864320,
    253952, 516096,  1040384, 2088960
};

// SERIAL DEBUG
void BARO::serialDebug(String input) 
{
    if (_serialDebug) Serial.println(input);
}