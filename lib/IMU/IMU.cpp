#include <IMU.h>

using namespace Aura;

void IMU::begin(uint32_t filterFrequency) {
    pinMode(IMU_CS_PIN, OUTPUT);
    digitalWrite(IMU_CS_PIN, HIGH);

    icm42688 = new ICM42688(spi, IMU_CS_PIN, spiFreq);
    icm42688->begin();

    filter.begin(filterFrequency);

    if (filterFrequency == 1000)
        filter.setBeta(0.004f);
    else if (filterFrequency == 100)
        filter.setBeta(0.04f);
}

void IMU::IMURead() {
    icm42688->getAGT();

    planeState.rawIMUAccel.accX = icm42688->accX();
    planeState.rawIMUAccel.accY = icm42688->accY();
    planeState.rawIMUAccel.accZ = icm42688->accZ();
    planeState.rawIMUAccel.timestamp = millis();

    filter.updateIMU(icm42688->gyrX(), icm42688->gyrY(), icm42688->gyrZ(), planeState.rawIMUAccel.accX, planeState.rawIMUAccel.accY, planeState.rawIMUAccel.accZ);
    planeState.orientation.roll = filter.getRoll();
    planeState.orientation.pitch = filter.getPitch();
    planeState.orientation.yaw = filter.getYaw();
    planeState.orientation.timestamp = millis();
    planeState.orientation.pitchRate = icm42688->gyrY();
    planeState.orientation.rollRate = icm42688->gyrX();
    planeState.orientation.yawRate = icm42688->gyrZ();

    //if (GPS) //Then estimate velocity using complementary filter
}