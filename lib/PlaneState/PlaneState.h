#pragma once
#include <Arduino.h> // also pulls in stdint, belt and braces

namespace Aura {
  struct PlaneState {
    bool UsingGPS = true; //Whether GPS is being used for navigation, if false there will be no velocity estimate beside vertical velocity.

    struct __attribute__((packed)) FlightStatus {
        uint8_t id = 0x01;
        uint32_t timestamp;
        enum class Mode : int8_t {
            //EMERGENCY     = -2,
            DATATRANSFER  = -1,
            UNARMED       =  0,
            ARMED         =  1,
            //STABILISED    =  2,
            //RTL           =  3,
        };
        Mode mode = Mode::UNARMED;
    } flightStatus;

    struct __attribute__((packed)) Orientation {
        uint8_t id = 0x02;
        uint32_t timestamp;
        float roll;
        float pitch;
        float yaw;
        float rollRate;
        float pitchRate;
        float yawRate;
    } orientation;

    struct __attribute__((packed)) RawIMUAccel {
        uint8_t id = 0x03;
        uint32_t timestamp;
        float accX;
        float accY;
        float accZ;
    } rawIMUAccel;

    struct __attribute__((packed)) Barometer {
        uint8_t id = 0x04;
        uint32_t timestamp;
        float height;
        float pressure;
        float temperature;
    } barometer;

    struct __attribute__((packed)) Velocity {
        uint8_t id = 0x05;
        uint32_t timestamp;
        float velX;
        float velY;
        float velZ;
    } velocity;

    struct __attribute__((packed)) GPS {
        uint8_t id = 0x06;
        uint32_t timestamp;
        double latitude;
        double longitude;
        float altitude;
        float velocityForward;
        float velocityLateral;
        uint8_t satellites;
        float hdop;
    } gps;

    struct __attribute__((packed)) RadioInput {
        uint8_t id = 0x07;
        uint32_t timestamp;
        uint16_t channels[8];
        uint8_t rssi;
        bool connected;
    } radio;

    struct __attribute__((packed)) Battery {
        uint8_t id = 0x08;
        uint32_t timestamp;
        uint32_t voltage;
    } battery;
  };

  extern PlaneState planeState;
}