#include <Arduino.h>
#include <SPI.h>
#include <PlaneState.h>
#include <IMU.h>
#include <BARO.h>
#include <Flash.h>

#define SERIAL_TIMEOUT_MS   10000
#define LED_PIN             PC_14
#define IMU_FREQUENCY_HZ    1000
#define IMU_INTERVAL        (1000000 / IMU_FREQUENCY_HZ) // microseconds

using namespace Aura;

//------------------------------------------------------- CONSOLE PRINT DEBUG -------------------------------------------------------

bool serialDebug = false;

//-----------------------------------------------------------------------------------------------------------------------------------
// Global instances
namespace Aura {
    PlaneState planeState;
}
IMU        imu;
BARO       baro;
Flash16MB  flash;

SPIClass SPI_2(PB15, PB14, PB13);

// Scheduler state
uint32_t nextIMUUpdate = 0;
uint16_t imuCount      = 0;

bool highRateLog = false;
bool stabilisationDue = false;
bool baroDue          = false;
bool logDue           = false;
bool gpsDue           = false;

bool runningTest = false;

//-------------------------------------------------------   SETUP    -------------------------------------------------------

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  Serial.begin(115200);

  // Set debugging mode
  //imu.serialDebug <- Not implemented yet
  baro._serialDebug = serialDebug;
  flash._serialDebug = serialDebug;

  // SPI Devices
  imu.begin(IMU_FREQUENCY_HZ);
  SPI_2.begin(); baro.begin(SPI_2);
  flash.begin(); // after serial so debug messages are visible

  // 5 blinks to indicate flight systems ready
  for (int i = 0; i < 5; i++) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(200);
  }
  digitalWrite(LED_PIN, HIGH);

  nextIMUUpdate = micros(); // start scheduler from now
  planeState.flightStatus.mode = PlaneState::FlightStatus::Mode::UNARMED;
}

//-------------------------------------------------------    MAIN LOOP    -------------------------------------------------------

uint32_t runTestTill = 0;

void loop() {
  if (Serial.available() && !serialDebug) {
    uint8_t firstByte = Serial.read();
    if (flash.serialCommunication(firstByte)) {
      runningTest = true;
      runTestTill = millis() + 30000;
    }
  }

  if (runTestTill < millis() && runningTest) {
    runningTest = false;
    digitalWrite(LED_PIN, LOW);
    flash.endWrite();
  }

  uint32_t now = micros();
  if ((int32_t)(now - nextIMUUpdate) >= 0) { // signed difference: safe across the ~71 min micros() rollover
    nextIMUUpdate += IMU_INTERVAL;
    imuCount++;
    if (imuCount >= 1000) imuCount = 0; // wrap on a multiple of every divider below so task phase never jumps

    imu.update();

    // Set due flags
    if (imuCount % 2  == 0) highRateLog      = true; // 500Hz IMU accel
    if (imuCount % 10 == 0) stabilisationDue = true; // 100Hz orientation + baro
    if (imuCount % 20 == 0) baroDue          = true; // 50Hz baro read
    if (imuCount % 100 == 0) gpsDue          = true; // 10Hz

    // Logging — runs during test only
    if (runningTest) {
      if (highRateLog) {
        highRateLog = false;
        flash.writePacket((uint8_t*)&planeState.rawIMUAccel, sizeof(planeState.rawIMUAccel));
      } else if (stabilisationDue) {
        stabilisationDue = false;
        flash.writePacket((uint8_t*)&planeState.orientation, sizeof(planeState.orientation));
      } else if (baroDue) {
        baroDue = false;
        baro.update();
        flash.writePacket((uint8_t*)&planeState.barometer,   sizeof(planeState.barometer));
      } else if (gpsDue) {
        gpsDue = false;
      }
    } else {
      // Normal flight tasks when not testing
      if (stabilisationDue) {
        stabilisationDue = false;
        // stabilisation.update();
        // servos.update();
      } else if (baroDue) {
        baroDue = false;
        baro.update();
      } else if (gpsDue) {
        gpsDue = false;
        // gps.update();
        // 10 Hz orientation print for serial plotting:
        if (serialDebug)
        {
          Serial.println(">Roll" + String(planeState.orientation.roll) + ",Pitch" + String(planeState.orientation.pitch) + ",Yaw" + String(planeState.orientation.yaw));
        }
      }
    }
  }
}