#pragma once
#include "Adafruit_Sensor.h"
enum { MPU6050_RANGE_8_G, MPU6050_RANGE_500_DEG, MPU6050_BAND_44_HZ };
struct Adafruit_MPU6050 {
  bool begin(int addr);
  void setAccelerometerRange(int) {}
  void setGyroRange(int) {}
  void setFilterBandwidth(int) {}
  void getEvent(sensors_event_t *a, sensors_event_t *g, sensors_event_t *t);
};
