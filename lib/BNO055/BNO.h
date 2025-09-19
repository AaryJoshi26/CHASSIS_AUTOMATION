#pragma once

#include <Wire.h>

#define OPR_MODE 0x3D
#define IMU_REGISTER 0x08
#define BNO_ADDR 0x28
#define YAW_LSB_REGISTER 0x1A
#define UNIT_REGISTER 0x3B
#define STANDARD_UNITS 0x00

class BNO {
private:
    int8_t Lsb;
    int8_t Msb;
    int16_t RawYaw;
    int16_t Yaw;

public:
    void Init(TwoWire& Wire);
    float GetYaw(TwoWire& Wire);
};