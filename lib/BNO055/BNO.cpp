
#include <Arduino.h>
#include <BNO.h>
#include <Wire.h>

void BNO::Init(TwoWire& Wire)
{
    Wire.beginTransmission(BNO_ADDR);
    Wire.write(OPR_MODE);
    Wire.write(IMU_REGISTER);
    Wire.endTransmission();

    Wire.beginTransmission(BNO_ADDR);
    Wire.write(UNIT_REGISTER);
    Wire.write(STANDARD_UNITS);
    Wire.endTransmission();
}

float BNO::GetYaw(TwoWire& Wire)
{
    Wire.beginTransmission(BNO_ADDR);
    Wire.write(YAW_LSB_REGISTER);
    Wire.endTransmission();

    Wire.requestFrom(BNO_ADDR, 2);
    Lsb = Wire.read();
    Msb = Wire.read();
    RawYaw = (Msb << 8) | Lsb;
    Yaw = RawYaw / 16; // conversion for euler angle

    return (float)Yaw;
}
