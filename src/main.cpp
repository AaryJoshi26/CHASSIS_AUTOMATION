#include <Arduino.h>
#include <BNO.h>
#include <PID.h>
#include <Ps3Controller.h>
#include <Wire.h>
#include <math.h>

//------- PIN DEFINITIONS--------//
#define PWM_A 26
#define PWM_B 14
#define PWM_C 33

#define DIR_A 25
#define DIR_B 27
#define DIR_C 32

#define RELAY 4
#define LED 2

#define BNO_WIRE Wire

#define ENC_X_A 18
#define ENC_X_B 19

#define ENC_Y_A 16
#define ENC_Y_B 17

#define CHANNEL_A 0
#define CHANNEL_B 1
#define CHANNEL_C 2

#define FREQ 1000
#define RESOLUTION 8
#define PWM 200

#define KP_W 6.0
#define KI_W 0.02
#define KD_W 0.5

#define PPR 600
#define WHEEL_DIA 47.42f

#define DEBUG
//------- GLOBAL VARIABLES-------//
float ps_x, ps_y, ps_w;
float f_a, f_b, f_c;
float finalX, finalY, finalW;
float speed_a, speed_b, speed_c;

long CordX = 0.0;
long CordY = 0.0;

float pid_w = 0.0;
float pid_y = 0.0;
float pid_x = 0.0;

float kpX = 1.0, kiX = 0.01, kdX = 0.1;
float kpY = 1.2, kiY = 0.01, kdY = 0.5;

float currentYaw = 0.0;

float setPointYaw = 0.0;
long setPointY = 1000.0;
long setPointX = 0.0;

volatile long pulsesOfX = 0.0;
volatile long pulsesOfY = 0.0;

bool relayState = false;
bool yawLock = false;
bool autoEnable = false;
bool setAll = true;

//------- OBJECTS-------//

BNO bno;
PID PidW(KP_W, KI_W, KD_W, 200.0f, 100.0f);
PID PidY(PidY.kp, PidY.ki, PidY.kd, 150.0f, 100.0f);
PID PidX(PidX.kp, PidX.ki, PidX.kd, 150.0f, 100.0f);

//------- FUNCTION DECLARATIONS-----//
void motion(float, float, float);
void finalVals(float, float, float);
void pidTune();
void isrForX();
void isrForY();

long getDistX();
long getDistY();

void setup()
{
    // put your setup code here, to run once:
    Serial.begin(115200);

    Ps3.begin("00:1a:7d:da:71:15");

    Wire.begin();

    ledcSetup(CHANNEL_A, FREQ, RESOLUTION);
    ledcAttachPin(PWM_A, CHANNEL_A);

    ledcSetup(CHANNEL_B, FREQ, RESOLUTION);
    ledcAttachPin(PWM_B, CHANNEL_B);

    ledcSetup(CHANNEL_C, FREQ, RESOLUTION);
    ledcAttachPin(PWM_C, CHANNEL_C);

    pinMode(DIR_A, OUTPUT);
    pinMode(DIR_B, OUTPUT);
    pinMode(DIR_C, OUTPUT);

    pinMode(RELAY, OUTPUT);
    pinMode(LED, OUTPUT);

    pinMode(ENC_X_A, INPUT_PULLUP);
    pinMode(ENC_X_B, INPUT_PULLUP);

    pinMode(ENC_Y_A, INPUT_PULLUP);
    pinMode(ENC_Y_B, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(ENC_X_A), isrForX, FALLING);
    attachInterrupt(digitalPinToInterrupt(ENC_Y_A), isrForY, FALLING);
}

void loop()
{
    // put your main code here, to run repeatedly:
    static unsigned long lastUpdate = 0;
    unsigned long now = millis();

    if (now - lastUpdate > 300) {

        if (Ps3.data.button.triangle) {
            relayState = !relayState;
            digitalWrite(RELAY, relayState);
            digitalWrite(LED, relayState);
        }

        if (Ps3.data.button.cross)
            yawLock = !yawLock;

        if (Ps3.data.button.l1)
            autoEnable = !autoEnable;

        if (Ps3.data.button.r1) {
            pulsesOfY = 0.0;
            pulsesOfX = 0.0;
            CordX = 0.0;
            CordY = 0.0;
        }

        lastUpdate = now;
    }

    if (relayState) {

        if (setAll) {
            pulsesOfX = 0;
            pulsesOfY = 0;
            bno.Init(BNO_WIRE);
            setAll = false;
        }

        currentYaw = bno.GetYaw(BNO_WIRE);

        ps_x = Ps3.data.analog.stick.lx;
        ps_y = Ps3.data.analog.stick.ly;
        ps_w = Ps3.data.analog.stick.rx;

        if (ps_x > -20 && ps_x < 20)
            ps_x = 0;

        if (ps_y > -30 && ps_y < 30)
            ps_y = 0;

        if (ps_w > -20 && ps_w < 20)
            ps_w = 0;

        setPointYaw = (currentYaw > 180.0) ? 359.0 : 0.0;

        CordX = getDistX();
        CordY = getDistY();

        pid_w = PidW.get_pid(setPointYaw - currentYaw, 2);
        pid_y = PidY.get_pid(setPointY - CordY, 2);
        pid_x = PidX.get_pid(setPointX - CordX, 2);

        if (abs(setPointY - CordY) < 10)
            finalY = 0;

        if (abs(setPointX - CordX) < 10)
            finalX = 0;

        if (abs(setPointYaw - currentYaw) < 2.0)
            finalW = 0;

        finalW = (yawLock) ? pid_w : ps_w;
        finalY = (autoEnable) ? -pid_y : ps_y;
        finalX = (autoEnable) ? -pid_x : ps_x;

        finalVals(finalX, finalY, finalW);

        pidTune();
    }

#ifdef DEBUG
    // Serial.print("Speed A: ");
    // Serial.print(speed_a);
    // Serial.print(" | Speed B: ");
    // Serial.print(speed_b);
    // Serial.print(" | Speed C: ");
    // Serial.print(speed_c);

    Serial.print(" |X: ");
    Serial.print(finalX);
    Serial.print(" | Y: ");
    Serial.print(finalY);
    Serial.print(" | W: ");
    Serial.print(finalW);

    Serial.print(" KPW: ");
    Serial.print(PidW.kp);
    Serial.print(" KIW: ");
    Serial.print(PidW.ki);
    Serial.print(" KDW: ");
    Serial.print(PidW.kd);

    Serial.print(" KPY: ");
    Serial.print(PidY.kp);
    // Serial.print(" KIY: ");
    // Serial.print(PidY.ki);
    Serial.print(" KDY: ");
    Serial.print(PidY.kd);

    Serial.print(" KPX: ");
    Serial.print(PidX.kp);
    // Serial.print(" KIY: ");
    // Serial.print(PidY.ki);
    Serial.print(" KDX: ");
    Serial.print(PidX.kd);

    // Serial.print(" ERROR: ");
    // Serial.print(setPoint - currentYaw);
    // Serial.print(" YAW: ");
    // Serial.print(currentYaw);

    // Serial.print(" X_COUNT: ");
    // Serial.print(pulsesOfX);

    // Serial.print(" Y_COUNT: ");
    // Serial.print(pulsesOfY);

    Serial.print(" X_CORD: ");
    Serial.print(CordX);

    Serial.print(" Y_CORD: ");
    Serial.print(CordY);

    Serial.print(" Y ERROR: ");
    Serial.print(setPointY - CordY);

    Serial.print(" X ERROR: ");
    Serial.print(setPointX - CordX);

    Serial.print("\n");

#endif
}

void finalVals(float xData, float yData, float wData)
{
    float valX = xData / 128;
    float valY = yData / 128;
    float valW = wData / 128;

    motion(valX, valY, valW);
}

void motion(float x, float y, float w)
{

    f_a = (x * 0.66 + y * 0 + w * 0.33);
    f_b = (x * -0.33 + y * -0.57 + w * 0.33);
    f_c = (x * -0.33 + y * 0.57 + w * 0.33);

    speed_a = (PWM * abs(f_a));
    speed_b = (PWM * abs(f_b));
    speed_c = (PWM * abs(f_c));

    digitalWrite(DIR_A, (f_a > 0) ? 1 : 0);
    digitalWrite(DIR_B, (f_b > 0) ? 0 : 1);
    digitalWrite(DIR_C, (f_c > 0) ? 1 : 0);

    ledcWrite(CHANNEL_A, speed_a);
    ledcWrite(CHANNEL_B, speed_b);
    ledcWrite(CHANNEL_C, speed_c);
}
void pidTune()
{
    static unsigned long lastUpdate = 0;
    unsigned long now = millis();

    if (now - lastUpdate > 300) {
        if (Ps3.data.button.up)
            kpY += 0.1;
        if (Ps3.data.button.down)
            kpY -= 0.1;
        if (Ps3.data.button.right)
            kdY += 0.1;
        if (Ps3.data.button.left)
            kdY -= 0.1;

        if (Ps3.data.button.l2)
            kpX += 0.1;
        if (Ps3.data.button.r2)
            kpX -= 0.1;
        if (Ps3.data.button.circle)
            kdX += 0.1;
        if (Ps3.data.button.square)
            kdX -= 0.1;

        PidY.kp = kpY;
        PidY.ki = kiY;
        PidY.kd = kdY;
        PidX.kp = kpX;
        PidX.ki = kiX;
        PidX.kd = kdX;

        lastUpdate = now;
    }
}

void isrForX()
{
    if (digitalRead(ENC_X_B)) {
        pulsesOfX++;
    } else {
        pulsesOfX--;
    }
}

void isrForY()
{
    if (!digitalRead(ENC_Y_B)) {
        pulsesOfY++;
    } else {
        pulsesOfY--;
    }
}
long getDistX()
{
    long distanceX = (pulsesOfX * (M_PI * WHEEL_DIA)) / PPR;
    return distanceX;
}
long getDistY()
{
    long distanceY = (pulsesOfY * (M_PI * WHEEL_DIA)) / PPR;
    return distanceY;
}