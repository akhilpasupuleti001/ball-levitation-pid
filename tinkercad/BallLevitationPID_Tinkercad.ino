/*
 * ============================================================================
 *  BALL LEVITATION WITH PID CONTROL (16 Hz / Ts = 62.5 ms)
 *  Politecnico di Milano Reference Design — Tinkercad Circuits Implementation
 * ============================================================================
 *  Hardware Pinout:
 *    D9  (OUT) : Hand Target HC-SR04 TRIG  -> measures target height r (%)
 *    D10 (IN)  : Hand Target HC-SR04 ECHO
 *    D4  (OUT) : Ball Height HC-SR04 TRIG  -> measures ball height y (%)
 *    D7  (IN)  : Ball Height HC-SR04 ECHO
 *    D3  (PWM) : Fan Power Stage (TIP120 / MJE800 Darlington switching 30-32V)
 *    D11 (PWM) : "Touchless Lamp" RGB LED via NPN BJT (brighter as ball rises)
 *    D5  (IN)  : ON / OFF Toggle Pushbutton (10k pull-down to GND)
 *    D2  (OUT) : System ON / OFF Status LED (Green)
 *    A4  (SDA) : I2C LCD Display (shows r%, y%, active Zone A/B/C, Fan u%)
 *    A5  (SCL) : I2C LCD Display
 * ============================================================================
 */

#include <Wire.h>
#include <Adafruit_LiquidCrystal.h>

// Tinkercad I2C 16x2 LCD (MCP23008 backpack at default address 0x20 -> 0)
Adafruit_LiquidCrystal lcd(0);

// ---- Pin Definitions (matches original AirBallLevitation.ino) ----
const int trigPinHand  = 9;   // Hand target ultrasonic sensor TRIG
const int echoPinHand  = 10;  // Hand target ultrasonic sensor ECHO
const int trigPinBall  = 4;   // Ball height ultrasonic sensor TRIG
const int echoPinBall  = 7;   // Ball height ultrasonic sensor ECHO
const int fanPin       = 3;   // PWM output -> TIP120/MJE800 fan driver (0-32 V)
const int tubeLightPin = 11;  // PWM output -> NPN transistor Touchless Lamp RGB LED
const int ledPin       = 2;   // Green ON/OFF indicator LED
const int buttonPin    = 5;   // ON/OFF toggle pushbutton (active HIGH)

// ---- Tube & Ball Geometry (Slides 4 & 12) ----
const double upperGap  = 1.0;   // Top dead-zone below ball sensor [cm]
const double lowerGap  = 10.0;  // Hand sensor zero-reference offset [cm]
const double columnL   = 38.5;  // Effective working tube height [cm]
const double ballDiam  = 4.0;   // 40 mm ping-pong ball (2.7 g) [cm]
const double PREV_REF  = 50.0;  // Default target height if hand out of range [%]
const unsigned long maxWaitUs = (unsigned long)(columnL * 3.5 / 0.0343);

// ---- 3-Zone Gain-Scheduled PID Constants (Slides 7, 9, 10) ----
const double samplingTime = 0.0625;        // Ts = 62.5 ms -> 16 Hz loop
const unsigned long loopPeriodMs = 62;     // Fixed millis() frame target (~62.5 ms)

// Zone A (0 - 18 %): Turbulent jet near fan -> 3x higher Kp
const double intTimea = 0.40 * 2.0;        // Ti = 0.80 s
const double difTimea = 0.02 * 0.77;       // Td = 0.0154 s
const double Kpa      = 0.70 * 3.0;        // Kp = 2.10
const double Kia      = Kpa / intTimea;    // Ki = 2.625 /s
const double Kda      = Kpa * difTimea;    // Kd = 0.03234 s

// Zone B (18 - 64 %): Main smooth-air working zone
const double intTimeb = 0.50 * 3.2;        // Ti = 1.60 s
const double difTimeb = 0.012 * 2.2;       // Td = 0.0264 s
const double Kpb      = 0.35 * 2.0;        // Kp = 0.70
const double Kib      = Kpb / intTimeb;    // Ki = 0.4375 /s
const double Kdb      = Kpb * difTimeb;    // Kd = 0.01848 s

// Zone C (64 - 85 %): Upper smooth air, very sensitive (>85% cuts fan off)
const double intTimec = 0.50 * 3.2;        // Ti = 1.60 s
const double difTimec = 0.014 * 1.1;       // Td = 0.0154 s
const double Kpc      = 0.45 * 1.65;       // Kp = 0.7425
const double Kic      = Kpc / intTimec;    // Ki = 0.4641 /s
const double Kdc      = Kpc * difTimec;    // Kd = 0.01143 s

// Zone & Touchless Lamp thresholds [%]
const int limitAB        = 18;
const int limitBC        = 64;
const int safetyCutoff   = 85;
const int intensLowerLim = 10;
const int intensUpperLim = 80;

// ---- Runtime State Variables ----
double ref             = PREV_REF;
double previousRef     = PREV_REF;
double ballPos         = 0.0;
double previousBallPos = 0.0;  // Tracks zone transitions
double prevBallPos     = 0.0;  // Updated every tick for D-on-measurement (Slide 11 Fix #1)

double controlP     = 0.0;
double controlI     = 0.0;
double controlD     = 0.0;
double control      = 0.0;
double err          = 0.0;
double prevControlI = 0.0;

double storeHandPos[3] = { PREV_REF, PREV_REF, PREV_REF };
int handSampleIdx      = 0;
bool flagRefErr        = false;
bool flagBallPosErr    = false;
int flagInstability    = 0;
char region            = 'a';

// Button 4-state press/release toggle machine (0=OFF, 1=turning ON, 2=RUN, 3=turning OFF)
int countButton   = 0;
int lcdTickCount  = 0;
bool offScreenDrawn = false;

// ---- Helper Prototypes ----
double pingSensorCm(int trigPin, int echoPin, bool &errFlag);
void runPID(char activeRegion);
void setFanPower(double powerPct);
void setLampBrightness(double heightPct);
void updateRunningLCD();
void showOffLCD();

void setup() {
  pinMode(trigPinBall,  OUTPUT);
  pinMode(echoPinBall,  INPUT);
  pinMode(trigPinHand,  OUTPUT);
  pinMode(echoPinHand,  INPUT);
  pinMode(fanPin,       OUTPUT);
  pinMode(tubeLightPin, OUTPUT);
  pinMode(ledPin,       OUTPUT);
  pinMode(buttonPin,    INPUT);

  digitalWrite(ledPin, LOW);
  analogWrite(fanPin, 0);
  analogWrite(tubeLightPin, 0);

  Serial.begin(9600);
  Serial.println("Ball Levitation PID Controller Ready. Press ON/OFF button (D5).");

  lcd.begin(16, 2);
  lcd.setBacklight(1);
  showOffLCD();
}

void loop() {
  unsigned long tickStartMs = millis();

  // ---- 1. ON/OFF Pushbutton State Machine ----
  int buttonState = digitalRead(buttonPin);
  if (buttonState == HIGH && countButton == 0) {
    countButton = 1;
  } else if (buttonState == LOW && countButton == 1) {
    if (flagInstability) {
      delay(80); // Let ball drop away from top sensor after >85% safety cutoff
      flagInstability = 0;
    }
    countButton     = 2;
    prevControlI    = 0.0;
    control         = 0.0;
    previousRef     = PREV_REF;
    ref             = PREV_REF;
    previousBallPos = 0.0;
    prevBallPos     = 0.0;
    handSampleIdx   = 0;
    lcdTickCount    = 15; // Force immediate LCD refresh on startup
    region          = 'a';
    offScreenDrawn  = false;
    lcd.clear();
  } else if (buttonState == HIGH && countButton == 2) {
    countButton = 3;
  } else if (buttonState == LOW && countButton == 3) {
    countButton    = 0;
    offScreenDrawn = false;
  }

  // ---- 2. Active 16 Hz PID Control Mode (countButton == 2) ----
  if (countButton == 2) {
    digitalWrite(ledPin, HIGH);

    // (a) Measure Hand Target r (mean of 3 pings, scaled to % of 38.5 cm tube)
    double distanceH = pingSensorCm(trigPinHand, echoPinHand, flagRefErr);
    double handPct   = (distanceH - lowerGap) * (100.0 / columnL);
    storeHandPos[handSampleIdx++] = handPct;

    if (handSampleIdx >= 3) {
      double avgRef = (storeHandPos[0] + storeHandPos[1] + storeHandPos[2]) / 3.0;
      if (avgRef < 21.0 || avgRef > 77.0 || flagRefErr) {
        ref = previousRef;
      } else {
        ref = avgRef;
        previousRef = ref;
      }
      flagRefErr    = false;
      handSampleIdx = 0;
    }

    // (b) Measure Ball Height y: y_cm = 39.5 - (d + 2), then * 100 / 38.5 (Slide 4)
    double distanceB = pingSensorCm(trigPinBall, echoPinBall, flagBallPosErr);
    ballPos = ((columnL + upperGap) - (distanceB + ballDiam / 2.0)) * (100.0 / columnL);

    if (ballPos < 0.0 || ballPos > 100.0 || flagBallPosErr) {
      ballPos = prevBallPos;
    }

    // (c) 3-Zone Gain Scheduling with Bumpless Integral Transfer (Slides 9 & 10)
    char newRegion = (ballPos <= limitAB) ? 'a' : ((ballPos <= limitBC) ? 'b' : 'c');
    if (newRegion != region) {
      double nKp = (newRegion == 'a') ? Kpa : ((newRegion == 'b') ? Kpb : Kpc);
      double nKi = (newRegion == 'a') ? Kia : ((newRegion == 'b') ? Kib : Kic);
      double nKd = (newRegion == 'a') ? Kda : ((newRegion == 'b') ? Kdb : Kdc);
      double eNow = ref - ballPos;
      // Bumpless switching: adjust integrator so total output u does not jump
      prevControlI = control
                   - nKp * eNow
                   - nKi * eNow * samplingTime
                   - nKd * (prevBallPos - ballPos) / samplingTime;
      region = newRegion;
    }

    // (d) Compute PID Control u in [0, 100] %
    runPID(region);

    // (e) Actuate Fan (D3) & Touchless Lamp (D11), with >85% Top Safety Cutoff
    if (ballPos > safetyCutoff) {
      setFanPower(0.0);
      flagInstability = 1;
      countButton     = 1; // Auto-reset once ball drops
      lcd.setCursor(0, 0);
      lcd.print(">85% TOP CUTOFF!");
      lcd.setCursor(0, 1);
      lcd.print("Fan OFF - Reset ");
    } else {
      setFanPower(control);
      setLampBrightness(ballPos);

      // Slide 11 Fix #1: Update prevBallPos EVERY loop so D brakes ball velocity
      prevBallPos     = ballPos;
      previousBallPos = ballPos;

      // Refresh LCD every 8 ticks (2 Hz) to keep I2C overhead low
      lcdTickCount++;
      if (lcdTickCount >= 8) {
        updateRunningLCD();
        lcdTickCount = 0;
      }
    }

    // Serial Plotter / Monitor telemetry
    Serial.print("r:");
    Serial.print(ref, 1);
    Serial.print(" y:");
    Serial.print(ballPos, 1);
    Serial.print(" u:");
    Serial.print(control, 1);
    Serial.print(" zone:");
    Serial.println((char)(region - 32));

    // Slide 11 Fix #2: Hold fixed Ts = 62.5 ms (16 Hz) using millis() timer
    unsigned long elapsed = millis() - tickStartMs;
    if (elapsed < loopPeriodMs) {
      delay(loopPeriodMs - elapsed);
    }
  }
  // ---- 3. Standby / OFF Modes ----
  else if (countButton == 0) {
    digitalWrite(ledPin, LOW);
    setFanPower(0.0);
    setLampBrightness(0.0);
    if (!offScreenDrawn) {
      showOffLCD();
      offScreenDrawn = true;
    }
    delay(20);
  } else if (countButton == 1) {
    digitalWrite(ledPin, HIGH);
    delay(10);
  } else if (countButton == 3) {
    digitalWrite(ledPin, LOW);
    setFanPower(0.0);
    setLampBrightness(0.0);
    delay(10);
  }
}

// ---- Ultrasonic Ping Helper (d = 0.0343 * t / 2 cm, Slide 4) ----
double pingSensorCm(int trigPin, int echoPin, bool &errFlag) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, maxWaitUs);
  if (duration == 0) {
    errFlag = true;
    return 0.0;
  }
  errFlag = false;
  return (duration * 0.0343) / 2.0;
}

// ---- Discrete PID Controller with Anti-Windup & D-on-Measurement (Slide 9) ----
void runPID(char activeRegion) {
  double Kp, Ki, Kd;
  if (activeRegion == 'a') {
    Kp = Kpa; Ki = Kia; Kd = Kda;
  } else if (activeRegion == 'b') {
    Kp = Kpb; Ki = Kib; Kd = Kdb;
  } else {
    Kp = Kpc; Ki = Kic; Kd = Kdc;
  }

  err      = ref - ballPos;
  controlP = Kp * err;
  controlI = prevControlI + Ki * err * samplingTime;
  controlD = Kd * (prevBallPos - ballPos) / samplingTime; // Derivative on measurement

  control = controlP + controlI + controlD;

  // Saturation + Integrator Anti-Windup
  if (control > 100.0 || control < 0.0) {
    control  = constrain(control, 0.0, 100.0);
    controlI = prevControlI;
  }
  prevControlI = controlI;
}

// ---- Fan PWM Output (0-100% -> 0-255 PWM on D3 driving TIP120/MJE800) ----
void setFanPower(double powerPct) {
  int pwm = (int)(constrain(powerPct, 0.0, 100.0) * 255.0 / 100.0);
  analogWrite(fanPin, pwm);
}

// ---- Touchless Lamp PWM Output (10-80% ball height -> 0-255 PWM on D11) ----
void setLampBrightness(double heightPct) {
  if (heightPct <= intensLowerLim) {
    analogWrite(tubeLightPin, 0);
    return;
  }
  double clamped = constrain(heightPct, (double)intensLowerLim, (double)intensUpperLim);
  int pwm = (int)(((clamped - intensLowerLim) / (intensUpperLim - intensLowerLim)) * 255.0);
  analogWrite(tubeLightPin, pwm);
}

// ---- I2C 16x2 LCD Helpers ----
void showOffLCD() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("BALL PID: [OFF] ");
  lcd.setCursor(0, 1);
  lcd.print("Press BTN -> RUN");
}

void updateRunningLCD() {
  // Row 0: "r:50% y:40% [B] "
  lcd.setCursor(0, 0);
  lcd.print("r:");
  lcd.print((int)(ref + 0.5));
  lcd.print("% y:");
  lcd.print((int)(ballPos + 0.5));
  lcd.print("% [");
  lcd.print((char)(region - 32));
  lcd.print("]   ");

  // Row 1: "Fan u: 42.3%    "
  lcd.setCursor(0, 1);
  lcd.print("Fan u: ");
  lcd.print(control, 1);
  lcd.print("%     ");
}
