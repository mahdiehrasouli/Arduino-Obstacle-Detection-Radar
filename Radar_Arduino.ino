#include <Servo.h>
#include <stdlib.h>
#include <string.h>

// =====================================
// رادار اولتراسونیک با کنترل زمانی سروو
// Arduino Uno + HC-SR04 + Servo
// =====================================

// پایه‌ها
const int trigPin = 10;
const int echoPin = 11;
const int servoPin = 9;

// محدوده نمایشی رادار
const int ABS_MIN_ANGLE = 15;
const int ABS_MAX_ANGLE = 165;

// تنظیمات حسگر
const int MAX_DISTANCE = 400;
const unsigned long ECHO_TIMEOUT_US = 24000UL;
const int MAX_SAMPLES = 7;
const unsigned long STATUS_INTERVAL = 1000;

// تنظیمات سرووی چرخش پیوسته
const int SERVO_STOP = 90;
const int SERVO_FORWARD = 100;
const int SERVO_BACKWARD = 80;

// زمان حرکت هر جهت؛ قابل تنظیم
unsigned long forwardTime = 1000;
unsigned long backwardTime = 1000;

// مکث در دو انتهای حرکت
const unsigned long END_PAUSE = 1300;

// =====================================
// متغیرها
// =====================================

Servo servo;

int minAngle = ABS_MIN_ANGLE;
int maxAngle = ABS_MAX_ANGLE;
int stepAngle = 5;
int stepDelay = 25;
int sampleCount = 3;

int currentAngle = 90;
int direction = 1;

bool scanning = true;
bool servoAttached = false;
bool measurePending = false;

unsigned long lastStatusTime = 0;
unsigned long moveStartTime = 0;
unsigned long pauseStartTime = 0;

bool waitingAtEnd = false;

char cmdBuf[32];
byte cmdLen = 0;

// =====================================
// خواندن فاصله
// =====================================

int readDistance() {
digitalWrite(trigPin, LOW);
delayMicroseconds(2);

digitalWrite(trigPin, HIGH);
delayMicroseconds(10);

digitalWrite(trigPin, LOW);

unsigned long duration =
pulseIn(echoPin, HIGH, ECHO_TIMEOUT_US);

if (duration == 0) return 0;

int d = (int)(duration * 0.0343 / 2.0);

if (d < 2 || d > MAX_DISTANCE) return 0;

return d;
}

// =====================================
// فیلتر میانه
// =====================================

int readFilteredDistance() {
int values[MAX_SAMPLES];
int valid = 0;

for (int i = 0; i < sampleCount; i++) {
int d = readDistance();


if (d > 0) {
  values[valid++] = d;
}

if (i < sampleCount - 1) {
  delay(4);
}


}

if (valid < sampleCount / 2 + 1) {
return 0;
}

for (int i = 1; i < valid; i++) {
int key = values[i];
int j = i - 1;


while (j >= 0 && values[j] > key) {
  values[j + 1] = values[j];
  j--;
}

values[j + 1] = key;


}

return values[valid / 2];
}

// =====================================
// ارسال داده‌ها
// =====================================

void sendReading() {
int distance = readFilteredDistance();

Serial.print("D,");
Serial.print(currentAngle);
Serial.print(",");
Serial.println(distance);
}

void sendStatus() {
Serial.print("S,");
Serial.print(scanning ? 1 : 0);
Serial.print(",");
Serial.print(minAngle);
Serial.print(",");
Serial.print(maxAngle);
Serial.print(",");
Serial.print(stepAngle);
Serial.print(",");
Serial.print(stepDelay);
Serial.print(",");
Serial.print(sampleCount);
Serial.print(",");
Serial.println(servoAttached ? 1 : 0);

lastStatusTime = millis();
}

// =====================================
// مدیریت سروو
// =====================================

void ensureAttached() {
if (!servoAttached) {
servo.attach(servoPin);
servoAttached = true;
servo.write(SERVO_STOP);
}
}

void stopServo() {
if (servoAttached) {
servo.write(SERVO_STOP);
}
}

// =====================================
// شروع حرکت در یک جهت
// =====================================

void startMovement() {
if (!scanning || !servoAttached) return;

if (direction == 1) {
servo.write(SERVO_FORWARD);
moveStartTime = millis();
} else {
servo.write(SERVO_BACKWARD);
moveStartTime = millis();
}

waitingAtEnd = false;
}

// =====================================
// دستورات سریال
// =====================================

void handleCommand(char* line) {
char* cmd = strtok(line, ",");

if (cmd == NULL) return;

char* a = strtok(NULL, ",");
char* b = strtok(NULL, ",");

long v1 = a ? atol(a) : 0;
long v2 = b ? atol(b) : 0;

if (strcmp(cmd, "P") == 0) {
scanning = false;
waitingAtEnd = false;
stopServo();
}

else if (strcmp(cmd, "R") == 0) {
ensureAttached();
scanning = true;
waitingAtEnd = false;
startMovement();
}

else if (strcmp(cmd, "SPD") == 0) {
stepDelay = constrain(v1, 10, 200);
}

else if (strcmp(cmd, "STP") == 0) {
stepAngle = constrain(v1, 1, 15);
}

else if (strcmp(cmd, "RNG") == 0) {
int lo = constrain(
v1, ABS_MIN_ANGLE, ABS_MAX_ANGLE - 10);


int hi = constrain(
    v2, lo + 10, ABS_MAX_ANGLE);

minAngle = lo;
maxAngle = hi;

currentAngle = constrain(
    currentAngle, minAngle, maxAngle);


}

else if (strcmp(cmd, "SMP") == 0) {
sampleCount = constrain(v1, 1, MAX_SAMPLES);
}

else if (strcmp(cmd, "GO") == 0) {
scanning = false;
waitingAtEnd = false;
stopServo();


currentAngle = constrain(
    v1, ABS_MIN_ANGLE, ABS_MAX_ANGLE);

sendReading();


}

else if (strcmp(cmd, "REL") == 0) {
scanning = false;
waitingAtEnd = false;


if (servoAttached) {
  servo.detach();
  servoAttached = false;
}

}

sendStatus();
}

void readSerial() {
while (Serial.available() > 0) {
char c = Serial.read();

if (c == '\r') continue;

if (c == '\n') {
  cmdBuf[cmdLen] = '\0';

  if (cmdLen > 0) {
    handleCommand(cmdBuf);
  }

  cmdLen = 0;
}

else if (cmdLen < sizeof(cmdBuf) - 1) {
  cmdBuf[cmdLen++] = c;
}

else {
  cmdLen = 0;
}

}
}

// =====================================
// کنترل رفت‌وبرگشت سروو
// =====================================

void updateServo() {
if (!scanning || !servoAttached) return;

unsigned long now = millis();

if (waitingAtEnd) {
if (now - pauseStartTime >= END_PAUSE) {
direction = -direction;
startMovement();
}


return;

}

unsigned long targetTime =
(direction == 1) ? forwardTime : backwardTime;

if (now - moveStartTime >= targetTime) {
stopServo();

// به‌روزرسانی زاویه تخمینی برای نمایش
if (direction == 1) {
  currentAngle = maxAngle;
} else {
  currentAngle = minAngle;
}

sendReading();

waitingAtEnd = true;
pauseStartTime = now;

}
}

// =====================================
// راه‌اندازی
// =====================================

void setup() {
pinMode(trigPin, OUTPUT);
pinMode(echoPin, INPUT);

digitalWrite(trigPin, LOW);

Serial.begin(9600);

servo.attach(servoPin);
servoAttached = true;

servo.write(SERVO_STOP);

currentAngle = 90;

delay(500);

Serial.println("RADAR_READY");

sendStatus();

startMovement();
}

// =====================================
// حلقه اصلی
// =====================================

void loop() {
readSerial();

updateServo();

if (millis() - lastStatusTime >= STATUS_INTERVAL) {
sendStatus();
}
}
