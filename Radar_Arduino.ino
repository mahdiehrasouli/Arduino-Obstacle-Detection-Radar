#include <Servo.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#if !defined(TCNT1)
#error "This sketch needs Timer1 (Arduino Uno / ATmega328P)"
#endif

// ---------- پایه‌ها ----------
const int trigPin  = 10;
const int echoPin  = 11;
const int servoPin = 9;
const int homePin  = 2;     // حسگر Home اختیاری (INT0)، فعال‌پایین

// ---------- محدوده مطلق ----------
const int   ABS_MIN_ANGLE = 0;
const int   ABS_MAX_ANGLE = 180;
const float SWEEP_SPAN    = 180.0f;

// =====================================================
//  تنظیمات کالیبراسیون (اینجا را تغییر دهید)
// =====================================================

// نقطه توقف واقعی سروو (TRM هم همین را عوض می‌کند)
int servoStopUs = 1500;

// اگر «ساعت‌گرد» برعکس شد true کنید (یا دستور INV,1)
bool invertDirection = false;

// اختلاف پالس نسبت به نقطه توقف در سرعت مرجع، برای هر جهت مستقل
int fwdOffsetUs  = 40;    // ساعت‌گرد   (0 -> 180)
int backOffsetUs = 40;    // پادساعت‌گرد (180 -> 0)

const int MIN_OFFSET_US  = 20;
const int MAX_OFFSET_US  = 200;
const int REF_STEP_DELAY = 25;

// زمان یک دور کامل (360 درجه) در سرعت مرجع، هر جهت مستقل
const float CAL_RANGE_DEG = 360.0f;
float fwdMsPerDegRef  = 2814.0f / 360.0f;
float backMsPerDegRef = 2810.0f / 360.0f;

// تأخیر شروع حرکت (ms، >= 0)
float fwdStartLagMs  = 0.0f;
float backStartLagMs = 0.0f;

// پیش‌دستی توقف (ms، علامت‌دار): مثبت = زودتر فرمان توقف بده
float fwdStopLeadMs  = 0.0f;
float backStopLeadMs = 0.0f;

const float MAX_STARTLAG_MS = 400.0f;
const float MAX_LEAD_MS     = 400.0f;

// قطع سیگنال PWM در مکث‌ها: اثر نقطه توقف ناصحیح (خزش) را حذف می‌کند
const bool DETACH_IN_PAUSE = true;
const unsigned long PWM_OFF_DELAY_MS = 45;   // حداقل دو پالس توقف قبل از قطع
const unsigned long PWM_ON_SETTLE_MS = 45;   // پایدار شدن فریم بعد از attach

// توقف مکانیکی اختیاری (0 = غیرفعال) — توصیه نمی‌شود
unsigned long homeOverdriveMs = 0;
unsigned long endOverdriveMs  = 0;

// زمان توقف در ابتدا و انتهای مسیر (PSE)
unsigned long endPauseMs  = 700;   // در 180 درجه
unsigned long homePauseMs = 700;   // در 0 درجه

const unsigned long ENDPOINT_SETTLE_MS = 120;
const unsigned long GOTO_SETTLE        = 150;

// شروع خودکار اسکن (سروو باید هنگام روشن شدن روی 0 درجه باشد)
const bool AUTO_START = true;

// ---------- زمان‌بندی فریمی سروو ----------
const unsigned long FRAME_US     = REFRESH_INTERVAL;                 // 20000
const float         FRAME_MS     = (float)REFRESH_INTERVAL / 1000.0f;
const unsigned int  TICKS_PER_US = (unsigned int)(clockCyclesPerMicrosecond() / 8);
const unsigned int  FRAME_TICKS  =
    (unsigned int)((unsigned long)REFRESH_INTERVAL * (clockCyclesPerMicrosecond() / 8));
// پنجره امن برای detach (بیرون از پالس 0.5..2.5ms)
const unsigned int  SAFE_LO_TICKS = (unsigned int)(3000UL  * (clockCyclesPerMicrosecond() / 8));
const unsigned int  SAFE_HI_TICKS = (unsigned int)(19000UL * (clockCyclesPerMicrosecond() / 8));

const unsigned long LEG_COAST_US  = 40000UL;   // صبر برای اتمام حرکت لختی بعد از توقف
const unsigned long READ_GUARD_US = 2500UL;    // اندازه‌گیری باید این مقدار قبل از فریم توقف تمام شود
const float         ENDPOINT_TOL  = 2.0f;

// ---------- تنظیمات حسگر ----------
const int MAX_DISTANCE = 400;
const int MIN_DISTANCE = 2;
const unsigned long ECHO_TIMEOUT_US  = 26000UL;  // ≈ 440 cm (400cm + حاشیه دما)
const unsigned long PING_INTERVAL_US = 30000UL;  // حداقل فاصله دو trigger (حذف پژواک قبلی)
const unsigned long PING_JITTER_US   = 5000UL;   // تصادفی: پژواک شبح ثابت نماند
const unsigned long ECHO_IDLE_MAX_US = 15000UL;  // حداکثر انتظار برای LOW شدن ECHO
const int AGREE_MIN_CM = 4;                      // تلورانس توافق دو نمونه
const int AGREE_PCT    = 4;                      // یا 4% فاصله (هرکدام بیشتر)
const int MAX_SAMPLES  = 7;
const unsigned long STATUS_INTERVAL = 1000;

// ---------- حسگر Home اختیاری ----------
bool  homeSensorEnabled = false;
float homeSensorAngle   = 10.0f;   // زاویه‌ای که حسگر در حرکت B فعال می‌شود
const float HOME_WINDOW_DEG = 20.0f;
const float HOME_MAX_CORR   = 15.0f;

// ---------- پارامترهای ابزار کالیبراسیون ----------
const int NEU_START_US = 1440;
const int NEU_END_US   = 1560;
const int NEU_STEP_US  = 2;
const unsigned long NEU_DWELL_MS = 700;
const unsigned long CAL_MAX_MS   = 120000UL;
const unsigned long LGT_PAUSE_MS = 500;

// =====================================
// متغیرها
// =====================================

enum Mode {
    MODE_STOPPED,
    MODE_SCAN,
    MODE_PAUSE,
    MODE_GOTO,
    MODE_SETTLE,
    MODE_CALRUN,
    MODE_NEUTRAL,
    MODE_LEGTEST,
    MODE_HOMING
};

Servo servo;

int minAngle = ABS_MIN_ANGLE;
int maxAngle = ABS_MAX_ANGLE;

int stepAngle   = 5;
int stepDelay   = 25;
int sampleCount = 3;

float angleEst = 0.0f;     // بهترین تخمین موقعیت واقعی
int direction  = 1;

bool scanning      = false;
bool servoAttached = false;
bool pwmDetached   = false;
bool moving        = false;
int  movingDir     = 1;

Mode mode = MODE_STOPPED;

// ---------- وضعیت حرکت فعلی (مدل فریمی) ----------
bool          legPlanned    = false;  // false = چرخش آزاد (CST / HOMING)
float         legStartAngle = 0.0f;
float         legTarget     = 0.0f;
float         legMpd        = 7.8f;   // ms/deg همین حرکت
float         legLagMs      = 0.0f;
float         legLeadMs     = 0.0f;
float         legDispDeg    = 0.0f;   // جابه‌جایی مدل برای legFrames فریم
long          legFrames     = 0;
unsigned long legF0Us       = 0;      // شروع اولین فریم حرکت
unsigned long legStopUs     = 0;      // زمان نوشتن پالس توقف (وسط آخرین فریم)
unsigned long legEndUs      = 0;      // شروع فریم توقف
bool          legStopSent   = false;
float         lastLegSpan[2] = {0.0f, 0.0f};   // [0]=F , [1]=B

unsigned long lastStatusTime     = 0;
unsigned long pauseStartTime     = 0;
unsigned long pauseDurationMs    = 0;
unsigned long lastReadDurationMs = 60;

bool  pauseAtMax    = false;
bool  pauseMeasured = false;
float nextReadAngle = 0.0f;
int   gotoTarget    = 0;

bool cycleLimited = false;
long cyclesLeft   = 0;

// حالت HOMING
unsigned long homingStart = 0;
unsigned long homingMs    = 0;
bool          homingAtMax = false;

// کالیبراسیون چرخشی (CST / CMK / CEN)
int           calDir        = 1;
bool          calMarked     = false;
unsigned long calStartTime  = 0;
float         calStartAngle = 0.0f;

// پیدا کردن نقطه توقف (NEU)
int           neuUs       = 0;
unsigned long neuStepTime = 0;

// تست پله‌ای (LGT / LAM)
int           lgDir        = 1;
int           lgN          = 12;
int           lgNLast      = 0;
int           lgIdx        = 0;
int           lgPhase      = 0;
float         lgLegDeg     = 30.0f;
float         lgTarget     = 0.0f;
float         lgStartAngle = 0.0f;
unsigned long lgPauseStart = 0;

// حسگر فاصله
unsigned long nextPingAtUs  = 0;
unsigned long lastPingMidUs = 0;
bool          lastPingNoEcho = false;

// حسگر Home
volatile bool          hsArmed  = false;
volatile bool          hsEdge   = false;
volatile unsigned long hsEdgeUs = 0;
bool                   hsSeenThisLeg = false;

bool infPending = false;

char cmdBuf[32];
byte cmdLen = 0;

// ---------- پیش‌اعلان توابع ----------
float estimateAngleAt(unsigned long tUs);
void  integrateAngle();
void  haltMotion();
void  idleServo();
void  stopServo();
void  enterPause(bool atMax);
void  startLeg();
void  scanArrived();
void  sendStatus();
void  printInfo();


// =====================================
// خواندن فاصله (یک پینگ)
// خروجی: فاصله cm یا 0 (بدون پژواک معتبر)
// lastPingMidUs = لحظه میانی رفت‌وبرگشت صوت (برای زاویه)
// =====================================

int readDistance() {

    // 1) فاصله کافی از پینگ قبلی (پژواک‌های قبلی محو شوند)
    while ((long)(micros() - nextPingAtUs) < 0) { }

    // 2) ECHO باید آزاد باشد؛ وگرنه ماژول trigger را نادیده می‌گیرد
    unsigned long w0 = micros();

    while (digitalRead(echoPin) == HIGH) {

        if ((unsigned long)(micros() - w0) > ECHO_IDLE_MAX_US) {

            unsigned long t = micros();

            nextPingAtUs   = t + PING_INTERVAL_US;
            lastPingMidUs  = t;
            lastPingNoEcho = true;

            return 0;
        }
    }

    // 3) trigger
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);

    unsigned long tTrig = micros();

    nextPingAtUs = tTrig + PING_INTERVAL_US + (unsigned long)random(0, (long)PING_JITTER_US);

    // pulseInLong با micros() کار می‌کند و با وقفه‌های Servo/millis خطا نمی‌گیرد
    unsigned long duration = pulseInLong(echoPin, HIGH, ECHO_TIMEOUT_US);

    if (duration == 0) {

        lastPingMidUs  = tTrig;
        lastPingNoEcho = true;

        return 0;
    }

    lastPingNoEcho = false;

    // پالس ECHO حدود 0.45ms بعد از trigger شروع می‌شود
    lastPingMidUs = tTrig + 450UL + duration / 2UL;

    // 58.3 us برای هر سانتی‌متر (رفت‌وبرگشت در 20 درجه)
    int d = (int)((duration * 10UL + 291UL) / 583UL);

    if (d < MIN_DISTANCE || d > MAX_DISTANCE)
        return 0;

    return d;
}


// =====================================
// فیلتر «توافق»: حداقل دو پژواک هم‌خوان
// useDeadline: اگر true، نمونه‌ای که ممکن است از deadline بگذرد گرفته نمی‌شود
// angleOut: میانگین زاویه نمونه‌های پذیرفته‌شده (یا وسط بازه اگر نامعتبر)
// takenOut: تعداد پینگ‌های انجام‌شده (0 = هیچ اندازه‌گیری‌ای نشد)
// =====================================

int readFilteredDistance(bool useDeadline, unsigned long deadlineUs,
                         float* angleOut, byte* takenOut) {

    int   vals[MAX_SAMPLES];
    float angs[MAX_SAMPLES];

    byte valid = 0;
    byte taken = 0;
    byte need  = (sampleCount >= 2) ? 2 : 1;

    float firstAng = angleEst;
    float lastAng  = angleEst;

    int   resultD = 0;
    float resultA = angleEst;
    bool  found   = false;

    for (byte i = 0; i < sampleCount; i++) {

        // دیگر امکان رسیدن به توافق نیست
        if (valid + (sampleCount - i) < need)
            break;

        if (useDeadline) {

            unsigned long now = micros();

            long restWait = (long)(nextPingAtUs - now);
            if (restWait < 0) restWait = 0;

            unsigned long idleWorst = lastPingNoEcho ? ECHO_IDLE_MAX_US : 1000UL;

            unsigned long worst =
                (unsigned long)restWait + idleWorst + ECHO_TIMEOUT_US + 600UL;

            if ((long)(deadlineUs - now) < (long)worst)
                break;
        }

        int   d = readDistance();
        float a = estimateAngleAt(lastPingMidUs);

        if (taken == 0) firstAng = a;
        lastAng = a;

        taken++;

        if (d <= 0)
            continue;

        vals[valid] = d;
        angs[valid] = a;
        valid++;

        if (need == 1) {

            resultD = d;
            resultA = a;
            found   = true;
            break;
        }

        int tol = (d * AGREE_PCT) / 100;
        if (tol < AGREE_MIN_CM) tol = AGREE_MIN_CM;

        byte  cnt  = 1;
        long  sumD = d;
        float sumA = a;

        for (byte j = 0; j + 1 < valid; j++) {

            if (abs(vals[j] - d) <= tol) {

                cnt++;
                sumD += vals[j];
                sumA += angs[j];
            }
        }

        if (cnt >= need) {

            resultD = (int)((sumD + cnt / 2) / cnt);
            resultA = sumA / (float)cnt;
            found   = true;
            break;
        }
    }

    if (!found)
        resultA = (firstAng + lastAng) * 0.5f;

    *angleOut = resultA;
    *takenOut = taken;

    return found ? resultD : 0;
}


// =====================================
// ارسال داده و وضعیت
// =====================================

void sendReading(int angle, int distance) {

    if (angle >= 360)
        angle -= 360;

    if (angle < 0)
        angle += 360;

    Serial.print("D,");
    Serial.print(angle);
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


void emitReading(float a, int distance) {

    if (a < minAngle - 2 || a > maxAngle + 2)
        return;

    int ang = (int)floor(a + 0.5f);

    ang = constrain(ang, ABS_MIN_ANGLE, ABS_MAX_ANGLE);

    sendReading(ang, distance);
}


// =====================================
// پارامترهای هر جهت
// =====================================

float startLagOf(int dir) {
    return (dir > 0) ? fwdStartLagMs : backStartLagMs;
}

float stopLeadOf(int dir) {
    return (dir > 0) ? fwdStopLeadMs : backStopLeadMs;
}

int currentOffsetUs(int dir) {

    int refOff = (dir > 0) ? fwdOffsetUs : backOffsetUs;

    long off = (long)refOff * REF_STEP_DELAY / stepDelay;

    return (int)constrain(off, MIN_OFFSET_US, MAX_OFFSET_US);
}


// توجه: رابطه سرعت/پالس سروو خطی نیست؛ خارج از سرعت کالیبره‌شده تقریبی است
float msPerDeg(int dir) {

    float ref    = (dir > 0) ? fwdMsPerDegRef : backMsPerDegRef;
    int   refOff = (dir > 0) ? fwdOffsetUs    : backOffsetUs;

    return ref * (float)refOff / (float)currentOffsetUs(dir);
}


// جابه‌جایی مدل برای n فریم حرکت
float dispForFrames(long frames, float mpd, float lagMs, float leadMs) {

    if (frames <= 0)
        return 0.0f;

    float d = ((float)frames * FRAME_MS - lagMs + leadMs) / mpd;

    return (d > 0.0f) ? d : 0.0f;
}


// تعداد فریم لازم برای جابه‌جایی spanDeg (گردشده؛ باقیمانده در angleEst می‌ماند)
long planFrames(int dir, float spanDeg) {

    if (spanDeg <= 0.0f)
        return 0;

    float exact =
        (startLagOf(dir) + spanDeg * msPerDeg(dir) - stopLeadOf(dir)) / FRAME_MS;

    long n = (long)floor(exact + 0.5f);

    return (n > 0) ? n : 0;
}


// =====================================
// تخمین زاویه
// =====================================

// زاویه تخمینی در لحظه tUs (micros)
float estimateAngleAt(unsigned long tUs) {

    if (!moving)
        return angleEst;

    long  dt = (long)(tUs - legF0Us);
    float ms = (float)dt / 1000.0f - legLagMs;

    if (ms < 0.0f)
        ms = 0.0f;

    float deg = ms / legMpd;

    if (legPlanned && deg > legDispDeg)
        deg = legDispDeg;

    return legStartAngle + (float)movingDir * deg;
}


void integrateAngle() {

    if (moving)
        angleEst = estimateAngleAt(micros());
}


// =====================================
// مدیریت سروو و PWM (همگام با فریم Timer1)
// =====================================

// پالس را می‌نویسد و زمان (micros) شروع فریمی را برمی‌گرداند که پالس جدید در آن اعمال می‌شود
unsigned long writePulseSynced(int us) {

    uint8_t s = SREG;
    cli();

    servo.writeMicroseconds(us);

    unsigned int  t = TCNT1;
    unsigned long m = micros();

    SREG = s;

    long remain = (long)FRAME_TICKS - (long)t;

    if (remain < 0)
        remain = 0;

    return m + (unsigned long)(remain / (long)TICKS_PER_US);
}


void pwmOn() {

    if (servoAttached && pwmDetached) {

        servo.attach(servoPin);

        servo.writeMicroseconds(servoStopUs);

        pwmDetached = false;

        // چند فریم توقف تا ساعت فریم Timer1 منظم شود
        delay(PWM_ON_SETTLE_MS);
    }
}


void pwmOff() {

    if (servoAttached && !pwmDetached) {

        servo.writeMicroseconds(servoStopUs);

        delay(PWM_OFF_DELAY_MS);

        // detach فقط بیرون از پالس؛ پالس نیمه‌کاره یعنی یک فریم حرکت ناخواسته
        unsigned long w0 = micros();

        while (true) {

            uint8_t s = SREG;
            cli();

            unsigned int t = TCNT1;

            if ((t > SAFE_LO_TICKS && t < SAFE_HI_TICKS) ||
                (unsigned long)(micros() - w0) > 25000UL) {

                servo.detach();
                digitalWrite(servoPin, LOW);

                SREG = s;
                break;
            }

            SREG = s;
        }

        pwmDetached = true;
    }
}


void ensureAttached() {

    if (!servoAttached) {

        servo.attach(servoPin);

        servoAttached = true;
        pwmDetached   = false;

        servo.writeMicroseconds(servoStopUs);

        delay(300);
    }
}


// شروع یک حرکت برنامه‌ریزی‌شده به target؛ false = حرکتی لازم نیست
bool startPlannedMove(int dir, float target) {

    if (!servoAttached)
        return false;

    float span = (float)dir * (target - angleEst);

    long n = planFrames(dir, span);

    if (n <= 0)
        return false;

    pwmOn();

    legPlanned    = true;
    legFrames     = n;
    legMpd        = msPerDeg(dir);
    legLagMs      = startLagOf(dir);
    legLeadMs     = stopLeadOf(dir);
    legDispDeg    = dispForFrames(n, legMpd, legLagMs, legLeadMs);
    legStartAngle = angleEst;
    legTarget     = target;
    legStopSent   = false;
    movingDir     = dir;

    hsArmed       = false;
    hsEdge        = false;
    hsSeenThisLeg = false;

    int d = invertDirection ? -dir : dir;

    legF0Us   = writePulseSynced(servoStopUs + d * currentOffsetUs(dir));
    legStopUs = legF0Us + (unsigned long)(n - 1) * FRAME_US + FRAME_US / 2UL;
    legEndUs  = legF0Us + (unsigned long)n * FRAME_US;

    moving = true;

    return true;
}


// چرخش آزاد بدون برنامه توقف (CST و HOMING)
void driveServo(int dir) {

    if (!servoAttached)
        return;

    pwmOn();

    bool fresh = (!moving) || (movingDir != dir);

    if (fresh && moving)
        stopServo();

    int d = invertDirection ? -dir : dir;

    unsigned long f0 = writePulseSynced(servoStopUs + d * currentOffsetUs(dir));

    if (fresh) {

        legF0Us       = f0;
        legStartAngle = angleEst;
        legTarget     = angleEst;
        legMpd        = msPerDeg(dir);
        legLagMs      = startLagOf(dir);
        legLeadMs     = stopLeadOf(dir);
        legDispDeg    = 0.0f;
        legFrames     = 0;
    }

    legPlanned  = false;
    legStopSent = false;
    movingDir   = dir;
    moving      = true;
}


// نوشتن پالس توقف و شمارش دقیق فریم‌های حرکت
void sendStopNow() {

    unsigned long fs = micros();

    if (servoAttached && !pwmDetached)
        fs = writePulseSynced(servoStopUs);

    long frames = ((long)(fs - legF0Us) + (long)(FRAME_US / 2UL)) / (long)FRAME_US;

    if (frames < 0)
        frames = 0;

    legFrames   = frames;
    legEndUs    = fs;
    legStopSent = true;
    legDispDeg  = dispForFrames(frames, legMpd, legLagMs, legLeadMs);
    legPlanned  = true;   // از این به بعد زاویه روی جابه‌جایی نهایی محدود می‌شود
}


// زمان‌بندی حساس: فرمان توقف سر وقت
void serviceMotionTiming() {

    if (moving && legPlanned && !legStopSent &&
        (long)(micros() - legStopUs) >= 0) {

        sendStopNow();
    }
}


bool legDoneNow() {

    return moving && legStopSent &&
           (long)(micros() - legEndUs) >= (long)LEG_COAST_US;
}


void finishMotion() {

    if (!moving)
        return;

    if (!legStopSent)
        sendStopNow();

    angleEst = legStartAngle + (float)movingDir * legDispDeg;

    lastLegSpan[movingDir > 0 ? 0 : 1] = legDispDeg;

    moving  = false;
    hsArmed = false;
}


void stopServo() {

    if (moving) {

        finishMotion();
    }
    else if (servoAttached && !pwmDetached) {

        servo.writeMicroseconds(servoStopUs);
    }
}


// توقف و (اختیاری) قطع PWM
void idleServo() {

    stopServo();

    if (DETACH_IN_PAUSE)
        pwmOff();
}


void haltMotion() {

    Mode prev = mode;

    scanning     = false;
    cycleLimited = false;

    idleServo();

    if (prev == MODE_HOMING) {
        angleEst = homingAtMax ? (float)maxAngle : (float)minAngle;
    }
    else if (prev == MODE_CALRUN) {
        angleEst = calStartAngle;
    }

    mode = MODE_STOPPED;
}


// =====================================
// حسگر Home اختیاری
// =====================================

void homeIsr() {

    if (hsArmed && !hsEdge) {

        hsEdgeUs = micros();
        hsEdge   = true;
    }
}


void serviceHomeSensor() {

    if (!homeSensorEnabled || !moving || movingDir > 0 || legStopSent)
        return;

    if (!hsArmed) {

        integrateAngle();

        if (angleEst <= homeSensorAngle + HOME_WINDOW_DEG) {

            noInterrupts();
            hsEdge  = false;
            hsArmed = true;
            interrupts();
        }

        return;
    }

    if (!hsEdge)
        return;

    noInterrupts();
    unsigned long te = hsEdgeUs;
    hsArmed = false;
    interrupts();

    hsSeenThisLeg = true;

    float estAt = estimateAngleAt(te);
    float corr  = homeSensorAngle - estAt;

    Serial.print(F("# HOME est="));
    Serial.print(estAt, 1);
    Serial.print(F(" corr="));
    Serial.println(corr, 1);

    // اصلاح فقط در مسیر B اسکن (GO فقط گزارش می‌دهد، برای کالیبراسیون)
    if (mode != MODE_SCAN || !legPlanned || fabs(corr) > HOME_MAX_CORR)
        return;

    legStartAngle += corr;

    float need = (float)movingDir * (legTarget - legStartAngle);

    if (need < 0.0f)
        need = 0.0f;

    long n = (long)floor((legLagMs + need * legMpd - legLeadMs) / FRAME_MS + 0.5f);

    long started = (long)((unsigned long)(micros() - legF0Us) / FRAME_US) + 1;

    if (n < started)
        n = started;

    legFrames  = n;
    legDispDeg = dispForFrames(n, legMpd, legLagMs, legLeadMs);
    legStopUs  = legF0Us + (unsigned long)(n - 1) * FRAME_US + FRAME_US / 2UL;
    legEndUs   = legF0Us + (unsigned long)n * FRAME_US;

    integrateAngle();
}


// =====================================
// منطق رفت‌وبرگشت
// =====================================

void enterPause(bool atMax) {

    mode = MODE_PAUSE;

    pauseAtMax      = atMax;
    pauseMeasured   = false;
    pauseStartTime  = millis();
    pauseDurationMs = atMax ? endPauseMs : homePauseMs;

    if (DETACH_IN_PAUSE)
        pwmOff();
}


// رسیدن به انتهای مسیر (بعد از توقف)
void scanArrived() {

    if (direction < 0 && cycleLimited && cyclesLeft > 0) {
        cyclesLeft--;
    }

    bool mech =
        (direction < 0)
        ? (minAngle == ABS_MIN_ANGLE && homeOverdriveMs > 0)
        : (maxAngle == ABS_MAX_ANGLE && endOverdriveMs > 0);

    if (mech) {

        homingAtMax = (direction > 0);
        homingMs    = (direction > 0) ? endOverdriveMs : homeOverdriveMs;
        homingStart = millis();

        mode = MODE_HOMING;

        driveServo(direction);

        return;
    }

    idleServo();

    enterPause(direction > 0);
}


void completeScanLeg() {

    bool missed =
        (direction < 0) && homeSensorEnabled &&
        ((float)minAngle < homeSensorAngle) && !hsSeenThisLeg;

    finishMotion();

    if (missed)
        Serial.println(F("# HOME miss"));

    scanArrived();
}


void startLeg() {

    mode     = MODE_SCAN;
    scanning = true;

    float target = (direction > 0) ? (float)maxAngle : (float)minAngle;

    // نقاط اندازه‌گیری روی شبکه ثابت minAngle + k*stepAngle در هر دو جهت
    float rel = (angleEst - (float)minAngle) / (float)stepAngle;

    long k = (direction > 0)
             ? (long)floor(rel + 0.01f) + 1
             : (long)ceil(rel - 0.01f) - 1;

    nextReadAngle = (float)minAngle + (float)k * (float)stepAngle;

    if (!startPlannedMove(direction, target)) {
        scanArrived();
    }
}


void beginScan() {

    ensureAttached();

    if (moving)
        stopServo();

    scanning = true;

    if (angleEst > maxAngle + ENDPOINT_TOL) {

        direction = -1;
        startLeg();
    }
    else if (angleEst < minAngle - ENDPOINT_TOL) {

        direction = 1;
        startLeg();
    }
    else if (angleEst >= maxAngle - ENDPOINT_TOL) {

        direction = -1;
        enterPause(true);
    }
    else if (angleEst <= minAngle + ENDPOINT_TOL) {

        direction = 1;
        enterPause(false);
    }
    else {

        startLeg();
    }
}


void requestScan() {

    if (mode == MODE_CALRUN || mode == MODE_NEUTRAL || mode == MODE_LEGTEST) {
        haltMotion();
    }

    if (mode != MODE_SCAN && mode != MODE_PAUSE && mode != MODE_HOMING) {
        beginScan();
    }
    else {
        scanning = true;
    }
}


void advanceNextRead() {

    nextReadAngle += direction * stepAngle;

    while (direction > 0 ? (nextReadAngle <= angleEst)
                         : (nextReadAngle >= angleEst)) {
        nextReadAngle += direction * stepAngle;
    }
}


// =====================================
// اندازه‌گیری حین حرکت
// =====================================

void measureAndSend() {

    unsigned long t0 = millis();

    float a     = angleEst;
    byte  taken = 0;

    int d = readFilteredDistance(true, legEndUs - READ_GUARD_US, &a, &taken);

    serviceMotionTiming();

    if (taken == 0)
        return;

    lastReadDurationMs = millis() - t0;

    integrateAngle();

    emitReading(a, d);
}


// =====================================
// مدیریت دستورات سریال
// =====================================

void handleCommand(char* line) {

    char* cmd = strtok(line, ",");

    if (cmd == NULL)
        return;

    char* a  = strtok(NULL, ",");
    char* b  = strtok(NULL, ",");
    char* cc = strtok(NULL, ",");

    long v1 = a ? atol(a) : 0;
    long v2 = b ? atol(b) : 0;

    integrateAngle();

    // ---------- توقف ----------
    if (strcmp(cmd, "P") == 0) {

        haltMotion();
    }

    // ---------- شروع / ادامه اسکن ----------
    else if (strcmp(cmd, "R") == 0) {

        cycleLimited = false;

        requestScan();
    }

    // ---------- n رفت‌وبرگشت و توقف روی 0 ----------
    else if (strcmp(cmd, "CYC") == 0) {

        cyclesLeft   = constrain(v1, 1, 1000);
        cycleLimited = true;

        requestScan();
    }

    // ---------- سرعت (از حرکت بعدی اعمال می‌شود) ----------
    else if (strcmp(cmd, "SPD") == 0) {

        stepDelay = constrain(v1, 10, 200);

        if (stepDelay != REF_STEP_DELAY) {
            Serial.println(F("# SPD: speed model approx, re-check with ACT"));
        }
    }

    // ---------- گام زاویه ----------
    else if (strcmp(cmd, "STP") == 0) {

        stepAngle = constrain(v1, 1, 15);
    }

    // ---------- محدوده اسکن ----------
    else if (strcmp(cmd, "RNG") == 0) {

        int lo = constrain(v1, ABS_MIN_ANGLE, ABS_MAX_ANGLE - 10);

        int hi = constrain(v2, lo + 10, ABS_MAX_ANGLE);

        minAngle = lo;
        maxAngle = hi;
    }

    // ---------- تعداد نمونه ----------
    else if (strcmp(cmd, "SMP") == 0) {

        sampleCount = constrain(v1, 1, MAX_SAMPLES);
    }

    // ---------- حرکت به زاویه مشخص ----------
    else if (strcmp(cmd, "GO") == 0) {

        int target = constrain(v1, ABS_MIN_ANGLE, ABS_MAX_ANGLE);

        if (mode == MODE_CALRUN || mode == MODE_NEUTRAL ||
            mode == MODE_LEGTEST || mode == MODE_HOMING) {
            haltMotion();
        }

        ensureAttached();

        scanning     = false;
        cycleLimited = false;

        if (moving) {

            stopServo();

            delay(LEG_COAST_US / 1000UL);
        }

        gotoTarget = target;

        int dir = ((float)target > angleEst) ? 1 : -1;

        if (startPlannedMove(dir, (float)target)) {

            mode = MODE_GOTO;
        }
        else {

            stopServo();

            mode = MODE_SETTLE;

            pauseStartTime = millis();
        }
    }

    // ---------- آزادسازی سروو ----------
    else if (strcmp(cmd, "REL") == 0) {

        haltMotion();

        pwmOff();

        servoAttached = false;
        pwmDetached   = false;
    }

    // ---------- CAL,fwdMs,backMs = زمان 360 درجه در سرعت فعلی ----------
    else if (strcmp(cmd, "CAL") == 0) {

        if (v1 >= 500 && v1 <= 60000) {

            float fwdMs  = (float)v1;
            float backMs = (v2 >= 500 && v2 <= 60000) ? (float)v2 : fwdMs;

            fwdMsPerDegRef  = (fwdMs  / CAL_RANGE_DEG) *
                              (float)currentOffsetUs(1)  / (float)fwdOffsetUs;
            backMsPerDegRef = (backMs / CAL_RANGE_DEG) *
                              (float)currentOffsetUs(-1) / (float)backOffsetUs;
        }
    }

    // ---------- نقطه توقف سروو ----------
    else if (strcmp(cmd, "TRM") == 0) {

        servoStopUs = constrain(v1, 1400, 1600);

        if (servoAttached && !pwmDetached && !moving) {

            servo.writeMicroseconds(servoStopUs);
        }
    }

    // ---------- تنظیم دستی زاویه فعلی ----------
    else if (strcmp(cmd, "SET") == 0) {

        if (!moving) {

            angleEst = constrain(v1, ABS_MIN_ANGLE, ABS_MAX_ANGLE);
        }
    }

    // زمان توقف: PSE,endMs,homeMs
    else if (strcmp(cmd, "PSE") == 0) {

        endPauseMs  = constrain(v1, 0, 20000);
        homePauseMs = constrain(b ? v2 : v1, 0, 20000);
    }

    // سرعت مستقل هر جهت: OFS,fwdUs,backUs  (از حرکت بعدی)
    else if (strcmp(cmd, "OFS") == 0) {

        int nf = constrain(v1, MIN_OFFSET_US, MAX_OFFSET_US);
        int nb = b ? constrain(v2, MIN_OFFSET_US, MAX_OFFSET_US) : nf;

        fwdMsPerDegRef  *= (float)fwdOffsetUs  / (float)nf;
        backMsPerDegRef *= (float)backOffsetUs / (float)nb;

        fwdOffsetUs  = nf;
        backOffsetUs = nb;
    }

    // وارونه کردن جهت: INV,0 یا INV,1
    else if (strcmp(cmd, "INV") == 0) {

        if (!moving) {
            invertDirection = (v1 != 0);
        }
    }

    // تأخیر شروع و پیش‌دستی توقف هر جهت: LAG,dir,startMs,leadMs
    else if (strcmp(cmd, "LAG") == 0) {

        int   dd = (v1 < 0) ? -1 : 1;
        float sl = b  ? (float)atof(b)  : 0.0f;
        float ld = cc ? (float)atof(cc) : 0.0f;

        sl = constrain(sl, 0.0f, MAX_STARTLAG_MS);
        ld = constrain(ld, -MAX_LEAD_MS, MAX_LEAD_MS);

        if (dd > 0) { fwdStartLagMs  = sl; fwdStopLeadMs  = ld; }
        else        { backStartLagMs = sl; backStopLeadMs = ld; }
    }

    // اصلاح پیش‌دستی توقف بعد از تست LGT: LAM,dir,e
    else if (strcmp(cmd, "LAM") == 0) {

        int   dd = (v1 < 0) ? -1 : 1;
        float e  = b ? (float)atof(b) : 0.0f;

        if (lgNLast > 0 && fabs(e) <= 180.0f) {

            float delta = e * msPerDeg(dd) / (float)lgNLast;

            if (dd > 0)
                fwdStopLeadMs  = constrain(fwdStopLeadMs  + delta, -MAX_LEAD_MS, MAX_LEAD_MS);
            else
                backStopLeadMs = constrain(backStopLeadMs + delta, -MAX_LEAD_MS, MAX_LEAD_MS);
        }
    }

    // تست پله‌ای: LGT,dir,n  (یک دور کامل؛ سیم‌ها باید آزاد باشند)
    else if (strcmp(cmd, "LGT") == 0) {

        haltMotion();

        ensureAttached();

        lgDir   = (v1 < 0) ? -1 : 1;
        lgN     = constrain(b ? v2 : 12, 3, 36);
        lgNLast = lgN;
        lgIdx   = 0;
        lgPhase = 0;

        lgLegDeg     = 360.0f / (float)lgN;
        lgStartAngle = angleEst;
        lgTarget     = angleEst + lgDir * lgLegDeg;

        mode = MODE_LEGTEST;

        startPlannedMove(lgDir, lgTarget);

        Serial.println(F("# LGT running (sensor wires must be free to turn)"));
    }

    // اصلاح رانش: DRF,x  (x = رانش هر رفت‌وبرگشت، مثبت = سمت 180)
    else if (strcmp(cmd, "DRF") == 0) {

        float x = a ? (float)atof(a) : 0.0f;

        if (fabs(x) <= 30.0f) {

            backStopLeadMs = constrain(
                backStopLeadMs - x * msPerDeg(-1),
                -MAX_LEAD_MS, MAX_LEAD_MS);
        }
    }

    // اصلاح با اندازه واقعی آخرین حرکت هر جهت: ACT,dir,actualDeg
    else if (strcmp(cmd, "ACT") == 0) {

        int   dd     = (v1 < 0) ? -1 : 1;
        float actual = b ? (float)atof(b) : 0.0f;
        float cmdSpan = lastLegSpan[dd > 0 ? 0 : 1];

        if (cmdSpan < 30.0f)
            cmdSpan = SWEEP_SPAN;

        if (actual >= cmdSpan * 0.5f && actual <= cmdSpan * 2.0f) {

            float k = cmdSpan / actual;

            if (dd > 0) fwdMsPerDegRef  *= k;
            else        backMsPerDegRef *= k;
        }
    }

    // توقف مکانیکی اختیاری: HOD,homeMs,endMs  (توصیه نمی‌شود)
    else if (strcmp(cmd, "HOD") == 0) {

        homeOverdriveMs = constrain(v1, 0, 1000);
        endOverdriveMs  = constrain(b ? v2 : 0, 0, 1000);

        if (homeOverdriveMs > 0 || endOverdriveMs > 0) {
            Serial.println(F("# warn: HOD pushes on a hard stop"));
        }
    }

    // حسگر Home: HOM,0 یا HOM,1,angle
    else if (strcmp(cmd, "HOM") == 0) {

        if (v1 != 0) {

            if (b) {
                homeSensorAngle = constrain((float)atof(b), 0.0f, 60.0f);
            }

            pinMode(homePin, INPUT_PULLUP);

            attachInterrupt(digitalPinToInterrupt(homePin), homeIsr, FALLING);

            homeSensorEnabled = true;
        }
        else {

            detachInterrupt(digitalPinToInterrupt(homePin));

            homeSensorEnabled = false;
            hsArmed = false;
        }
    }

    // پیدا کردن نقطه توقف
    else if (strcmp(cmd, "NEU") == 0) {

        haltMotion();

        ensureAttached();

        pwmOn();

        mode  = MODE_NEUTRAL;
        neuUs = NEU_START_US;

        servo.writeMicroseconds(neuUs);

        Serial.print("N,");
        Serial.println(neuUs);

        neuStepTime = millis();

        Serial.println(F("# NEU running. P = abort. Afterwards use SET to define position"));
    }

    // کالیبراسیون چرخشی: CST,dir -> CMK -> CEN,turns
    else if (strcmp(cmd, "CST") == 0) {

        haltMotion();

        ensureAttached();

        calDir        = (a && v1 < 0) ? -1 : 1;
        calStartAngle = angleEst;
        calMarked     = false;
        calStartTime  = millis();

        mode = MODE_CALRUN;

        driveServo(calDir);

        Serial.println(F("# CST spinning. Send CMK when marker passes reference, then CEN,<turns>"));
    }

    else if (strcmp(cmd, "CMK") == 0) {

        if (mode == MODE_CALRUN) {

            calStartTime = millis();
            calMarked    = true;

            Serial.println(F("# CMK timer started"));
        }
    }

    else if (strcmp(cmd, "CEN") == 0) {

        if (mode == MODE_CALRUN && v1 >= 1 && v1 <= 50) {

            unsigned long el = millis() - calStartTime;

            idleServo();

            mode = MODE_STOPPED;

            float mpd = (float)el / ((float)v1 * 360.0f);

            int refOff = (calDir > 0) ? fwdOffsetUs : backOffsetUs;

            float ref = mpd * (float)currentOffsetUs(calDir) / (float)refOff;

            if (calDir > 0) fwdMsPerDegRef  = ref;
            else            backMsPerDegRef = ref;

            angleEst = calStartAngle;

            Serial.print("C,");
            Serial.print(calDir);
            Serial.print(",");
            Serial.println(mpd * 360.0f, 1);

            if (!calMarked) {
                Serial.println(F("# warn: CMK not used, startup lag included"));
            }
        }
    }

    // گزارش پارامترها (در اولین لحظه‌ای که سروو ساکن است چاپ می‌شود)
    else if (strcmp(cmd, "INF") == 0) {

        infPending = true;
    }

    sendStatus();
}


void printInfo() {

    Serial.print(F("# INF angleEst="));
    Serial.print(angleEst, 1);
    Serial.print(F(" stopUs="));
    Serial.print(servoStopUs);
    Serial.print(F(" fwdUs="));
    Serial.print(currentOffsetUs(1));
    Serial.print(F(" backUs="));
    Serial.print(currentOffsetUs(-1));
    Serial.print(F(" fwdMsPerRev="));
    Serial.print(msPerDeg(1) * 360.0f, 1);
    Serial.print(F(" backMsPerRev="));
    Serial.print(msPerDeg(-1) * 360.0f, 1);
    Serial.print(F(" fwdLag="));
    Serial.print(fwdStartLagMs, 1);
    Serial.print(F(" fwdLead="));
    Serial.print(fwdStopLeadMs, 1);
    Serial.print(F(" backLag="));
    Serial.print(backStartLagMs, 1);
    Serial.print(F(" backLead="));
    Serial.print(backStopLeadMs, 1);
    Serial.print(F(" pauseEnd="));
    Serial.print(endPauseMs);
    Serial.print(F(" pauseHome="));
    Serial.print(homePauseMs);
    Serial.print(F(" hod="));
    Serial.print(homeOverdriveMs);
    Serial.print(F("/"));
    Serial.print(endOverdriveMs);
    Serial.print(F(" inv="));
    Serial.print(invertDirection ? 1 : 0);
    Serial.print(F(" spanF="));
    Serial.print(lastLegSpan[0], 1);
    Serial.print(F(" spanB="));
    Serial.print(lastLegSpan[1], 1);
    Serial.print(F(" frames="));
    Serial.print(legFrames);
    Serial.print(F(" hom="));
    Serial.print(homeSensorEnabled ? 1 : 0);
    Serial.print(F("/"));
    Serial.print(homeSensorAngle, 1);
    Serial.print(F(" spdRef="));
    Serial.println(stepDelay == REF_STEP_DELAY ? 1 : 0);
}


// =====================================
// دریافت اطلاعات سریال
// =====================================

void readSerial() {

    while (Serial.available() > 0) {

        char c = Serial.read();

        if (c == '\r')
            continue;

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
// ماشین حالت حرکت
// =====================================

void updateMotion() {

    serviceMotionTiming();

    // قفل ایمنی: هرگز خارج از 0..180 حرکت نکن (به‌جز کالیبراسیون و HOMING)
    if (moving && (mode == MODE_SCAN || mode == MODE_GOTO)) {

        integrateAngle();

        float slack = 2.0f + FRAME_MS / legMpd;

        if (legLeadMs < 0.0f)
            slack += (-legLeadMs) / legMpd;

        if (angleEst > ABS_MAX_ANGLE + slack ||
            angleEst < ABS_MIN_ANGLE - slack) {

            haltMotion();

            Serial.println(F("# LIMIT hit, motion halted"));

            return;
        }
    }

    switch (mode) {

        // ---------- حرکت F یا B ----------
        case MODE_SCAN: {

            if (!moving)
                break;

            serviceHomeSensor();

            if (legDoneNow()) {

                completeScanLeg();

                return;
            }

            if (legStopSent)
                break;

            integrateAngle();

            float readLeadDeg = ((float)lastReadDurationMs * 0.5f) / legMpd;

            bool due =
                (direction > 0)
                ? (angleEst + readLeadDeg >= nextReadAngle)
                : (angleEst - readLeadDeg <= nextReadAngle);

            bool beyond =
                (direction > 0)
                ? (nextReadAngle >= maxAngle - 0.5f)
                : (nextReadAngle <= minAngle + 0.5f);

            if (due && !beyond) {

                measureAndSend();

                advanceNextRead();
            }

            break;
        }


        // ---------- فشار روی مانع مکانیکی (فقط اگر HOD فعال باشد) ----------
        case MODE_HOMING: {

            if (millis() - homingStart >= homingMs) {

                idleServo();

                angleEst = homingAtMax ? (float)maxAngle : (float)minAngle;

                enterPause(homingAtMax);
            }

            break;
        }


        // ---------- مکث، اندازه‌گیری نقطه انتها، تغییر جهت ----------
        case MODE_PAUSE: {

            unsigned long el = millis() - pauseStartTime;

            if (!pauseMeasured && el >= ENDPOINT_SETTLE_MS) {

                float a;
                byte  taken;

                int d = readFilteredDistance(false, 0, &a, &taken);

                emitReading(angleEst, d);

                pauseMeasured = true;
            }

            if (pauseMeasured && millis() - pauseStartTime >= pauseDurationMs) {

                if (cycleLimited && !pauseAtMax && cyclesLeft == 0) {

                    haltMotion();

                    Serial.println(F("# CYC done, stopped at home"));

                    sendStatus();

                    break;
                }

                direction = pauseAtMax ? -1 : 1;

                startLeg();
            }

            break;
        }


        // ---------- حرکت به زاویه مشخص ----------
        case MODE_GOTO: {

            serviceHomeSensor();

            if (legDoneNow()) {

                finishMotion();

                idleServo();

                mode = MODE_SETTLE;

                pauseStartTime = millis();
            }

            break;
        }


        // ---------- اندازه‌گیری پس از GO ----------
        case MODE_SETTLE: {

            if (millis() - pauseStartTime >= GOTO_SETTLE) {

                float a;
                byte  taken;

                int d = readFilteredDistance(false, 0, &a, &taken);

                int ang = constrain((int)floor(angleEst + 0.5f), ABS_MIN_ANGLE, ABS_MAX_ANGLE);

                sendReading(ang, d);

                mode = MODE_STOPPED;
            }

            break;
        }


        // ---------- چرخش آزاد برای کالیبراسیون ----------
        case MODE_CALRUN: {

            if (millis() - calStartTime > CAL_MAX_MS) {

                idleServo();

                angleEst = calStartAngle;

                mode = MODE_STOPPED;

                Serial.println(F("# CST timeout, stopped. Use SET"));
            }

            break;
        }


        // ---------- تست پله‌ای ----------
        case MODE_LEGTEST: {

            if (lgPhase == 0) {

                if (!moving || legDoneNow()) {

                    finishMotion();

                    idleServo();

                    lgIdx++;

                    if (lgIdx >= lgN) {

                        // یک دور کامل؛ باقیمانده گردکردن حفظ می‌شود
                        angleEst -= (float)lgDir * 360.0f;

                        mode = MODE_STOPPED;

                        Serial.println(F("# LGT done. Read error e (deg beyond start mark, + = overshoot) then send LAM,dir,e"));
                    }
                    else {

                        lgPhase      = 1;
                        lgPauseStart = millis();
                    }
                }
            }
            else if (millis() - lgPauseStart >= LGT_PAUSE_MS) {

                lgTarget += lgDir * lgLegDeg;

                lgPhase = 0;

                startPlannedMove(lgDir, lgTarget);
            }

            break;
        }


        // ---------- پیدا کردن نقطه توقف ----------
        case MODE_NEUTRAL: {

            if (millis() - neuStepTime >= NEU_DWELL_MS) {

                neuUs += NEU_STEP_US;

                if (neuUs > NEU_END_US) {

                    haltMotion();

                    Serial.println(F("# NEU done"));
                }
                else {

                    servo.writeMicroseconds(neuUs);

                    Serial.print("N,");
                    Serial.println(neuUs);

                    neuStepTime = millis();
                }
            }

            break;
        }


        default:
            break;
    }
}


// =====================================
// راه‌اندازی
// =====================================

void setup() {

    pinMode(trigPin, OUTPUT);

    pinMode(echoPin, INPUT);

    pinMode(homePin, INPUT_PULLUP);

    digitalWrite(trigPin, LOW);

    Serial.begin(9600);

    randomSeed(analogRead(A0));

    servo.attach(servoPin);

    servoAttached = true;
    pwmDetached   = false;

    servo.writeMicroseconds(servoStopUs);

    angleEst  = (float)ABS_MIN_ANGLE;
    direction = 1;

    delay(500);

    Serial.println("RADAR_READY");

    if (homeSensorEnabled) {
        attachInterrupt(digitalPinToInterrupt(homePin), homeIsr, FALLING);
    }

    if (AUTO_START) {
        beginScan();
    }

    sendStatus();
}


// =====================================
// حلقه اصلی
// =====================================

void loop() {

    serviceMotionTiming();

    readSerial();

    serviceMotionTiming();

    updateMotion();

    if (infPending && !moving) {

        printInfo();

        infPending = false;
    }

    // وضعیت دوره‌ای؛ اما نه درست قبل از فرمان توقف
    bool stopSoon =
        moving && legPlanned && !legStopSent &&
        (long)(legStopUs - micros()) < 40000L;

    if (!stopSoon && millis() - lastStatusTime >= STATUS_INTERVAL) {

        sendStatus();
    }
}
