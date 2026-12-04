// ===================================================
// رادار اولتراسونیک ۰ تا ۱۸۰ درجه — نسخه ۳ (هماهنگ با Arduino v3)
// Ultrasonic Radar 0°–180° — v3 (matches the Arduino v3 sketch)
//
// دریافت از آردوینو (9600 baud) — بدون تغییر پروتکل:
//   D,angle,distance     زاویه 0..180 ، فاصله cm (0 = پژواکی دریافت نشد)
//   S,scanning,min,max,step,delay,samples,attached
//   RADAR_READY
//   # ...                پیام‌های متنی (فقط نمایش / ثبت در کنسول)
//
// کلیدها / Keys:
//   S = تنظیمات / Settings     D = حالت دمو / Demo mode
//   M = صدای هشدار / Mute      T = تغییر سریع تم / Cycle theme
//   Esc = بستن تنظیمات / Close settings
// ===================================================

import processing.serial.*;
import javax.sound.sampled.*;
import java.util.ArrayList;
import java.util.HashMap;
import java.io.File;
import java.sql.Connection;
import java.sql.DriverManager;
import java.sql.PreparedStatement;
import java.sql.Statement;

PFont font, fontMono;
Serial myPort;
PGraphics bg;


// =====================================
// ثابت‌ها
// =====================================

final String DEFAULT_PORT = "COM6";
final int BAUD_RATE = 9600;

// محدوده زاویه آردوینو
final int ARD_MIN = 0;
final int ARD_MAX = 180;

// نیم‌دایره رادار
final float RADAR_X = 400;
final float RADAR_Y = 612;
final float RADAR_RADIUS = 345;

final int TARGET_FADE_TIME = 1800;
final int ANGLE_TOLERANCE = 3;     // هم‌زاویه بودن دو اندازه‌گیری (درجه)
final int CLEAR_TOLERANCE = 1;     // پاک کردن هدف قدیمی در همان زاویه
final int DATA_TIMEOUT = 3000;
final int MAX_TARGETS = 300;

final int TRAIL_LEN = 45;
final int HIST_LEN = 120;

final String SETTINGS_FILE = "radar_settings.txt";

// SQLite
final String DATABASE_FILE = "radar_database.db";
Connection dbConnection = null;
PreparedStatement insertScanStatement = null;
boolean databaseReady = false;
long savedScanCount = 0;

// پنل اطلاعات
final float PX = 800;
final float PY = 36;
final float PW = 370;
final float PH = 628;
final float P_IN_L = 822;   // لبه چپ محتوا
final float P_IN_R = 1148;  // لبه راست محتوا


// =====================================
// تنظیمات قابل تغییر (در منو)
// =====================================

int lang = 0;               // 0 = فارسی ، 1 = English
int theme = 0;              // 0 = سبز کلاسیک ، 1 = کهربایی نظامی ، 2 = نئون سایبر
boolean soundOn = true;
int volume = 70;            // 0..100
int unitIdx = 1;            // 0 = cm ، 1 = m
int warnDist = 300;
int cautionDist = 180;
int dangerDist = 80;
int maxDist = 400;
int targetTimeout = 4000;
boolean showTrail = true;
int orient = 0;             // 0 = زاویه ۰ سمت راست ، 1 = زاویه ۰ سمت چپ
String portName = DEFAULT_PORT;

final int[] RANGE_OPTIONS = {100, 200, 300, 400};


// =====================================
// رنگ‌های تم فعال
// =====================================

int cBg, cMain, cDim, cText, cPanel, cGauge, cGaugeLine, cSep;
int cSafe, cCaution, cDanger, cScan, cMuted, cCard;

void applyTheme() {

  switch (theme) {

  case 1: // کهربایی نظامی
    cBg = color(14, 9, 3);
    cMain = color(255, 176, 0);
    cSafe = color(150, 230, 80);
    cCaution = color(255, 130, 0);
    cDanger = color(255, 45, 35);
    cText = color(255, 235, 200);
    break;

  case 2: // نئون سایبر
    cBg = color(6, 6, 22);
    cMain = color(0, 225, 255);
    cSafe = color(0, 255, 170);
    cCaution = color(255, 210, 0);
    cDanger = color(255, 40, 120);
    cText = color(225, 240, 255);
    break;

  default: // سبز کلاسیک
    cBg = color(4, 10, 8);
    cMain = color(0, 255, 100);
    cSafe = color(0, 255, 110);
    cCaution = color(255, 185, 0);
    cDanger = color(255, 60, 60);
    cText = color(235);
    break;
  }

  cDim = lerpColor(cBg, cMain, 0.55);
  cPanel = lerpColor(cBg, cMain, 0.05);
  cGauge = lerpColor(cBg, cMain, 0.10);
  cGaugeLine = lerpColor(cBg, cMain, 0.28);
  cSep = lerpColor(cBg, cMain, 0.30);
  cScan = lerpColor(cMain, color(255), 0.6);
  cMuted = lerpColor(cText, cBg, 0.42);
  cCard = lerpColor(cBg, cMain, 0.08);
}

// گردی گوشه‌ها بسته به تم
float rr() {
  return theme == 1 ? 0 : (theme == 2 ? 20 : 14);
}

float rs() {
  return theme == 1 ? 0 : (theme == 2 ? 10 : 7);
}


// =====================================
// متغیرها
// =====================================

int iAngle = 0;
int iDistance = 0;

float dispAngle = 0;
float dispDist = 0;

float[] trail = new float[TRAIL_LEN];
float[] hist = new float[HIST_LEN];

boolean connected = false;      // پورت باز است
boolean dataReceived = false;   // حداقل یک D دریافت شده
boolean demoMode = false;

volatile boolean toneBusy = false;

long lastDataTime = 0;          // آخرین D
long lastAliveTime = 0;         // آخرین هر پیام معتبر (D ، S ، # ...)
long lastBeep = 0;

// وضعیت گزارش‌شده توسط آردوینو (پیام S)
boolean ardKnown = false;
boolean ardScanning = false;
boolean ardAttached = false;
int ardMin = ARD_MIN;
int ardMax = ARD_MAX;
int ardStep = 5;
int ardDelay = 25;
int ardSamples = 3;

// بازسازی پس‌زمینه وقتی محدوده اسکن آردوینو عوض شود
volatile boolean bgDirty = false;
int bgMin = -1;
int bgMax = -1;
boolean bgKnown = false;

// حالت دمو
float demoAngle = 0;
int demoDir = 1;

// پیام کوتاه پایین صفحه
String toastMsg = "";
long toastTime = -10000;


// =====================================
// منوی تنظیمات
// =====================================

boolean settingsOpen = false;
int selRow = 0;
String[] portList = new String[0];

final int ID_LANG = 0;
final int ID_THEME = 1;
final int ID_UNIT = 2;
final int ID_RANGE = 3;
final int ID_ORIENT = 4;
final int ID_HOLD = 5;
final int ID_TRAIL = 6;
final int ID_SOUND = 7;
final int ID_VOLUME = 8;
final int ID_WARN = 9;
final int ID_CAUTION = 10;
final int ID_DANGER = 11;
final int ID_DEMO = 12;
final int ID_PORT = 13;
final int ID_RECONNECT = 14;
final int ID_RESET = 15;
final int ID_CLOSE = 16;

final int SET_COUNT = 17;

final String[] ROW_KEYS = {
  "setLanguage", "setTheme", "setUnits", "setRange", "setOrient", "setHold", "setTrail",
  "setSound", "setVolume", "setWarn", "setCaution", "setDanger",
  "setDemo", "setPort", "setReconnect", "setReset", "setClose"
};

final int[] GROUP_START = {0, 7, 12};
final String[] GROUP_KEYS = {"grpDisplay", "grpAlerts", "grpConn"};

final float PAN_X = 300;
final float PAN_Y = 14;
final float PAN_W = 600;
final float PAN_H = 672;
final float ROW_H = 29;
final float GROUP_H = 24;
final float CTRL_W = 230;

boolean isAction(int i) {
  return i >= ID_RECONNECT;
}

int groupOf(int i) {
  if (i >= GROUP_START[2]) return 2;
  if (i >= GROUP_START[1]) return 1;
  return 0;
}

float rowY(int i) {
  return PAN_Y + 70 + (groupOf(i) + 1) * GROUP_H + i * ROW_H;
}

float groupY(int g) {
  return PAN_Y + 70 + g * GROUP_H + GROUP_START[g] * ROW_H;
}


// =====================================
// ترجمه‌ها
// =====================================

HashMap<String, String[]> dict = new HashMap<String, String[]>();

void addText(String k, String fa, String en) {
  dict.put(k, new String[] {fa, en});
}

String tr(String k) {
  String[] v = dict.get(k);
  if (v == null) return k;
  return v[lang];
}

boolean isFA() {
  return lang == 0;
}

void buildDictionary() {

  // سربرگ
  addText("appTitle", "رادار اولتراسونیک", "ULTRASONIC RADAR");
  addText("subScan", "محدوده اسکن", "Scan");
  addText("subRange", "برد", "Range");

  // پنل اصلی
  addText("panelTitle", "اطلاعات رادار", "Radar Info");
  addText("grpConnInfo", "ارتباط", "CONNECTION");
  addText("grpReading", "آخرین اندازه‌گیری", "LAST READING");
  addText("lblConn", "وضعیت ارتباط:", "Connection:");
  addText("lblDevice", "وضعیت آردوینو:", "Arduino:");
  addText("lblDist", "فاصله:", "Distance:");
  addText("lblAngle", "زاویه:", "Angle:");
  addText("lblDir", "موقعیت:", "Position:");
  addText("lblTarget", "وضعیت هدف:", "Target status:");
  addText("lblAlarm", "هشدار صوتی:", "Audio alert:");
  addText("proximity", "میزان نزدیکی", "Proximity");
  addText("graphTitle", "نمودار فاصله (۱۲۰ نمونه‌ی اخیر)", "Distance graph (last 120 samples)");
  addText("footA", "محدوده اندازه‌گیری: ", "Measuring range: ");
  addText("footB", "هشدار صوتی از ", "Audio alert from ");
  addText("sysTag", "سامانه رادار", "RADAR SYSTEM");

  addText("connected", "متصل", "Connected");
  addText("noData", "پورت باز است، داده‌ای نمی‌رسد", "Port open, no data");
  addText("disconnected", "قطع ارتباط", "Disconnected");
  addText("demo", "حالت دمو", "Demo mode");
  addText("demoBig", "حالت دمو", "DEMO MODE");
  addText("noEcho", "پژواکی دریافت نشد", "No echo");

  addText("ardUnknown", "نامشخص", "Unknown");
  addText("ardScanning", "در حال اسکن", "Scanning");
  addText("ardStopped", "متوقف", "Stopped");
  addText("ardReleased", "سروو آزاد", "Servo released");
  addText("stepShort", "گام", "step");

  addText("m", "متر", "m");
  addText("cm", "سانتی‌متر", "cm");
  addText("sec", "ثانیه", "s");

  // جدول اهداف
  addText("tblTitle", "اهداف شناسایی‌شده", "Detected targets");
  addText("tblCount", "تعداد:", "Total:");
  addText("tblAngle", "زاویه", "Angle");
  addText("tblDist", "فاصله", "Dist");
  addText("tblStatus", "وضعیت", "Status");
  addText("tblNone", "هدفی شناسایی نشد", "No targets detected");
  addText("tblMore", "هدف دورتر", "more (farther)");

  // موقعیت‌ها (پنج بخش نیم‌دایره، بر اساس سمت نمایش روی صفحه)
  addText("dRight", "راست", "Right");
  addText("dFrontRight", "جلو-راست", "Front-right");
  addText("dFront", "جلو", "Front");
  addText("dFrontLeft", "جلو-چپ", "Front-left");
  addText("dLeft", "چپ", "Left");

  // وضعیت هدف
  addText("sUnknown", "نامشخص", "Unknown");
  addText("sDanger", "خطر", "Danger");
  addText("sCaution", "هشدار", "Warning");
  addText("sSafe", "عادی", "Normal");
  addText("sBeyond", "بیرون از برد نمایش", "Beyond display range");

  // هشدار
  addText("aMuted", "بی‌صدا", "Muted");
  addText("aActive", "فعال", "Active");
  addText("aInactive", "غیرفعال", "Inactive");

  // راهنمای پایین صفحه
  addText("hudSound", "صدا", "Sound");
  addText("hudSettings", "تنظیمات", "Settings");
  addText("hudTheme", "تم", "Theme");
  addText("hudDemo", "دمو", "Demo");
  addText("on", "روشن", "On");
  addText("off", "خاموش", "Off");

  // تنظیمات
  addText("settings", "تنظیمات", "Settings");
  addText("grpDisplay", "نمایش", "DISPLAY");
  addText("grpAlerts", "هشدارها", "ALERTS");
  addText("grpConn", "ارتباط و سیستم", "CONNECTION & SYSTEM");
  addText("setLanguage", "زبان", "Language");
  addText("setTheme", "تم رابط کاربری", "Interface theme");
  addText("setUnits", "واحد فاصله", "Distance unit");
  addText("setRange", "بُرد رادار", "Radar range");
  addText("setOrient", "جهت نمایش", "Display orientation");
  addText("setHold", "ماندگاری هدف", "Target hold time");
  addText("setTrail", "دنباله اسکن", "Sweep trail");
  addText("setSound", "هشدار صوتی", "Audio alert");
  addText("setVolume", "بلندی صدا", "Volume");
  addText("setWarn", "شروع هشدار صوتی", "Audio alert distance");
  addText("setCaution", "مرز وضعیت هشدار", "Warning status distance");
  addText("setDanger", "مرز وضعیت خطر", "Danger status distance");
  addText("setDemo", "حالت دمو", "Demo mode");
  addText("setPort", "پورت سریال", "Serial port");
  addText("setReconnect", "اتصال مجدد", "Reconnect");
  addText("setReset", "بازنشانی تنظیمات", "Reset defaults");
  addText("setClose", "بستن تنظیمات", "Close settings");
  addText("run", "اجرا", "Run");
  addText("close", "بستن", "Close");
  addText("unitCm", "سانتی‌متر", "Centimeters");
  addText("unitM", "متر", "Meters");
  addText("theme0", "سبز کلاسیک", "Classic Green");
  addText("theme1", "کهربایی نظامی", "Military Amber");
  addText("theme2", "نئون سایبر", "Cyber Neon");
  addText("orient0", "۰° در سمت راست", "0° on the right");
  addText("orient1", "۰° در سمت چپ", "0° on the left");
  addText("langName", "فارسی", "English");
  addText("noPort", "(بدون پورت)", "(no port)");
  addText("hint",
    "↑↓ انتخاب    ←→ تغییر    Enter اجرا    Esc / S / ✕ بستن",
    "↑↓ select    ←→ change    Enter run    Esc / S / ✕ close");

  // پیام‌ها
  addText("msgConnected", "اتصال برقرار شد: ", "Connected to: ");
  addText("msgFailed", "اتصال ناموفق: ", "Connection failed: ");
  addText("msgReset", "تنظیمات بازنشانی شد", "Settings reset");
  addText("msgNoPort", "پورتی پیدا نشد", "No serial port found");
  addText("msgReady", "آردوینو آماده است", "Arduino is ready");
  addText("noteLimit", "آردوینو: حرکت به‌دلیل عبور از محدوده متوقف شد", "Arduino: motion stopped at the safety limit");
  addText("noteHome", "آردوینو: حسگر Home دیده نشد", "Arduino: home sensor not detected");
  addText("noteCyc", "آردوینو: چرخه‌ها تمام شد", "Arduino: cycles finished");
}


// =====================================
// متن فارسی / انگلیسی
// =====================================

// ارقام فارسی و جداکننده‌ها در حالت فارسی
String nums(String s) {

  if (!isFA()) {
    return s;
  }

  StringBuilder b = new StringBuilder(s.length());

  for (int i = 0; i < s.length(); i++) {

    char c = s.charAt(i);

    if (c >= '0' && c <= '9') {
      b.append((char) ('۰' + (c - '0')));
    } else if (c == '.') {
      b.append('٫');
    } else if (c == '%') {
      b.append('٪');
    } else {
      b.append(c);
    }
  }

  return b.toString();
}

String nums(int v) {
  return nums(str(v));
}

// علامت RLM در ابتدای متن فارسی: جهت پایه متن راست‌به‌چپ می‌شود
// (برای متن‌های ترکیبی مثل «COM7 · متصل» یا اعداد + واحد)
String bidi(String s) {
  return isFA() ? "‏" + s : s;
}

void txt(String s, float x, float y) {
  text(bidi(s), x, y);
}

void btxt(String s, float x, float y) {
  bg.text(bidi(s), x, y);
}

// سمت برچسب و مقدار بسته به زبان
float labelX() {
  return isFA() ? P_IN_R : P_IN_L;
}

float valueX() {
  return isFA() ? P_IN_L : P_IN_R;
}

int labelAlign() {
  return isFA() ? RIGHT : LEFT;
}

int valueAlign() {
  return isFA() ? LEFT : RIGHT;
}


// =====================================
// کلاس هدف رادار
// =====================================

class RadarTarget {

  int angle;
  int distance;

  long lastSeen;

  float alpha = 255;

  RadarTarget(int a, int d) {
    angle = a;
    distance = d;
    lastSeen = millis();
  }

  void update(int a, int d) {

    angle = a;
    distance = d;

    lastSeen = millis();
    alpha = 255;
  }

  // اندازه‌گیری جدید در همین زاویه این هدف را تأیید نکرد: محو شدن از همین حالا
  void fadeNow() {

    long limit = millis() - targetTimeout;

    if (lastSeen > limit) {
      lastSeen = limit;
    }
  }

  void updateAlpha() {

    long elapsed = millis() - lastSeen;

    if (elapsed <= targetTimeout) {

      alpha = 255;

    } else {

      float progress =
        (elapsed - targetTimeout) /
        (float) TARGET_FADE_TIME;

      alpha = constrain(255 * (1 - progress), 0, 255);
    }
  }

  boolean isExpired() {

    return millis() - lastSeen >
      targetTimeout + TARGET_FADE_TIME;
  }
}

ArrayList<RadarTarget> targets =
  new ArrayList<RadarTarget>();


// =====================================
// زاویه و مختصات
// =====================================

// زاویه آردوینو -> زاویه روی صفحه (۰ = راست ، ۹۰ = بالا ، ۱۸۰ = چپ)
float screenAngle(float a) {
  return orient == 0 ? a : 180 - a;
}

PVector polar(float angle, float dist) {

  float r = map(dist, 0, maxDist, 0, RADAR_RADIUS);
  float s = radians(screenAngle(angle));

  return new PVector(
    RADAR_X + r * cos(s),
    RADAR_Y - r * sin(s)
  );
}

// زاویه شروع/پایان کمان در دستگاه Processing برای بازه زاویه آردوینو [a1, a2]
float[] arcRange(float a1, float a2) {

  float s1 = screenAngle(a1);
  float s2 = screenAngle(a2);

  float lo = min(s1, s2);
  float hi = max(s1, s2);

  return new float[] {TWO_PI - radians(hi), TWO_PI - radians(lo)};
}


// =====================================
// تنظیمات اولیه
// =====================================

void settings() {

  size(1200, 700);
  smooth(8);
}

String pickFont(String[] wanted, String fallback) {

  String[] all = PFont.list();

  for (String w : wanted) {
    for (String f : all) {
      if (f.equalsIgnoreCase(w)) {
        return f;
      }
    }
  }

  return fallback;
}

void setup() {

  surface.setTitle("Ultrasonic Radar");

  // Vazirmatn اگر نصب باشد؛ وگرنه Segoe UI / Tahoma (هر دو حروف فارسی دارند)
  String uiName = pickFont(
    new String[] {"Vazirmatn", "Vazirmatn Regular", "Vazir", "Segoe UI", "Tahoma"},
    "Tahoma");

  String monoName = pickFont(
    new String[] {"Consolas", "Cascadia Mono", "Courier New"},
    "Monospaced");

  font = createFont(uiName, 32, true);
  fontMono = createFont(monoName, 32, true);

  println("Font: " + uiName + " / " + monoName);

  buildDictionary();
  loadSettings();
  applyTheme();
  openDatabase();

  for (int i = 0; i < TRAIL_LEN; i++) {
    trail[i] = 0;
  }

  buildBackground();

  println("پورت‌های سریال موجود:");
  printArray(Serial.list());

  if (connectSerial()) {

    println("پورت سریال باز شد: " + portName);
    println("منتظر دریافت اطلاعات از آردوینو...");

  } else {

    println("حالت دمو فعال شد.");
    demoMode = true;
  }
}


// =====================================
// اتصال سریال
// =====================================

boolean connectSerial() {

  try {

    if (myPort != null) {
      myPort.stop();
      myPort = null;
    }

    myPort = new Serial(this, portName, BAUD_RATE);

    myPort.clear();

    // آردوینو پیام‌ها را با println می‌فرستد
    myPort.bufferUntil('\n');

    connected = true;
    dataReceived = false;
    ardKnown = false;
    lastAliveTime = 0;
    bgDirty = true;

    return true;

  } catch (Exception e) {

    println("خطا در اتصال به آردوینو:");
    println(e.getMessage());

    myPort = null;
    connected = false;

    return false;
  }
}


// =====================================
// ذخیره و بارگذاری تنظیمات
// =====================================

void saveSettings() {

  String[] lines = {
    "lang=" + lang,
    "theme=" + theme,
    "sound=" + (soundOn ? 1 : 0),
    "volume=" + volume,
    "unit=" + unitIdx,
    "warn=" + warnDist,
    "caution=" + cautionDist,
    "danger=" + dangerDist,
    "range=" + maxDist,
    "hold=" + targetTimeout,
    "trail=" + (showTrail ? 1 : 0),
    "orient=" + orient,
    "port=" + portName
  };

  try {
    saveStrings(sketchPath(SETTINGS_FILE), lines);
  } catch (Exception e) {
    println("خطا در ذخیره تنظیمات: " + e);
  }
}

void loadSettings() {

  File f = new File(sketchPath(SETTINGS_FILE));

  if (!f.exists()) {
    return;
  }

  String[] lines = loadStrings(f.getAbsolutePath());

  if (lines == null) {
    return;
  }

  for (String l : lines) {

    String[] kv = split(l, '=');

    if (kv.length < 2) {
      continue;
    }

    String k = trim(kv[0]);
    String v = trim(kv[1]);

    try {

      if (k.equals("lang")) lang = constrain(Integer.parseInt(v), 0, 1);
      else if (k.equals("theme")) theme = constrain(Integer.parseInt(v), 0, 2);
      else if (k.equals("sound")) soundOn = Integer.parseInt(v) == 1;
      else if (k.equals("volume")) volume = constrain(Integer.parseInt(v), 0, 100);
      else if (k.equals("unit")) unitIdx = constrain(Integer.parseInt(v), 0, 1);
      else if (k.equals("warn")) warnDist = Integer.parseInt(v);
      else if (k.equals("caution")) cautionDist = Integer.parseInt(v);
      else if (k.equals("danger")) dangerDist = Integer.parseInt(v);
      else if (k.equals("range")) maxDist = Integer.parseInt(v);
      else if (k.equals("hold")) targetTimeout = constrain(Integer.parseInt(v), 1000, 10000);
      else if (k.equals("trail")) showTrail = Integer.parseInt(v) == 1;
      else if (k.equals("orient")) orient = constrain(Integer.parseInt(v), 0, 1);
      else if (k.equals("port") && v.length() > 0) portName = v;

    } catch (Exception e) {

      println("مقدار نامعتبر در تنظیمات: " + l);
    }
  }

  validateSettings();
}

// مطمئن می‌شود مقادیر با هم سازگارند
void validateSettings() {

  boolean ok = false;

  for (int r : RANGE_OPTIONS) {
    if (r == maxDist) ok = true;
  }

  if (!ok) maxDist = 400;

  warnDist = constrain(warnDist, 30, maxDist);
  cautionDist = constrain(cautionDist, 20, warnDist - 10);
  dangerDist = constrain(dangerDist, 10, cautionDist - 10);
}

void resetSettings() {

  lang = 0;
  theme = 0;
  soundOn = true;
  volume = 70;
  unitIdx = 1;
  warnDist = 300;
  cautionDist = 180;
  dangerDist = 80;
  maxDist = 400;
  targetTimeout = 4000;
  showTrail = true;
  orient = 0;
  portName = DEFAULT_PORT;

  synchronized (this) {
    targets.clear();
  }

  applyTheme();
  buildBackground();
  saveSettings();
  showMsg(tr("msgReset"));
}

void showMsg(String s) {
  toastMsg = s;
  toastTime = millis();
}


// =====================================
// SQLite database
// =====================================

void openDatabase() {
  try {
    Class.forName("org.sqlite.JDBC");

    String dbPath = sketchPath(DATABASE_FILE);
    println("مسیر پایگاه داده: " + dbPath);

    dbConnection = DriverManager.getConnection("jdbc:sqlite:" + dbPath);

    Statement st = dbConnection.createStatement();
    st.executeUpdate(
      "CREATE TABLE IF NOT EXISTS scans (" +
      "id INTEGER PRIMARY KEY AUTOINCREMENT, " +
      "angle INTEGER NOT NULL, " +
      "distance_cm INTEGER NOT NULL, " +
      "status TEXT NOT NULL, " +
      "source TEXT NOT NULL, " +
      "created_at TEXT NOT NULL DEFAULT (datetime('now','localtime'))" +
      ")"
    );
    st.executeUpdate(
      "CREATE INDEX IF NOT EXISTS idx_scans_created_at ON scans(created_at)"
    );
    st.close();

    insertScanStatement = dbConnection.prepareStatement(
      "INSERT INTO scans (angle, distance_cm, status, source) VALUES (?, ?, ?, ?)"
    );

    dbConnection.setAutoCommit(false);
    dbConnection.commit();
    databaseReady = true;
    println("اتصال SQLite برقرار شد.");
    println("Database file: " + new File(dbPath).getAbsolutePath());

  } catch (Exception e) {
    databaseReady = false;
    println("خطا در راه‌اندازی پایگاه داده SQLite:");
    e.printStackTrace();
  }
}

String databaseStatus(int distance) {
  if (distance <= 0) return "NO_TARGET";
  if (distance <= dangerDist) return "DANGER";
  if (distance <= cautionDist) return "CAUTION";
  return "SAFE";
}

void saveScanToDatabase(int angle, int distance) {
  if (!databaseReady || dbConnection == null || insertScanStatement == null) {
    return;
  }

  try {
    insertScanStatement.setInt(1, angle);
    insertScanStatement.setInt(2, distance);
    insertScanStatement.setString(3, databaseStatus(distance));
    insertScanStatement.setString(4, "ARDUINO");
    insertScanStatement.executeUpdate();
    dbConnection.commit();
    savedScanCount++;

    if (savedScanCount == 1 || savedScanCount % 100 == 0) {
      println("تعداد رکوردهای ذخیره‌شده در SQLite: " + savedScanCount);
    }
  } catch (Exception e) {
    try {
      dbConnection.rollback();
    } catch (Exception ignored) {
    }
    println("خطا در ذخیره داده در SQLite:");
    e.printStackTrace();
  }
}

void closeDatabase() {
  try {
    if (insertScanStatement != null) insertScanStatement.close();
  } catch (Exception e) {
    println("خطا در بستن دستور SQLite: " + e);
  }

  try {
    if (dbConnection != null) {
      dbConnection.commit();
      dbConnection.close();
    }
  } catch (Exception e) {
    println("خطا در بستن پایگاه داده: " + e);
  }

  databaseReady = false;
}

void dispose() {
  closeDatabase();

  if (myPort != null) {
    myPort.stop();
    myPort = null;
  }
}


// =====================================
// دریافت اطلاعات از آردوینو
// =====================================

void serialEvent(Serial port) {

  String incoming = null;

  try {
    incoming = port.readStringUntil('\n');
  } catch (Exception e) {
    return;
  }

  if (incoming == null) {
    return;
  }

  incoming = trim(incoming);

  if (incoming.length() == 0) {
    return;
  }

  // پیام آماده بودن آردوینو (بعد از ریست)
  if (incoming.equals("RADAR_READY")) {

    lastAliveTime = millis();
    ardKnown = false;

    println("آردوینو آماده است.");
    showMsg(tr("msgReady"));

    return;
  }

  // پیام‌های متنی آردوینو
  if (incoming.charAt(0) == '#') {

    lastAliveTime = millis();
    handleNote(incoming);

    return;
  }

  String[] values = split(incoming, ',');

  // D,زاویه,فاصله
  if (values.length == 3 && values[0].equals("D")) {

    int angle;
    int distance;

    try {
      angle = Integer.parseInt(trim(values[1]));
      distance = Integer.parseInt(trim(values[2]));
    } catch (NumberFormatException e) {
      println("داده نامعتبر: " + incoming);
      return;
    }

    lastAliveTime = millis();

    if (angle < ARD_MIN || angle > ARD_MAX || distance < 0) {
      println("داده خارج از محدوده: " + incoming);
      return;
    }

    if (!demoMode) {
      saveScanToDatabase(angle, distance);
      registerReading(angle, distance);
    }
  }

  // S,اسکن,min,max,step,delay,samples,servo
  else if (values.length == 8 && values[0].equals("S")) {

    int[] s = new int[7];

    try {
      for (int i = 0; i < 7; i++) {
        s[i] = Integer.parseInt(trim(values[i + 1]));
      }
    } catch (NumberFormatException e) {
      println("وضعیت نامعتبر: " + incoming);
      return;
    }

    lastAliveTime = millis();

    ardScanning = (s[0] == 1);
    ardMin = constrain(s[1], ARD_MIN, ARD_MAX);
    ardMax = constrain(s[2], ARD_MIN, ARD_MAX);
    ardStep = s[3];
    ardDelay = s[4];
    ardSamples = s[5];
    ardAttached = (s[6] == 1);

    if (!bgKnown || ardMin != bgMin || ardMax != bgMax) {
      bgDirty = true;
    }

    ardKnown = true;
  }

  // C,... / N,... و سایر پیام‌های ابزار کالیبراسیون
  else {

    lastAliveTime = millis();
    println("Arduino: " + incoming);
  }
}

void handleNote(String note) {

  println("Arduino " + note);

  if (note.indexOf("LIMIT") >= 0) {
    showMsg(tr("noteLimit"));
  } else if (note.indexOf("HOME miss") >= 0) {
    showMsg(tr("noteHome"));
  } else if (note.indexOf("CYC done") >= 0) {
    showMsg(tr("noteCyc"));
  }
}


// =====================================
// ثبت اطلاعات دریافتی
// =====================================

void registerReading(int angle, int distance) {

  synchronized (this) {

    iAngle = angle;
    iDistance = distance;

    dataReceived = true;
    lastDataTime = millis();

    // نمودار: 0 یعنی پژواک نیامد (در نمودار رسم نمی‌شود)
    System.arraycopy(hist, 1, hist, 0, HIST_LEN - 1);
    hist[HIST_LEN - 1] = distance;

    if (distance > 0 && distance <= maxDist) {
      updateTarget(angle, distance);
    } else {
      // فاصله 0 یا بیرون از برد: هدف قدیمی همین زاویه دیگر تأیید نمی‌شود
      clearStale(angle, null);
    }
  }
}


// =====================================
// به‌روزرسانی اهداف
// =====================================

boolean sameDistance(int d1, int d2) {

  int tol = max(15, (int) (0.10 * max(d1, d2)));

  return abs(d1 - d2) <= tol;
}

void updateTarget(int angle, int distance) {

  RadarTarget closest = null;

  float smallest = 999;

  for (RadarTarget target : targets) {

    float da = abs(target.angle - angle);

    if (da <= ANGLE_TOLERANCE &&
        sameDistance(target.distance, distance) &&
        da < smallest) {

      smallest = da;
      closest = target;
    }
  }

  if (closest != null) {

    closest.update(angle, distance);

  } else {

    closest = new RadarTarget(angle, distance);

    targets.add(closest);

    if (targets.size() > MAX_TARGETS) {
      targets.remove(0);
    }
  }

  clearStale(angle, closest);
}

// هدف‌های دیگر دقیقاً در همین زاویه که با اندازه‌گیری جدید جور نیستند محو می‌شوند
void clearStale(int angle, RadarTarget keep) {

  for (RadarTarget t : targets) {

    if (t != keep && abs(t.angle - angle) <= CLEAR_TOLERANCE) {
      t.fadeNow();
    }
  }
}


// =====================================
// حالت دمو
// =====================================

void demoStep() {

  if (frameCount % 2 != 0) {
    return;
  }

  // رفت 0 -> 180 و برگشت 180 -> 0 (مثل آردوینو)
  demoAngle += demoDir * 2;

  if (demoAngle >= ARD_MAX) {
    demoAngle = ARD_MAX;
    demoDir = -1;
  }

  if (demoAngle <= ARD_MIN) {
    demoAngle = ARD_MIN;
    demoDir = 1;
  }

  float t = millis() / 1000.0;

  float[] objAngle = {
    40,
    90 + 8 * sin(t * 0.4),
    115,
    140
  };

  float[] objDist = {
    260 + 30 * sin(t * 0.3),
    150 + 20 * sin(t * 0.8),
    330,
    65 + 25 * sin(t * 0.7)
  };

  int d = 0;

  for (int i = 0; i < objAngle.length; i++) {

    if (abs(demoAngle - objAngle[i]) < 5) {

      int di = (int) (objDist[i] + random(-2, 2));

      if (d == 0 || di < d) {
        d = di;
      }
    }
  }

  registerReading((int) demoAngle, d);
}


// =====================================
// حلقه اصلی
// =====================================

void draw() {

  if (bgDirty) {
    bgDirty = false;
    buildBackground();
  }

  image(bg, 0, 0);

  if (demoMode) {
    demoStep();
  }

  updateSmoothing();
  updateTargets();

  if (showTrail) {
    drawSweepTrail();
  }

  drawTargets();
  drawScanLine();
  drawDangerRing();

  drawHeaderLive();
  drawInfoPanel();
  drawHud();
  drawGearButton();

  warningSound();

  if (settingsOpen) {
    drawSettings();
  }

  drawToast();
}


// =====================================
// کیبورد و ماوس
// =====================================

void keyPressed() {

  // جلوگیری از بسته شدن برنامه با Esc
  if (key == ESC) {

    key = 0;

    if (settingsOpen) {
      closeSettings();
    }

    return;
  }

  if (key == 's' || key == 'S' || key == 'س') {

    if (settingsOpen) {
      closeSettings();
    } else {
      openSettings();
    }

    return;
  }

  if (settingsOpen) {

    if (key == CODED) {

      if (keyCode == UP) {
        selRow = (selRow + SET_COUNT - 1) % SET_COUNT;
      } else if (keyCode == DOWN) {
        selRow = (selRow + 1) % SET_COUNT;
      } else if (keyCode == LEFT) {
        changeSetting(selRow, -1);
      } else if (keyCode == RIGHT) {
        changeSetting(selRow, 1);
      }

    } else if (key == ENTER || key == RETURN) {

      changeSetting(selRow, 1);
    }

    return;
  }

  if (key == 'd' || key == 'D' || key == 'ی') {

    setDemo(!demoMode);
  }

  if (key == 'm' || key == 'M' || key == 'ئ') {

    soundOn = !soundOn;
    saveSettings();
  }

  if (key == 't' || key == 'T' || key == 'ف') {

    changeSetting(ID_THEME, 1);
  }
}

void mousePressed() {

  if (mouseButton != LEFT) {
    return;
  }

  if (!settingsOpen) {

    if (overGear()) {
      openSettings();
    }

    return;
  }

  // دکمه‌ی ✕ بالای پنل
  if (overClose()) {

    closeSettings();
    return;
  }

  // کلیک بیرون از پنل = بستن
  if (mouseX < PAN_X || mouseX > PAN_X + PAN_W ||
      mouseY < PAN_Y || mouseY > PAN_Y + PAN_H) {

    closeSettings();
    return;
  }

  float cx = controlX();

  for (int i = 0; i < SET_COUNT; i++) {

    float y = rowY(i);

    if (mouseY >= y && mouseY < y + ROW_H) {

      selRow = i;

      if (mouseX < cx || mouseX > cx + CTRL_W) {
        return;
      }

      if (isAction(i)) {

        changeSetting(i, 1);

      } else if (mouseX < cx + CTRL_W / 2) {

        changeSetting(i, -1);

      } else {

        changeSetting(i, 1);
      }

      return;
    }
  }
}

void openSettings() {

  settingsOpen = true;
  portList = Serial.list();
}

void closeSettings() {

  settingsOpen = false;
  saveSettings();
}

void setDemo(boolean v) {

  demoMode = v;

  synchronized (this) {
    targets.clear();
  }

  if (demoMode) {

    dataReceived = false;
    println("حالت دمو فعال شد.");

  } else {

    dataReceived = false;
    println("حالت دمو غیرفعال شد.");
  }
}

boolean overGear() {

  return mouseX >= 740 && mouseX <= 774 &&
         mouseY >= 20 && mouseY <= 54;
}

boolean overClose() {

  return mouseX >= PAN_X + PAN_W - 46 &&
         mouseX <= PAN_X + PAN_W - 16 &&
         mouseY >= PAN_Y + 12 &&
         mouseY <= PAN_Y + 42;
}


// =====================================
// تغییر مقدار تنظیمات
// =====================================

void changeSetting(int i, int dir) {

  boolean rebuild = false;

  switch (i) {

  case ID_LANG:
    lang = 1 - lang;
    rebuild = true;
    break;

  case ID_THEME:
    theme = (theme + dir + 3) % 3;
    applyTheme();
    rebuild = true;
    break;

  case ID_UNIT:
    unitIdx = 1 - unitIdx;
    rebuild = true;
    break;

  case ID_RANGE: {
    int idx = 3;
    for (int k = 0; k < RANGE_OPTIONS.length; k++) {
      if (RANGE_OPTIONS[k] == maxDist) idx = k;
    }
    idx = constrain(idx + dir, 0, RANGE_OPTIONS.length - 1);
    maxDist = RANGE_OPTIONS[idx];

    warnDist = min(warnDist, maxDist);
    cautionDist = min(cautionDist, warnDist - 10);
    dangerDist = min(dangerDist, cautionDist - 10);

    synchronized (this) {
      targets.clear();
    }

    rebuild = true;
    break;
  }

  case ID_ORIENT:
    orient = 1 - orient;
    rebuild = true;
    break;

  case ID_HOLD:
    targetTimeout = constrain(targetTimeout + dir * 500, 1000, 10000);
    break;

  case ID_TRAIL:
    showTrail = !showTrail;
    break;

  case ID_SOUND:
    soundOn = !soundOn;
    break;

  case ID_VOLUME:
    volume = constrain(volume + dir * 10, 0, 100);
    if (soundOn) {
      playTone(900, 120);
    }
    break;

  case ID_WARN:
    warnDist = constrain(warnDist + dir * 10, cautionDist + 10, maxDist);
    rebuild = true;
    break;

  case ID_CAUTION:
    cautionDist = constrain(cautionDist + dir * 10, dangerDist + 10, warnDist - 10);
    break;

  case ID_DANGER:
    dangerDist = constrain(dangerDist + dir * 10, 10, cautionDist - 10);
    break;

  case ID_DEMO:
    setDemo(!demoMode);
    break;

  case ID_PORT: {
    portList = Serial.list();

    if (portList.length == 0) {
      showMsg(tr("msgNoPort"));
      break;
    }

    int cur = -1;

    for (int k = 0; k < portList.length; k++) {
      if (portList[k].equals(portName)) cur = k;
    }

    if (cur < 0) {
      cur = (dir > 0) ? 0 : portList.length - 1;
    } else {
      cur = (cur + dir + portList.length) % portList.length;
    }

    portName = portList[cur];
    break;
  }

  case ID_RECONNECT:
    if (connectSerial()) {
      setDemo(false);
      showMsg(tr("msgConnected") + portName);
    } else {
      showMsg(tr("msgFailed") + portName);
    }
    break;

  case ID_RESET:
    resetSettings();
    return;

  case ID_CLOSE:
    closeSettings();
    return;
  }

  if (rebuild) {
    buildBackground();
  }

  saveSettings();
}


// =====================================
// نرم‌سازی حرکت
// =====================================

void updateSmoothing() {

  // نیم‌دایره است؛ عبور از 359 به 0 وجود ندارد => درون‌یابی خطی ساده
  dispAngle += (iAngle - dispAngle) * 0.3;

  if (hasReading()) {
    dispDist = lerp(dispDist, iDistance, 0.25);
  }

  for (int i = TRAIL_LEN - 1; i > 0; i--) {
    trail[i] = trail[i - 1];
  }

  trail[0] = dispAngle;
}


// =====================================
// به‌روزرسانی نشانگرها
// =====================================

void updateTargets() {

  synchronized (this) {

    for (int i = targets.size() - 1; i >= 0; i--) {

      RadarTarget target = targets.get(i);

      target.updateAlpha();

      if (target.isExpired()) {
        targets.remove(i);
      }
    }
  }
}


// =====================================
// توابع کمکی
// =====================================

// آخرین اندازه‌گیری یک پژواک معتبر بوده است
boolean hasReading() {

  return dataReceived &&
    iDistance > 0 &&
    millis() - lastDataTime < DATA_TIMEOUT;
}

// آردوینو هنوز پیام می‌فرستد (S هر یک ثانیه، حتی وقتی اسکن متوقف است)
boolean isAlive() {

  return connected &&
    lastAliveTime > 0 &&
    millis() - lastAliveTime < DATA_TIMEOUT;
}

boolean isLive() {

  return demoMode || isAlive();
}

int statusColor(int d) {

  if (d > maxDist) {
    return cMuted;
  }

  if (d <= dangerDist) {
    return cDanger;
  }

  if (d <= cautionDist) {
    return cCaution;
  }

  return cSafe;
}

int getStatusColor() {

  if (!hasReading()) {
    return cMuted;
  }

  return statusColor(iDistance);
}

void fillA(int c, float a) {
  fill(red(c), green(c), blue(c), a);
}

void strokeA(int c, float a) {
  stroke(red(c), green(c), blue(c), a);
}

// نمایش فاصله با واحد انتخاب‌شده (ورودی: سانتی‌متر)
String fmt(float cm) {

  if (unitIdx == 0) {
    return nums(str(round(cm))) + " " + tr("cm");
  }

  return nums(nf(cm / 100.0, 1, 2)) + " " + tr("m");
}

// برچسب کوتاه برای حلقه‌های فاصله
String axisLabel(float cm) {

  if (unitIdx == 0) {
    return nums(str(round(cm)));
  }

  float m = cm / 100.0;

  String s = (abs(m - round(m)) < 0.001) ?
    str(round(m)) :
    nf(m, 1, 1);

  return nums(s);
}

String axisUnit() {
  return unitIdx == 0 ? tr("cm") : tr("m");
}

String angleStr(int a) {
  return nums(a) + "°";
}

// موقعیت بر اساس سمتی که روی صفحه نمایش داده می‌شود
String posName(int ang) {

  float s = screenAngle(ang);

  if (s < 36) return tr("dRight");
  if (s < 72) return tr("dFrontRight");
  if (s <= 108) return tr("dFront");
  if (s <= 144) return tr("dFrontLeft");
  return tr("dLeft");
}

String getPosition() {
  return posName(iAngle);
}

String statusName(int d) {

  if (d > maxDist) {
    return tr("sBeyond");
  }

  if (d <= dangerDist) {
    return tr("sDanger");
  }

  if (d <= cautionDist) {
    return tr("sCaution");
  }

  return tr("sSafe");
}

String getStatus() {

  if (!hasReading()) {
    return tr("sUnknown");
  }

  return statusName(iDistance);
}

String scanRangeText() {

  int lo = ardKnown ? ardMin : ARD_MIN;
  int hi = ardKnown ? ardMax : ARD_MAX;

  return angleStr(lo) + " – " + angleStr(hi);
}


// =====================================
// ساخت پس‌زمینه
// =====================================

void buildBackground() {

  bgKnown = ardKnown;
  bgMin = ardMin;
  bgMax = ardMax;

  bg = createGraphics(width, height);

  bg.beginDraw();

  bg.smooth(8);
  bg.background(cBg);

  // درخشش مرکزی
  bg.noStroke();

  int glow = lerpColor(cBg, cMain, 0.30);

  for (int i = 0; i < 30; i++) {

    float d = RADAR_RADIUS * 2.6 * (1 - i / 30.0);

    bg.fill(glow, 4);
    bg.ellipse(RADAR_X, RADAR_Y, d, d);
  }

  // شبکه پس‌زمینه (کم‌رنگ)
  bg.stroke(cMain, theme == 1 ? 6 : 8);
  bg.strokeWeight(1);

  for (int x = 0; x < width; x += 40) {
    bg.line(x, 0, x, height);
  }

  for (int y = 0; y < height; y += 40) {
    bg.line(0, y, width, y);
  }

  float D = RADAR_RADIUS * 2;

  // سطح نیم‌دایره
  bg.noStroke();
  bg.fill(cMain, 14);
  bg.arc(RADAR_X, RADAR_Y, D, D, PI, TWO_PI, PIE);

  // بخش‌های بیرون از محدوده اسکن آردوینو (تیره)
  if (ardKnown) {

    bg.fill(cBg, 170);

    if (ardMin > ARD_MIN) {
      float[] r = arcRange(ARD_MIN, ardMin);
      bg.arc(RADAR_X, RADAR_Y, D + 2, D + 2, r[0], r[1], PIE);
    }

    if (ardMax < ARD_MAX) {
      float[] r = arcRange(ardMax, ARD_MAX);
      bg.arc(RADAR_X, RADAR_Y, D + 2, D + 2, r[0], r[1], PIE);
    }
  }

  // حلقه‌های فاصله
  bg.noFill();

  for (int i = 1; i <= 8; i++) {

    float d = D * i / 8.0;

    if (i % 2 == 0) {
      bg.stroke(cMain, 140);
      bg.strokeWeight(1.5);
    } else {
      bg.stroke(cMain, 50);
      bg.strokeWeight(1);
    }

    bg.arc(RADAR_X, RADAR_Y, d, d, PI, TWO_PI);
  }

  // تم نئون: لبه درخشان + خطوط فرعی
  if (theme == 2) {

    bg.noFill();

    bg.stroke(cMain, 35);
    bg.strokeWeight(9);
    bg.arc(RADAR_X, RADAR_Y, D, D, PI, TWO_PI);

    bg.stroke(cMain, 230);
    bg.strokeWeight(2.2);
    bg.arc(RADAR_X, RADAR_Y, D, D, PI, TWO_PI);

    bg.stroke(cMain, 28);
    bg.strokeWeight(1);

    for (int a = 15; a < 180; a += 30) {
      float s = radians(a);
      bg.line(RADAR_X, RADAR_Y,
        RADAR_X + RADAR_RADIUS * cos(s),
        RADAR_Y - RADAR_RADIUS * sin(s));
    }
  }

  // خطوط زاویه (هر ۳۰ درجه)
  bg.stroke(cDim, 140);
  bg.strokeWeight(1);

  for (int a = 30; a < 180; a += 30) {
    float s = radians(a);
    bg.line(RADAR_X, RADAR_Y,
      RADAR_X + RADAR_RADIUS * cos(s),
      RADAR_Y - RADAR_RADIUS * sin(s));
  }

  // خط مبنا
  bg.stroke(cMain, 170);
  bg.line(RADAR_X - RADAR_RADIUS - 12, RADAR_Y, RADAR_X + RADAR_RADIUS + 12, RADAR_Y);

  // تیک‌های زاویه
  bg.stroke(cMain, 180);

  for (int a = 0; a <= 180; a += 5) {

    float len = (a % 30 == 0) ? 14 : (a % 10 == 0 ? 9 : 5);

    float s = radians(screenAngle(a));
    float c = cos(s);
    float sn = sin(s);

    bg.line(
      RADAR_X + RADAR_RADIUS * c,
      RADAR_Y - RADAR_RADIUS * sn,
      RADAR_X + (RADAR_RADIUS + len) * c,
      RADAR_Y - (RADAR_RADIUS + len) * sn
    );
  }

  // برچسب زاویه‌ها (زاویه واقعی آردوینو)
  bg.noStroke();
  bg.fill(cMain, 210);
  bg.textFont(isFA() ? font : fontMono);
  bg.textSize(14);
  bg.textAlign(CENTER, CENTER);

  for (int a = 0; a <= 180; a += 30) {

    float s = radians(screenAngle(a));

    bg.text(
      angleStr(a),
      RADAR_X + (RADAR_RADIUS + 28) * cos(s),
      RADAR_Y - (RADAR_RADIUS + 28) * sin(s) - (a == 0 || a == 180 ? 10 : 0)
    );
  }

  // برچسب فاصله زیر خط مبنا (دو طرف)
  bg.textFont(font);
  bg.textSize(12);
  bg.textAlign(CENTER, TOP);
  bg.fill(cMain, 190);

  for (int m = 1; m <= 4; m++) {

    float r = RADAR_RADIUS * m / 4.0;
    String lab = axisLabel(maxDist * m / 4.0);

    bg.text(lab, RADAR_X - r, RADAR_Y + 8);
    bg.text(lab, RADAR_X + r, RADAR_Y + 8);
  }

  bg.fill(cDim);
  bg.text(axisUnit(), RADAR_X, RADAR_Y + 8);

  // مرکز رادار
  bg.fill(cMain);
  bg.ellipse(RADAR_X, RADAR_Y, 8, 8);

  // سربرگ
  float hx = isFA() ? 724 : 36;

  bg.textAlign(isFA() ? RIGHT : LEFT, BASELINE);

  bg.fill(cMain);

  if (isFA()) {
    bg.textFont(font);
    bg.textSize(26);
  } else {
    bg.textFont(fontMono);
    bg.textSize(24);
  }

  btxt(tr("appTitle"), hx, 52);

  bg.fill(cDim);
  bg.textFont(font);
  bg.textSize(14);

  btxt(tr("subScan") + "  " + scanRangeText() + "     |     " +
       tr("subRange") + "  " + fmt(maxDist), hx, 78);

  // قاب پنل
  bg.fill(cPanel, 235);
  bg.stroke(cSep);
  bg.strokeWeight(1.2);

  bg.rect(PX, PY, PW, PH, rr());

  // گوشه‌های تزئینی
  if (theme == 1) {

    bg.noStroke();
    bg.fill(cMain);

    bg.rect(PX - 4, PY - 4, 9, 9);
    bg.rect(PX + PW - 5, PY - 4, 9, 9);
    bg.rect(PX - 4, PY + PH - 5, 9, 9);
    bg.rect(PX + PW - 5, PY + PH - 5, 9, 9);

  } else {

    if (theme == 2) {
      bg.stroke(cMain, 50);
      bg.strokeWeight(7);
      bracketCorners();
    }

    bg.stroke(cMain);
    bg.strokeWeight(2.5);
    bracketCorners();
  }

  // کارت «آخرین اندازه‌گیری»
  bg.noStroke();
  bg.fill(cCard, 200);
  bg.rect(P_IN_L - 10, 196, (P_IN_R - P_IN_L) + 20, 180, rs());

  // متن‌های ثابت پنل
  float lx = labelX();

  bg.textFont(font);
  bg.textAlign(labelAlign(), BASELINE);

  bg.fill(cMain);
  bg.textSize(22);
  btxt(tr("panelTitle"), lx, 76);

  bg.stroke(cSep);
  bg.strokeWeight(1);
  bg.line(P_IN_L, 92, P_IN_R, 92);

  // عنوان بخش‌ها
  bg.noStroke();
  bg.fill(cMuted);
  bg.textSize(12);

  btxt(tr("grpConnInfo"), lx, 116);
  btxt(tr("grpReading"), lx, 218);
  btxt(tr("proximity"), lx, 404);
  btxt(tr("graphTitle"), lx, 456);

  // برچسب‌ها
  bg.fill(cText);
  bg.textSize(16);

  btxt(tr("lblConn"), lx, 142);
  btxt(tr("lblDevice"), lx, 170);
  btxt(tr("lblDist"), lx, 252);
  btxt(tr("lblAngle"), lx, 284);
  btxt(tr("lblDir"), lx, 310);
  btxt(tr("lblTarget"), lx, 336);
  btxt(tr("lblAlarm"), lx, 362);

  // قاب گیج و نمودار
  bg.fill(cGauge);
  bg.stroke(cGaugeLine);
  bg.strokeWeight(1);

  bg.rect(P_IN_L, 414, P_IN_R - P_IN_L, 14, rs());
  bg.rect(P_IN_L, 466, P_IN_R - P_IN_L, 124, rs());

  // خطوط افقی نمودار (هر متر)
  bg.stroke(cGaugeLine);

  for (int m = 1; m <= 3; m++) {

    if (m * 100 >= maxDist) {
      continue;
    }

    float y = 466 + 124 - 124 * (m * 100.0 / maxDist);

    bg.line(P_IN_L + 2, y, P_IN_R - 2, y);
  }

  bg.stroke(cSep);
  bg.line(P_IN_L, 606, P_IN_R, 606);

  bg.noStroke();
  bg.fill(cMain);
  bg.textSize(13);

  btxt(tr("footA") + fmt(maxDist) + "   |   " +
       tr("footB") + fmt(warnDist), lx, 630);

  // توجه: textFont اندازه را بازنشانی می‌کند؛ پس textSize باید بعد از آن باشد
  bg.fill(cMuted);
  bg.textFont(isFA() ? font : fontMono);
  bg.textSize(11);
  bg.textAlign(valueAlign(), BASELINE);

  btxt(tr("sysTag"), valueX(), 652);

  // تم نظامی: خطوط مانیتور CRT
  if (theme == 1) {

    bg.stroke(0, 0, 0, 45);
    bg.strokeWeight(1);

    for (int y = 0; y < height; y += 3) {
      bg.line(0, y, width, y);
    }
  }

  bg.endDraw();
}

// گوشه‌های قاب پنل (روی bg)
void bracketCorners() {

  float x1 = PX;
  float x2 = PX + PW;
  float y1 = PY;
  float y2 = PY + PH;

  bg.line(x1, y1 + 22, x1, y1);
  bg.line(x1, y1, x1 + 22, y1);

  bg.line(x2, y1 + 22, x2, y1);
  bg.line(x2 - 22, y1, x2, y1);

  bg.line(x1, y2 - 22, x1, y2);
  bg.line(x1, y2, x1 + 22, y2);

  bg.line(x2, y2 - 22, x2, y2);
  bg.line(x2 - 22, y2, x2, y2);
}


// =====================================
// سربرگ (بخش زنده)
// =====================================

void drawHeaderLive() {

  if (!demoMode) {
    return;
  }

  fill(red(cCaution), green(cCaution), blue(cCaution),
       150 + 100 * sin(millis() * 0.005));

  textFont(font);
  textSize(15);
  textAlign(isFA() ? RIGHT : LEFT, BASELINE);

  txt(tr("demoBig"), isFA() ? 724 : 36, 104);
}


// =====================================
// دنباله خط اسکن
// =====================================

void drawSweepTrail() {

  noStroke();

  for (int i = 0; i < TRAIL_LEN - 1; i++) {

    float a1 = trail[i];
    float a2 = trail[i + 1];

    if (abs(a2 - a1) < 0.001) {
      continue;
    }

    float[] r = arcRange(a1, a2);

    float k = 1 - i / (float) TRAIL_LEN;

    fill(cMain, 70 * k * k);

    arc(RADAR_X, RADAR_Y, RADAR_RADIUS * 2, RADAR_RADIUS * 2, r[0], r[1], PIE);
  }
}


// =====================================
// خط اسکن
// =====================================

void drawScanLine() {

  float s = radians(screenAngle(dispAngle));

  float x = RADAR_X + RADAR_RADIUS * cos(s);
  float y = RADAR_Y - RADAR_RADIUS * sin(s);

  strokeCap(ROUND);

  stroke(cMain, 28);
  strokeWeight(12);
  line(RADAR_X, RADAR_Y, x, y);

  stroke(cMain, 100);
  strokeWeight(5);
  line(RADAR_X, RADAR_Y, x, y);

  stroke(cScan, 255);
  strokeWeight(1.6);
  line(RADAR_X, RADAR_Y, x, y);

  noStroke();

  fill(cScan, 230);
  ellipse(x, y, 7, 7);
}


// =====================================
// رسم اهداف
// =====================================

void drawTargets() {

  synchronized (this) {

    for (RadarTarget t : targets) {

      if (t.distance <= 0 || t.distance > maxDist || t.alpha <= 0) {
        continue;
      }

      PVector p = polar(t.angle, t.distance);

      int c = statusColor(t.distance);

      float a = t.alpha;

      float pulse = (sin(millis() * 0.006 + t.angle) + 1) / 2;

      // درخشش بیرونی
      noStroke();

      fillA(c, a * 0.10);
      ellipse(p.x, p.y, 44, 44);

      fillA(c, a * 0.16);
      ellipse(p.x, p.y, 28, 28);

      // حلقه پینگ
      float k = (millis() - t.lastSeen) / 700.0;

      if (k < 1) {

        noFill();

        strokeA(c, a * (1 - k));
        strokeWeight(2);

        ellipse(p.x, p.y, 10 + k * 50, 10 + k * 50);
      }

      // حلقه‌های متحرک
      noFill();

      strokeA(c, a);
      strokeWeight(2);
      ellipse(p.x, p.y, 16 + pulse * 8, 16 + pulse * 8);

      strokeA(c, a * 0.6);
      strokeWeight(1.4);
      ellipse(p.x, p.y, 27 + pulse * 8, 27 + pulse * 8);

      // مرکز هدف
      noStroke();

      fillA(c, a);
      ellipse(p.x, p.y, 7, 7);

    }

    // همه اهداف: گروه‌بندی، شماره روی رادار و جدول اطلاعات
    ArrayList<RadarObject> objs = buildObjects();

    drawObjectBadges(objs);
    drawTargetTable(objs);
  }
}


// =====================================
// گروه‌بندی اهداف
// =====================================
// پرتو HC-SR04 حدود ۱۵ درجه پهنا دارد؛ یک مانع در چند زاویه پشت‌سرهم دیده می‌شود.
// نقاطی که زاویه‌شان پیوسته (فاصله کمتر از OBJ_ANGLE_GAP) و فاصله‌شان یکسان است
// یک «هدف» حساب می‌شوند تا تعداد اهداف واقعی باشد، نه تعداد نقاط.

final float OBJ_ANGLE_GAP = 8;
final int TABLE_ROWS = 6;
final float TBL_W = 224;

class RadarObject {

  float angleSum = 0;
  int count = 0;
  float lastAngle = 0;
  int dist = 0;        // نزدیک‌ترین نقطه این هدف
  float alpha = 0;
  int number = 0;

  void add(RadarTarget t) {

    angleSum += t.angle;
    count++;
    lastAngle = t.angle;

    if (count == 1 || t.distance < dist) {
      dist = t.distance;
    }

    alpha = max(alpha, t.alpha);
  }

  float angle() {
    return angleSum / count;
  }
}

// باید داخل synchronized(this) صدا زده شود
ArrayList<RadarObject> buildObjects() {

  ArrayList<RadarTarget> vis = new ArrayList<RadarTarget>();

  for (RadarTarget t : targets) {
    if (t.distance > 0 && t.distance <= maxDist && t.alpha > 0) {
      vis.add(t);
    }
  }

  vis.sort((x, y) -> x.angle - y.angle);

  ArrayList<RadarObject> objs = new ArrayList<RadarObject>();

  for (RadarTarget t : vis) {

    RadarObject g = null;

    for (RadarObject o : objs) {
      if (t.angle - o.lastAngle <= OBJ_ANGLE_GAP && sameDistance(t.distance, o.dist)) {
        g = o;
        break;
      }
    }

    if (g == null) {
      g = new RadarObject();
      objs.add(g);
    }

    g.add(t);
  }

  // شماره‌گذاری به ترتیب زاویه (۰ ← ۱۸۰)، مستقل از زبان و جهت نمایش
  objs.sort((x, y) -> Float.compare(x.angle(), y.angle()));

  for (int i = 0; i < objs.size(); i++) {
    objs.get(i).number = i + 1;
  }

  return objs;
}

// فاصله بدون واحد (واحد در سرستون جدول آمده)
String distNum(int cm) {

  if (unitIdx == 0) {
    return nums(str(cm));
  }

  return nums(nf(cm / 100.0, 1, 2));
}


// =====================================
// شماره هر هدف روی رادار
// =====================================

void drawObjectBadges(ArrayList<RadarObject> objs) {

  textFont(font);
  textSize(11);
  textAlign(CENTER, CENTER);

  for (RadarObject o : objs) {

    PVector p = polar(o.angle(), o.dist);

    int c = statusColor(o.dist);
    float a = o.alpha;

    float bx = p.x + 15;
    float by = p.y - 15;

    if (bx > 780) {
      bx = p.x - 15;
    }

    fill(cBg, a * 0.9);
    strokeA(c, a);
    strokeWeight(1.3);
    ellipse(bx, by, 18, 18);

    noStroke();
    fillA(c, a);
    text(nums(o.number), bx, by - 1);
  }
}


// =====================================
// جدول اطلاعات همه اهداف
// =====================================

// موقعیت ستون: انگلیسی از چپ، فارسی از راست (آینه‌ای)
float tcol(float x, float off) {
  return isFA() ? x + TBL_W - off : x + off;
}

void drawTargetTable(ArrayList<RadarObject> objs) {

  int total = objs.size();

  RadarObject nearest = null;

  for (RadarObject o : objs) {
    if (nearest == null || o.dist < nearest.dist) {
      nearest = o;
    }
  }

  // اگر اهداف زیاد باشند، نزدیک‌ترین‌ها نمایش داده می‌شوند (باز هم به ترتیب شماره)
  ArrayList<RadarObject> show = new ArrayList<RadarObject>(objs);

  if (show.size() > TABLE_ROWS) {

    show.sort((x, y) -> x.dist - y.dist);
    show = new ArrayList<RadarObject>(show.subList(0, TABLE_ROWS));
    show.sort((x, y) -> x.number - y.number);
  }

  int more = total - show.size();

  float titleH = 26;
  float headH = 18;
  float rowH = 17;

  float h = titleH + headH + max(1, show.size()) * rowH + (more > 0 ? 16 : 0) + 6;

  // گوشه بالای ناحیه رادار (فارسی: راست ، انگلیسی: چپ)؛ هیچ هدفی را نمی‌پوشاند
  float x = isFA() ? 786 - TBL_W : 14;
  float y = 108;

  // بدنه
  fill(cBg, 225);
  stroke(cSep);
  strokeWeight(1.2);
  rect(x, y, TBL_W, h, rs());

  // نوار عنوان
  noStroke();
  fill(cMain, 34);
  rect(x + 1, y + 1, TBL_W - 2, titleH - 1, rs(), rs(), 0, 0);

  textFont(font);

  // عنوان و تعداد کل
  textSize(14);
  fill(cMain);
  textAlign(isFA() ? RIGHT : LEFT, CENTER);
  txt(tr("tblTitle"), tcol(x, 12), y + titleH / 2);

  textSize(13);
  fill(total > 0 ? cText : cMuted);
  textAlign(isFA() ? LEFT : RIGHT, CENTER);
  txt(tr("tblCount") + " " + nums(total), tcol(x, TBL_W - 12), y + titleH / 2);

  // سرستون‌ها
  float hy = y + titleH + headH / 2;

  textSize(11);
  fill(cMuted);
  textAlign(CENTER, CENTER);

  text("#", tcol(x, 16), hy);
  txt(tr("tblAngle"), tcol(x, 52), hy);
  txt(tr("tblDist") + " (" + axisUnit() + ")", tcol(x, 108), hy);

  textAlign(isFA() ? RIGHT : LEFT, CENTER);
  txt(tr("tblStatus"), tcol(x, 152), hy);

  stroke(cSep, 140);
  strokeWeight(1);
  line(x + 8, y + titleH + headH, x + TBL_W - 8, y + titleH + headH);

  float ry0 = y + titleH + headH;

  // بدون هدف
  if (show.size() == 0) {

    noStroke();
    fill(cMuted);
    textSize(13);
    textAlign(CENTER, CENTER);
    txt(tr("tblNone"), x + TBL_W / 2, ry0 + rowH / 2 + 1);

    return;
  }

  // ردیف‌ها
  for (int i = 0; i < show.size(); i++) {

    RadarObject o = show.get(i);

    int c = statusColor(o.dist);
    float a = o.alpha;

    float ry = ry0 + i * rowH;
    float cy = ry + rowH / 2 + 1;

    // برجسته کردن نزدیک‌ترین هدف
    if (o == nearest) {
      noStroke();
      fillA(c, 30 * a / 255);
      rect(x + 4, ry + 1, TBL_W - 8, rowH - 1, 3);
    }

    noStroke();
    textSize(13);
    textAlign(CENTER, CENTER);

    fillA(c, a);
    text(nums(o.number), tcol(x, 16), cy);

    fillA(cText, a);
    txt(angleStr(round(o.angle())), tcol(x, 52), cy);
    text(distNum(o.dist), tcol(x, 108), cy);

    // وضعیت: نقطه رنگی + متن
    fillA(c, a);
    ellipse(tcol(x, 156), cy, 7, 7);

    textAlign(isFA() ? RIGHT : LEFT, CENTER);
    txt(statusName(o.dist), tcol(x, 164), cy);
  }

  // اهداف دورتری که در جدول جا نشدند
  if (more > 0) {

    fill(cMuted);
    textSize(11);
    textAlign(CENTER, CENTER);
    String moreTxt = isFA() ? nums(more) + " " + tr("tblMore") : "+" + more + " " + tr("tblMore");
    txt(moreTxt,
        x + TBL_W / 2, ry0 + show.size() * rowH + 9);
  }
}


// =====================================
// حلقه هشدار خطر
// =====================================

void drawDangerRing() {

  if (!hasReading() || iDistance > dangerDist) {
    return;
  }

  float pulse = (sin(millis() * 0.015) + 1) / 2;

  noFill();
  strokeA(cDanger, 70 + pulse * 150);
  strokeWeight(3);

  arc(RADAR_X, RADAR_Y, RADAR_RADIUS * 2 + 8, RADAR_RADIUS * 2 + 8, PI, TWO_PI);
}


// =====================================
// پنل اطلاعات (مقادیر زنده)
// =====================================

void drawInfoPanel() {

  boolean live = isLive();
  boolean has = hasReading();

  int sc = getStatusColor();

  float vx = valueX();

  textFont(font);
  textAlign(valueAlign(), BASELINE);
  noStroke();
  textSize(16);

  // ---------- وضعیت ارتباط ----------
  float pulse = (sin(millis() * 0.008) + 1) / 2;

  float dotX = isFA() ? P_IN_L + 5 : P_IN_R - 5;
  float txtX = isFA() ? P_IN_L + 18 : P_IN_R - 18;

  String connText;
  int connColor;

  if (demoMode) {
    connText = tr("demo");
    connColor = cCaution;
  } else if (isAlive()) {
    connText = tr("connected") + "  ·  " + portName;
    connColor = cSafe;
  } else if (connected) {
    connText = tr("noData");
    connColor = cCaution;
  } else {
    connText = tr("disconnected");
    connColor = cDanger;
  }

  if (live) {
    fillA(connColor, 40 + pulse * 100);
    ellipse(dotX, 137, 10 + pulse * 7, 10 + pulse * 7);
  }

  fill(connColor);
  ellipse(dotX, 137, 8, 8);

  textSize(connText.length() > 22 ? 13 : 16);
  txt(connText, txtX, 142);

  // ---------- وضعیت آردوینو ----------
  textSize(15);

  String dev;

  if (demoMode || !ardKnown || !isAlive()) {

    fill(cMuted);
    dev = demoMode ? "—" : tr("ardUnknown");

  } else if (!ardAttached) {

    fill(cCaution);
    dev = tr("ardReleased");

  } else {

    fill(ardScanning ? cSafe : cCaution);
    dev = (ardScanning ? tr("ardScanning") : tr("ardStopped")) +
          "  ·  " + tr("stepShort") + " " + angleStr(ardStep);
  }

  txt(dev, vx, 170);

  // ---------- فاصله ----------
  // عدد واقعی آخرین اندازه‌گیری (نه مقدار نرم‌شده؛ آن فقط برای گیج است)
  if (has) {

    fill(sc);
    textSize(28);
    txt(fmt(iDistance), vx, 256);

  } else if (dataReceived && millis() - lastDataTime < DATA_TIMEOUT) {

    fill(cMuted);
    textSize(15);
    txt(tr("noEcho"), vx, 252);

  } else {

    fill(cMuted);
    textSize(18);
    txt("---", vx, 252);
  }

  textSize(16);

  boolean recent = dataReceived && millis() - lastDataTime < DATA_TIMEOUT;

  // زاویه
  fill(cText);
  txt(recent ? angleStr(iAngle) : "---", vx, 284);

  // موقعیت
  txt(recent ? getPosition() : "---", vx, 310);

  // وضعیت هدف
  fill(sc);
  txt(getStatus(), vx, 336);

  // هشدار صوتی
  boolean buzzer = has && iDistance <= warnDist;

  if (buzzer && !soundOn) {
    fill(cCaution);
    txt(tr("aMuted"), vx, 362);
  } else if (buzzer) {
    fill(cSafe);
    txt(tr("aActive"), vx, 362);
  } else {
    fill(cMuted);
    txt(tr("aInactive"), vx, 362);
  }

  // ---------- گیج نزدیکی ----------
  float gx = P_IN_L;
  float gy = 414;
  float gw = P_IN_R - P_IN_L;
  float gh = 14;

  if (has) {

    float fillW = gw * constrain(1 - dispDist / maxDist, 0, 1);

    fillA(sc, 230);
    noStroke();

    // فارسی: پر شدن از راست به چپ
    if (isFA()) {
      rect(gx + gw - max(fillW, 8), gy, max(fillW, 8), gh, rs());
    } else {
      rect(gx, gy, max(fillW, 8), gh, rs());
    }
  }

  // علامت‌های هشدار روی گیج
  int[] marks = {dangerDist, cautionDist, warnDist};
  int[] markCol = {cDanger, cCaution, cSafe};

  strokeWeight(2);

  for (int i = 0; i < 3; i++) {

    float f = 1 - marks[i] / (float) maxDist;
    float mx = isFA() ? gx + gw * (1 - f) : gx + gw * f;

    strokeA(markCol[i], 200);
    line(mx, gy - 4, mx, gy + gh + 4);
  }

  // ---------- نمودار فاصله ----------
  float px = P_IN_L;
  float py = 466;
  float pw = P_IN_R - P_IN_L;
  float ph = 124;

  // خطوط آستانه
  int[] th = {dangerDist, cautionDist};
  int[] thc = {cDanger, cCaution};

  strokeWeight(1);

  for (int i = 0; i < 2; i++) {

    float y = py + ph - 4 - (ph - 8) * constrain(th[i], 0, maxDist) / maxDist;

    strokeA(thc[i], 70);

    for (float x = px + 4; x < px + pw - 4; x += 8) {
      line(x, y, x + 4, y);
    }
  }

  synchronized (this) {

    strokeCap(ROUND);

    for (int i = 0; i < HIST_LEN; i++) {

      if (hist[i] <= 0) {
        continue;
      }

      float hv = constrain(hist[i], 0, maxDist);

      float x = px + 4 + (pw - 8) * i / (HIST_LEN - 1);
      float y = py + ph - 4 - (ph - 8) * hv / maxDist;

      stroke(statusColor((int) hist[i]));
      strokeWeight(3);
      point(x, y);

      if (i > 0 && hist[i - 1] > 0) {

        float hv0 = constrain(hist[i - 1], 0, maxDist);

        float x0 = px + 4 + (pw - 8) * (i - 1) / (HIST_LEN - 1);
        float y0 = py + ph - 4 - (ph - 8) * hv0 / maxDist;

        strokeWeight(1.5);
        line(x0, y0, x, y);
      }
    }
  }
}


// =====================================
// راهنمای کلیدها
// =====================================

void drawHud() {

  String[] keys = {"S", "D", "M", "T"};

  String[] labels = {
    tr("hudSettings"),
    tr("hudDemo") + ": " + (demoMode ? tr("on") : tr("off")),
    tr("hudSound") + ": " + (soundOn ? tr("on") : tr("off")),
    tr("hudTheme") + ": " + tr("theme" + theme)
  };

  textFont(font);
  textSize(13);

  float y = 684;
  float x = isFA() ? 764 : 36;

  for (int i = 0; i < keys.length; i++) {

    float kw = 20;
    float lw = textWidth(bidi(labels[i]));

    float boxX = isFA() ? x - kw : x;

    // کلید
    fill(cGauge);
    stroke(cGaugeLine);
    strokeWeight(1);
    rect(boxX, y - 10, kw, 20, 4);

    noStroke();
    fill(cMain);
    textAlign(CENTER, CENTER);
    text(keys[i], boxX + kw / 2, y - 1);

    // برچسب
    fill(cMuted);

    if (isFA()) {
      textAlign(RIGHT, CENTER);
      txt(labels[i], boxX - 7, y - 1);
      x = boxX - 7 - lw - 22;
    } else {
      textAlign(LEFT, CENTER);
      txt(labels[i], boxX + kw + 7, y - 1);
      x = boxX + kw + 7 + lw + 22;
    }
  }
}


// =====================================
// دکمه‌ی چرخ‌دنده
// =====================================

void drawGearButton() {

  float gx = 740;
  float gy = 20;
  float gs = 34;

  boolean hov = overGear() || settingsOpen;

  if (hov) {
    fill(cMain, 60);
  } else {
    fill(cPanel, 220);
  }

  stroke(cDim);
  strokeWeight(1.2);

  rect(gx, gy, gs, gs, rs());

  pushMatrix();

  translate(gx + gs / 2, gy + gs / 2);

  stroke(cMain);
  strokeWeight(3);
  strokeCap(SQUARE);

  for (int i = 0; i < 8; i++) {
    rotate(QUARTER_PI);
    line(0, -9, 0, -12);
  }

  noFill();
  strokeWeight(2.5);
  ellipse(0, 0, 18, 18);

  strokeWeight(2);
  ellipse(0, 0, 6, 6);

  popMatrix();

  strokeCap(ROUND);
}


// =====================================
// منوی تنظیمات
// =====================================

float controlX() {
  return isFA() ? PAN_X + 30 : PAN_X + PAN_W - 30 - CTRL_W;
}

String settingValue(int i) {

  switch (i) {

  case ID_LANG:
    return tr("langName");

  case ID_THEME:
    return tr("theme" + theme);

  case ID_UNIT:
    return unitIdx == 0 ? tr("unitCm") : tr("unitM");

  case ID_RANGE:
    return fmt(maxDist);

  case ID_ORIENT:
    return tr("orient" + orient);

  case ID_HOLD:
    return nums(nf(targetTimeout / 1000.0, 1, 1)) + " " + tr("sec");

  case ID_TRAIL:
    return showTrail ? tr("on") : tr("off");

  case ID_SOUND:
    return soundOn ? tr("on") : tr("off");

  case ID_VOLUME:
    return nums(volume + "%");

  case ID_WARN:
    return fmt(warnDist);

  case ID_CAUTION:
    return fmt(cautionDist);

  case ID_DANGER:
    return fmt(dangerDist);

  case ID_DEMO:
    return demoMode ? tr("on") : tr("off");

  case ID_PORT:
    return portName.length() > 0 ? portName : tr("noPort");

  case ID_RECONNECT:
  case ID_RESET:
    return tr("run");

  case ID_CLOSE:
    return tr("close");
  }

  return "";
}

// مثلث جهت‌دار برای دکمه‌های کم/زیاد
void arrowTri(float cx, float cy, int dir) {

  float s = 4.5;

  triangle(cx + dir * s, cy, cx - dir * s, cy - s, cx - dir * s, cy + s);
}

void drawSettings() {

  // تیره کردن پس‌زمینه
  noStroke();
  fill(0, 0, 0, 190);
  rect(0, 0, width, height);

  // قاب
  fill(lerpColor(cBg, cMain, 0.06));
  stroke(cDim);
  strokeWeight(1.5);

  rect(PAN_X, PAN_Y, PAN_W, PAN_H, rr());

  if (theme == 2) {
    noFill();
    stroke(cMain, 40);
    strokeWeight(7);
    rect(PAN_X, PAN_Y, PAN_W, PAN_H, rr());
  }

  // عنوان
  noStroke();
  textFont(font);
  textAlign(CENTER, BASELINE);
  textSize(24);
  fill(cMain);

  txt(tr("settings"), PAN_X + PAN_W / 2, PAN_Y + 42);

  stroke(cSep);
  strokeWeight(1);
  line(PAN_X + 30, PAN_Y + 58, PAN_X + PAN_W - 30, PAN_Y + 58);

  // دکمه‌ی ✕
  boolean hc = overClose();

  fill(hc ? color(red(cDanger), green(cDanger), blue(cDanger), 90) : cGauge);
  stroke(hc ? cDanger : cDim);
  strokeWeight(1.2);

  rect(PAN_X + PAN_W - 46, PAN_Y + 12, 30, 30, rs());

  stroke(hc ? cDanger : cMain);
  strokeWeight(2.4);
  strokeCap(ROUND);

  float xc = PAN_X + PAN_W - 31;
  float yc = PAN_Y + 27;

  line(xc - 6, yc - 6, xc + 6, yc + 6);
  line(xc - 6, yc + 6, xc + 6, yc - 6);

  float lx = isFA() ? PAN_X + PAN_W - 30 : PAN_X + 30;

  // عنوان گروه‌ها
  for (int g = 0; g < GROUP_START.length; g++) {

    float gy = groupY(g);

    noStroke();
    fill(cMain, 200);
    textSize(12);
    textAlign(isFA() ? RIGHT : LEFT, CENTER);

    txt(tr(GROUP_KEYS[g]), lx, gy + GROUP_H / 2 + 2);

    float tw = textWidth(bidi(tr(GROUP_KEYS[g])));

    stroke(cSep, 120);
    strokeWeight(1);

    if (isFA()) {
      line(PAN_X + 30, gy + GROUP_H / 2 + 3, lx - tw - 10, gy + GROUP_H / 2 + 3);
    } else {
      line(lx + tw + 10, gy + GROUP_H / 2 + 3, PAN_X + PAN_W - 30, gy + GROUP_H / 2 + 3);
    }
  }

  float cx = controlX();

  for (int i = 0; i < SET_COUNT; i++) {

    float y = rowY(i);
    float ty = y + ROW_H / 2 - 1;

    boolean sel = (i == selRow);
    boolean action = isAction(i);
    boolean hover = mouseY >= y && mouseY < y + ROW_H &&
                    mouseX >= PAN_X && mouseX <= PAN_X + PAN_W;

    // برجسته کردن ردیف انتخاب‌شده
    if (sel || hover) {

      noStroke();
      fill(cMain, sel ? 30 : 14);
      rect(PAN_X + 16, y + 1, PAN_W - 32, ROW_H - 2, rs());

      if (sel) {
        fill(cMain);
        if (isFA()) {
          rect(PAN_X + PAN_W - 19, y + 6, 3, ROW_H - 12, 2);
        } else {
          rect(PAN_X + 16, y + 6, 3, ROW_H - 12, 2);
        }
      }
    }

    // برچسب
    noStroke();
    fill(cText);
    textSize(16);
    textAlign(isFA() ? RIGHT : LEFT, CENTER);

    txt(tr(ROW_KEYS[i]), lx, ty);

    // کنترل
    if (action) {

      boolean danger = (i == ID_RESET);
      boolean closeBtn = (i == ID_CLOSE);

      fill(closeBtn ? lerpColor(cBg, cMain, 0.22) : cGauge);
      stroke(danger ? cDanger : cDim);
      strokeWeight(1);

      rect(cx, y + 3, CTRL_W, ROW_H - 6, rs());

      noStroke();
      fill(danger ? cDanger : cMain);
      textAlign(CENTER, CENTER);
      textSize(15);

      txt(settingValue(i), cx + CTRL_W / 2, ty);

    } else {

      fill(cGauge);
      stroke(cDim);
      strokeWeight(1);

      rect(cx, y + 3, CTRL_W, ROW_H - 6, rs());

      // دکمه‌های کم/زیاد
      noStroke();
      fill(cMain);

      arrowTri(cx + 14, ty, -1);
      arrowTri(cx + CTRL_W - 14, ty, 1);

      // مقدار
      boolean toggle = (i == ID_SOUND || i == ID_TRAIL || i == ID_DEMO);

      if (toggle) {
        boolean v = (i == ID_SOUND) ? soundOn : (i == ID_TRAIL) ? showTrail : demoMode;
        fill(v ? cSafe : cMuted);
      } else if (i == ID_THEME) {
        fill(cMain);
      } else {
        fill(cText);
      }

      textAlign(CENTER, CENTER);
      textSize(15);

      // نام پورت لاتین است و بدون RLM نوشته می‌شود
      if (i == ID_PORT) {
        text(settingValue(i), cx + CTRL_W / 2, ty);
      } else {
        txt(settingValue(i), cx + CTRL_W / 2, ty);
      }
    }
  }

  // راهنما
  noStroke();
  fill(cMuted);
  textSize(13);
  textAlign(CENTER, BASELINE);

  txt(tr("hint"), PAN_X + PAN_W / 2, PAN_Y + PAN_H - 14);
}

void drawToast() {

  if (millis() - toastTime > 2500) {
    return;
  }

  textFont(font);
  textSize(14);

  String s = bidi(toastMsg);

  float w = textWidth(s) + 30;

  float a = constrain(255 * (1 - (millis() - toastTime - 1800) / 700.0), 0, 255);

  fill(cPanel, a);
  stroke(cMain, a);
  strokeWeight(1);

  rect(RADAR_X - w / 2, 642, w, 26, rs());

  noStroke();
  fill(cMain, a);
  textAlign(CENTER, CENTER);

  text(s, RADAR_X, 654);
}


// =====================================
// هشدار صوتی
// =====================================

void warningSound() {

  if (!soundOn ||
      volume <= 0 ||
      !hasReading() ||
      iDistance > warnDist) {

    return;
  }

  int beepInterval = (int) map(iDistance, 20, warnDist, 100, 1000);

  beepInterval = constrain(beepInterval, 100, 1000);

  if (millis() - lastBeep >= beepInterval) {

    // هرچه هدف نزدیک‌تر باشد، صدا زیرتر است
    int freq = (int) map(iDistance, 0, warnDist, 1400, 650);

    playTone(freq, 100);

    lastBeep = millis();
  }
}


// =====================================
// تولید صدای هشدار
// =====================================

void playTone(final int frequency, final int duration) {

  if (toneBusy) {
    return;
  }

  toneBusy = true;

  final double amp = 120.0 * volume / 100.0;

  new Thread(() -> {

    try {

      float sampleRate = 44100;

      AudioFormat format = new AudioFormat(sampleRate, 8, 1, true, false);

      SourceDataLine line = AudioSystem.getSourceDataLine(format);

      line.open(format);
      line.start();

      int n = (int) (sampleRate * duration / 1000);

      byte[] buffer = new byte[n];

      double fade = sampleRate * 0.006;

      for (int i = 0; i < n; i++) {

        double env = Math.min(1.0, Math.min(i, n - i) / fade);

        double angle = 2.0 * Math.PI * i * frequency / sampleRate;

        buffer[i] = (byte) (Math.sin(angle) * amp * env);
      }

      line.write(buffer, 0, n);

      line.drain();
      line.stop();
      line.close();

    } catch (Exception e) {

      println("خطا در پخش صدا: " + e);

    } finally {

      toneBusy = false;
    }

  }).start();
}
