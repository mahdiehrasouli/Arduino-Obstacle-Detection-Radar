// ===================================================

// رادار اولتراسونیک - نسخه با منوی تنظیمات + ۳ تم

// Ultrasonic Radar - Settings menu + 3 themes

//

// دریافت اطلاعات از آردوینو:

// D,زاویه,فاصله

// S,اسکن,min,max,step,delay,samples,servo

// RADAR_READY

//

// کلیدها / Keys:

// S = تنظیمات / Settings

// D = حالت دمو / Demo mode

// M = صدای هشدار / Mute

// T = تغییر سریع تم / Cycle theme

// ===================================================



import processing.serial.*;

import javax.sound.sampled.*;

import java.util.ArrayList;

import java.util.HashMap;
import java.sql.Connection;
import java.sql.DriverManager;
import java.sql.PreparedStatement;
import java.sql.SQLException;
import java.sql.Statement;



PFont font, fontMono;

Serial myPort;

PGraphics bg;





// =====================================

// ثابت‌ها

// =====================================



final String DEFAULT_PORT = "COM6";

final int BAUD_RATE = 9600;



final int MIN_ANGLE = 15;

final int MAX_ANGLE = 165;



final float RADAR_X = 410;

final float RADAR_Y = 640;

final float RADAR_RADIUS = 330;



final int TARGET_FADE_TIME = 1800;

final int ANGLE_TOLERANCE = 3;

final int DATA_TIMEOUT = 3000;



final int TRAIL_LEN = 45;

final int HIST_LEN = 120;



final String SETTINGS_FILE = "radar_settings.txt";

// SQLite database
final String DATABASE_FILE = "radar_database.db";
Connection dbConnection = null;
PreparedStatement insertScanStatement = null;
boolean databaseReady = false;
long savedScanCount = 0;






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

int targetTimeout = 1800;

boolean showTrail = true;

String portName = DEFAULT_PORT;



final int[] RANGE_OPTIONS = {100, 200, 300, 400};





// =====================================

// رنگ‌های تم فعال

// =====================================



int cBg, cMain, cDim, cText, cPanel, cGauge, cGaugeLine, cSep;

int cSafe, cCaution, cDanger, cScan;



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

  cSep = lerpColor(cBg, cMain, 0.35);

  cScan = lerpColor(cMain, color(255), 0.6);

}



// گردی گوشه‌ها بسته به تم

float rr() {

  return theme == 1 ? 0 : (theme == 2 ? 24 : 16);

}



float rs() {

  return theme == 1 ? 0 : (theme == 2 ? 12 : 8);

}





// =====================================

// متغیرها

// =====================================



int iAngle = MIN_ANGLE;

int iDistance = 0;



float dispAngle = MIN_ANGLE;

float dispDist = 0;



float[] trail = new float[TRAIL_LEN];

float[] hist = new float[HIST_LEN];



boolean connected = false;

boolean dataReceived = false;

boolean demoMode = false;



volatile boolean toneBusy = false;



long lastDataTime = 0;

long lastBeep = 0;



// حالت دمو

float demoAngle = MIN_ANGLE;

int demoDir = 1;



// پیام کوتاه پایین صفحه

String toastMsg = "";

long toastTime = -10000;



// منوی تنظیمات

boolean settingsOpen = false;

int selRow = 0;

String[] portList = new String[0];



final int SET_COUNT = 16;

final float PAN_X = 300;

final float PAN_Y = 20;

final float PAN_W = 600;

final float PAN_H = 660;

final float ROW_H = 32;

final float ROW_Y0 = 92;



final String[] ROW_KEYS = {

  "setLanguage", "setTheme", "setSound", "setVolume", "setUnits",

  "setWarn", "setCaution", "setDanger", "setRange",

  "setHold", "setTrail", "setDemo", "setPort",

  "setReconnect", "setReset", "setClose"

};



boolean isAction(int i) {

  return i >= 13;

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



  // پنل اصلی

  addText("panelTitle", "اطلاعات رادار", "Radar Info");

  addText("lblConn", "وضعیت ارتباط:", "Connection:");

  addText("lblDist", "آخرین فاصله:", "Last distance:");

  addText("lblAngle", "زاویه اسکن:", "Scan angle:");

  addText("lblDir", "جهت اسکن:", "Direction:");

  addText("lblTarget", "وضعیت هدف:", "Target status:");

  addText("lblAlarm", "هشدار صوتی:", "Audio alert:");

  addText("proximity", "میزان نزدیکی", "Proximity");

  addText("graphTitle", "نمودار فاصله (۱۲۰ نمونه‌ی اخیر)", "Distance graph (last 120 samples)");

  addText("footA", "محدوده اندازه‌گیری: ", "Measuring range: ");

  addText("footB", "هشدار صوتی از ", "Audio alert from ");



  addText("connected", "متصل", "Connected");

  addText("disconnected", "قطع ارتباط", "Disconnected");

  addText("demo", "حالت دمو", "Demo mode");

  addText("demoBig", "حالت دمو", "DEMO MODE");



  addText("m", "متر", "m");

  addText("cm", "سانتی‌متر", "cm");

  addText("sec", "ثانیه", "s");

  addText("deg", "درجه", "deg");



  // کادر اطلاعات هدف

  addText("tgtTitle", "اطلاعات هدف", "TARGET INFO");

  addText("tgtDist", "فاصله", "Distance");

  addText("tgtAngle", "زاویه", "Angle");

  addText("tgtDir", "جهت", "Direction");

  addText("tgtStatus", "وضعیت", "Status");



  // جهت‌ها

  addText("dRight", "راست", "Right");

  addText("dRightMid", "راست-میانی", "Right-mid");

  addText("dFrontRight", "جلو-راست", "Front-right");

  addText("dFront", "جلو", "Front");

  addText("dFrontLeft", "جلو-چپ", "Front-left");

  addText("dLeftMid", "چپ-میانی", "Left-mid");

  addText("dLeft", "چپ", "Left");



  // وضعیت هدف

  addText("sUnknown", "نامشخص", "Unknown");

  addText("sDanger", "خطر", "Danger");

  addText("sCaution", "احتیاط", "Caution");

  addText("sSafe", "ایمن", "Safe");



  // هشدار

  addText("aMuted", "بی‌صدا", "Muted");

  addText("aActive", "فعال", "Active");

  addText("aInactive", "غیرفعال", "Inactive");



  // راهنمای پایین صفحه

  addText("hudSound", "صدا", "sound");

  addText("hudSettings", "تنظیمات", "settings");

  addText("hudTheme", "تم", "theme");

  addText("on", "روشن", "On");

  addText("off", "خاموش", "Off");



  // تنظیمات

  addText("settings", "تنظیمات", "Settings");

  addText("setLanguage", "زبان", "Language");

  addText("setTheme", "تم رابط کاربری", "Interface theme");

  addText("setSound", "هشدار صوتی", "Audio alert");

  addText("setVolume", "بلندی صدا", "Volume");

  addText("setUnits", "واحد فاصله", "Distance unit");

  addText("setWarn", "فاصله هشدار", "Warning distance");

  addText("setCaution", "فاصله احتیاط", "Caution distance");

  addText("setDanger", "فاصله خطر", "Danger distance");

  addText("setRange", "بُرد رادار", "Radar range");

  addText("setHold", "ماندگاری هدف", "Target hold time");

  addText("setTrail", "دنباله اسکن", "Sweep trail");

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

  addText("hint",

    "↑↓ انتخاب    ←→ تغییر    Enter اجرا    Esc / S / ✕ بستن",

    "↑↓ select    ←→ change    Enter run    Esc / S / ✕ close");



  // پیام‌ها

  addText("msgConnected", "اتصال برقرار شد: ", "Connected to: ");

  addText("msgFailed", "اتصال ناموفق: ", "Connection failed: ");

  addText("msgReset", "تنظیمات بازنشانی شد", "Settings reset");

  addText("msgNoPort", "پورتی پیدا نشد", "No serial port found");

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



  void updateAlpha() {



    long elapsed = millis() - lastSeen;



    if (elapsed <= targetTimeout) {



      alpha = 255;



    } else {



      float progress =

        (elapsed - targetTimeout) /

        (float) TARGET_FADE_TIME;



      alpha = constrain(

        255 * (1 - progress),

        0,

        255

      );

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

// تنظیمات اولیه

// =====================================



void settings() {



  size(1200, 700);

  smooth(8);

}



void setup() {



  font = createFont("Tahoma", 32);

  fontMono = createFont("Consolas", 32);



  buildDictionary();

  loadSettings();
  openDatabase();

  applyTheme();



  for (int i = 0; i < TRAIL_LEN; i++) {

    trail[i] = MIN_ANGLE;

  }



  buildBackground();



  println("پورت‌های سریال موجود:");

  printArray(Serial.list());



  if (connectSerial()) {



    println("پورت سریال باز شد.");

    println("منتظر دریافت اطلاعات از آردوینو...");



  } else {



    println("حالت دمو فعال شد.");

    demoMode = true;

  }

}





// =====================================
// SQLite database management
// =====================================

void openDatabase() {
  try {
    Class.forName("org.sqlite.JDBC");
    String dbPath = sketchPath(DATABASE_FILE);
    dbConnection = DriverManager.getConnection("jdbc:sqlite:" + dbPath);
    dbConnection.setAutoCommit(false);

    Statement schemaStatement = dbConnection.createStatement();
    schemaStatement.execute(
      "CREATE TABLE IF NOT EXISTS scans (" +
      "id INTEGER PRIMARY KEY AUTOINCREMENT," +
      "angle INTEGER NOT NULL," +
      "distance_cm INTEGER NOT NULL," +
      "status TEXT NOT NULL," +
      "source TEXT NOT NULL DEFAULT 'LIVE'," +
      "created_at TEXT NOT NULL DEFAULT (datetime('now','localtime'))" +
      ")"
    );
    schemaStatement.execute(
      "CREATE INDEX IF NOT EXISTS idx_scans_created_at ON scans(created_at)"
    );
    schemaStatement.close();
    dbConnection.commit();

    insertScanStatement = dbConnection.prepareStatement(
      "INSERT INTO scans(angle, distance_cm, status, source) VALUES(?, ?, ?, ?)"
    );
    databaseReady = true;
    println("SQLite connected: " + dbPath);
    showMsg("SQLite connected");
  } catch (Exception e) {
    databaseReady = false;
    println("SQLite connection error: " + e.getMessage());
    showMsg("Database error - check sqlite-jdbc driver");
  }
}

String databaseStatus(int distance) {
  if (distance <= 0) return "NO_TARGET";
  if (distance <= dangerDist) return "DANGER";
  if (distance <= cautionDist) return "CAUTION";
  return "SAFE";
}

void saveScanToDatabase(int angle, int distance, String source) {
  if (!databaseReady || insertScanStatement == null) return;
  try {
    insertScanStatement.setInt(1, angle);
    insertScanStatement.setInt(2, distance);
    insertScanStatement.setString(3, databaseStatus(distance));
    insertScanStatement.setString(4, source);
    insertScanStatement.executeUpdate();
    dbConnection.commit();
    savedScanCount++;
  } catch (SQLException e) {
    println("SQLite insert error: " + e.getMessage());
    try {
      if (dbConnection != null) dbConnection.rollback();
    } catch (SQLException ignored) {
    }
  }
}

void closeDatabase() {
  try {
    if (insertScanStatement != null) {
      insertScanStatement.close();
      insertScanStatement = null;
    }
    if (dbConnection != null) {
      dbConnection.close();
      dbConnection = null;
    }
    databaseReady = false;
    println("SQLite closed. Saved readings: " + savedScanCount);
  } catch (SQLException e) {
    println("SQLite close error: " + e.getMessage());
  }
}

void dispose() {
  closeDatabase();
  if (myPort != null) {
    try {
      myPort.stop();
    } catch (Exception e) {
      println("Serial close error: " + e.getMessage());
    }
    myPort = null;
  }
  super.dispose();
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



    myPort = new Serial(

      this,

      portName,

      BAUD_RATE

    );



    myPort.clear();



    // آردوینو پیام‌ها را با println می‌فرستد

    myPort.bufferUntil('\n');



    connected = true;

    dataReceived = false;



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

      else if (k.equals("hold")) targetTimeout = constrain(Integer.parseInt(v), 1000, 5000);

      else if (k.equals("trail")) showTrail = Integer.parseInt(v) == 1;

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

  targetTimeout = 1800;

  showTrail = true;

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

// دریافت اطلاعات از آردوینو

// =====================================



void serialEvent(Serial port) {



  String incoming = port.readStringUntil('\n');



  if (incoming == null) {

    return;

  }



  incoming = trim(incoming);



  if (incoming.length() == 0) {

    return;

  }



  // نمایش پیام آماده بودن آردوینو

  if (incoming.equals("RADAR_READY")) {



    println("آردوینو آماده است.");



    return;

  }



  // تفکیک بخش‌های پیام

  String[] values = split(incoming, ',');



  // پیام اندازه‌گیری فاصله: D,زاویه,فاصله

  if (values.length == 3 &&

      values[0].equals("D")) {



    try {



      int angle = int(trim(values[1]));

      int distance = int(trim(values[2]));



      if (angle < MIN_ANGLE ||

          angle > MAX_ANGLE ||

          distance < 0 ||

          distance > maxDist) {



        return;

      }



      if (!demoMode) {

        registerReading(angle, distance);

      }



    } catch (Exception e) {



      println("خطا در دریافت داده: " + incoming);

    }



  }



  // پیام وضعیت: S,اسکن,min,max,step,delay,samples,servo

  else if (values.length == 8 &&

           values[0].equals("S")) {



    println("وضعیت آردوینو: " + incoming);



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

    // Store live Arduino readings only; demo data is not written to the database.
    if (!demoMode) {
      saveScanToDatabase(angle, distance, "LIVE");
    }



    // به‌روزرسانی نمودار

    System.arraycopy(

      hist,

      1,

      hist,

      0,

      HIST_LEN - 1

    );



    hist[HIST_LEN - 1] = distance;



    // ثبت هدف

    if (distance > 0) {

      updateTarget(angle, distance);

    }

  }

}





// =====================================

// به‌روزرسانی اهداف

// =====================================



void updateTarget(int angle, int distance) {



  RadarTarget closest = null;



  int smallestDifference = 999;



  for (RadarTarget target : targets) {



    int difference = abs(target.angle - angle);



    if (difference <= ANGLE_TOLERANCE &&

        difference < smallestDifference) {



      smallestDifference = difference;

      closest = target;

    }

  }



  if (closest != null) {



    closest.update(angle, distance);



  } else {



    targets.add(

      new RadarTarget(angle, distance)

    );

  }

}





// =====================================

// حالت دمو

// =====================================



void demoStep() {



  if (frameCount % 2 != 0) {

    return;

  }



  demoAngle += demoDir;



  if (demoAngle >= MAX_ANGLE) {



    demoAngle = MAX_ANGLE;

    demoDir = -1;

  }



  if (demoAngle <= MIN_ANGLE) {



    demoAngle = MIN_ANGLE;

    demoDir = 1;

  }



  float t = millis() / 1000.0;



  float[] objAngle = {

    55 + 10 * sin(t * 0.5),

    118,

    150

  };



  float[] objDist = {

    260 + 30 * sin(t * 0.3),

    140 + 20 * sin(t * 0.8),

    60 + 25 * sin(t * 0.7)

  };



  int d = 0;



  for (int i = 0; i < objAngle.length; i++) {



    if (abs(demoAngle - objAngle[i]) < 4) {



      d = int(

        objDist[i] + random(-2, 2)

      );

    }

  }



  // خارج از بُرد انتخاب‌شده دیده نمی‌شود

  if (d > maxDist) {

    d = 0;

  }



  registerReading(

    int(demoAngle),

    d

  );

}





// =====================================

// حلقه اصلی

// =====================================



void draw() {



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



    changeSetting(1, 1);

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



    float y = ROW_Y0 + i * ROW_H;



    if (mouseY >= y && mouseY < y + ROW_H) {



      selRow = i;



      if (isAction(i)) {



        if (mouseX >= cx && mouseX <= cx + 230) {

          changeSetting(i, 1);

        }



      } else if (mouseX >= cx && mouseX < cx + 70) {



        changeSetting(i, -1);



      } else if (mouseX >= cx + 70 && mouseX <= cx + 230) {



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



  if (demoMode) {



    dataReceived = false;

    println("حالت دمو فعال شد.");



  } else {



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



  case 0: // زبان

    lang = 1 - lang;

    rebuild = true;

    break;



  case 1: // تم

    theme = (theme + dir + 3) % 3;

    applyTheme();

    rebuild = true;

    break;



  case 2: // هشدار صوتی

    soundOn = !soundOn;

    break;



  case 3: // بلندی صدا

    volume = constrain(volume + dir * 10, 0, 100);

    if (soundOn) {

      playTone(900, 120);

    }

    break;



  case 4: // واحد

    unitIdx = 1 - unitIdx;

    rebuild = true;

    break;



  case 5: // فاصله هشدار

    warnDist = constrain(warnDist + dir * 10, cautionDist + 10, maxDist);

    rebuild = true;

    break;



  case 6: // فاصله احتیاط

    cautionDist = constrain(cautionDist + dir * 10, dangerDist + 10, warnDist - 10);

    break;



  case 7: // فاصله خطر

    dangerDist = constrain(dangerDist + dir * 10, 10, cautionDist - 10);

    break;



  case 8: { // بُرد رادار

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



  case 9: // ماندگاری هدف

    targetTimeout = constrain(targetTimeout + dir * 500, 1000, 5000);

    break;



  case 10: // دنباله اسکن

    showTrail = !showTrail;

    break;



  case 11: // حالت دمو

    setDemo(!demoMode);

    break;



  case 12: { // انتخاب پورت

    portList = Serial.list();



    if (portList.length == 0) {

      showMsg(tr("msgNoPort"));

      break;

    }



    int cur = -1;



    for (int k = 0; k < portList.length; k++) {

      if (portList[k].equals(portName)) cur = k;

    }



    cur = (cur + dir + portList.length) % portList.length;

    portName = portList[cur];

    break;

  }



  case 13: // اتصال مجدد

    if (connectSerial()) {

      demoMode = false;

      showMsg(tr("msgConnected") + portName);

    } else {

      showMsg(tr("msgFailed") + portName);

    }

    break;



  case 14: // بازنشانی

    resetSettings();

    return;



  case 15: // بستن تنظیمات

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



  dispAngle = lerp(

    dispAngle,

    iAngle,

    0.3

  );



  if (hasReading()) {



    dispDist = lerp(

      dispDist,

      iDistance,

      0.25

    );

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



boolean hasReading() {



  return dataReceived &&

    iDistance > 0 &&

    millis() - lastDataTime < DATA_TIMEOUT;

}





boolean isLive() {



  return demoMode ||

    (

      connected &&

      dataReceived &&

      millis() - lastDataTime < DATA_TIMEOUT

    );

}





int statusColor(int d) {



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

    return color(150);

  }



  return statusColor(iDistance);

}





void fillA(int c, float a) {



  fill(

    red(c),

    green(c),

    blue(c),

    a

  );

}





void strokeA(int c, float a) {



  stroke(

    red(c),

    green(c),

    blue(c),

    a

  );

}





PVector polar(float angle, float dist) {



  float r = map(

    dist,

    0,

    maxDist,

    0,

    RADAR_RADIUS

  );



  return new PVector(

    RADAR_X + r * cos(radians(angle)),

    RADAR_Y - r * sin(radians(angle))

  );

}





// نمایش فاصله با واحد انتخاب‌شده (ورودی: سانتی‌متر)

String fmt(float cm) {



  if (unitIdx == 0) {

    return int(round(cm)) + " " + tr("cm");

  }



  return nf(cm / 100.0, 1, 2) + " " + tr("m");

}



// برچسب کوتاه برای حلقه‌های فاصله

String axisLabel(float cm) {



  if (unitIdx == 0) {

    return int(round(cm)) + " " + tr("cm");

  }



  float m = cm / 100.0;



  String s = (abs(m - round(m)) < 0.001) ?

    str(int(round(m))) :

    nf(m, 1, 2);



  return s + " " + tr("m");

}





String posName(int ang) {



  if (ang < 30) {

    return tr("dRight");

  }



  else if (ang < 60) {

    return tr("dRightMid");

  }



  else if (ang < 90) {

    return tr("dFrontRight");

  }



  else if (ang == 90) {

    return tr("dFront");

  }



  else if (ang < 120) {

    return tr("dFrontLeft");

  }



  else if (ang < 150) {

    return tr("dLeftMid");

  }



  else {

    return tr("dLeft");

  }

}



String getPosition() {

  return posName(iAngle);

}





String statusName(int d) {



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





// =====================================

// ساخت پس‌زمینه

// =====================================



void buildBackground() {



  bg = createGraphics(width, height);



  bg.beginDraw();



  bg.smooth(8);

  bg.background(cBg);



  // درخشش مرکزی

  bg.noStroke();



  int glow = lerpColor(cBg, cMain, 0.30);



  for (int i = 0; i < 30; i++) {



    float d =

      RADAR_RADIUS * 2.7 *

      (1 - i / 30.0);



    bg.fill(glow, 5);



    bg.ellipse(

      RADAR_X,

      RADAR_Y,

      d,

      d

    );

  }



  // شبکه پس‌زمینه

  bg.stroke(cMain, theme == 1 ? 7 : 10);

  bg.strokeWeight(1);



  for (int x = 0; x < width; x += 40) {

    bg.line(x, 0, x, height);

  }



  for (int y = 0; y < height; y += 40) {

    bg.line(0, y, width, y);

  }



  // محدوده اسکن

  bg.noStroke();

  bg.fill(cMain, 12);



  bg.arc(

    RADAR_X,

    RADAR_Y,

    RADAR_RADIUS * 2,

    RADAR_RADIUS * 2,

    -radians(MAX_ANGLE),

    -radians(MIN_ANGLE),

    PIE

  );



  // حلقه‌های فاصله

  bg.noFill();



  for (int i = 1; i <= 8; i++) {



    float d =

      RADAR_RADIUS * 2 * i / 8.0;



    if (i % 2 == 0) {



      bg.stroke(cMain, 150);

      bg.strokeWeight(1.6);



    } else {



      bg.stroke(cMain, 55);

      bg.strokeWeight(1);

    }



    bg.arc(

      RADAR_X,

      RADAR_Y,

      d,

      d,

      PI,

      TWO_PI

    );

  }



  // تم نئون: حلقه‌ی بیرونی درخشان + خطوط ۱۵ درجه

  if (theme == 2) {



    bg.noFill();



    bg.stroke(cMain, 35);

    bg.strokeWeight(9);

    bg.arc(RADAR_X, RADAR_Y, RADAR_RADIUS * 2, RADAR_RADIUS * 2, PI, TWO_PI);



    bg.stroke(cMain, 230);

    bg.strokeWeight(2.2);

    bg.arc(RADAR_X, RADAR_Y, RADAR_RADIUS * 2, RADAR_RADIUS * 2, PI, TWO_PI);



    bg.stroke(cMain, 28);

    bg.strokeWeight(1);



    for (int a = 15; a < 180; a += 30) {



      bg.line(

        RADAR_X,

        RADAR_Y,

        RADAR_X + RADAR_RADIUS * cos(radians(a)),

        RADAR_Y - RADAR_RADIUS * sin(radians(a))

      );

    }

  }



  // خطوط زاویه

  bg.stroke(cDim, 150);

  bg.strokeWeight(1);



  for (int a = 0; a <= 180; a += 30) {



    bg.line(

      RADAR_X,

      RADAR_Y,

      RADAR_X + RADAR_RADIUS * cos(radians(a)),

      RADAR_Y - RADAR_RADIUS * sin(radians(a))

    );

  }



  // خط افقی

  bg.stroke(cMain, 170);



  bg.line(

    RADAR_X - RADAR_RADIUS - 12,

    RADAR_Y,

    RADAR_X + RADAR_RADIUS + 12,

    RADAR_Y

  );



  // تم نظامی: خط عمودی مرکز (هدف‌گیر)

  if (theme == 1) {



    bg.stroke(cMain, 90);



    bg.line(

      RADAR_X,

      RADAR_Y,

      RADAR_X,

      RADAR_Y - RADAR_RADIUS - 12

    );

  }



  // تیک‌های زاویه

  bg.stroke(cMain, 180);



  for (int a = 0; a <= 180; a += 5) {



    float len =

      (a % 30 == 0) ? 14 :

      (a % 10 == 0 ? 9 : 5);



    float c = cos(radians(a));

    float s = sin(radians(a));



    bg.line(

      RADAR_X + RADAR_RADIUS * c,

      RADAR_Y - RADAR_RADIUS * s,

      RADAR_X + (RADAR_RADIUS + len) * c,

      RADAR_Y - (RADAR_RADIUS + len) * s

    );

  }



  // برچسب زاویه‌ها

  bg.noStroke();

  bg.fill(cMain, 200);



  bg.textFont(fontMono);

  bg.textSize(14);

  bg.textAlign(CENTER, CENTER);



  for (int a = 0; a <= 180; a += 30) {



    bg.text(

      a + "°",

      RADAR_X + (RADAR_RADIUS + 30) * cos(radians(a)),

      RADAR_Y - (RADAR_RADIUS + 30) * sin(radians(a))

    );

  }



  // برچسب فاصله

  bg.textFont(font);

  bg.textSize(14);

  bg.textAlign(LEFT, BOTTOM);

  bg.fill(cMain, 220);



  for (int m = 1; m <= 4; m++) {



    float r = RADAR_RADIUS * m / 4.0;



    bg.text(

      axisLabel(maxDist * m / 4.0),

      RADAR_X + 6,

      RADAR_Y - r + (m == 4 ? 18 : -2)

    );

  }



  // مرکز رادار

  bg.fill(cMain);



  bg.ellipse(

    RADAR_X,

    RADAR_Y,

    8,

    8

  );



  // عنوان

  bg.fill(cMain);

  bg.textFont(fontMono);

  bg.textAlign(LEFT, BASELINE);

  bg.textSize(22);



  bg.text(

    "ULTRASONIC RADAR",

    36,

    52

  );



  bg.fill(cDim);

  bg.textFont(font);

  bg.textSize(13);



  bg.text(

    "SCAN " + MIN_ANGLE + "° - " +

    MAX_ANGLE + "°   |   RANGE " + fmt(maxDist),

    36,

    74

  );



  // قاب پنل

  bg.fill(cPanel, 235);

  bg.stroke(cDim);

  bg.strokeWeight(1.2);



  bg.rect(

    800,

    40,

    370,

    620,

    rr()

  );



  // گوشه‌های تزئینی

  if (theme == 1) {



    // مربع‌های کوچک در گوشه‌ها

    bg.noStroke();

    bg.fill(cMain);



    bg.rect(796, 36, 9, 9);

    bg.rect(1165, 36, 9, 9);

    bg.rect(796, 655, 9, 9);

    bg.rect(1165, 655, 9, 9);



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



  // متن‌های پنل (راست‌چین برای فارسی، چپ‌چین برای انگلیسی)

  bg.noStroke();



  bg.textFont(font);



  float lx = isFA() ? 1145 : 830;



  bg.textAlign(isFA() ? RIGHT : LEFT, BASELINE);



  bg.fill(cMain);

  bg.textSize(26);



  bg.text(

    tr("panelTitle"),

    lx,

    95

  );



  bg.stroke(cSep);

  bg.strokeWeight(1);



  bg.line(830, 115, 1145, 115);



  bg.noStroke();

  bg.fill(cText);

  bg.textSize(19);



  bg.text(tr("lblConn"), lx, 160);

  bg.text(tr("lblDist"), lx, 205);

  bg.text(tr("lblAngle"), lx, 250);

  bg.text(tr("lblDir"), lx, 295);

  bg.text(tr("lblTarget"), lx, 340);

  bg.text(tr("lblAlarm"), lx, 385);



  bg.fill(150);

  bg.textSize(14);



  bg.text(tr("proximity"), lx, 412);



  bg.text(

    tr("graphTitle"),

    lx,

    480

  );



  // قاب گیج و نمودار

  bg.fill(cGauge);

  bg.stroke(cGaugeLine);



  bg.rect(830, 420, 315, 16, rs());

  bg.rect(830, 495, 315, 105, rs());



  // خطوط نمودار

  bg.stroke(cGaugeLine);



  for (int m = 1; m <= 3; m++) {



    if (m * 100 >= maxDist) {

      continue;

    }



    float y =

      495 + 105 -

      105 * (m * 100.0 / maxDist);



    bg.line(832, y, 1143, y);

  }



  bg.stroke(cSep);



  bg.line(830, 612, 1145, 612);



  bg.noStroke();

  bg.fill(cMain);

  bg.textSize(15);



  bg.text(

    tr("footA") + fmt(maxDist) + "  |  " +

    tr("footB") + fmt(warnDist),

    lx,

    633

  );



  bg.fill(110);

  bg.textFont(fontMono);

  bg.textAlign(RIGHT, BASELINE);

  bg.textSize(13);



  bg.text(

    "RADAR SYSTEM",

    1145,

    651

  );



  // تم نظامی: خطوط اسکن مانیتور CRT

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



  bg.line(800, 62, 800, 40);

  bg.line(800, 40, 822, 40);



  bg.line(1170, 62, 1170, 40);

  bg.line(1148, 40, 1170, 40);



  bg.line(800, 638, 800, 660);

  bg.line(800, 660, 822, 660);



  bg.line(1170, 638, 1170, 660);

  bg.line(1148, 660, 1170, 660);

}





// =====================================

// دنباله خط اسکن

// =====================================



void drawSweepTrail() {



  pushMatrix();



  translate(RADAR_X, RADAR_Y);

  noStroke();



  for (int i = 0; i < TRAIL_LEN - 1; i++) {



    float a1 = trail[i];

    float a2 = trail[i + 1];



    if (abs(a1 - a2) < 0.001) {

      continue;

    }



    float k =

      1 - i / (float) TRAIL_LEN;



    fill(cMain, 70 * k * k);



    arc(

      0,

      0,

      RADAR_RADIUS * 2,

      RADAR_RADIUS * 2,

      -radians(max(a1, a2)),

      -radians(min(a1, a2)),

      PIE

    );

  }



  popMatrix();

}





// =====================================

// خط اسکن

// =====================================



void drawScanLine() {



  float x =

    RADAR_X +

    RADAR_RADIUS * cos(radians(dispAngle));



  float y =

    RADAR_Y -

    RADAR_RADIUS * sin(radians(dispAngle));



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



    RadarTarget nearest = null;



    for (RadarTarget t : targets) {



      if (t.distance <= 0 || t.alpha <= 0) {

        continue;

      }



      PVector p = polar(

        t.angle,

        t.distance

      );



      int c = statusColor(t.distance);



      float a = t.alpha;



      float pulse =

        (sin(millis() * 0.006 + t.angle) + 1) / 2;



      // درخشش بیرونی

      noStroke();



      fillA(c, a * 0.10);

      ellipse(p.x, p.y, 48, 48);



      fillA(c, a * 0.16);

      ellipse(p.x, p.y, 30, 30);



      // حلقه پینگ

      float k =

        (millis() - t.lastSeen) / 700.0;



      if (k < 1) {



        noFill();



        strokeA(c, a * (1 - k));

        strokeWeight(2);



        ellipse(

          p.x,

          p.y,

          10 + k * 55,

          10 + k * 55

        );

      }



      // حلقه‌های متحرک

      noFill();



      strokeA(c, a);

      strokeWeight(2);



      ellipse(

        p.x,

        p.y,

        16 + pulse * 10,

        16 + pulse * 10

      );



      strokeA(c, a * 0.6);

      strokeWeight(1.4);



      ellipse(

        p.x,

        p.y,

        28 + pulse * 10,

        28 + pulse * 10

      );



      // مرکز هدف

      noStroke();



      fillA(c, a);

      ellipse(p.x, p.y, 7, 7);



      // نزدیک‌ترین هدف

      if (a > 80 &&

          (nearest == null ||

           t.distance < nearest.distance)) {



        nearest = t;

      }

    }



    if (nearest != null) {



      drawTargetLabel(nearest);

    }

  }

}





// =====================================

// کادر اطلاعات نزدیک‌ترین هدف

// =====================================



void drawTargetLabel(RadarTarget t) {



  PVector p = polar(

    t.angle,

    t.distance

  );



  int c = statusColor(t.distance);



  float a = t.alpha;



  float w = 214;

  float h = 114;



  // جای کادر: کنار هدف، به سمت داخل صفحه

  float dir = (p.x > RADAR_X) ? -1 : 1;



  float cx = (dir > 0) ? p.x + 46 : p.x - 46 - w;

  float cy = p.y - h - 22;



  if (cy < 90) {

    cy = p.y + 28;

  }



  cx = constrain(cx, 16, 790 - w);

  cy = constrain(cy, 90, 676 - h);



  // خط ارتباطی هدف ← کادر

  float ax = constrain(p.x, cx, cx + w);

  float ay = (cy + h / 2 < p.y) ? cy + h : cy;



  strokeA(c, a * 0.8);

  strokeWeight(1.2);



  line(p.x, p.y, ax, ay);



  noStroke();

  fillA(c, a);

  ellipse(ax, ay, 5, 5);



  // بدنه‌ی کادر

  fill(cBg, a * 0.92);

  strokeA(c, a);

  strokeWeight(1.4);



  rect(cx, cy, w, h, rs() + (theme == 2 ? 2 : 0));



  // سربرگ (بسته به تم)

  textFont(font);

  textSize(14);

  textAlign(CENTER, CENTER);



  if (theme == 0) {



    stroke(c, a * 0.5);

    strokeWeight(1);



    line(cx + 8, cy + 28, cx + w - 8, cy + 28);



    noStroke();

    fillA(c, a);



    text(tr("tgtTitle"), cx + w / 2, cy + 14);



  } else if (theme == 1) {



    noStroke();

    fillA(c, a * 0.28);



    rect(cx + 1, cy + 1, w - 2, 26);



    fillA(c, a);



    text(tr("tgtTitle"), cx + w / 2, cy + 14);



    // نشانه‌های گوشه (براکت نظامی)

    stroke(c, a);

    strokeWeight(2.2);



    line(cx - 3, cy - 3, cx + 11, cy - 3);

    line(cx - 3, cy - 3, cx - 3, cy + 11);



    line(cx + w + 3, cy + h + 3, cx + w - 11, cy + h + 3);

    line(cx + w + 3, cy + h + 3, cx + w + 3, cy + h - 11);



  } else {



    // نئون: درخشش دور کادر + نوار سربرگ رنگی

    noFill();



    strokeA(c, a * 0.18);

    strokeWeight(6);



    rect(cx, cy, w, h, rs() + 2);



    noStroke();

    fillA(c, a * 0.9);



    rect(cx, cy, w, 28, rs() + 2, rs() + 2, 0, 0);



    fill(cBg, a);



    text(tr("tgtTitle"), cx + w / 2, cy + 14);

  }



  // ردیف‌های اطلاعات با برچسب مشخص

  String[] lab = {

    tr("tgtDist"),

    tr("tgtAngle"),

    tr("tgtDir"),

    tr("tgtStatus")

  };



  String[] val = {

    fmt(t.distance),

    t.angle + " " + tr("deg"),

    posName(t.angle),

    statusName(t.distance)

  };



  float labX = isFA() ? cx + w - 14 : cx + 14;

  float valX = isFA() ? cx + 14 : cx + w - 14;



  textSize(14);



  for (int i = 0; i < 4; i++) {



    float ry = cy + 46 + i * 20;



    // برچسب

    textAlign(isFA() ? RIGHT : LEFT, CENTER);

    noStroke();

    fill(165, a);



    text(lab[i] + ":", labX, ry);



    // مقدار

    textAlign(isFA() ? LEFT : RIGHT, CENTER);



    if (i == 0 || i == 3) {

      fillA(c, a);

    } else {

      fill(cText, a);

    }



    text(val[i], valX, ry);

  }

}





// =====================================

// حلقه هشدار خطر

// =====================================



void drawDangerRing() {



  if (!hasReading() ||

      iDistance > dangerDist) {



    return;

  }



  float pulse =

    (sin(millis() * 0.015) + 1) / 2;



  noFill();



  strokeA(

    cDanger,

    70 + pulse * 150

  );



  strokeWeight(3);



  arc(

    RADAR_X,

    RADAR_Y,

    RADAR_RADIUS * 2 + 6,

    RADAR_RADIUS * 2 + 6,

    PI,

    TWO_PI

  );

}





// =====================================

// پنل اطلاعات

// =====================================



float valX() {

  return isFA() ? 830 : 1145;

}



void valAlign() {

  textAlign(isFA() ? LEFT : RIGHT, BASELINE);

}



void drawInfoPanel() {



  boolean live = isLive();

  boolean has = hasReading();



  int sc = getStatusColor();



  textFont(font);

  valAlign();



  noStroke();

  textSize(20);



  // وضعیت ارتباط

  float pulse =

    (sin(millis() * 0.008) + 1) / 2;



  float dotX = isFA() ? 838 : 1139;

  float txtX = isFA() ? 856 : 1127;



  if (live) {



    fillA(cSafe, 40 + pulse * 100);



    ellipse(

      dotX,

      153,

      10 + pulse * 8,

      10 + pulse * 8

    );



    fill(cSafe);



    ellipse(dotX, 153, 8, 8);



    text(

      demoMode ? tr("demo") : tr("connected"),

      txtX,

      160

    );



  } else {



    fill(cDanger);



    ellipse(dotX, 153, 8, 8);



    text(

      tr("disconnected"),

      txtX,

      160

    );

  }



  // فاصله

  if (has) {



    fill(sc);

    textSize(24);



    text(

      fmt(dispDist),

      valX(),

      206

    );



    textSize(20);



  } else {



    fill(150);



    text(

      "---",

      valX(),

      205

    );

  }



  // زاویه

  fill(cText);



  text(

    iAngle + " " + tr("deg"),

    valX(),

    250

  );



  // جهت

  text(

    getPosition(),

    valX(),

    295

  );



  // وضعیت هدف

  fill(sc);



  text(

    getStatus(),

    valX(),

    340

  );



  // هشدار صوتی

  boolean buzzer =

    has && iDistance <= warnDist;



  if (buzzer && !soundOn) {



    fill(cCaution);



    text(

      tr("aMuted"),

      valX(),

      385

    );



  } else if (buzzer) {



    fill(cSafe);



    text(

      tr("aActive"),

      valX(),

      385

    );



  } else {



    fill(150);



    text(

      tr("aInactive"),

      valX(),

      385

    );

  }



  // گیج نزدیکی

  float gx = 830;

  float gy = 420;

  float gw = 315;

  float gh = 16;



  if (has) {



    float fillW =

      gw * constrain(

        1 - dispDist / maxDist,

        0,

        1

      );



    fillA(sc, 230);

    noStroke();



    rect(

      gx,

      gy,

      max(fillW, 8),

      gh,

      rs()

    );

  }



  // علامت‌های هشدار

  stroke(255, 255, 255, 90);

  strokeWeight(1);



  int[] marks = {

    dangerDist,

    cautionDist,

    warnDist

  };



  for (int m : marks) {



    float mx =

      gx + gw * (1 - m / (float) maxDist);



    line(

      mx,

      gy - 3,

      mx,

      gy + gh + 3

    );

  }



  // نمودار فاصله

  float px = 830;

  float py = 495;

  float pw = 315;

  float ph = 105;



  synchronized (this) {



    strokeCap(ROUND);



    for (int i = 0; i < HIST_LEN; i++) {



      if (hist[i] <= 0) {

        continue;

      }



      float hv = constrain(hist[i], 0, maxDist);



      float x =

        px + 4 +

        (pw - 8) * i / (HIST_LEN - 1);



      float y =

        py + ph - 4 -

        (ph - 8) * hv / maxDist;



      stroke(statusColor(int(hv)));

      strokeWeight(3);



      point(x, y);



      if (i > 0 && hist[i - 1] > 0) {



        float hv0 = constrain(hist[i - 1], 0, maxDist);



        float x0 =

          px + 4 +

          (pw - 8) * (i - 1) / (HIST_LEN - 1);



        float y0 =

          py + ph - 4 -

          (ph - 8) * hv0 / maxDist;



        strokeWeight(1.5);



        line(

          x0,

          y0,

          x,

          y

        );

      }

    }

  }

}





// =====================================

// راهنمای کلیدها

// =====================================



void drawHud() {



  textFont(font);

  textSize(13);



  textAlign(LEFT, BASELINE);

  noStroke();



  fill(110);



  text(

    "[D] " + tr("demo") + ": " +

    (demoMode ? tr("on") : tr("off")) +

    "    [M] " + tr("hudSound") + ": " +

    (soundOn ? tr("on") : tr("off")) +

    "    [T] " + tr("hudTheme") + ": " + tr("theme" + theme) +

    "    [S] " + tr("hudSettings"),

    36,

    690

  );



  if (demoMode) {



    fill(

      red(cCaution),

      green(cCaution),

      blue(cCaution),

      150 + 100 * sin(millis() * 0.005)

    );



    textSize(15);



    text(

      tr("demoBig"),

      36,

      100

    );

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

  return isFA() ? PAN_X + 30 : PAN_X + PAN_W - 30 - 230;

}



String settingValue(int i) {



  switch (i) {



  case 0:

    return isFA() ? "فارسی" : "English";



  case 1:

    return tr("theme" + theme);



  case 2:

    return soundOn ? tr("on") : tr("off");



  case 3:

    return volume + "%";



  case 4:

    return unitIdx == 0 ? tr("unitCm") : tr("unitM");



  case 5:

    return fmt(warnDist);



  case 6:

    return fmt(cautionDist);



  case 7:

    return fmt(dangerDist);



  case 8:

    return fmt(maxDist);



  case 9:

    return nf(targetTimeout / 1000.0, 1, 1) + " " + tr("sec");



  case 10:

    return showTrail ? tr("on") : tr("off");



  case 11:

    return demoMode ? tr("on") : tr("off");



  case 12:

    return portName;



  case 13:

  case 14:

    return tr("run");



  case 15:

    return tr("close");

  }



  return "";

}



void drawSettings() {



  // تیره کردن پس‌زمینه

  noStroke();

  fill(0, 0, 0, 190);

  rect(0, 0, width, height);



  // قاب

  fill(cPanel, 250);

  fill(lerpColor(cBg, cMain, 0.06));

  stroke(cDim);

  strokeWeight(1.5);



  rect(PAN_X, PAN_Y, PAN_W, PAN_H, rr());



  // درخشش لبه در تم نئون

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

  textSize(26);

  fill(cMain);



  text(

    tr("settings"),

    PAN_X + PAN_W / 2,

    PAN_Y + 45

  );



  stroke(cSep);

  strokeWeight(1);



  line(

    PAN_X + 30,

    PAN_Y + 62,

    PAN_X + PAN_W - 30,

    PAN_Y + 62

  );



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



  float cx = controlX();



  for (int i = 0; i < SET_COUNT; i++) {



    float y = ROW_Y0 + i * ROW_H;

    float ty = y + ROW_H / 2 - 2;



    boolean sel = (i == selRow);

    boolean action = isAction(i);



    // برجسته کردن ردیف انتخاب‌شده

    if (sel) {



      noStroke();

      fill(cMain, 28);



      rect(PAN_X + 16, y, PAN_W - 32, ROW_H - 3, rs());

    }



    // برچسب

    noStroke();

    fill(cText);

    textSize(18);



    if (isFA()) {



      textAlign(RIGHT, CENTER);

      text(tr(ROW_KEYS[i]), PAN_X + PAN_W - 30, ty);



    } else {



      textAlign(LEFT, CENTER);

      text(tr(ROW_KEYS[i]), PAN_X + 30, ty);

    }



    // کنترل

    if (action) {



      boolean danger = (i == 14);

      boolean closeBtn = (i == 15);



      fill(closeBtn ? lerpColor(cBg, cMain, 0.22) : cGauge);

      stroke(danger ? cDanger : cDim);

      strokeWeight(1);



      rect(cx, y + 2, 230, ROW_H - 8, rs());



      noStroke();

      fill(danger ? cDanger : cMain);

      textAlign(CENTER, CENTER);



      text(settingValue(i), cx + 115, ty);



    } else {



      fill(cGauge);

      stroke(cDim);

      strokeWeight(1);



      rect(cx, y + 2, 28, ROW_H - 8, rs() * 0.75);

      rect(cx + 202, y + 2, 28, ROW_H - 8, rs() * 0.75);



      noStroke();

      fill(cMain);

      textAlign(CENTER, CENTER);



      text("<", cx + 14, ty);

      text(">", cx + 216, ty);



      // مقدار

      if (i == 2 || i == 10 || i == 11) {

        boolean v = (i == 2) ? soundOn : (i == 10) ? showTrail : demoMode;

        fill(v ? cSafe : color(160));

      } else if (i == 1) {

        fill(cMain);

      } else {

        fill(255);

      }



      textSize(16);

      text(settingValue(i), cx + 115, ty);

    }

  }



  // راهنما

  noStroke();

  fill(130);

  textSize(14);

  textAlign(CENTER, BASELINE);



  text(

    tr("hint"),

    PAN_X + PAN_W / 2,

    PAN_Y + PAN_H - 14

  );

}



void drawToast() {



  if (millis() - toastTime > 2500) {

    return;

  }



  textFont(font);

  textSize(15);



  float w = textWidth(toastMsg) + 30;



  float a = constrain(

    255 * (1 - (millis() - toastTime - 1800) / 700.0),

    0,

    255

  );



  fill(cPanel, a);

  stroke(cMain, a);

  strokeWeight(1);



  rect(width / 2 - w / 2, 658, w, 28, rs());



  noStroke();

  fill(cMain, a);

  textAlign(CENTER, CENTER);



  text(toastMsg, width / 2, 671);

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



  int beepInterval = int(

    map(

      iDistance,

      20,

      warnDist,

      100,

      1000

    )

  );



  beepInterval = constrain(

    beepInterval,

    100,

    1000

  );



  if (millis() - lastBeep >= beepInterval) {



    // هرچه هدف نزدیک‌تر باشد، صدا زیرتر است

    int freq = int(

      map(

        iDistance,

        0,

        warnDist,

        1400,

        650

      )

    );



    playTone(freq, 100);



    lastBeep = millis();

  }

}





// =====================================

// تولید صدای هشدار

// =====================================



void playTone(

  final int frequency,

  final int duration

) {



  if (toneBusy) {

    return;

  }



  toneBusy = true;



  final double amp = 120.0 * volume / 100.0;



  new Thread(() -> {



    try {



      float sampleRate = 44100;



      AudioFormat format = new AudioFormat(

        sampleRate,

        8,

        1,

        true,

        false

      );



      SourceDataLine line =

        AudioSystem.getSourceDataLine(format);



      line.open(format);

      line.start();



      int n = (int)(

        sampleRate * duration / 1000

      );



      byte[] buffer = new byte[n];



      double fade = sampleRate * 0.006;



      for (int i = 0; i < n; i++) {



        double env = Math.min(

          1.0,

          Math.min(i, n - i) / fade

        );



        double angle =

          2.0 * Math.PI *

          i * frequency / sampleRate;



        buffer[i] = (byte)(

          Math.sin(angle) * amp * env

        );

      }



      line.write(

        buffer,

        0,

        n

      );



      line.drain();

      line.stop();

      line.close();



    } catch (Exception e) {



      println(

        "خطا در پخش صدا: " + e

      );



    } finally {



      toneBusy = false;

    }



  }).start();

}
