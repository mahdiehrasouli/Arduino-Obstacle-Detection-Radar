import processing.serial.*;
import javax.sound.sampled.*;
import java.util.ArrayList;

PFont font, fontMono;
Serial myPort;
PGraphics bg;   

final String PORT_NAME = "COM6";
final int BAUD_RATE = 9600;

final int MIN_ANGLE = 15;
final int MAX_ANGLE = 165;
final int MAX_DISTANCE = 400;     

final float RADAR_X = 410;
final float RADAR_Y = 640;
final float RADAR_RADIUS = 330;

// زمان نگهداری و محو شدن نشانگر
final int TARGET_TIMEOUT = 1800;
final int TARGET_FADE_TIME = 1800;
final int ANGLE_TOLERANCE = 3;

final int WARNING_DISTANCE = 300;
final int CAUTION_DISTANCE = 180;
final int DANGER_DISTANCE = 80;
final int DATA_TIMEOUT = 3000;

final int TRAIL_LEN = 45;
final int HIST_LEN = 120;


int iAngle = MIN_ANGLE;
int iDistance = 0;

float dispAngle = MIN_ANGLE;   
float dispDist = 0;

float[] trail = new float[TRAIL_LEN];
float[] hist = new float[HIST_LEN];

boolean connected = false;
boolean dataReceived = false;
boolean demoMode = false;
boolean muted = false;
volatile boolean toneBusy = false;

long lastDataTime = 0;
long lastBeep = 0;

float demoAngle = MIN_ANGLE;
int demoDir = 1;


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

    if (elapsed <= TARGET_TIMEOUT) {
      alpha = 255;
    } else {
      float progress = (elapsed - TARGET_TIMEOUT) / (float) TARGET_FADE_TIME;
      alpha = constrain(255 * (1 - progress), 0, 255);
    }
  }

  boolean isExpired() {
    return millis() - lastSeen > TARGET_TIMEOUT + TARGET_FADE_TIME;
  }
}

ArrayList<RadarTarget> targets = new ArrayList<RadarTarget>();



void settings() {
  size(1200, 700);
  smooth(8);
}

void setup() {

  font = createFont("Tahoma", 32);
  fontMono = createFont("Consolas", 32);

  for (int i = 0; i < TRAIL_LEN; i++) trail[i] = MIN_ANGLE;

  buildBackground();

  println("پورت‌های سریال موجود:");
  printArray(Serial.list());

  try {
    myPort = new Serial(this, PORT_NAME, BAUD_RATE);
    myPort.clear();
    myPort.bufferUntil('.');
    connected = true;
    println("اتصال به آردوینو برقرار شد.");

  } catch (Exception e) {
    println("خطا در اتصال به آردوینو:");
    println(e.getMessage());
    println("حالت دمو فعال شد (کلید D برای خاموش/روشن).");
    demoMode = true;
  }
}



void serialEvent(Serial port) {

  String incoming = port.readStringUntil('.');

  if (incoming == null || demoMode) {
    return;
  }

  incoming = trim(incoming).replace(".", "");

  String[] values = split(incoming, ',');

  if (values.length != 2) {
    return;
  }

  try {
    int angle = int(trim(values[0]));
    int distance = int(trim(values[1]));

    if (angle < MIN_ANGLE || angle > MAX_ANGLE ||
        distance < 0 || distance > MAX_DISTANCE) {
      return;
    }

    registerReading(angle, distance);

  } catch (Exception e) {
    println("داده نامعتبر: " + incoming);
  }
}

void registerReading(int angle, int distance) {

  synchronized (this) {

    iAngle = angle;
    iDistance = distance;
    dataReceived = true;
    lastDataTime = millis();

    System.arraycopy(hist, 1, hist, 0, HIST_LEN - 1);
    hist[HIST_LEN - 1] = distance;

    if (distance > 0) {
      updateTarget(angle, distance);
    }
  }
}

void updateTarget(int angle, int distance) {

  RadarTarget closest = null;
  int smallestDifference = 999;

  for (RadarTarget target : targets) {
    int difference = abs(target.angle - angle);

    if (difference <= ANGLE_TOLERANCE && difference < smallestDifference) {
      smallestDifference = difference;
      closest = target;
    }
  }

  if (closest != null) {
    closest.update(angle, distance);
  } else {
    targets.add(new RadarTarget(angle, distance));
  }
}


void demoStep() {

  if (frameCount % 2 != 0) return;

  demoAngle += demoDir;

  if (demoAngle >= MAX_ANGLE) { demoAngle = MAX_ANGLE; demoDir = -1; }
  if (demoAngle <= MIN_ANGLE) { demoAngle = MIN_ANGLE; demoDir = 1; }

  float t = millis() / 1000.0;

  float[] objAngle = { 55 + 10 * sin(t * 0.5), 118, 150 };
  float[] objDist  = { 260 + 30 * sin(t * 0.3), 140 + 20 * sin(t * 0.8), 60 + 25 * sin(t * 0.7) };

  int d = 0;

  for (int i = 0; i < objAngle.length; i++) {
    if (abs(demoAngle - objAngle[i]) < 4) {
      d = int(objDist[i] + random(-2, 2));
    }
  }

  registerReading(int(demoAngle), d);
}


void draw() {

  image(bg, 0, 0);

  if (demoMode) demoStep();

  updateSmoothing();
  updateTargets();

  drawSweepTrail();
  drawTargets();
  drawScanLine();
  drawDangerRing();

  drawInfoPanel();
  drawHud();

  warningSound();
}

void keyPressed() {
  if (key == 'd' || key == 'D') demoMode = !demoMode;
  if (key == 'm' || key == 'M') muted = !muted;
}

void updateSmoothing() {

  dispAngle = lerp(dispAngle, iAngle, 0.3);

  if (hasReading()) {
    dispDist = lerp(dispDist, iDistance, 0.25);
  }

  for (int i = TRAIL_LEN - 1; i > 0; i--) trail[i] = trail[i - 1];
  trail[0] = dispAngle;
}

void updateTargets() {

  synchronized (this) {
    for (int i = targets.size() - 1; i >= 0; i--) {
      RadarTarget target = targets.get(i);
      target.updateAlpha();
      if (target.isExpired()) targets.remove(i);
    }
  }
}


boolean hasReading() {
  return dataReceived && iDistance > 0 && millis() - lastDataTime < DATA_TIMEOUT;
}

boolean isLive() {
  return (connected || demoMode) && millis() - lastDataTime < DATA_TIMEOUT;
}

int statusColor(int d) {
  if (d <= DANGER_DISTANCE) return color(255, 60, 60);
  if (d <= CAUTION_DISTANCE) return color(255, 185, 0);
  return color(0, 255, 110);
}

int getStatusColor() {
  if (!hasReading()) return color(150);
  return statusColor(iDistance);
}

void fillA(int c, float a) {
  fill(red(c), green(c), blue(c), a);
}

void strokeA(int c, float a) {
  stroke(red(c), green(c), blue(c), a);
}

PVector polar(float angle, float dist) {
  float r = map(dist, 0, MAX_DISTANCE, 0, RADAR_RADIUS);
  return new PVector(RADAR_X + r * cos(radians(angle)),
                     RADAR_Y - r * sin(radians(angle)));
}

String getPosition() {
  if (iAngle < 30) return "راست";
  else if (iAngle < 60) return "راست-میانی";
  else if (iAngle < 90) return "جلو-راست";
  else if (iAngle == 90) return "جلو";
  else if (iAngle < 120) return "جلو-چپ";
  else if (iAngle < 150) return "چپ-میانی";
  else return "چپ";
}

String getStatus() {
  if (!hasReading()) return "نامشخص";
  if (iDistance <= DANGER_DISTANCE) return "خطر";
  if (iDistance <= CAUTION_DISTANCE) return "احتیاط";
  return "ایمن";
}


void buildBackground() {

  bg = createGraphics(width, height);
  bg.beginDraw();
  bg.smooth(8);
  bg.background(4, 10, 8);

  bg.noStroke();
  for (int i = 0; i < 30; i++) {
    float d = RADAR_RADIUS * 2.7 * (1 - i / 30.0);
    bg.fill(0, 70, 35, 5);
    bg.ellipse(RADAR_X, RADAR_Y, d, d);
  }

  bg.stroke(0, 255, 100, 10);
  bg.strokeWeight(1);
  for (int x = 0; x < width; x += 40) bg.line(x, 0, x, height);
  for (int y = 0; y < height; y += 40) bg.line(0, y, width, y);

  bg.noStroke();
  bg.fill(0, 255, 100, 12);
  bg.arc(RADAR_X, RADAR_Y, RADAR_RADIUS * 2, RADAR_RADIUS * 2,
         -radians(MAX_ANGLE), -radians(MIN_ANGLE), PIE);

  bg.noFill();
  for (int i = 1; i <= 8; i++) {
    float d = RADAR_RADIUS * 2 * i / 8.0;
    if (i % 2 == 0) {
      bg.stroke(0, 200, 80, 150);
      bg.strokeWeight(1.6);
    } else {
      bg.stroke(0, 160, 65, 55);
      bg.strokeWeight(1);
    }
    bg.arc(RADAR_X, RADAR_Y, d, d, PI, TWO_PI);
  }

  bg.stroke(0, 140, 55, 110);
  bg.strokeWeight(1);
  for (int a = 0; a <= 180; a += 30) {
    bg.line(RADAR_X, RADAR_Y,
            RADAR_X + RADAR_RADIUS * cos(radians(a)),
            RADAR_Y - RADAR_RADIUS * sin(radians(a)));
  }

  bg.stroke(0, 200, 80, 170);
  bg.line(RADAR_X - RADAR_RADIUS - 12, RADAR_Y, RADAR_X + RADAR_RADIUS + 12, RADAR_Y);

  bg.stroke(0, 220, 90, 180);
  for (int a = 0; a <= 180; a += 5) {
    float len = (a % 30 == 0) ? 14 : (a % 10 == 0 ? 9 : 5);
    float c = cos(radians(a)), s = sin(radians(a));
    bg.line(RADAR_X + RADAR_RADIUS * c, RADAR_Y - RADAR_RADIUS * s,
            RADAR_X + (RADAR_RADIUS + len) * c, RADAR_Y - (RADAR_RADIUS + len) * s);
  }

  bg.noStroke();
  bg.fill(0, 255, 100, 200);
  bg.textFont(fontMono);
  bg.textSize(14);
  bg.textAlign(CENTER, CENTER);
  for (int a = 0; a <= 180; a += 30) {
    bg.text(a + "°",
            RADAR_X + (RADAR_RADIUS + 30) * cos(radians(a)),
            RADAR_Y - (RADAR_RADIUS + 30) * sin(radians(a)));
  }

 
  bg.textAlign(LEFT, BOTTOM);
  bg.fill(0, 255, 100, 220);
  for (int m = 1; m <= 4; m++) {
    float r = RADAR_RADIUS * m / 4.0;
    bg.text(m + " m", RADAR_X + 6, RADAR_Y - r + (m == 4 ? 18 : -2));
  }

  bg.fill(0, 255, 100);
  bg.ellipse(RADAR_X, RADAR_Y, 8, 8);

  bg.fill(0, 255, 100);
  bg.textAlign(LEFT, BASELINE);
  bg.textSize(22);
  bg.text("ULTRASONIC RADAR", 36, 52);
  bg.fill(0, 160, 70);
  bg.textSize(13);
  bg.text("SCAN " + MIN_ANGLE + "° - " + MAX_ANGLE + "°   |   RANGE 4.00 m", 36, 74);

  bg.fill(10, 20, 16, 235);
  bg.stroke(0, 120, 50);
  bg.strokeWeight(1.2);
  bg.rect(800, 40, 370, 620, 16);

  bg.stroke(0, 255, 100);
  bg.strokeWeight(2.5);
  bg.line(800, 62, 800, 40 + 0); bg.line(800, 40, 822, 40);
  bg.line(1170, 62, 1170, 40); bg.line(1148, 40, 1170, 40);
  bg.line(800, 638, 800, 660); bg.line(800, 660, 822, 660);
  bg.line(1170, 638, 1170, 660); bg.line(1148, 660, 1170, 660);

  bg.noStroke();
  bg.textFont(font);
  bg.textAlign(RIGHT, BASELINE);

  bg.fill(0, 255, 100);
  bg.textSize(26);
  bg.text("اطلاعات رادار", 1145, 95);

  bg.stroke(65, 100, 75);
  bg.strokeWeight(1);
  bg.line(830, 115, 1145, 115);
  bg.noStroke();

  bg.fill(235);
  bg.textSize(19);
  bg.text("وضعیت ارتباط:", 1145, 160);
  bg.text("آخرین فاصله:", 1145, 205);
  bg.text("زاویه اسکن:", 1145, 250);
  bg.text("جهت اسکن:", 1145, 295);
  bg.text("وضعیت هدف:", 1145, 340);
  bg.text("هشدار صوتی:", 1145, 385);

  bg.fill(150);
  bg.textSize(14);
  bg.text("میزان نزدیکی", 1145, 412);
  bg.text("نمودار فاصله (۱۲۰ نمونه‌ی اخیر)", 1145, 480);

  // قاب گیج و نمودار
  bg.fill(18, 32, 26);
  bg.stroke(40, 80, 58);
  bg.rect(830, 420, 315, 16, 8);
  bg.rect(830, 495, 315, 105, 8);

  // خطوط افقی نمودار (۱، ۲، ۳ متر)
  bg.stroke(40, 80, 58);
  for (int m = 1; m <= 3; m++) {
    float y = 495 + 105 - 105 * (m * 100.0 / MAX_DISTANCE);
    bg.line(832, y, 1143, y);
  }

  bg.stroke(65, 100, 75);
  bg.line(830, 612, 1145, 612);

  bg.noStroke();
  bg.fill(0, 255, 100);
  bg.textSize(15);
  bg.text("محدوده اندازه‌گیری: ۴ متر  |  هشدار صوتی از ۳ متر", 1145, 633);

  bg.fill(110);
  bg.textFont(fontMono);
  bg.textSize(13);
  bg.text("RADAR SYSTEM", 1145, 651);

  bg.endDraw();
}


void drawSweepTrail() {

  pushMatrix();
  translate(RADAR_X, RADAR_Y);
  noStroke();

  for (int i = 0; i < TRAIL_LEN - 1; i++) {

    float a1 = trail[i];
    float a2 = trail[i + 1];

    if (abs(a1 - a2) < 0.001) continue;

    float k = 1 - i / (float) TRAIL_LEN;

    fill(0, 255, 90, 70 * k * k);

    arc(0, 0, RADAR_RADIUS * 2, RADAR_RADIUS * 2,
        -radians(max(a1, a2)), -radians(min(a1, a2)), PIE);
  }

  popMatrix();
}


void drawScanLine() {

  float x = RADAR_X + RADAR_RADIUS * cos(radians(dispAngle));
  float y = RADAR_Y - RADAR_RADIUS * sin(radians(dispAngle));

  strokeCap(ROUND);

  stroke(0, 255, 80, 28);
  strokeWeight(12);
  line(RADAR_X, RADAR_Y, x, y);

  stroke(0, 255, 90, 100);
  strokeWeight(5);
  line(RADAR_X, RADAR_Y, x, y);

  stroke(150, 255, 180, 255);
  strokeWeight(1.6);
  line(RADAR_X, RADAR_Y, x, y);

  noStroke();
  fill(150, 255, 180, 230);
  ellipse(x, y, 7, 7);
}

void drawTargets() {

  synchronized (this) {

    RadarTarget nearest = null;

    for (RadarTarget t : targets) {

      if (t.distance <= 0 || t.alpha <= 0) continue;

      PVector p = polar(t.angle, t.distance);
      int c = statusColor(t.distance);
      float a = t.alpha;

      float pulse = (sin(millis() * 0.006 + t.angle) + 1) / 2;

     
      noStroke();
      fillA(c, a * 0.10);
      ellipse(p.x, p.y, 48, 48);
      fillA(c, a * 0.16);
      ellipse(p.x, p.y, 30, 30);

      float k = (millis() - t.lastSeen) / 700.0;
      if (k < 1) {
        noFill();
        strokeA(c, a * (1 - k));
        strokeWeight(2);
        ellipse(p.x, p.y, 10 + k * 55, 10 + k * 55);
      }

      noFill();
      strokeA(c, a);
      strokeWeight(2);
      ellipse(p.x, p.y, 16 + pulse * 10, 16 + pulse * 10);

      strokeA(c, a * 0.6);
      strokeWeight(1.4);
      ellipse(p.x, p.y, 28 + pulse * 10, 28 + pulse * 10);

      noStroke();
      fillA(c, a);
      ellipse(p.x, p.y, 7, 7);

      if (a > 80 && (nearest == null || t.distance < nearest.distance)) {
        nearest = t;
      }
    }

    if (nearest != null) drawTargetLabel(nearest);
  }
}

void drawTargetLabel(RadarTarget t) {

  PVector p = polar(t.angle, t.distance);
  int c = statusColor(t.distance);
  float a = t.alpha;

  float dir = (p.x > 600) ? -1 : 1;
  float lx = p.x + 34 * dir;
  float ly = p.y - 34;

  strokeA(c, a * 0.8);
  strokeWeight(1);
  line(p.x + 8 * dir, p.y - 8, lx, ly);

  String s = nf(t.distance / 100.0, 1, 2) + " m  " + t.angle + "°";

  textFont(fontMono);
  textSize(14);
  float w = textWidth(s) + 16;

  float bx = (dir > 0) ? lx : lx - w;

  fill(8, 18, 14, a * 0.85);
  strokeA(c, a);
  rect(bx, ly - 14, w, 24, 6);

  noStroke();
  fillA(c, a);
  textAlign(LEFT, CENTER);
  text(s, bx + 8, ly - 2);
}



void drawDangerRing() {

  if (!hasReading() || iDistance > DANGER_DISTANCE) return;

  float pulse = (sin(millis() * 0.015) + 1) / 2;

  noFill();
  stroke(255, 50, 50, 70 + pulse * 150);
  strokeWeight(3);

  arc(RADAR_X, RADAR_Y,
      RADAR_RADIUS * 2 + 6, RADAR_RADIUS * 2 + 6, PI, TWO_PI);
}



void drawInfoPanel() {

  boolean live = isLive();
  boolean has = hasReading();
  int sc = getStatusColor();

  textFont(font);
  textAlign(LEFT, BASELINE);
  noStroke();
  textSize(20);

  
  float pulse = (sin(millis() * 0.008) + 1) / 2;

  if (live) {
    fill(0, 255, 110, 40 + pulse * 100);
    ellipse(838, 153, 10 + pulse * 8, 10 + pulse * 8);
    fill(0, 255, 110);
    ellipse(838, 153, 8, 8);
    text(demoMode ? "حالت دمو" : "متصل", 856, 160);
  } else {
    fill(255, 80, 80);
    ellipse(838, 153, 8, 8);
    text("قطع ارتباط", 856, 160);
  }

  if (has) {
    fill(sc);
    textSize(24);
    text(nf(dispDist / 100.0, 1, 2) + " متر", 830, 206);
    textSize(20);
  } else {
    fill(150);
    text("---", 830, 205);
  }

  fill(255);
  text(iAngle + " درجه", 830, 250);
  text(getPosition(), 830, 295);

  fill(sc);
  text(getStatus(), 830, 340);

  boolean buzzer = has && iDistance <= WARNING_DISTANCE;

  if (buzzer && muted) {
    fill(255, 180, 0);
    text("بی‌صدا", 830, 385);
  } else if (buzzer) {
    fill(0, 255, 110);
    text("فعال", 830, 385);
  } else {
    fill(150);
    text("غیرفعال", 830, 385);
  }

  float gx = 830, gy = 420, gw = 315, gh = 16;

  if (has) {
    float fillW = gw * constrain(1 - dispDist / MAX_DISTANCE, 0, 1);
    fillA(sc, 230);
    noStroke();
    rect(gx, gy, max(fillW, 8), gh, 8);
  }

  stroke(255, 255, 255, 90);
  strokeWeight(1);
  int[] marks = { DANGER_DISTANCE, CAUTION_DISTANCE, WARNING_DISTANCE };
  for (int m : marks) {
    float mx = gx + gw * (1 - m / (float) MAX_DISTANCE);
    line(mx, gy - 3, mx, gy + gh + 3);
  }

  float px = 830, py = 495, pw = 315, ph = 105;

  synchronized (this) {

    strokeCap(ROUND);

    for (int i = 0; i < HIST_LEN; i++) {

      if (hist[i] <= 0) continue;

      float x = px + 4 + (pw - 8) * i / (HIST_LEN - 1);
      float y = py + ph - 4 - (ph - 8) * hist[i] / MAX_DISTANCE;

      stroke(statusColor(int(hist[i])));
      strokeWeight(3);
      point(x, y);

      if (i > 0 && hist[i - 1] > 0) {
        float x0 = px + 4 + (pw - 8) * (i - 1) / (HIST_LEN - 1);
        float y0 = py + ph - 4 - (ph - 8) * hist[i - 1] / MAX_DISTANCE;
        strokeWeight(1.5);
        line(x0, y0, x, y);
      }
    }
  }
}


void drawHud() {

  textFont(fontMono);
  textSize(13);
  textAlign(LEFT, BASELINE);
  noStroke();

  fill(110);
  text("[D] demo: " + (demoMode ? "ON" : "OFF") + "    [M] sound: " + (muted ? "MUTED" : "ON"), 36, 690);

  if (demoMode) {
    fill(255, 185, 0, 150 + 100 * sin(millis() * 0.005));
    textSize(15);
    text("DEMO MODE", 36, 100);
  }
}



void warningSound() {

  if (muted || !hasReading() || iDistance > WARNING_DISTANCE) return;

  int beepInterval = int(map(iDistance, 20, WARNING_DISTANCE, 100, 1000));
  beepInterval = constrain(beepInterval, 100, 1000);

  if (millis() - lastBeep >= beepInterval) {

    int freq = int(map(iDistance, 0, WARNING_DISTANCE, 1400, 650));

    playTone(freq, 100);
    lastBeep = millis();
  }
}

void playTone(final int frequency, final int duration) {

  if (toneBusy) return;

  toneBusy = true;

  new Thread(() -> {

    try {

      float sampleRate = 44100;

      AudioFormat format = new AudioFormat(sampleRate, 8, 1, true, false);

      SourceDataLine line = AudioSystem.getSourceDataLine(format);

      line.open(format);
      line.start();

      int n = (int) (sampleRate * duration / 1000);
      byte[] buffer = new byte[n];

      double fade = sampleRate * 0.006;   // محو کوتاه برای حذف صدای «تق»

      for (int i = 0; i < n; i++) {

        double env = Math.min(1.0, Math.min(i, n - i) / fade);

        double angle = 2.0 * Math.PI * i * frequency / sampleRate;

        buffer[i] = (byte) (Math.sin(angle) * 90 * env);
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
