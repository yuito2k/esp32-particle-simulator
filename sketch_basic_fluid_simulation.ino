#include <Wire.h>
#include <Adafruit_NeoPixel.h>

// ---- change these to fix direction ----
const bool SWAP_XY = true;
const bool FLIP_X  = true;
const bool FLIP_Y  = false;
// ---- feel ----
const float GRAVITY = 90;      // higher = faster
const float DAMPING = 0.992;   // lower = thicker liquid
const int N = 22;              // amount of liquid

Adafruit_NeoPixel leds(64, 14, NEO_RGB + NEO_KHZ800);
const float DT = 0.006;
float x[N], y[N], vx[N], vy[N];
float shown[8][8];
float gx = 0, gy = 0;

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(0x6B);
  Wire.write(reg); Wire.write(val);
  Wire.endTransmission();
}

void readGravity() {
  Wire.beginTransmission(0x6B);
  Wire.write(0x35);
  Wire.endTransmission(false);
  Wire.requestFrom(0x6B, 4);
  int16_t rx = Wire.read(); rx |= Wire.read() << 8;
  int16_t ry = Wire.read(); ry |= Wire.read() << 8;
  float ax = rx / 8192.0, ay = ry / 8192.0;
  if (SWAP_XY) { float t = ax; ax = ay; ay = t; }
  if (FLIP_X) ax = -ax;
  if (FLIP_Y) ay = -ay;
  gx += 0.4 * (ax * GRAVITY - gx);  // remove sensor jitter
  gy += 0.4 * (ay * GRAVITY - gy);
}

void step() {
  float px[N], py[N];
  for (int i = 0; i < N; i++) {
    px[i] = x[i]; py[i] = y[i];
    vx[i] = (vx[i] + gx * DT) * DAMPING;
    vy[i] = (vy[i] + gy * DT) * DAMPING;
    x[i] += vx[i] * DT;
    y[i] += vy[i] * DT;
  }
  for (int k = 0; k < 3; k++) {
    for (int i = 0; i < N; i++)
      for (int j = i + 1; j < N; j++) {
        float dx = x[j] - x[i], dy = y[j] - y[i];
        float d = sqrtf(dx * dx + dy * dy);
        if (d < 0.9 && d > 0.001) {
          float s = 0.35 * (0.9 - d) / d;
          x[i] -= dx * s; y[i] -= dy * s;
          x[j] += dx * s; y[j] += dy * s;
        }
      }
    for (int i = 0; i < N; i++) {
      x[i] = constrain(x[i], 0.0f, 7.0f);
      y[i] = constrain(y[i], 0.0f, 7.0f);
    }
  }
  for (int i = 0; i < N; i++) {
    vx[i] = (x[i] - px[i]) / DT;
    vy[i] = (y[i] - py[i]) / DT;
  }
}

void draw() {
  float d[9][9] = {0};
  for (int i = 0; i < N; i++) {
    int cx = x[i], cy = y[i];
    float fx = x[i] - cx, fy = y[i] - cy;
    d[cy][cx]         += (1 - fx) * (1 - fy);
    d[cy][cx + 1]     += fx * (1 - fy);
    d[cy + 1][cx]     += (1 - fx) * fy;
    d[cy + 1][cx + 1] += fx * fy;
  }
  for (int r = 0; r < 8; r++)
    for (int c = 0; c < 8; c++) {
      shown[r][c] += 0.5 * (min(d[r][c], 1.0f) - shown[r][c]);
      float v = shown[r][c];
      leds.setPixelColor(r * 8 + c, 0, v * v * v * 15, v * v * 45);
    }
  leds.show();
}

void setup() {
  Wire.begin(11, 12);
  Wire.setClock(400000);
  writeReg(0x02, 0x40);
  writeReg(0x03, 0x15);
  writeReg(0x08, 0x01);
  leds.begin();
  leds.setBrightness(30);      // keep low, board heats up
  for (int i = 0; i < N; i++) { x[i] = i % 8; y[i] = i / 8; }
}

void loop() {
  unsigned long start = millis();
  readGravity();
  step();
  step();
  draw();
  unsigned long used = millis() - start;
  if (used < 12) delay(12 - used);  // steady frame rate
}
