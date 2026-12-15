#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>

// ---------- 引脚 ----------
#define PIN_MOSI 11
#define PIN_SCLK 12
#define PIN_CS   13
#define PIN_DC   14
#define PIN_RST  9
#define PIN_BL   8
#define PIN_SDA  4
#define PIN_SCL  5

// ---------- 棱镜适配 ----------
// 1.54 寸 240x240 屏有效显示区约 27.7mm，约 8.66 像素/mm。
// 25.4mm 棱镜底面最多盖住约 220 像素，扣掉棱边倒角和斜看时的偏差，默认只画中间 176 像素（约 20mm）。
#define VIEW_SIZE      200   // 画面边长(像素)，看到被棱镜边缘切掉就调小，嫌小就调大（最大 220 左右）
#define VIEW_OFFSET_X  0     // 棱镜没放在屏幕正中时，用这两个值平移画面
#define VIEW_OFFSET_Y  0
#define SHOW_FRAME     0     // 设 1 显示画面边框，方便对准棱镜，对好后改回 0
#define MIRROR_X       1     // 棱镜反射是镜像，这里翻回来
#define MIRROR_Y       1     // 上下翻转
#define SCREEN_ROT     0     // 0~3：树倒着就 +2，横着就 +1 或 +3

// ---------- 交互参数 ----------
#define TAP_THRESHOLD    0.45f  // 敲击阈值(g)：太灵敏调大，敲不动调小
#define DOUBLE_TAP_MIN   80     // 两次敲击最短间隔(ms)
#define DOUBLE_TAP_MAX   450    // 两次敲击最长间隔(ms)
#define SHAKE_THRESHOLD  0.25f  // 摇晃阈值(g)：轻轻一碰就掉叶子就调大
#define TILT_AXIS        1      // 左右倾斜时绕陀螺仪哪个轴转：0=X 1=Y 2=Z（实测为 Y）
#define TILT_INVERT      1      // 往左倒却往右飘，就改成 1
#define TILT_DEADZONE    0.08f  // 约 5° 以内视为放平
#define WIND_GAIN        2.2f   // 倾斜时飘落的横向速度
#define BALL_GAIN        0.35f  // 倾斜时雪球的加速度
#define DEBUG_IMU        0      // 设 1 每 100ms 串口打印传感器数值，用来调阈值

#define VW VIEW_SIZE
#define VIEW_X0 ((240 - VW) / 2 + VIEW_OFFSET_X)
#define VIEW_Y0 ((240 - VW) / 2 + VIEW_OFFSET_Y)
static_assert(VW > 0 && VW <= 240, "VIEW_SIZE 必须在 1~240");

static const float S = VW / 240.0f;   // 以 240 像素为基准的缩放
static const int GROUND = VW - 6;     // 树根所在高度（不画地面，只作落点）

Adafruit_ST7789 tft(&SPI, PIN_CS, PIN_DC, PIN_RST);
GFXcanvas16 canvas(VW, VW);

enum Season { SPRING, SUMMER, AUTUMN, WINTER };
const char *seasonName[] = { "SPRING", "SUMMER", "AUTUMN", "WINTER" };
int season = SPRING;

// IMU 任务 -> 主循环
volatile float g_tilt = 0;      // 左右倾斜，约等于 sin(角度)，带符号
volatile float g_shake = 0;     // 摇晃强度(g)
volatile bool g_doubleTap = false;
volatile float g_gx = 0, g_gy = 0, g_gz = 0;  // 平滑后的重力分量(g)
volatile bool g_imuOk = false;
// 水平基准：装置放平时的重力方向，存在 Flash 里，掉电不丢
volatile float g_refX = -0.956f, g_refY = 0.003f, g_refZ = -0.047f;  // 出厂值为实测水平读数
volatile bool g_calibReq = false, g_calibDone = false;

struct C3 { uint8_t r, g, b; };

static inline uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}
static inline uint16_t rgbk(uint8_t r, uint8_t g, uint8_t b, float k) {
  return rgb(r * k, g * k, b * k);
}

// 确定性随机数：每次生成的树形一样
static uint32_t seed = 12345;
static float frand() { seed = seed * 1664525u + 1013904223u; return (seed >> 8) / 16777216.0f; }
static float frange(float a, float b) { return a + (b - a) * frand(); }
// 运行时随机数
static float rnd(float a, float b) { return a + (b - a) * (esp_random() / 4294967296.0f); }

// ---------- 树枝（启动时生成一次） ----------
struct Seg { int16_t x0, y0, x1, y1; float w0, w1; uint8_t depth; };
struct Tip { int16_t x, y; };
Seg segs[128]; int segN = 0;
Tip tips[64];  int tipN = 0;

void growBranch(float x, float y, float ang, float len, float w, int depth) {
  float x2 = x + cosf(ang) * len;
  float y2 = y - sinf(ang) * len;
  float w2 = w * 0.68f;
  if (segN < 128) segs[segN++] = { (int16_t)x, (int16_t)y, (int16_t)x2, (int16_t)y2, w, depth == 0 ? 1.0f : w2, (uint8_t)depth };
  if (depth == 0) {
    if (tipN < 64) tips[tipN++] = { (int16_t)x2, (int16_t)y2 };
    return;
  }
  float spread = frange(0.38f, 0.62f);
  growBranch(x2, y2, ang + spread + frange(-0.1f, 0.1f), len * frange(0.78f, 0.86f), w2, depth - 1);
  growBranch(x2, y2, ang - spread + frange(-0.1f, 0.1f), len * frange(0.78f, 0.86f), w2, depth - 1);
}

void buildTree() {
  seed = 20240601;
  segN = tipN = 0;
  // 主干短一些，枝杈长一些，树冠占画面更多
  growBranch(VW / 2, GROUND + 2, PI / 2, 36 * S, 13 * S, 6);
}

void thickLine(float x0, float y0, float x1, float y1, float w0, float w1, uint16_t col) {
  float dx = x1 - x0, dy = y1 - y0;
  float l = sqrtf(dx * dx + dy * dy);
  if (l < 0.5f) return;
  float nx = -dy / l, ny = dx / l;
  float a = w0 / 2, b = w1 / 2;
  int ax = x0 + nx * a, ay = y0 + ny * a, bx = x0 - nx * a, by = y0 - ny * a;
  int cx = x1 + nx * b, cy = y1 + ny * b, ex = x1 - nx * b, ey = y1 - ny * b;
  canvas.fillTriangle(ax, ay, bx, by, cx, cy, col);
  canvas.fillTriangle(bx, by, cx, cy, ex, ey, col);
  if (b >= 1) canvas.fillCircle(x1, y1, (int)b, col);
}

// ---------- 树上的花 / 叶 / 积雪 ----------
struct Decor {
  int16_t x, y;
  uint8_t r, shape;      // shape 0=圆团 1=枝上积雪
  C3 c; uint16_t col;
  bool on; float scale; uint32_t regrowAt;
};
#define DMAX 280
Decor decor[DMAX]; int decorN = 0;

const C3 PINKS[]  = { {255, 140, 180}, {255, 180, 210}, {255, 110, 160}, {255, 215, 230} };
const C3 GREENS[] = { {40, 170, 60}, {70, 200, 80}, {30, 140, 50}, {110, 220, 100} };
const C3 WARMS[]  = { {255, 90, 30}, {255, 170, 40}, {230, 50, 30}, {255, 130, 20} };
const C3 SNOW     = { 235, 240, 255 };
const C3 BARK[]   = { {150, 100, 70}, {140, 90, 60}, {150, 95, 55}, {150, 130, 120} };

void addDecor(float x, float y, float r, uint8_t shape, C3 c) {
  if (decorN >= DMAX) return;
  Decor &d = decor[decorN++];
  d.x = x; d.y = y; d.r = max(1, (int)(r + 0.5f)); d.shape = shape;
  d.c = c; d.col = rgb(c.r, c.g, c.b);
  d.on = true;
  d.scale = -frand() * 0.8f;  // 错开时间，一簇一簇长出来
  d.regrowAt = 0;
}

void buildDecor() {
  decorN = 0;
  seed = 1000 + season * 77;
  for (int i = 0; i < tipN; i++) {
    const Tip &t = tips[i];
    switch (season) {
      case SPRING:
        for (int k = 0; k < 4; k++)
          addDecor(t.x + frange(-13, 13) * S, t.y + frange(-13, 10) * S, frange(6, 11) * S + 1, 0, PINKS[(int)(frand() * 4)]);
        break;
      case SUMMER:
        for (int k = 0; k < 4; k++)
          addDecor(t.x + frange(-14, 14) * S, t.y + frange(-14, 10) * S, frange(10, 16) * S + 1, 0, GREENS[(int)(frand() * 4)]);
        break;
      case AUTUMN:
        for (int k = 0; k < 4; k++) {
          if (frand() < 0.3f) continue;
          addDecor(t.x + frange(-14, 14) * S, t.y + frange(-14, 10) * S, frange(7, 12) * S + 1, 0, WARMS[(int)(frand() * 4)]);
        }
        break;
      case WINTER:
        addDecor(t.x, t.y - 1, 1 + 1.5f * S, 0, SNOW);
        break;
    }
  }
  if (season == WINTER) {
    for (int i = 0; i < segN; i++) {
      const Seg &s = segs[i];
      if (s.depth < 1 || s.depth > 5) continue;
      float dx = s.x1 - s.x0, dy = s.y1 - s.y0;
      if (fabsf(dx) < fabsf(dy) * 0.6f) continue;  // 太竖的枝不积雪
      float w = (s.w0 + s.w1) / 2;
      addDecor((s.x0 + s.x1) / 2.0f, (s.y0 + s.y1) / 2.0f - w / 2, max(2.0f, w * 0.5f + 1.5f), 1, SNOW);
    }
  }
}

// ---------- 粒子：飘落的花瓣 / 叶子 / 雪，夏天的萤火虫 ----------
enum PType : uint8_t { P_PETAL, P_LEAF, P_SNOW, P_FIREFLY };
enum PState : uint8_t { P_FREE, P_FALLING, P_LANDED };
struct Particle {
  float x, y, vx, vy, phase;
  C3 c; uint8_t size, type, state;
  int16_t life;
};
#define PMAX 220
Particle parts[PMAX];

Particle *allocParticle() {
  for (int i = 0; i < PMAX; i++) if (parts[i].state == P_FREE) return &parts[i];
  return nullptr;
}

void spawnFall(float x, float y, uint8_t type, C3 c, bool burst) {
  Particle *p = allocParticle();
  if (!p) return;
  p->x = x; p->y = y;
  p->vx = burst ? rnd(-1.2f, 1.2f) : rnd(-0.2f, 0.2f);
  p->vy = burst ? rnd(-0.6f, 0.3f) : rnd(0.1f, 0.4f);
  p->phase = rnd(0, 6.28f);
  p->c = c; p->type = type; p->state = P_FALLING; p->life = 0;
  p->size = type == P_SNOW ? (esp_random() & 1) : (type == P_LEAF ? 2 : 1);
}

void spawnFirefly() {
  Particle *p = allocParticle();
  if (!p || decorN == 0) return;
  const Decor &d = decor[esp_random() % decorN];
  p->x = d.x; p->y = d.y;
  p->vx = rnd(-0.3f, 0.3f); p->vy = rnd(-0.3f, 0.3f);
  p->phase = rnd(0, 6.28f);
  p->c = { 220, 255, 120 }; p->type = P_FIREFLY; p->state = P_FALLING; p->size = 1;
}

void clearParticles() { for (int i = 0; i < PMAX; i++) parts[i].state = P_FREE; }

uint8_t fallType() { return season == SPRING ? P_PETAL : (season == WINTER ? P_SNOW : P_LEAF); }

// ---------- 彩蛋：冬天的雪球 ----------
struct { float x, vx, r, ang; } ball;
const float BALL_RMAX = VW * 0.12f;

void resetBall() { ball.x = VW * 0.2f; ball.vx = 0; ball.r = 3; ball.ang = 0; }

void updateBall(float tilt, float f) {
  ball.vx += tilt * BALL_GAIN * f;
  ball.vx *= 1 - 0.03f * f;  // 滚动摩擦
  if (tilt == 0 && fabsf(ball.vx) < 0.05f) ball.vx = 0;
  float dx = ball.vx * f;
  ball.x += dx;
  if (ball.x - ball.r < 0)   { ball.x = ball.r;      ball.vx = -ball.vx * 0.35f; }
  if (ball.x + ball.r > VW)  { ball.x = VW - ball.r; ball.vx = -ball.vx * 0.35f; }
  ball.r = min(BALL_RMAX, ball.r + fabsf(dx) * 0.012f);  // 越滚越大
  ball.ang += dx / ball.r;
  // 滚过地上的积雪会把雪粘起来
  for (int i = 0; i < PMAX; i++) {
    Particle &p = parts[i];
    if (p.state == P_LANDED && p.type == P_SNOW && fabsf(p.x - ball.x) < ball.r) {
      p.state = P_FREE;
      ball.r = min(BALL_RMAX, ball.r + 0.08f);
    }
  }
}

void drawBall() {
  int r = (int)(ball.r + 0.5f);
  int cx = ball.x, cy = GROUND - r;
  canvas.fillCircle(cx, cy, r, rgb(150, 165, 195));
  canvas.fillCircle(cx - r * 0.15f, cy - r * 0.15f, max(1, (int)(r * 0.85f)), rgb(240, 245, 255));
  if (r >= 5) {  // 滚动的纹路
    int dr = max(1, r / 7);
    for (int k = 0; k < 2; k++) {
      float a = ball.ang + k * PI;
      canvas.fillCircle(cx + cosf(a) * r * 0.5f, cy + sinf(a) * r * 0.5f, dr, rgb(185, 195, 220));
    }
  }
}

// ---------- 每帧更新 ----------
void updateDecor(uint32_t now, float f, float shake, bool shaking) {
  float p = shaking ? (shake - SHAKE_THRESHOLD) * 0.08f * f : 0;
  uint8_t type = fallType();
  for (int i = 0; i < decorN; i++) {
    Decor &d = decor[i];
    if (d.on) {
      if (d.scale < 1) d.scale = min(1.0f, d.scale + 0.03f * f);
      if (p > 0 && d.scale > 0.5f && rnd(0, 1) < p) {  // 摇掉
        d.on = false;
        d.regrowAt = now + 4000 + (esp_random() % 5000);
        int n = 1 + d.r / 4;
        if (n > 4) n = 4;
        for (int k = 0; k < n; k++)
          spawnFall(d.x + rnd(-d.r, d.r), d.y + rnd(-d.r, d.r), type, d.c, true);
      }
    } else {
      if (shaking && d.regrowAt < now + 2000) d.regrowAt = now + 2000 + (esp_random() % 4000);
      if (!shaking && now > d.regrowAt) { d.on = true; d.scale = 0; }  // 慢慢长回来
    }
  }
}

void ambientSpawn(uint32_t now) {
  static uint32_t nextAt = 0;
  if (season == SUMMER) {
    int n = 0;
    for (int i = 0; i < PMAX; i++) if (parts[i].state != P_FREE && parts[i].type == P_FIREFLY) n++;
    if (n < 5) spawnFirefly();
    return;
  }
  if (now < nextAt) return;
  if (season == WINTER) {
    spawnFall(rnd(0, VW), -2, P_SNOW, { 220, 230, 255 }, false);
    nextAt = now + 120 + esp_random() % 150;
    return;
  }
  if (decorN > 0) {
    const Decor &d = decor[esp_random() % decorN];
    if (d.on && d.scale >= 1) spawnFall(d.x + rnd(-d.r, d.r), d.y, fallType(), d.c, false);
  }
  nextAt = now + (season == SPRING ? 300 + esp_random() % 300 : 500 + esp_random() % 500);
}

void updateDrawParticles(uint32_t now, float f, int dtms, float tilt) {
  float wind = tilt * WIND_GAIN;
  for (int i = 0; i < PMAX; i++) {
    Particle &p = parts[i];
    if (p.state == P_FREE) continue;

    if (p.type == P_FIREFLY) {
      p.vx = constrain(p.vx + rnd(-0.05f, 0.05f) * f + wind * 0.01f, -0.5f, 0.5f);
      p.vy = constrain(p.vy + rnd(-0.05f, 0.05f) * f, -0.5f, 0.5f);
      p.x += p.vx * f; p.y += p.vy * f;
      if (p.x < 8 || p.x > VW - 8) p.vx = -p.vx;
      if (p.y < 10 || p.y > GROUND - 10) p.vy = -p.vy;
      p.x = constrain(p.x, 8.0f, VW - 8.0f); p.y = constrain(p.y, 10.0f, GROUND - 10.0f);
      float k = (sinf(now * 0.004f + p.phase) + 1) * 0.5f;
      if (k > 0.3f) canvas.fillCircle(p.x, p.y, k > 0.75f ? 1 : 0, rgbk(p.c.r, p.c.g, p.c.b, k));
      continue;
    }

    float k = 1;
    if (p.state == P_FALLING) {
      float term = p.type == P_PETAL ? 0.45f : (p.type == P_LEAF ? 0.8f : 0.6f);
      float sway = sinf(now * 0.003f + p.phase) * (p.type == P_SNOW ? 0.25f : 0.6f);
      p.vx += (wind + sway - p.vx) * 0.06f * f;
      p.vy += (term - p.vy) * 0.05f * f;
      p.x += p.vx * f;
      p.y += p.vy * f;
      if (p.x < -8 || p.x > VW + 8) { p.state = P_FREE; continue; }
      if (p.y >= GROUND) { p.y = GROUND; p.state = P_LANDED; p.life = p.type == P_SNOW ? 4000 : 3000; }
    } else {
      p.life -= dtms;
      if (p.life <= 0) { p.state = P_FREE; continue; }
      k = min(1.0f, p.life / 1500.0f) * 0.8f;  // 落地后慢慢淡出
    }

    uint16_t col = rgbk(p.c.r, p.c.g, p.c.b, k);
    int x = p.x, y = p.y;
    switch (p.type) {
      case P_PETAL: canvas.fillCircle(x, y, 1, col); break;
      case P_LEAF: {
        int s = p.state == P_FALLING ? (int)(sinf(now * 0.006f + p.phase) * 2) : 0;
        canvas.fillTriangle(x - 2, y, x + 2, y + s, x, y - 2, col);
        break;
      }
      case P_SNOW:
        if (p.size) canvas.fillCircle(x, y, 1, col); else canvas.drawPixel(x, y, col);
        break;
    }
  }
}

void drawTree(uint32_t now, float jitter) {
  C3 b = BARK[season];
  uint16_t bark = rgb(b.r, b.g, b.b);
  for (int i = 0; i < segN; i++) {
    const Seg &s = segs[i];
    thickLine(s.x0, s.y0, s.x1, s.y1, s.w0, s.w1, bark);
  }
  for (int i = 0; i < decorN; i++) {
    const Decor &d = decor[i];
    if (!d.on || d.scale <= 0) continue;
    float r = d.r * d.scale;
    if (r < 0.6f) continue;
    int ox = jitter > 0 ? (int)lroundf(sinf(now * 0.04f + i * 1.7f) * jitter) : 0;  // 摇晃时抖动
    if (d.shape == 1) {
      int w = max(3, (int)(r * 2.8f)), h = max(2, (int)(r * 1.1f));
      canvas.fillRoundRect(d.x - w / 2 + ox, d.y - h + 1, w, h, h / 2, d.col);
    } else {
      canvas.fillCircle(d.x + ox, d.y, (int)(r + 0.5f), d.col);
    }
  }
}

void pushFrame() {
  uint16_t *buf = canvas.getBuffer();
#if MIRROR_X
  for (int y = 0; y < VW; y++) {
    uint16_t *row = buf + y * VW;
    for (int a = 0, b = VW - 1; a < b; a++, b--) { uint16_t t = row[a]; row[a] = row[b]; row[b] = t; }
  }
#endif
#if MIRROR_Y
  for (int a = 0, b = VW - 1; a < b; a++, b--) {
    uint16_t *ra = buf + a * VW, *rb = buf + b * VW;
    for (int x = 0; x < VW; x++) { uint16_t t = ra[x]; ra[x] = rb[x]; rb[x] = t; }
  }
#endif
  tft.drawRGBBitmap(VIEW_X0, VIEW_Y0, buf, VW, VW);
}

void nextSeason() {
  season = (season + 1) % 4;
  buildDecor();
  clearParticles();
  resetBall();
  Serial.printf("Season -> %s\n", seasonName[season]);
}

// ---------- MPU6050：双击 / 摇晃 / 倾斜（独立任务，500Hz） ----------
#define MPU_ADDR 0x68

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(val);
  Wire.endTransmission();
}

bool mpuReadAccel(float &ax, float &ay, float &az) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 6) != 6) return false;
  int16_t x = (Wire.read() << 8) | Wire.read();
  int16_t y = (Wire.read() << 8) | Wire.read();
  int16_t z = (Wire.read() << 8) | Wire.read();
  ax = x / 8192.0f; ay = y / 8192.0f; az = z / 8192.0f;  // ±4g
  return true;
}

void imuTask(void *) {
  float fx = 0, fy = 0, fz = 0;  // 快速基线（约 0.2s），去掉重力后剩下的是冲击
  float sx = 0, sy = 0, sz = 0;  // 慢速基线（约 0.5s），即重力方向，用来算倾斜
  float env = 0, peak = 0;
  bool init = false, armed = true;
  uint32_t lastEdge = 0, quietSince = 0, firstTap = 0, secondTap = 0;
#if DEBUG_IMU
  uint32_t lastPrint = 0;
#endif
  int tapCount = 0;
  const uint32_t startMs = millis();

  for (;;) {
    float ax, ay, az;
    if (mpuReadAccel(ax, ay, az)) {
      if (!init) { fx = sx = ax; fy = sy = ay; fz = sz = az; init = true; }
      float dx = ax - fx, dy = ay - fy, dz = az - fz;
      float dyn = sqrtf(dx * dx + dy * dy + dz * dz);
      fx += dx * 0.01f; fy += dy * 0.01f; fz += dz * 0.01f;
      sx += (ax - sx) * 0.004f; sy += (ay - sy) * 0.004f; sz += (az - sz) * 0.004f;
      env += (dyn - env) * 0.005f;  // 摇晃是持续的冲击，敲击只是一瞬间
      if (dyn > peak) peak = dyn;

      if (g_calibReq) {  // 把当前姿态记为"水平"
        g_refX = sx; g_refY = sy; g_refZ = sz;
        g_calibReq = false;
        g_calibDone = true;
      }
      // 把当前重力和水平基准都投影到垂直于转轴的平面上，求两者夹角
      float c[3] = { sx, sy, sz }, r[3] = { g_refX, g_refY, g_refZ };
      c[TILT_AXIS] = 0; r[TILT_AXIS] = 0;
      const int i1 = (TILT_AXIS + 1) % 3, i2 = (TILT_AXIS + 2) % 3;
      float cross = r[i1] * c[i2] - r[i2] * c[i1];
      float dot = r[i1] * c[i1] + r[i2] * c[i2];
      float t = (fabsf(cross) + fabsf(dot)) > 0.1f ? -sinf(atan2f(cross, dot)) : 0;  // 向右为正
      if (TILT_INVERT) t = -t;
      g_tilt = fabsf(t) < TILT_DEADZONE ? 0 : t - copysignf(TILT_DEADZONE, t);
      g_shake = env;
      g_gx = sx; g_gy = sy; g_gz = sz;
      bool shaking = env > SHAKE_THRESHOLD;

      uint32_t now = millis();
      if (now - startMs > 1500) {
        if (armed && dyn > TAP_THRESHOLD) {  // 一次敲击的上升沿
          armed = false;
          lastEdge = now;
          if (shaking) tapCount = 0;
          else if (tapCount == 0) { tapCount = 1; firstTap = now; }
          else if (tapCount == 1) {
            uint32_t gap = now - firstTap;
            if (gap > DOUBLE_TAP_MAX) firstTap = now;
            else if (gap >= DOUBLE_TAP_MIN) { tapCount = 2; secondTap = now; }
          } else tapCount = 0;  // 连续第三下：多半是在晃，取消
        }
        if (!armed) {  // 等震动平息后再接收下一次敲击
          if (dyn < TAP_THRESHOLD * 0.5f) {
            if (quietSince == 0) quietSince = now;
            if (now - quietSince > 30 && now - lastEdge > 60) { armed = true; quietSince = 0; }
          } else quietSince = 0;
        }
        if (tapCount == 1 && now - firstTap > DOUBLE_TAP_MAX) tapCount = 0;
        if (tapCount == 2 && now - secondTap > 200) {  // 双击后安静 200ms 才算数
          if (!shaking) { g_doubleTap = true; Serial.println("DOUBLE TAP"); }
          tapCount = 0;
        }
      }
#if DEBUG_IMU
      if (now - lastPrint > 100) {
        lastPrint = now;
        Serial.printf("peak=%.2fg shake=%.2fg tilt=%+.2f\n", peak, env, (float)g_tilt);
        peak = 0;
      }
#endif
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

bool mpuBegin() {
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;
  mpuWrite(0x6B, 0x00);  // 唤醒
  delay(50);
  mpuWrite(0x1A, 0x00);  // 关闭低通，保留敲击的高频分量
  mpuWrite(0x1C, 0x08);  // 加速度 ±4g
  mpuWrite(0x19, 0x00);
  return true;
}

// ---------- 串口调试（没接陀螺仪也能测） ----------
// n=下一季  s=模拟摇晃  a=向左倾  d=向右倾  x=放平/恢复传感器
uint32_t simShakeUntil = 0;
bool simTiltOn = false;
float simTilt = 0;
bool imuPrint = false;

void handleSerial(uint32_t now) {
  while (Serial.available()) {
    switch (Serial.read()) {
      case 'n': g_doubleTap = true; break;
      case 's': simShakeUntil = now + 1500; break;
      case 'a': simTiltOn = true; simTilt = -0.4f; break;
      case 'd': simTiltOn = true; simTilt = 0.4f; break;
      case 'x': simTiltOn = false; break;
      case 'i': imuPrint = !imuPrint; break;
      case 'c': g_calibReq = true; break;
    }
  }
  if (g_calibDone) {
    g_calibDone = false;
    Preferences pref;
    pref.begin("tree", false);
    pref.putFloat("rx", g_refX); pref.putFloat("ry", g_refY); pref.putFloat("rz", g_refZ);
    pref.end();
    Serial.printf("CALIB saved: level = (%+.3f %+.3f %+.3f)\n", (float)g_refX, (float)g_refY, (float)g_refZ);
  }
  static uint32_t lastPrint = 0;
  if (imuPrint && now - lastPrint >= 200) {
    lastPrint = now;
    float gx = g_gx, gy = g_gy, gz = g_gz;
    float n = sqrtf(gx * gx + gy * gy + gz * gz);
    Serial.printf("IMU ok=%d g=(%+.3f %+.3f %+.3f) |g|=%.3f angX=%+.1f angY=%+.1f angZ=%+.1f tilt=%+.3f shake=%.3f\n",
                  (int)g_imuOk, gx, gy, gz, n,
                  degrees(asinf(constrain(gx / n, -1.f, 1.f))), degrees(asinf(constrain(gy / n, -1.f, 1.f))),
                  degrees(asinf(constrain(gz / n, -1.f, 1.f))), (float)g_tilt, (float)g_shake);
  }
}

// ---------- 主程序 ----------
void setup() {
  Serial.begin(115200);
  pinMode(PIN_BL, OUTPUT);
  digitalWrite(PIN_BL, HIGH);

  SPI.begin(PIN_SCLK, -1, PIN_MOSI, PIN_CS);
  tft.init(240, 240);
  tft.setSPISpeed(40000000);
  tft.setRotation(SCREEN_ROT);
  tft.fillScreen(ST77XX_BLACK);

  if (!canvas.getBuffer()) {
    tft.setTextColor(ST77XX_RED); tft.setCursor(10, 10); tft.print("canvas alloc failed");
    while (true) delay(1000);
  }

  buildTree();
  buildDecor();
  resetBall();

  {
    Preferences pref;
    pref.begin("tree", true);
    if (pref.isKey("rx")) {
      g_refX = pref.getFloat("rx"); g_refY = pref.getFloat("ry"); g_refZ = pref.getFloat("rz");
    }
    pref.end();
    Serial.printf("Level ref = (%+.3f %+.3f %+.3f)\n", (float)g_refX, (float)g_refY, (float)g_refZ);
  }

  if (mpuBegin()) {
    g_imuOk = true;
    xTaskCreatePinnedToCore(imuTask, "imu", 4096, nullptr, 2, nullptr, 0);
    Serial.println("MPU6050 OK");
  } else {
    Serial.println("MPU6050 not found! check SDA=IO4 SCL=IO5");
  }
}

void loop() {
  static uint32_t last = millis();
  uint32_t now = millis();
  if (now - last < 20) { delay(20 - (now - last)); now = millis(); }  // 约 50 帧/秒
  int dtms = now - last;
  last = now;
  float f = min(dtms / 16.67f, 3.0f);  // 以 60 帧为基准的步长

  handleSerial(now);
  if (g_doubleTap) { g_doubleTap = false; nextSeason(); }

  float tilt = simTiltOn ? simTilt : g_tilt;
  float shake = now < simShakeUntil ? 0.8f : g_shake;
  bool shaking = shake > SHAKE_THRESHOLD;

  updateDecor(now, f, shake, shaking);
  if (!shaking) ambientSpawn(now);
  if (season == WINTER) updateBall(tilt, f);

  canvas.fillScreen(ST77XX_BLACK);
  float jitter = shaking ? min(2.5f, (shake - SHAKE_THRESHOLD) * 6) : 0;
  drawTree(now, jitter);
  if (season == WINTER) drawBall();
  updateDrawParticles(now, f, dtms, tilt);
#if SHOW_FRAME
  canvas.drawRect(0, 0, VW, VW, rgb(80, 80, 80));
#endif
  pushFrame();
}
