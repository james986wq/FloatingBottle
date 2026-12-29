#include <M5Unified.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

// FloatingBottle - sand and water toy for M5StickS3.
// Two modes, switched with button A:
//   WATER (default): "Liquid Wave Paperweight".
//     A sealed, full container: dyed water on the bottom, clear mineral oil on
//     top, and a buoyant ship that rides the interface between them.  The water
//     and oil move as two layers, so the waves are slow and tall.  The ship
//     rights itself and stays upright against gravity.
//   SAND: dry sand grains with falling and diagonal sliding, piled in a dune.
// Both modes react to device tilt (accelerometer + gyroscope).
// Button B hides or shows the ship (water mode only).

// ---------------------------------------------------------------------------
// Basic constants and helpers
// ---------------------------------------------------------------------------
static constexpr int W = 240;
static constexpr int H = 135;
static constexpr uint32_t STEP_MS = 28;   // simulation step period
static constexpr uint32_t IMU_MS = 8;     // IMU read period
static constexpr float DEG2RAD = 0.017453292519943295f;
static constexpr float WATER_FRAC = 0.56f;  // water area / screen area
static constexpr float SAND_FRAC = 0.56f;   // sand area / screen area

static inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
static inline int clampi(int v, int lo, int hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
static inline uint16_t rgb565(int r, int g, int b) {
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
static inline uint32_t hash3(uint32_t x, uint32_t y, uint32_t seed) {
  uint32_t h = x * 374761393u + y * 668265263u + seed * 2147483647u;
  h = (h ^ (h >> 13)) * 1274126177u;
  h ^= h >> 16;
  return h;
}
static inline uint16_t lerp565(uint16_t a, uint16_t b, float t) {
  int ar = (a >> 11) & 31, ag = (a >> 5) & 63, ab = a & 31;
  int br = (b >> 11) & 31, bg = (b >> 5) & 63, bb = b & 31;
  int r = clampi(ar + (int)lroundf((br - ar) * t), 0, 31);
  int g = clampi(ag + (int)lroundf((bg - ag) * t), 0, 63);
  int bl = clampi(ab + (int)lroundf((bb - ab) * t), 0, 31);
  return (uint16_t)((r << 11) | (g << 5) | bl);
}

static uint16_t frameBuf[W * H];
static uint32_t rngState = 0xA341316Cu;

static uint32_t random32() {
  rngState ^= rngState << 13;
  rngState ^= rngState >> 17;
  rngState ^= rngState << 5;
  return rngState;
}

static bool sandMode = false;   // start in WATER mode
static bool boatOn = true;
static uint32_t lastStep = 0;

// ---------------------------------------------------------------------------
// Gravity from IMU: accelerometer + gyroscope fusion (screen space)
// Screen coordinates: x right, y down.  M5StickS3 device axes: +X portrait
// bottom, +Y portrait right, +Z out of screen.  M5GFX rotation 1 turns the
// portrait picture 90 degrees counter-clockwise on the glass, so the logical
// screen right edge is +X and the logical screen bottom is -Y.  With the
// rotation-1 picture upright the device reads ay = +1, which is screen-down.
// So the gravity pull on the screen is (-ax, +ay), and the gyro z rate
// (counter-clockwise toward the viewer) turns the gravity vector.
// ---------------------------------------------------------------------------
static float gravX = 0.0f, gravY = 1.0f;
static bool gravReady = false;
static uint32_t lastImuMs = 0;

static const int8_t DIRX[8] = {1, 1, 0, -1, -1, -1, 0, 1};
static const int8_t DIRY[8] = {0, 1, 1, 1, 0, -1, -1, -1};
static int sandDir = 2;   // (0,1) = down

static void updateSandDir() {
  float mag = sqrtf(gravX * gravX + gravY * gravY);
  if (mag < 0.20f) return;   // too little in-plane gravity: keep the last direction
  float nx = gravX / mag, ny = gravY / mag;
  // Diagonal directions are stored as (1,1) style vectors: scale them to unit
  // length so all eight candidates are compared as angles.
  static const float diag = 0.70710678f;
  float bestD = -2.0f;
  int bestK = sandDir;
  for (int k = 0; k < 8; ++k) {
    float d = (nx * DIRX[k] + ny * DIRY[k]) * ((DIRX[k] != 0 && DIRY[k] != 0) ? diag : 1.0f);
    if (d > bestD) { bestD = d; bestK = k; }
  }
  if (bestK != sandDir) {
    float curD = (nx * DIRX[sandDir] + ny * DIRY[sandDir]) *
                 ((DIRX[sandDir] != 0 && DIRY[sandDir] != 0) ? diag : 1.0f);
    if (bestD - curD > 0.09f) sandDir = bestK;   // hysteresis: ~28 degrees
  }
}

static void updateGravity(uint32_t now) {
  if (now - lastImuMs < IMU_MS) return;
  float dt = (now - lastImuMs) * 0.001f;
  lastImuMs = now;
  if (dt > 0.05f) dt = 0.05f;
  if (dt < 0.001f) dt = 0.001f;

  float ax, ay, az, gx, gy, gz;
  if (!M5.Imu.getAccel(&ax, &ay, &az)) return;
  bool okG = M5.Imu.getGyro(&gx, &gy, &gz);
  if (!isfinite(ax) || !isfinite(ay) || !isfinite(az)) return;
  float amag = sqrtf(ax * ax + ay * ay + az * az);
  if (amag < 0.05f || amag > 4.0f) return;

  // In-plane gravity target from the accelerometer.  When the screen faces
  // up (device lying flat) the in-plane pull is small: fade it out and use a
  // gentle downward pull instead.
  float flatW = clampf((fabsf(az) - 0.60f) / 0.32f, 0.0f, 1.0f);
  float tx = -ax * (1.0f - 0.75f * flatW);
  float ty =  ay * (1.0f - 0.75f * flatW) + 0.5f * flatW;

  if (!gravReady) {
    gravX = tx;
    gravY = ty;
    gravReady = true;
    updateSandDir();
    return;
  }

  // Turn the old gravity vector with the gyro, then correct it toward the
  // accelerometer target (slow filter: separates tilted gravity from shaking).
  float px = gravX, py = gravY;
  if (okG && isfinite(gz)) {
    float phi = clampf(gz * DEG2RAD * dt, -0.5f, 0.5f);
    float c = cosf(phi), s = sinf(phi);
    px = c * gravX - s * gravY;
    py = s * gravX + c * gravY;
  }
  float alpha = 1.0f - expf(-dt / 0.09f);
  gravX = px + (tx - px) * alpha;
  gravY = py + (ty - py) * alpha;
  float gm = sqrtf(gravX * gravX + gravY * gravY);
  if (!isfinite(gm) || gm > 4.0f) {
    gravX = tx;
    gravY = ty;
  }
  updateSandDir();
}

// ---------------------------------------------------------------------------
// SAND MODE: dry sand cellular automaton on a 240 x 135 grid (1 px cells)
// Cell byte: bits 0..1 = type (0 empty, 1 sand), bit 2 = moved flag,
// bits 3..4 = grain shade (0..3).
// ---------------------------------------------------------------------------
static uint8_t world[H * W];
static constexpr uint8_t EMPTY = 0;
static constexpr uint8_t SAND = 1;
static constexpr uint8_t TYPE_MASK = 0x03;
static constexpr uint8_t MOVED_BIT = 0x04;
static constexpr int SAND_FALL_STEPS = 3;
static uint16_t sandLut[4][4];   // [depth behind 0..3][shade]

static void buildSandPalette() {
  static const int tones[4][3] = {
      {232, 202, 144}, {221, 187, 126}, {209, 172, 108}, {197, 158, 94}};
  static const float mult[4] = {1.12f, 1.0f, 0.86f, 0.72f};
  for (int d = 0; d < 4; ++d) {
    for (int sh = 0; sh < 4; ++sh) {
      int r = clampi((int)lroundf(tones[sh][0] * mult[d]), 0, 255);
      int g = clampi((int)lroundf(tones[sh][1] * mult[d]), 0, 255);
      int b = clampi((int)lroundf(tones[sh][2] * mult[d]), 0, 255);
      sandLut[d][sh] = rgb565(r, g, b);
    }
  }
}

static inline bool inBounds(int x, int y) {
  return (unsigned)x < (unsigned)W && (unsigned)y < (unsigned)H;
}
static inline bool isEmpty(int x, int y) {
  return inBounds(x, y) && (world[y * W + x] & TYPE_MASK) == EMPTY;
}
static inline void moveCell(int x1, int y1, int x2, int y2) {
  uint8_t c = world[y1 * W + x1];
  world[y1 * W + x1] = EMPTY;
  world[y2 * W + x2] = (uint8_t)((c & ~MOVED_BIT) | MOVED_BIT);
}

static bool fallAlong(int x, int y, int dx, int dy, int maxDist) {
  int best = 0;
  for (int s = 1; s <= maxDist; ++s) {
    int nx = x + dx * s, ny = y + dy * s;
    if (!isEmpty(nx, ny)) break;
    best = s;
  }
  if (best == 0) return false;
  moveCell(x, y, x + dx * best, y + dy * best);
  return true;
}

static bool updateSandParticle(int x, int y, int gdx, int gdy, bool yDom) {
  if (fallAlong(x, y, gdx, gdy, SAND_FALL_STEPS)) return true;
  int first = (random32() & 1) ? -1 : 1;
  if (gdx == 0) {
    for (int i = 0; i < 2; ++i) {
      int sx = (i == 0) ? first : -first;
      if (isEmpty(x + sx, y + gdy)) {
        moveCell(x, y, x + sx, y + gdy);
        return true;
      }
    }
  } else if (gdy == 0) {
    for (int i = 0; i < 2; ++i) {
      int sy = (i == 0) ? first : -first;
      if (isEmpty(x + gdx, y + sy)) {
        moveCell(x, y, x + gdx, y + sy);
        return true;
      }
    }
  } else if (yDom) {
    if (isEmpty(x, y + gdy)) { moveCell(x, y, x, y + gdy); return true; }
    if (isEmpty(x + gdx, y)) { moveCell(x, y, x + gdx, y); return true; }
  } else {
    if (isEmpty(x + gdx, y)) { moveCell(x, y, x + gdx, y); return true; }
    if (isEmpty(x, y + gdy)) { moveCell(x, y, x, y + gdy); return true; }
  }
  return false;
}

static int stepSand() {
  const int gdx = DIRX[sandDir], gdy = DIRY[sandDir];
  const bool yDom = fabsf(gravY) >= fabsf(gravX);
  for (int i = 0; i < W * H; ++i) world[i] &= (uint8_t)~MOVED_BIT;
  const int yBegin = (gdy > 0) ? H - 1 : 0;
  const int yEnd = (gdy > 0) ? -1 : H;
  const int yStep = (gdy > 0) ? -1 : 1;
  const int xBegin = (gdx > 0) ? W - 1 : 0;
  const int xEnd = (gdx > 0) ? -1 : W;
  const int xStep = (gdx > 0) ? -1 : 1;
  int moved = 0;
  for (int y = yBegin; y != yEnd; y += yStep) {
    const int row = y * W;
    for (int x = xBegin; x != xEnd; x += xStep) {
      uint8_t c = world[row + x];
      uint8_t t = c & TYPE_MASK;
      if (t != SAND || (c & MOVED_BIT)) continue;
      if (updateSandParticle(x, y, gdx, gdy, yDom)) ++moved;
    }
  }
  return moved;
}

// Seed a dune laid out along the current gravity direction, covering SAND_FRAC
// of the screen.  Gravity-aligned so the sand starts at rest on any tilt.
static void seedSand() {
  memset(world, 0, sizeof(world));
  const int gdx = DIRX[sandDir], gdy = DIRY[sandDir];
  const int target = (int)(W * H * SAND_FRAC);
  const float vMax = (gdx > 0 ? (float)gdx * (W - 1) : 0.0f) + (gdy > 0 ? (float)gdy * (H - 1) : 0.0f);
  const float vRange = fabsf((float)gdx) * (W - 1) + fabsf((float)gdy) * (H - 1);
  const float uCenter = -gdy * (W - 1) * 0.5f + gdx * (H - 1) * 0.5f;
  const float uHalf = fabsf((float)gdy) * (W - 1) * 0.5f + fabsf((float)gdx) * (H - 1) * 0.5f;
  const float scale = vRange / 135.0f;
  const int uSpan = (int)(2.0f * uHalf) + 2;
  static float prof[800];
  for (int k = 0; k < uSpan && k < 800; ++k) {
    float uu = -uHalf + k;
    float ss = uu / uHalf;
    float a = fabsf(ss);
    float bulge = (a >= 1.0f) ? 0.0f : 26.0f * scale * powf(fmaxf(0.0f, 1.0f - ss * ss), 0.85f);
    float wob = 0.0f;
    if (a > 0.02f && a < 0.95f) {
      wob = (1.6f * sinf(ss * 7.0f + 0.5f) + 0.9f * sinf(ss * 17.0f + 1.7f)) * scale;
    }
    prof[k] = bulge + wob;
  }
  // Binary search the fill depth so the dune holds exactly the target volume.
  float lo = 0.0f, hi = vRange;
  for (int it = 0; it < 22; ++it) {
    float mid = 0.5f * (lo + hi);
    int cnt = 0;
    for (int y = 0; y < H; ++y) {
      for (int x = 0; x < W; ++x) {
        int k = (int)(-gdy * x + gdx * y - uCenter + uHalf);
        k = clampi(k, 0, uSpan - 1);
        float depth = vMax - (float)(gdx * x + gdy * y);
        if (depth < mid + prof[k]) ++cnt;
      }
    }
    if (cnt < target) lo = mid; else hi = mid;
  }
  const float base = 0.5f * (lo + hi);
  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {
      int k = (int)(-gdy * x + gdx * y - uCenter + uHalf);
      k = clampi(k, 0, uSpan - 1);
      float depth = vMax - (float)(gdx * x + gdy * y);
      if (depth < base + prof[k]) {
        world[y * W + x] = (uint8_t)(SAND | ((random32() & 3) << 3));
      }
    }
  }
}

static void renderSand() {
  const int bx = -DIRX[sandDir], by = -DIRY[sandDir];
  for (int y = 0; y < H; ++y) {
    uint16_t* row = frameBuf + y * W;
    for (int x = 0; x < W; ++x) {
      uint8_t c = world[y * W + x];
      if ((c & TYPE_MASK) == EMPTY) {
        row[x] = 0x0000;
        continue;
      }
      int d = 0;
      while (d < 3) {
        int nx = x + bx * (d + 1), ny = y + by * (d + 1);
        if (!inBounds(nx, ny) || (world[ny * W + nx] & TYPE_MASK) == EMPTY) break;
        ++d;
      }
      row[x] = sandLut[d][(c >> 3) & 3];
    }
  }
}

// ---------------------------------------------------------------------------
// WATER MODE: "Liquid Wave Paperweight"
// Two immiscible layers in a sealed, full container: dyed water (dense, on the
// low side of gravity) under clear mineral oil (lighter).  The boundary
// between them (the interface) is simulated as a 1-D wave in the frame of
// gravity, so the surface is always level when the device rests.  Tilt makes
// the water run downhill and push oil uphill; the reduced gravity between the
// two liquids gives tall, slow waves, and oil viscosity damps short ripples.
// The ship floats at the interface: it follows the local wave height, heels
// with the wave slope and rights itself against gravity.
// ---------------------------------------------------------------------------
static constexpr int LN = 36;            // wave columns across the container
static constexpr float K_WAVE = 0.90f;   // wave stiffness
static constexpr float DAMP = 0.982f;    // flow damping
static constexpr float NU = 0.06f;       // interface diffusion (viscosity)
static constexpr float K_BOB = 0.14f, C_BOB = 0.30f;    // ship heave spring
static constexpr float K_HEEL = 0.035f, C_HEEL = 0.20f; // ship roll spring
static constexpr float DRIFT = 0.10f;    // ship drift with the wave flow
static constexpr float AMBIENT = 3.5f;   // slow ambient swell
static constexpr float SHIP_MARGIN = 24.0f;

struct Stop { int pos; int r, g, b; };
static const Stop OIL_STOPS[] = {
    {0, 46, 74, 196}, {3, 38, 62, 176}, {12, 30, 50, 156},
    {30, 22, 38, 132}, {60, 16, 28, 108}, {100, 12, 21, 86}};
static const Stop WATER_STOPS[] = {
    {0, 86, 224, 250}, {2, 34, 178, 244}, {5, 18, 138, 238}, {10, 13, 110, 230},
    {20, 10, 88, 214}, {36, 8, 68, 190}, {60, 7, 52, 164}, {100, 7, 40, 138}};
static uint16_t oilLut[160];
static uint16_t waterLut[160];
static uint16_t foamWhite, foamLight, foamCyan, foamDeep;

static void buildLut(const Stop* stops, int ns, uint16_t* out) {
  for (int i = 0; i < 160; ++i) {
    int r, g, b;
    if (i <= stops[0].pos) {
      r = stops[0].r; g = stops[0].g; b = stops[0].b;
    } else if (i >= stops[ns - 1].pos) {
      r = stops[ns - 1].r; g = stops[ns - 1].g; b = stops[ns - 1].b;
    } else {
      int k = 0;
      while (k < ns - 2 && i > stops[k + 1].pos) ++k;
      const Stop& a = stops[k];
      const Stop& c = stops[k + 1];
      float t = (float)(i - a.pos) / (float)(c.pos - a.pos);
      r = (int)lroundf(a.r + (c.r - a.r) * t);
      g = (int)lroundf(a.g + (c.g - a.g) * t);
      b = (int)lroundf(a.b + (c.b - a.b) * t);
    }
    out[i] = rgb565(r, g, b);
  }
}

static void buildWaterPalette() {
  buildLut(OIL_STOPS, (int)(sizeof(OIL_STOPS) / sizeof(OIL_STOPS[0])), oilLut);
  buildLut(WATER_STOPS, (int)(sizeof(WATER_STOPS) / sizeof(WATER_STOPS[0])), waterLut);
  foamWhite = rgb565(242, 253, 255);
  foamLight = rgb565(170, 244, 253);
  foamCyan = rgb565(62, 230, 248);
  foamDeep = rgb565(0, 198, 240);
}

struct Liquid {
  // Gravity frame: g = gravity direction (down), p = perpendicular (+u).
  float gx, gy, px, py;
  float umin, umax, du;
  float target;             // water area in px^2
  float s[LN];              // interface position (v) per column
  float f[LN - 1];          // flow speed across the faces between columns
  float u[LN], vmin[LN], vmax[LN], len[LN];
  float t;
  // Ship state (in the gravity frame).
  float shipU, shipV, shipVV, heel, heelV;
  float upx, upy, rtx, rty;

  // Clip the line P(t) = ui * p + t * g to the container [0,W] x [0,H].
  bool clipLine(float ui, float& t0, float& t1) const {
    t0 = -1e18f;
    t1 = 1e18f;
    for (int axis = 0; axis < 2; ++axis) {
      float origin = ui * (axis == 0 ? px : py);
      float d = (axis == 0 ? gx : gy);
      float hi = (axis == 0) ? (float)W : (float)H;
      if (fabsf(d) < 1e-9f) {
        if (origin < 0.0f || origin > hi) return false;
      } else {
        float a = (0.0f - origin) / d;
        float b = (hi - origin) / d;
        if (a > b) { float tmp = a; a = b; b = tmp; }
        if (a > t0) t0 = a;
        if (b < t1) t1 = b;
        if (t1 < t0) return false;
      }
    }
    return true;
  }

  void geom() {
    float us[4] = {0.0f, px * W, py * H, px * W + py * H};
    umin = umax = us[0];
    for (int i = 1; i < 4; ++i) {
      if (us[i] < umin) umin = us[i];
      if (us[i] > umax) umax = us[i];
    }
    du = (umax - umin) / LN;
    for (int i = 0; i < LN; ++i) {
      float ui = umin + (i + 0.5f) * du;
      u[i] = ui;
      float t0, t1;
      if (clipLine(ui, t0, t1)) {
        vmin[i] = t0;
        vmax[i] = t1;
        len[i] = fmaxf(0.0f, t1 - t0);
      } else {
        vmin[i] = vmax[i] = 0.0f;
        len[i] = 0.0f;
      }
    }
  }

  float waterW(int i) const { return clampf(vmax[i] - s[i], 0.0f, len[i]); }

  float volume() const {
    float v = 0.0f;
    for (int i = 0; i < LN; ++i) v += waterW(i);
    return v * du;
  }

  // Interface v and slope ds/du at u coordinate uu.
  float sAt(float uu, float* slope) const {
    float d = (uu - umin) / du - 0.5f;
    int i = (int)floorf(d);
    float fr = d - i;
    if (i < 0) { i = 0; fr = 0.0f; }
    else if (i >= LN - 1) { i = LN - 2; fr = 1.0f; }
    float s0 = s[i], s1 = s[i + 1];
    if (slope) *slope = (s1 - s0) / du;
    return s0 + (s1 - s0) * fr;
  }

  // Water area if every interface column is shifted by delta.
  float volAtShift(float delta) const {
    float v = 0.0f;
    for (int i = 0; i < LN; ++i) {
      v += clampf(vmax[i] - clampf(s[i] + delta, vmin[i], vmax[i]), 0.0f, len[i]);
    }
    return v * du;
  }

  // Keep the water area exactly at target (no air, no leaks).
  void fixVolume() {
    float vol = volume();
    if (fabsf(vol - target) < 0.01f) return;
    float lo = vol > target ? 0.0f : -140.0f;
    float hi = vol > target ? 140.0f : 0.0f;
    for (int it = 0; it < 24; ++it) {
      float mid = 0.5f * (lo + hi);
      float vm = volAtShift(mid);
      if (vm > target) lo = mid; else hi = mid;
      if (fabsf(vm - target) < 0.01f) break;
    }
    float delta = 0.5f * (lo + hi);
    for (int i = 0; i < LN; ++i) s[i] = clampf(s[i] + delta, vmin[i], vmax[i]);
  }

  // Water-ness (>0 = water) of a point on the new grid, measured in the old
  // gravity frame (used when gravity turns and the grid rotates).
  float waternessOld(float tt, float uNew, float oldGx, float oldGy, float oldPx, float oldPy,
                     float oldUmin, float oldDu, const float* oldS) const {
    float X = uNew * px + tt * gx;
    float Y = uNew * py + tt * gy;
    float uOld = oldPx * X + oldPy * Y;
    float vOld = oldGx * X + oldGy * Y;
    float d = (uOld - oldUmin) / oldDu - 0.5f;
    int i = (int)floorf(d);
    float fr = d - i;
    if (i < 0) { i = 0; fr = 0.0f; }
    else if (i >= LN - 1) { i = LN - 2; fr = 1.0f; }
    float sOld = oldS[i] + (oldS[i + 1] - oldS[i]) * fr;
    return vOld - sOld;
  }

  // New gravity direction: rotate the grid and carry the water over.
  void setGravity(float ngx, float ngy) {
    float mag = sqrtf(ngx * ngx + ngy * ngy);
    if (mag < 1e-4f) return;
    ngx /= mag;
    ngy /= mag;
    float cosang = ngx * gx + ngy * gy;
    if (cosang > 0.99996f) return;
    float oldGx = gx, oldGy = gy, oldPx = px, oldPy = py, oldUmin = umin, oldDu = du;
    float oldS[LN];
    memcpy(oldS, s, sizeof(s));
    gx = ngx; gy = ngy;
    px = -ngy; py = ngx;
    geom();
    const int M = 32;
    for (int i = 0; i < LN; ++i) {
      float t0 = vmin[i], t1 = vmax[i], ln = len[i];
      if (ln <= 0.0f) { s[i] = t0; continue; }
      float step = ln / (float)M;
      float prevW = waternessOld(t0, u[i], oldGx, oldGy, oldPx, oldPy, oldUmin, oldDu, oldS);
      float L = 0.0f;
      for (int k = 1; k <= M; ++k) {
        float tt = t0 + k * step;
        float w = waternessOld(tt, u[i], oldGx, oldGy, oldPx, oldPy, oldUmin, oldDu, oldS);
        if (prevW > 0.0f) L += (w > 0.0f) ? step : step * prevW / (prevW - w);
        else if (w > 0.0f) L += step * w / (w - prevW);
        prevW = w;
      }
      s[i] = clampf(t1 - clampf(L, 0.0f, ln), vmin[i], vmax[i]);
    }
    for (int i = 0; i < LN - 1; ++i) f[i] *= fmaxf(0.0f, cosang);
    fixVolume();
  }

  void updateAxes() {
    float ch = cosf(heel), sh = sinf(heel);
    upx = sh * px - ch * gx;
    upy = sh * py - ch * gy;
    rtx = -ch * px - sh * gx;
    rty = -ch * py - sh * gy;
  }

  // u range of the free surface (columns that hold both water and oil).
  void chordBounds(float& lo, float& hi) const {
    bool any = false;
    lo = hi = 0.0f;
    for (int i = 0; i < LN; ++i) {
      float w = waterW(i);
      if (w > 2.0f && w < len[i] - 2.0f) {
        if (!any) { lo = u[i]; any = true; }
        hi = u[i];
      }
    }
    if (!any) lo = hi = 0.5f * (umin + umax);
  }

  bool shipFits(float uu) const {
    float slope;
    float sv = sAt(uu, &slope);
    float ax = uu * px + sv * gx;
    float ay = uu * py + sv * gy;
    float ex = fabsf(rtx) * 23.5f + fabsf(upx) * 39.5f;
    float ey = fabsf(rty) * 23.5f + fabsf(upy) * 39.5f;
    return ax - ex >= 1.0f && ax + ex <= (float)W - 2.0f &&
           ay - ey >= 1.0f && ay + ey <= (float)H - 2.0f;
  }

  // Keep the ship on the free surface of the water and fully on the screen.
  void fitShip() {
    float lo, hi;
    chordBounds(lo, hi);
    float ulo, uhi;
    if (hi - lo > 2.0f * SHIP_MARGIN) {
      ulo = lo + SHIP_MARGIN;
      uhi = hi - SHIP_MARGIN;
    } else {
      ulo = uhi = 0.5f * (lo + hi);
    }
    float uu = clampf(shipU, ulo, uhi);
    if (!shipFits(uu)) {
      bool found = false;
      for (int k = 1; k <= 40 && !found; ++k) {
        for (int sgn = -1; sgn <= 1 && !found; sgn += 2) {
          float cand = uu + (float)sgn * (uhi - ulo) * (float)k / 40.0f;
          if (cand >= ulo && cand <= uhi && shipFits(cand)) {
            uu = cand;
            found = true;
          }
        }
      }
      if (!found) uu = 0.5f * (ulo + uhi);
    }
    shipU = uu;
  }

  void init(float igx, float igy) {
    float mag = sqrtf(igx * igx + igy * igy);
    if (mag < 1e-4f) { igx = 0.0f; igy = 1.0f; mag = 1.0f; }
    gx = igx / mag; gy = igy / mag;
    px = -gy; py = gx;
    target = WATER_FRAC * (float)W * (float)H;
    t = 0.0f;
    for (int i = 0; i < LN - 1; ++i) f[i] = 0.0f;
    geom();
    for (int i = 0; i < LN; ++i) s[i] = 0.5f * (vmin[i] + vmax[i]);
    fixVolume();
    float lo, hi;
    chordBounds(lo, hi);
    shipU = 0.5f * (lo + hi);
    float slope;
    shipV = sAt(shipU, &slope);
    shipVV = 0.0f;
    heel = 0.0f;
    heelV = 0.0f;
    updateAxes();
    fitShip();
  }

  void shipStep() {
    float slope;
    sAt(shipU, &slope);
    float d = (shipU - umin) / du - 0.5f;
    int i = clampi((int)floorf(d), 0, LN - 2);
    float fr = clampf(d - (float)i, 0.0f, 1.0f);
    float fv = f[i] * (1.0f - fr) + f[clampi(i + 1, 0, LN - 2)] * fr;
    shipU += DRIFT * fv;
    fitShip();
    float sv = sAt(shipU, &slope);
    float acc = K_BOB * (sv - shipV) - C_BOB * shipVV;
    shipVV += acc;
    shipV += shipVV;
    float targetHeel = clampf(atanf(slope), -0.55f, 0.55f);
    heelV += K_HEEL * (targetHeel - heel) - C_HEEL * heelV;
    heel += heelV;
    updateAxes();
  }

  void step() {
    for (int i = 0; i < LN - 1; ++i) {
      f[i] = clampf((f[i] + K_WAVE * (s[i + 1] - s[i])) * DAMP, -4.0f, 4.0f);
    }
    for (int i = 0; i < LN - 1; ++i) {
      float wi = clampf(vmax[i] - s[i], 0.0f, len[i]);
      float wj = clampf(vmax[i + 1] - s[i + 1], 0.0f, len[i + 1]);
      float capI = fmaxf(0.0f, len[i] - wi);
      float capJ = fmaxf(0.0f, len[i + 1] - wj);
      float q = f[i];
      if (q > 0.0f) q = fminf(q, fminf(wi, capJ));
      else q = -fminf(-q, fminf(wj, capI));
      s[i] = clampf(s[i] + q, vmin[i], vmax[i]);
      s[i + 1] = clampf(s[i + 1] - q, vmin[i + 1], vmax[i + 1]);
      if (fabsf(q) < fabsf(f[i]) - 1e-4f) f[i] = 0.0f;   // hit a wall or a limit
    }
    // Viscosity: diffuse the interface.  Short ripples die out quickly, long
    // rolling waves keep going.
    float ns[LN];
    for (int i = 0; i < LN; ++i) ns[i] = s[i];
    for (int i = 1; i < LN - 1; ++i) ns[i] = s[i] + NU * (s[i - 1] - 2.0f * s[i] + s[i + 1]);
    for (int i = 0; i < LN; ++i) s[i] = clampf(ns[i], vmin[i], vmax[i]);
    fixVolume();
    t += 1.0f;
    if (AMBIENT > 0.0f) {
      float a = AMBIENT * sinf(t * 0.085f);
      f[0] += a;
      f[LN - 2] -= a;
    }
    shipStep();
  }

  // Foam thickness (px) per column: a base band plus a thick white cap on the
  // crests and faces of big waves.
  void foamProfile(float* foam) const {
    float tt = t * 0.05f;
    float meanH = 0.0f;
    for (int i = 0; i < LN; ++i) meanH += -s[i];
    meanH /= (float)LN;
    for (int i = 0; i < LN; ++i) {
      float elev = -s[i] - meanH;
      int il = i > 0 ? i - 1 : 0;
      int ir = i < LN - 1 ? i + 1 : LN - 1;
      float slope = (s[ir] - s[il]) / ((float)(ir - il) * du);
      float ripple = 4.2f + 2.4f * sinf(u[i] * 0.075f + tt * 1.15f) +
                     1.5f * sinf(u[i] * 0.031f - tt * 0.75f + 1.3f);
      float crest = 26.0f * fmaxf(0.0f, elev - 1.0f) / 18.0f;
      float face = 9.0f * fminf(1.0f, fabsf(slope) * 0.85f);
      foam[i] = clampf(ripple + crest + face, 1.5f, 34.0f);
    }
  }
};

static Liquid liq;

// ---------------------------------------------------------------------------
// Ship sprite (46 x 46 pixels, bow to the left, waterline at row 39).
// '.' = transparent.
// ---------------------------------------------------------------------------
static const char* const SHIP_ROWS[46] = {
    "..............................................",
    "........................RRRRRr................",
    "........................RRRRr.................",
    "........................RRRr..................",
    "......................MmRRr...................",
    "......................MmRR....................",
    "......................Mm......................",
    "......................Mm......................",
    "......................MmsSSSSSSSsszz..........",
    "....................zzMmsSSSSSSSSSsszz........",
    "....................zzMmsSSSSSSSSSSsszz.......",
    "...................zzsMmsSSSSSSSSSSSsszz......",
    "..................zzssMmsSSSSSSSSSSSsszz......",
    "..................zzssMmssssssssssssssszz.....",
    ".................zzssSMmsSSSSSSSSSSSSsszz.....",
    "................zzssSSMmsSSSSSSSSSSSSsszz.....",
    "................zzssSSMmsSSSSSSSSSSSSsszz.....",
    "...............zzssSSSMmsSSSSSSSSSSSSsszz.....",
    "..............zzssSSSSMmsssssssssssssszz......",
    "..............zzssSSSSMmsSSSSSSSSSSSsszz......",
    ".............zzssSSSSSMmsSSSSSSSSSSsszz.......",
    "............zzssSSSSSSMmsSSSSSSSSSSsszz.......",
    "............zzssSSSSSSMmsSSSSSSSSSsszz........",
    "...........zzssSSSSSSSMmsSSSSSSSSsszz.........",
    "..........zzssSSSSSSSSMmsSSSSSSsszz...........",
    "..........zzssSSSSSSSSMmMMMMMMMMMMMMMM........",
    ".........zzssSSSSSSSSSMm......................",
    "........zzssSSSSSSSSSSMm.....ooooooooooo......",
    "........zzssSSSSSSSSSSMm.....WWbBWbBWbBw......",
    ".......sssssssssssssssMm.....WWBBWBBWBBw......",
    "......ssssssssssssssssMm.....wwwwwwwwwww......",
    ".....DDDDDDDDDDDDDDDDDMMDDDDDDDDDDDDDDDDD.....",
    "..HDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDD...",
    ".HDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDD..",
    "DGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGGG..",
    "HHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHHH..",
    ".HHHHHHHHHbBHHHHHHbBHHHHHHHHHHHbBHHHHbBHHHH...",
    "..HHHHHHHHbBHHHHHHbBHHHHHHHHHHHbBHHHHbBHHH....",
    "...hhhhhhhhhhhhhhhhhhhhhhhhhhhhhhhhhhhhhh.....",
    "....kkkkkkkkkkkkkkkkkkkkkkkkkkkkkkkkkkkk......",
    "......kkkkkkkkkkkkkkkkkkkkkkkkkkkkkkkk........",
    "........kkkkkkkkkkkkkkkkkkkkkkkkkkkk..........",
    "...........kkkkkkkkkkkkkkkkkkkkkk.............",
    "..............kkkkkkkkkkkkkkk.................",
    ".................kkkkkkkk.....................",
    ".............................................."};

static uint16_t shipColLut[128];

static void buildShipPalette() {
  memset(shipColLut, 0, sizeof(shipColLut));
  shipColLut[(int)'S'] = rgb565(248, 247, 240);  // sail light
  shipColLut[(int)'s'] = rgb565(224, 224, 216);  // sail mid
  shipColLut[(int)'z'] = rgb565(184, 192, 206);  // sail shadow
  shipColLut[(int)'M'] = rgb565(128, 86, 48);    // mast
  shipColLut[(int)'m'] = rgb565(92, 60, 34);     // mast dark
  shipColLut[(int)'R'] = rgb565(232, 76, 58);    // flag
  shipColLut[(int)'r'] = rgb565(172, 46, 36);    // flag dark
  shipColLut[(int)'D'] = rgb565(210, 162, 102);  // deck rail
  shipColLut[(int)'H'] = rgb565(156, 100, 54);   // hull
  shipColLut[(int)'h'] = rgb565(112, 68, 36);    // hull dark
  shipColLut[(int)'k'] = rgb565(84, 54, 32);     // keel
  shipColLut[(int)'G'] = rgb565(242, 202, 98);   // gold stripe
  shipColLut[(int)'W'] = rgb565(238, 232, 216);  // cabin
  shipColLut[(int)'w'] = rgb565(196, 190, 176);  // cabin shade
  shipColLut[(int)'o'] = rgb565(178, 70, 52);    // roof
  shipColLut[(int)'B'] = rgb565(255, 216, 120);  // lit window
  shipColLut[(int)'b'] = rgb565(64, 48, 40);     // window frame
}

static void drawShip(uint32_t seed) {
  const Liquid& L = liq;
  float ax = L.shipU * L.px + L.shipV * L.gx;
  float ay = L.shipU * L.py + L.shipV * L.gy;
  float ex = fabsf(L.rtx) * 24.0f + fabsf(L.upx) * 41.0f;
  float ey = fabsf(L.rty) * 24.0f + fabsf(L.upy) * 41.0f;
  int x0 = clampi((int)floorf(ax - ex), 0, W - 1);
  int x1 = clampi((int)ceilf(ax + ex), 0, W - 1);
  int y0 = clampi((int)floorf(ay - ey), 0, H - 1);
  int y1 = clampi((int)ceilf(ay + ey), 0, H - 1);
  uint16_t tint = rgb565(130, 175, 250);
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      float dx = (float)x - ax, dy = (float)y - ay;
      int sx = (int)floorf(dx * L.rtx + dy * L.rty + 0.5f);
      int sy = (int)floorf(dx * L.upx + dy * L.upy + 0.5f);
      int sc = sx + 23;
      int sr = 39 - sy;
      if ((unsigned)sc >= 46u || (unsigned)sr >= 46u) continue;
      char ch = SHIP_ROWS[sr][sc];
      if (ch == '.') continue;
      uint16_t base = shipColLut[(int)ch];
      float uu = L.px * (float)x + L.py * (float)y;
      float vv = L.gx * (float)x + L.gy * (float)y;
      float sv = L.sAt(uu, nullptr);
      float d = vv - sv;   // > 0: below the waterline (in the water)
      uint32_t hs = hash3((uint32_t)x, (uint32_t)y, seed);
      uint16_t col;
      if (d > 0.0f) {
        uint16_t wcol = waterLut[clampi((int)d + 4, 0, 159)];
        float f = clampf(0.25f + d / 16.0f, 0.0f, 0.88f);
        col = lerp565(base, wcol, f);
        if (d < 2.2f && (hs & 1u) == 0u) col = (hs & 2u) ? foamLight : foamWhite;
      } else if (d > -1.6f && (hs & 3u) == 0u) {
        col = foamLight;
      } else {
        col = lerp565(base, tint, 0.05f);
      }
      frameBuf[y * W + x] = col;
    }
  }
}

static void renderWater() {
  const Liquid& L = liq;
  float foam[LN];
  L.foamProfile(foam);
  const float invDu = 1.0f / L.du;
  const float tt = L.t * 0.05f;
  const uint32_t seed = ((uint32_t)(tt * 57.0f)) & 0xFFFFu;
  static const int8_t jitOil[4] = {-1, 0, 0, 1};
  static const int8_t jitWater[8] = {-2, -1, -1, 0, 0, 1, 1, 2};
  for (int y = 0; y < H; ++y) {
    uint16_t* row = frameBuf + y * W;
    float u = L.py * (float)y;
    float v = L.gy * (float)y;
    for (int x = 0; x < W; ++x) {
      float dcol = (u - L.umin) * invDu - 0.5f;
      int ci = (int)floorf(dcol);
      float fr = dcol - ci;
      if (ci < 0) { ci = 0; fr = 0.0f; }
      else if (ci >= LN - 1) { ci = LN - 2; fr = 1.0f; }
      float sv = L.s[ci] + (L.s[ci + 1] - L.s[ci]) * fr;
      float d = v - sv;
      if (d <= 0.0f) {
        // Oil layer: deep royal blue, slightly lighter near the interface.
        int oi = (int)(-d) + jitOil[hash3((uint32_t)(x >> 1), (uint32_t)(y >> 1), seed >> 2) & 3u];
        row[x] = oilLut[clampi(oi, 0, 159)];
      } else {
        float fv = foam[ci] + (foam[ci + 1] - foam[ci]) * fr;
        if (d < fv) {
          // Foam: white crest highlights over bright cyan.
          float q = d / fv;
          float n = ((hash3((uint32_t)(x >> 1), (uint32_t)(y >> 1), seed >> 1) & 0xFFu) * 0.55f +
                     (hash3((uint32_t)x, (uint32_t)y, seed) & 0xFFu) * 0.45f) * (1.0f / 255.0f);
          float score = (1.0f - q) * 0.80f + (n - 0.5f) * 0.95f + 0.22f;
          row[x] = score > 0.72f ? foamWhite : score > 0.50f ? foamLight
                 : score > 0.27f ? foamCyan : foamDeep;
        } else {
          // Water body: bright blue near the surface, deep blue further down.
          int di = (int)(d - fv) + jitWater[hash3((uint32_t)(x >> 1), (uint32_t)(y >> 2), seed >> 2) & 7u];
          row[x] = waterLut[clampi(di, 0, 159)];
        }
      }
      u += L.px;
      v += L.gx;
    }
  }
  if (boatOn) drawShip(seed);
}

// ---------------------------------------------------------------------------
// Display output and mode switching
// ---------------------------------------------------------------------------
static void drawFrame() {
  if (sandMode) renderSand(); else renderWater();
  M5.Display.pushImage(0, 0, W, H, frameBuf);
}

static void switchMode() {
  sandMode = !sandMode;
  if (sandMode) seedSand();
  else liq.init(gravX, gravY);
  drawFrame();
}

void setup() {
  auto config = M5.config();
  M5.begin(config);
  M5.Display.setRotation(1);
  M5.Display.setBrightness(180);
  M5.Display.setSwapBytes(true);

  rngState ^= (uint32_t)esp_random();
  buildSandPalette();
  buildWaterPalette();
  buildShipPalette();

  // Take a first gravity reading before placing the liquids.
  lastImuMs = millis() - IMU_MS;
  for (int i = 0; i < 20 && !gravReady; ++i) {
    M5.update();
    updateGravity(millis());
    if (!gravReady) delay(5);
  }
  liq.init(gravX, gravY);
  drawFrame();
  lastStep = millis();
}

void loop() {
  M5.update();
  const uint32_t now = millis();
  updateGravity(now);

  if (M5.BtnA.wasPressed()) {
    switchMode();
    lastStep = now;
  }
  if (M5.BtnB.wasPressed() && !sandMode) {
    boatOn = !boatOn;   // hide or show the ship (water mode only)
  }

  if (now - lastStep >= STEP_MS) {
    lastStep = now;
    if (sandMode) {
      if (stepSand() > 0) drawFrame();   // redraw only when grains move
    } else {
      liq.setGravity(gravX, gravY);
      liq.step();
      drawFrame();
    }
  }
}
