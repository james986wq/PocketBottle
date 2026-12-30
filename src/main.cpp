#include <M5Unified.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

// FloatingBottle - sand and water toy for M5StickS3.
// Two modes, switched with button A:
//   WATER (default): "Liquid Wave Paperweight".
//     A sealed, full container: dyed water on the bottom, clear mineral oil on
//     top, and a buoyant ship that rides the interface between them.  The
//     water sloshes like real water in a bottle: fast waves that run up the
//     walls, churn into foam and settle slowly.  The ship floats with
//     buoyancy and drifts with the flow.
//   SAND: dry golden sand, piled in a dune.
// Both modes react to device tilt (accelerometer + gyroscope).
// Button B hides or shows the ship (water mode only).

// ---------------------------------------------------------------------------
// Basic constants and helpers
// ---------------------------------------------------------------------------
static constexpr int W = 240;
static constexpr int H = 135;
static constexpr uint32_t STEP_MS = 16;   // frame period (60 FPS)
static constexpr uint32_t IMU_MS = 8;     // IMU read period
static constexpr float DEG2RAD = 0.017453292519943295f;
static constexpr float WATER_FRAC = 0.39f;  // water area / screen area
static constexpr float SAND_FRAC = 0.56f;   // sand area / screen area

static inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
static inline int clampi(int v, int lo, int hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
static inline uint16_t rgb565(int r, int g, int b) {
  r = clampi(r, 0, 255);
  g = clampi(g, 0, 255);
  b = clampi(b, 0, 255);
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
  int r = ar + (int)lroundf((br - ar) * t);
  int g = ag + (int)lroundf((bg - ag) * t);
  int bl = ab + (int)lroundf((bb - ab) * t);
  r = clampi(r, 0, 31); g = clampi(g, 0, 63); bl = clampi(bl, 0, 31);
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
}

// ---------------------------------------------------------------------------
// Smooth tileable noise (64 x 64 value noise, built once at start-up).
// Used for foam texture, water shimmer and oil shimmer.
// ---------------------------------------------------------------------------
static uint8_t noiseTile[64 * 64];

static inline int tileAt(int ix, int iy) {
  return noiseTile[((iy) & 63) * 64 + ((ix) & 63)];
}

static void buildNoiseTile() {
  uint8_t lat[8 * 8];
  for (int i = 0; i < 64; ++i) lat[i] = (uint8_t)(random32() & 0xFFu);
  for (int y = 0; y < 64; ++y) {
    int gy = y >> 3, fy = y & 7;
    for (int x = 0; x < 64; ++x) {
      int gx = x >> 3, fx = x & 7;
      int a = lat[gy * 8 + gx], b = lat[gy * 8 + ((gx + 1) & 7)];
      int c = lat[((gy + 1) & 7) * 8 + gx], d = lat[((gy + 1) & 7) * 8 + ((gx + 1) & 7)];
      int top = a * (8 - fx) + b * fx;
      int bot = c * (8 - fx) + d * fx;
      noiseTile[y * 64 + x] = (uint8_t)((top * (8 - fy) + bot * fy) >> 6);
    }
  }
}

// ---------------------------------------------------------------------------
// SAND MODE: dry sand is simulated as a frictional (yield-stress) granular
// fluid in the gravity frame.  Sand rests wherever the surface slope is below
// the angle of repose; steeper slopes flow downhill, pick up speed and stop
// again at repose.  This gives quick, smooth avalanches at any tilt angle and
// keeps a natural dune shape.
// ---------------------------------------------------------------------------
static uint8_t grainTex[W * H];
static uint16_t sandLut[8][8][4];   // [depth 0..7][grain shade 0..7][light class]

static void buildGrainTex() {
  for (int i = 0; i < W * H; ++i) grainTex[i] = (uint8_t)(random32() & 0xFFu);
}

static void buildSandPalette() {
  // Golden sand tones, from pale cream grains to darker brown grains.
  static const int tones[8][3] = {
      {247, 220, 160}, {241, 212, 149}, {234, 204, 139}, {227, 196, 129},
      {219, 187, 119}, {211, 178, 109}, {202, 169, 99},  {193, 159, 89}};
  // Darker with depth into the pile.
  static const float dep[8] = {1.00f, 0.955f, 0.91f, 0.875f, 0.84f, 0.81f, 0.78f, 0.75f};
  // Light classes from the surface normal (0 = shaded face .. 3 = lit face).
  static const float cls[4] = {0.74f, 0.86f, 0.98f, 1.10f};
  for (int d = 0; d < 8; ++d) {
    for (int sh = 0; sh < 8; ++sh) {
      for (int c = 0; c < 4; ++c) {
        float m = dep[d] * cls[c];
        sandLut[d][sh][c] = rgb565((int)lroundf(tones[sh][0] * m),
                                   (int)lroundf(tones[sh][1] * m),
                                   (int)lroundf(tones[sh][2] * m));
      }
    }
  }
}

// ---------------------------------------------------------------------------
// WATER MODE: "Liquid Wave Paperweight"
// Dyed water (dense) under clear mineral oil (lighter) in a sealed, full
// container.  The boundary between them (the interface) is a 1-D height field
// in the frame of gravity, so the surface is always level when the device
// rests.  Tilt makes the water run downhill and push oil uphill; the flow is
// a nonlinear shallow-water model: the wave speed follows sqrt(g * depth), so
// crests outrun troughs and the surface steepens like sloshing water, and
// waves reflect at the walls and run up them.  Short ripples die out; big
// sloshes roll on for several seconds.  The ship floats at the interface with
// buoyancy: it is carried by the flow and rolls with the wave slope.
// ---------------------------------------------------------------------------
static constexpr int LN = 120;             // wave columns across the container (fine grid)
static constexpr int SUB_W = 64;           // physics ticks per frame (high-rate, stable)
static constexpr float GW = 1.8f;          // gravity: wave speed = sqrt(GW * depth)
static constexpr float DAMP_W = 0.99945f;  // drag per tick (waves settle in a few seconds)
static constexpr float NU_W = 0.0005f;     // interface diffusion (viscosity) per tick
static constexpr float UMAX_W = 6.0f;      // flow speed cap (cells per frame)
static constexpr float AMBIENT = 0.006f;   // gentle idle swell forcing (cells per frame)
static constexpr float ADV_W = 2.2f;       // nonlinear steepening: crest outruns trough
static constexpr float BRK_SLOPE = 2.4f;   // breaking: front steeper than this dissipates
static constexpr int DROPLETS = 40;        // max spray droplets shed from a breaking lip
static constexpr float SHIP_K = 0.16f;     // ship heave spring (rides the surface)
static constexpr float SHIP_C = 0.72f;     // ship heave damping (nearly critical)
static constexpr float SHIP_FILT = 0.50f;  // smoothing of the surface under the hull
static constexpr float SHIP_GAP = 13.0f;   // ship: largest gap to the water (px)
static constexpr float SHIP_VMAX = 3.0f;   // ship: vertical speed limit (px per frame)
static constexpr float K_HEEL = 0.030f, C_HEEL = 0.28f;  // ship roll spring
static constexpr float DRIFT = 0.45f;      // share of the water speed that carries the ship
static constexpr float SHIP_MARGIN = 24.0f;
// Dry sand (yield flow): repose slope, stiffness, damping and speed cap.
// Sand is cheap to step (a few columns), so it runs many small sub-steps per
// frame; this keeps an avalanche stable and still lets it finish quickly.
static constexpr float MU_SAND = 0.64f;     // angle of repose, tan(about 33 deg)
static constexpr float K_SAND = 0.45f;      // slope-excess stiffness
static constexpr float DAMP_SAND = 0.50f;   // granular damping per sub-step
static constexpr float FMAX_SAND = 6.0f;    // flow cap per sub-step (px)
static constexpr int SUB_SAND = 96;         // sand sub-steps per frame

struct Stop { int pos; int r, g, b; };
static const Stop OIL_STOPS[] = {
    {0, 52, 100, 216}, {4, 39, 74, 192}, {12, 29, 56, 170}, {26, 22, 44, 148},
    {50, 17, 34, 124}, {85, 13, 25, 102}, {140, 10, 19, 86}};
static const Stop WATER_STOPS[] = {
    {0, 150, 242, 252}, {2, 78, 222, 250}, {5, 34, 186, 248}, {10, 16, 146, 242},
    {18, 11, 114, 234}, {30, 8, 88, 220}, {50, 7, 66, 198}, {80, 6, 50, 168},
    {120, 6, 38, 140}, {158, 5, 30, 116}};
static const Stop FOAM_STOPS[] = {
    {0, 250, 254, 255}, {8, 214, 248, 254}, {9, 214, 248, 254},
    {22, 96, 234, 251}, {23, 96, 234, 251}, {36, 40, 196, 248},
    {37, 40, 196, 248}, {47, 26, 170, 246}};
static uint16_t oilLut[160];
static uint16_t waterLut[160];
static uint16_t foamLut[48];

static void buildLut(const Stop* stops, int ns, uint16_t* out, int n) {
  for (int i = 0; i < n; ++i) {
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
  buildLut(OIL_STOPS, (int)(sizeof(OIL_STOPS) / sizeof(OIL_STOPS[0])), oilLut, 160);
  buildLut(WATER_STOPS, (int)(sizeof(WATER_STOPS) / sizeof(WATER_STOPS[0])), waterLut, 160);
  buildLut(FOAM_STOPS, (int)(sizeof(FOAM_STOPS) / sizeof(FOAM_STOPS[0])), foamLut, 48);
}

struct Liquid {
  // Gravity frame: g = gravity direction (down), p = perpendicular (+u).
  float gx, gy, px, py;
  float umin, umax, du;
  float target;             // water area in px^2
  float s[LN];              // interface position (v) per column
  float f[LN - 1];          // water: flux across each face (px/frame); sand: flow
  float vel[LN - 1];        // water: cross velocity at each face (cells/frame)
  float e[LN];              // water: foam energy per column (0..1)
  float u[LN], vmin[LN], vmax[LN], len[LN];
  float t;                  // time in frames
  // Ship state (in the gravity frame).
  float shipU, shipV, shipVV, heel, heelV, shipUV;
  float shipS;              // smoothed water surface under the hull
  // Spray droplets shed from a breaking lip (gravity frame: u along surface,
  // vv along gravity).  Small ballistic sprites with drag, dying on re-entry.
  struct Drop { float u, vv, vu, vvv; uint8_t life; };
  Drop drops[DROPLETS];
  int dropHead = 0;
  float fitLo, fitHi;       // smoothed u range the ship may float in
  float upx, upy, rtx, rty;
  bool dry = false;         // true: dry sand (yield flow), false: two liquids
  bool dirty = false;       // set when a remap or a seed changed the shape
  int relaxFrames = 0;      // frames left of loosened (post-flip) sand flow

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
    if (fabsf(vol - target) < 0.05f) return;
    float lo = vol > target ? 0.0f : -140.0f;
    float hi = vol > target ? 140.0f : 0.0f;
    float delta = 0.0f;
    for (int it = 0; it < 24; ++it) {
      float mid = 0.5f * (lo + hi);
      float vm = volAtShift(mid);
      delta = mid;
      if (fabsf(vm - target) < 0.01f) break;
      if (vm > target) lo = mid; else hi = mid;
    }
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
    // Ship: keep its screen position and velocity across the frame change.
    const float sx = shipU * oldPx + shipV * oldGx;
    const float sy = shipU * oldPy + shipV * oldGy;
    const float svx = shipUV * oldPx + shipVV * oldGx;
    const float svy = shipUV * oldPy + shipVV * oldGy;
    const float ssx = shipU * oldPx + shipS * oldGx;   // smoothed surface point
    const float ssy = shipU * oldPy + shipS * oldGy;
    gx = ngx; gy = ngy;
    px = -ngy; py = ngx;
    geom();
    shipU = px * sx + py * sy;
    shipV = gx * sx + gy * sy;
    shipUV = px * svx + py * svy;
    shipVV = gx * svx + gy * svy;
    shipS = gx * ssx + gy * ssy;
    fitLo = umin + SHIP_MARGIN;
    fitHi = umax - SHIP_MARGIN;
    const int M = 40;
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
    for (int i = 0; i < LN - 1; ++i) {
      vel[i] *= fmaxf(0.0f, cosang);
      f[i] *= fmaxf(0.0f, cosang);
    }
    fixVolume();
    dirty = true;
    // Sand after a flip (gravity turned more than 90 degrees): the remap
    // keeps the old thickness profile on the new floor.  Fluidise it for a
    // moment so a turned-over dune flows into a fresh heap instead of
    // freezing as a slab with a dent.
    if (dry && cosang < 0.0f) relaxFrames = 30;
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

  // Keep the ship on the free surface and on the screen.  The allowed range
  // is smoothed and the ship moves toward it at a limited speed, so a wave
  // sweeping past never snaps the boat to a new place.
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
    fitLo += (ulo - fitLo) * 0.08f;
    fitHi += (uhi - fitHi) * 0.08f;
    if (fitLo > fitHi) fitLo = fitHi = 0.5f * (fitLo + fitHi);
    float want = clampf(shipU, fitLo, fitHi);
    if (!shipFits(want)) want = 0.5f * (lo + hi);
    const float dU = want - shipU;
    if (fabsf(dU) > 0.001f) {
      shipU += clampf(dU, -1.2f, 1.2f);
      if (dU * shipUV < 0.0f) shipUV *= 0.4f;
    }
    if (shipU <= fitLo + 0.05f && shipUV < 0.0f) shipUV = 0.0f;
    if (shipU >= fitHi - 0.05f && shipUV > 0.0f) shipUV = 0.0f;
  }

  // Set a level surface (constant v) that holds the target volume.  Used to
  // seed a scene at rest for any gravity direction.
  void levelFill() {
    float lo = vmin[0], hi = vmax[0];
    for (int i = 1; i < LN; ++i) {
      if (vmin[i] < lo) lo = vmin[i];
      if (vmax[i] > hi) hi = vmax[i];
    }
    lo -= 2.0f;
    for (int it = 0; it < 40; ++it) {
      float mid = 0.5f * (lo + hi);
      float v = 0.0f;
      for (int i = 0; i < LN; ++i) v += clampf(vmax[i] - mid, 0.0f, len[i]);
      if (v * du > target) lo = mid; else hi = mid;
    }
    const float level = 0.5f * (lo + hi);
    for (int i = 0; i < LN; ++i) s[i] = clampf(level, vmin[i], vmax[i]);
  }

  void init(float igx, float igy) {
    float mag = sqrtf(igx * igx + igy * igy);
    if (mag < 1e-4f) { igx = 0.0f; igy = 1.0f; mag = 1.0f; }
    gx = igx / mag; gy = igy / mag;
    px = -gy; py = gx;
    dry = false;
    dirty = false;
    relaxFrames = 0;
    target = WATER_FRAC * (float)W * (float)H;
    t = 0.0f;
    for (int i = 0; i < LN - 1; ++i) { f[i] = 0.0f; vel[i] = 0.0f; }
    for (int i = 0; i < LN; ++i) e[i] = 0.0f;
    for (int i = 0; i < DROPLETS; ++i) drops[i].life = 0;
    geom();
    levelFill();
    float lo, hi;
    chordBounds(lo, hi);
    shipU = 0.5f * (lo + hi);
    if (hi - lo > 2.0f * SHIP_MARGIN) {
      fitLo = lo + SHIP_MARGIN;
      fitHi = hi - SHIP_MARGIN;
    } else {
      fitLo = fitHi = shipU;
    }
    float slope;
    shipV = sAt(shipU, &slope);
    shipS = shipV;
    shipVV = 0.0f;
    shipUV = 0.0f;
    heel = 0.0f;
    heelV = 0.0f;
    updateAxes();
    fitShip();
  }

  // Ship: a floating body on the hull-averaged water surface.  It rides the
  // waves with a smooth, nearly critically damped heave spring; its gap to
  // the water is capped so it never flies off the surface.  It drifts with
  // the flow and rolls toward the hull-averaged surface slope.
  void shipStep() {
    const float half = 20.0f;      // hull half-length along u (px)
    float sAvg = 0.0f, sl;
    for (int k = 0; k < 5; ++k) sAvg += sAt(shipU + ((float)k - 2.0f) * (half * 0.5f), &sl);
    sAvg *= 0.2f;
    const float sL = sAt(shipU - half, &sl);
    const float sR = sAt(shipU + half, &sl);
    const float slope = (sR - sL) / (2.0f * half);

    // Drift: carried by the flow under the hull, smoothed and limited.
    float d = (shipU - umin) / du - 0.5f;
    int i = clampi((int)floorf(d), 0, LN - 2);
    float fr = clampf(d - (float)i, 0.0f, 1.0f);
    float flow = vel[i] * (1.0f - fr) + vel[clampi(i + 1, 0, LN - 2)] * fr;
    float targetU = clampf(DRIFT * flow * du, -1.3f, 1.3f);   // px/frame
    shipUV += (targetU - shipUV) * 0.12f;
    shipU += shipUV;
    fitShip();

    // Heave: the ship has mass.  The surface under the hull is smoothed
    // first, then the hull follows it with a nearly critical spring and a
    // speed limit, so a fast wave lifts the boat smoothly instead of
    // throwing it.  The gap to the water is capped, so the boat never flies
    // off the surface or sinks deep into it.
    shipS += (sAvg - shipS) * SHIP_FILT;
    float acc = SHIP_K * (shipS - shipV) - SHIP_C * shipVV;
    shipVV = clampf(shipVV + acc, -SHIP_VMAX, SHIP_VMAX);
    shipV += shipVV;
    float gap = shipV - sAvg;               // > 0: hull sits below the surface
    if (gap > SHIP_GAP) { shipV = sAvg + SHIP_GAP; if (shipVV > 0.0f) shipVV *= 0.5f; }
    else if (gap < -SHIP_GAP) { shipV = sAvg - SHIP_GAP; if (shipVV < 0.0f) shipVV *= 0.5f; }

    // Roll toward the surface slope (hull average), smooth spring-damper.
    float targetHeel = clampf(atanf(slope * 0.9f), -0.5f, 0.5f);
    heelV = clampf(heelV + K_HEEL * (targetHeel - heel) - C_HEEL * heelV, -0.045f, 0.045f);
    heel = clampf(heel + heelV, -0.8f, 0.8f);
    updateAxes();
  }

  // Water sub-step: nonlinear shallow-water sloshing like the reference toy:
  // a tall wave travels across, its front steepens and curls over, then it
  // collapses into a churning trough and settles in a few seconds.  The wave
  // speed follows sqrt(GW * depth), so a crest runs faster than a trough
  // and the surface steepens like real sloshing water; the eddy-viscosity
  // breaking below then rolls the steep face over.  Walls reflect the flow,
  // so a wave hitting a wall runs up it.  (There is no momentum advection
  // term: with the depth-weighted flux it made the thin water film in the
  // bottom corner of a steeply tilted bottle self-oscillate forever.)
  void waterSubstep() {
    const float dt = 1.0f / (float)SUB_W;
    float vn[LN - 1];
    for (int i = 0; i < LN - 1; ++i) {
      const float vi = vel[i];
      const float acc = GW * (s[i + 1] - s[i]);
      vn[i] = clampf((vi + acc * dt) * DAMP_W, -UMAX_W, UMAX_W);
    }
    memcpy(vel, vn, sizeof(vel));
    // Continuity: carry the face flux into BOTH neighbours at once (the
    // update is deferred into ns[], so the same q moves water from column i
    // to i+1 exactly once).  Volume is conserved to machine precision every
    // tick -- the old in-place update leaked water whenever a face flux was
    // clamped, which is how the fill drifted off its target.  Positivity only where
    // a column would truly empty/overflow; no slope limiter, so faces stay
    // free to steepen like real water.
    float nq[LN];
    memcpy(nq, s, sizeof(s));
    for (int i = 0; i < LN - 1; ++i) {
      const float hi = clampf(vmax[i] - s[i], 0.0f, len[i]);
      const float hj = clampf(vmax[i + 1] - s[i + 1], 0.0f, len[i + 1]);
      const float vi = vel[i];
      const float hf = (vi >= 0.0f) ? hi : hj;
      float q = hf * vi;
      if (q > 0.0f) q = (s[i] < vmax[i + 1]) ? fminf(q, fminf(hi, len[i + 1] - hj) / dt) : 0.0f;
      else if (q < 0.0f) q = (s[i + 1] < vmax[i]) ? -fminf(-q, fminf(hj, len[i] - hi) / dt) : 0.0f;
      const float dq = q * dt;
      nq[i] += dq;
      nq[i + 1] -= dq;
      f[i] = q;
    }
    for (int i = 0; i < LN; ++i) s[i] = clampf(nq[i], vmin[i], vmax[i]);
    // Viscosity: diffuse the interface a little so tiny ripples die out.
    float ns[LN];
    ns[0] = s[0] + NU_W * (s[1] - s[0]);
    for (int i = 1; i < LN - 1; ++i) ns[i] = s[i] + NU_W * (s[i - 1] - 2.0f * s[i] + s[i + 1]);
    ns[LN - 1] = s[LN - 1] + NU_W * (s[LN - 2] - s[LN - 1]);
    for (int i = 0; i < LN; ++i) s[i] = clampf(ns[i], vmin[i], vmax[i]);
    // Breaking (eddy viscosity): a face steeper than BRK_SLOPE dissipates
    // locally and churns up foam energy into e[], so the tall curling face
    // forms, sheds its lip, then collapses into a churny trough.
    for (int i = 0; i < LN - 1; ++i) {
      const float ds = (s[i + 1] - s[i]) / du;
      const float ad = fabsf(ds);
      if (ad > BRK_SLOPE) {
        const float w = fminf(1.0f, (ad - BRK_SLOPE) * 0.35f) * 0.45f;
        vel[i] *= (1.0f - w);
        const float m = 0.5f * (s[i] + s[i + 1]);
        s[i] = clampf(s[i] + (m - s[i]) * w, vmin[i], vmax[i]);
        s[i + 1] = clampf(s[i + 1] + (m - s[i + 1]) * w, vmin[i + 1], vmax[i + 1]);
        e[i] = clampf(e[i] + w * 0.6f, 0.0f, 1.0f);
        e[i + 1] = clampf(e[i + 1] + w * 0.6f, 0.0f, 1.0f);
      }
    }
  }

  // Spray: where a steep face is moving fast, throw droplets off the lip.
  // They fly ballistically in the gravity frame (u along the surface, vv
  // along gravity) and die when they fall back into the water -- the thin
  // falling spray of isolated droplets seen in the reference frames.
  void spawnSpray() {
    for (int i = 1; i < LN - 1; ++i) {
      const float ads = fabsf((s[i + 1] - s[i - 1]) / (2.0f * du));
      const float spd = fabsf(vel[i]);
      if (ads > 2.0f && spd > 1.2f && (random32() & 7u) == 0u) {
        Drop& d = drops[dropHead];
        dropHead = (dropHead + 1) % DROPLETS;
        d.u = u[i];
        d.vv = s[i] - 1.0f;
        d.vu = vel[i] * du * 0.55f;
        d.vvv = -spd * 0.35f - 0.8f;
        d.life = 26;
      }
    }
  }

  void stepSpray() {
    const float gStep = GW * 0.045f;      // droplet gravity per frame
    for (int i = 0; i < DROPLETS; ++i) {
      Drop& d = drops[i];
      if (!d.life) continue;
      d.vvv += gStep;
      d.vu *= 0.985f; d.vvv *= 0.985f;
      d.u += d.vu; d.vv += d.vvv;
      float slope;
      const float sv = sAt(d.u, &slope);
      if (d.vv >= sv || d.u < umin || d.u > umax || --d.life == 0) d.life = 0;
    }
  }

  // Dry sand sub-step: flow only where the surface is steeper than the angle
  // of repose; it stops quickly once the surface is back at repose.  After a
  // flip the sand flows almost like a liquid for a moment (repose 0.10).
  void sandSubstep() {
    const float lim = (relaxFrames > 0 ? 0.10f : MU_SAND) * du;
    for (int i = 0; i < LN - 1; ++i) {
      float ds = s[i + 1] - s[i];
      float drive = (ds > lim) ? (ds - lim) : ((ds < -lim) ? (ds + lim) : 0.0f);
      float nf = clampf((f[i] + K_SAND * drive) * DAMP_SAND, -FMAX_SAND, FMAX_SAND);
      f[i] = (fabsf(nf) < 0.02f) ? 0.0f : nf;
    }
    for (int i = 0; i < LN - 1; ++i) {
      float wi = clampf(vmax[i] - s[i], 0.0f, len[i]);
      float wj = clampf(vmax[i + 1] - s[i + 1], 0.0f, len[i + 1]);
      float q = f[i];
      if (q > 0.0f) q = fminf(q, fminf(wi, len[i + 1] - wj));
      else q = -fminf(-q, fminf(wj, len[i] - wi));
      if (q != f[i]) f[i] = q;
      s[i] = clampf(s[i] + q, vmin[i], vmax[i]);
      s[i + 1] = clampf(s[i + 1] - q, vmin[i + 1], vmax[i + 1]);
    }
  }

  // Foam energy: churned up where the water moves fast or the surface is
  // steep; it fades over about one second.
  void updateFoam() {
    for (int i = 0; i < LN; ++i) {
      float spd = 0.0f;
      if (i > 0) spd = fmaxf(spd, fabsf(vel[i - 1]));
      if (i < LN - 1) spd = fmaxf(spd, fabsf(vel[i]));
      int il = i > 0 ? i - 1 : 0;
      int ir = i < LN - 1 ? i + 1 : LN - 1;
      float steep = fabsf(s[ir] - s[il]) / ((float)(ir - il) * du);
      float churn = 0.040f * clampf(spd - 0.5f, 0.0f, 4.0f) + 0.030f * clampf(steep - 0.50f, 0.0f, 2.0f);
      e[i] = clampf(e[i] * 0.94f + churn, 0.0f, 1.0f);
    }
  }

  void step() {
    for (int k = 0; k < SUB_W; ++k) waterSubstep();
    // Gentle idle swell: small zero-mean forcing that wanders slowly, so the
    // surface breathes a little without rocking side to side.
    if (AMBIENT > 0.0f) {
      float tt = t * 0.028f;
      for (int i = 0; i < LN - 1; ++i) {
        float uu = (i + 1) * du;
        float a = AMBIENT * (sinf(uu * 0.085f + tt * 2.3f) + 0.7f * sinf(uu * 0.039f - tt * 1.1f + 2.1f));
        vel[i] = clampf(vel[i] + a, -UMAX_W, UMAX_W);
      }
    }
    fixVolume();
    spawnSpray();
    stepSpray();
    shipStep();
    updateFoam();
    t += 1.0f;
  }

  // Dry sand seed: a level bed with a soft dune mound in the middle, plus
  // small wind ripples.  All slopes stay below the angle of repose, so the
  // dune starts at rest.
  void initSand(float igx, float igy) {
    float mag = sqrtf(igx * igx + igy * igy);
    if (mag < 1e-4f) { igx = 0.0f; igy = 1.0f; mag = 1.0f; }
    dry = true;
    dirty = false;
    relaxFrames = 0;
    gx = igx / mag; gy = igy / mag;
    px = -gy; py = gx;
    target = SAND_FRAC * (float)W * (float)H;
    t = 0.0f;
    for (int i = 0; i < LN - 1; ++i) { f[i] = 0.0f; vel[i] = 0.0f; }
    geom();
    levelFill();
    const float uMid = 0.5f * (umin + umax);
    const float uHalf = 0.5f * (umax - umin);
    const float scale = (fabsf(gx) * (W - 1) + fabsf(gy) * (H - 1)) / 135.0f;
    const float amp = fminf(26.0f * scale, 0.30f * uHalf);
    for (int i = 0; i < LN; ++i) {
      float ss = (u[i] - uMid) / uHalf;
      float a2 = 1.0f - ss * ss;
      if (a2 <= 0.0f) continue;
      float wob = a2 * (1.4f * sinf(ss * 6.3f + 0.5f) + 0.7f * sinf(ss * 15.5f + 1.7f)) * scale;
      float bulge = amp * powf(a2, 1.2f) + wob;
      s[i] = clampf(s[i] - bulge, vmin[i], vmax[i]);
    }
    fixVolume();
    dirty = true;
  }

  // Advance the sand by one frame.  Returns true when the shape changed (so
  // the display needs a new frame).
  bool stepSand() {
    float old[LN];
    memcpy(old, s, sizeof(s));
    if (relaxFrames > 0) --relaxFrames;
    for (int k = 0; k < SUB_SAND; ++k) sandSubstep();
    fixVolume();
    t += 1.0f;
    bool changed = dirty || memcmp(old, s, sizeof(s)) != 0;
    dirty = false;
    return changed;
  }

  // Foam thickness (px) per column: a thin base band plus a thick white cap on
  // the crests and faces of big waves.
  void foamProfile(float* foam) const {
    float meanH = 0.0f;
    for (int i = 0; i < LN; ++i) meanH -= s[i];
    meanH /= (float)LN;
    for (int i = 0; i < LN; ++i) {
      float elev = -s[i] - meanH;
      int il = i > 0 ? i - 1 : 0;
      int ir = i < LN - 1 ? i + 1 : LN - 1;
      float slope = (s[ir] - s[il]) / ((float)(ir - il) * du);
      float ripple = 2.2f + 1.3f * sinf(u[i] * 0.105f + t * 0.22f) +
                     0.9f * sinf(u[i] * 0.043f - t * 0.135f + 1.3f);
      float crest = 25.0f * fmaxf(0.0f, elev - 0.5f) / 15.0f;
      float face = 8.0f * fminf(1.0f, fabsf(slope) * 0.9f);
      float churn = 26.0f * e[i];
      foam[i] = clampf(ripple * (0.75f + 0.5f * e[i]) + crest + face + churn, 1.2f, 40.0f);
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
    "..HHHHHHHHbBHHHHHHbBHHHHHHHHHHHbBHHHHbHHH....",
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
  const uint16_t fWhite = foamLut[3];
  const uint16_t fLight = foamLut[14];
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
        if (d < 2.2f && (hs & 1u) == 0u) col = (hs & 2u) ? fLight : fWhite;
      } else if (d > -1.6f && (hs & 3u) == 0u) {
        col = fLight;
      } else {
        col = lerp565(base, tint, 0.05f);
      }
      frameBuf[y * W + x] = col;
    }
  }
}

// Water rendering: every pixel is shaded in the gravity frame (u along the
// surface, v along gravity).  The interface height and the foam thickness are
// interpolated between wave columns; textures come from the noise tile.
static void renderWater() {
  const Liquid& L = liq;
  float foam[LN];
  L.foamProfile(foam);
  const float invDu = 1.0f / L.du;
  const float cOff = -L.umin * invDu - 0.5f;
  const float px = L.px, py = L.py, gx = L.gx, gy = L.gy;
  const float tx = L.t * 0.055f;              // texture time drift (slow)
  const float tu = tx * 3.0f;
  const float td = tx * 2.2f;
  const float* s = L.s;
  const float* e = L.e;
  // Per-column slopes and 1/foam, precomputed once per frame so the pixel
  // loop is multiplies only (no per-pixel division or array re-reads).
  static float dslope[LN], dfoam[LN], de[LN], invFv[LN];
  for (int i = 0; i < LN - 1; ++i) {
    dslope[i] = s[i + 1] - s[i];
    dfoam[i] = foam[i + 1] - foam[i];
    de[i] = e[i + 1] - e[i];
  }
  dslope[LN - 1] = 0.0f; dfoam[LN - 1] = 0.0f; de[LN - 1] = 0.0f;
  for (int i = 0; i < LN; ++i) invFv[i] = 1.0f / fmaxf(foam[i], 0.001f);
  const float dcv = px * invDu;             // column-space step per pixel
  const uint32_t seed = ((uint32_t)(L.t * 0.3f)) & 0xFFFFu;
  uint16_t* dst = frameBuf;
  for (int y = 0; y < H; ++y) {
    float u = py * (float)y;
    float v = gy * (float)y;
    float cv = u * invDu + cOff;
    for (int x = 0; x < W; ++x, u += px, v += gx, cv += dcv) {
      int ci;
      float fr;
      if (cv < 0.0f) { ci = 0; fr = 0.0f; }
      else if (cv >= (float)(LN - 1)) { ci = LN - 2; fr = 1.0f; }
      else { ci = (int)cv; fr = cv - (float)ci; }
      const float sv = s[ci] + dslope[ci] * fr;
      const float d = v - sv;                 // px below the interface (negative = oil)
      uint16_t col;
      if (d > 0.5f) {
        // Foam band on the surface, then the water body.
        const float fv = foam[ci] + dfoam[ci] * fr;
        int n = tileAt((int)(u * 0.80f + tu), (int)(d * 1.15f - td * 1.5f));
        if (d < fv) {
          float q = d * (invFv[ci] + (invFv[ci + 1] - invFv[ci]) * fr);
          float w = (1.0f - q) * 1.35f + ((float)n * (1.0f / 255.0f) - 0.60f) * 1.9f;
          col = foamLut[clampi((int)((1.0f - w) * 47.0f), 0, 47)];
          float rem = fv - d;
          if (rem < 1.3f) col = lerp565(waterLut[0], col, rem * (1.0f / 1.3f));
        } else {
          float shim = ((float)n - 128.0f) * (5.0f / 128.0f);
          col = waterLut[clampi((int)(d - fv + shim), 0, 159)];
          // Bubbles and streaks in churned water (faster flow -> more foam).
          const float ee = e[ci] + de[ci] * fr;
          if (ee > 0.10f) {
            int n2 = tileAt((int)(u * 1.30f - tu * 2.2f + 13.0f), (int)(d * 1.20f - td * 3.0f + 29.0f));
            float thr = 255.0f - 95.0f * ee;
            if ((float)n2 > thr) {
              float b = ((float)n2 - thr) * (1.0f / 60.0f);
              col = lerp565(col, foamLut[2], clampf(b * 0.85f, 0.0f, 0.85f));
            }
          }
        }
      } else if (d < -0.5f) {
        // Oil layer: deep royal blue, with a light spill just above the wave.
        float oa = -d;
        const float fv = foam[ci] + dfoam[ci] * fr;
        int n = tileAt((int)(u * 0.45f + tu), (int)(oa * 0.85f - td));
        float shimmer = ((float)n - 128.0f) * (3.5f / 128.0f);
        float spill = (oa < 20.0f) ? fv * 0.55f * (1.0f - oa * 0.05f) : 0.0f;
        col = oilLut[clampi((int)(oa - spill + shimmer), 0, 159)];
      } else {
        // Boundary pixel: mix oil with the bright top of the water surface.
        const float fv = foam[ci] + dfoam[ci] * fr;
        int n = tileAt((int)(u * 0.45f + tu), (int)(-td));
        float shimmer = ((float)n - 128.0f) * (3.5f / 128.0f);
        uint16_t ocol = oilLut[clampi((int)(-fv * 0.55f + shimmer), 0, 159)];
        col = lerp565(ocol, foamLut[0], clampf(d + 0.5f, 0.0f, 1.0f));
      }
      *dst++ = col;
    }
  }
  // Spray droplets: bright cyan-white specks above the surface.
  for (int i = 0; i < DROPLETS; ++i) {
    const Liquid::Drop& d = L.drops[i];
    if (!d.life) continue;
    const float x = d.u * px + d.vv * gx;
    const float y = d.u * py + d.vv * gy;
    const int xi = (int)lroundf(x), yi = (int)lroundf(y);
    if (xi < 0 || xi >= W || yi < 0 || yi >= H) continue;
    uint16_t* cell = &frameBuf[yi * W + xi];
    *cell = foamLut[clampi((int)d.life, 4, 24)];
  }
  if (boatOn) drawShip(seed);
}

// Sand rendering: the surface height comes from the gravity-frame columns.
// Grains are a fixed speckle texture; the surface is lit from the upper left
// (screen space) using the surface normal, and the sand darkens with depth.
static void renderSand() {
  const Liquid& L = liq;
  const float invDu = 1.0f / L.du;
  const float cOff = -L.umin * invDu - 0.5f;
  const float px = L.px, py = L.py, gx = L.gx, gy = L.gy;
  const float* s = L.s;
  uint8_t cls[LN];
  for (int i = 0; i < LN; ++i) {
    int il = i > 0 ? i - 1 : 0;
    int ir = i < LN - 1 ? i + 1 : LN - 1;
    float slope = (s[ir] - s[il]) / ((float)(ir - il) * L.du);
    float inv = 1.0f / sqrtf(1.0f + slope * slope);
    float nx = (slope * px - gx) * inv;
    float ny = (slope * py - gy) * inv;
    float lit = nx * -0.32f + ny * -0.95f;    // light from the upper left
    cls[i] = (uint8_t)clampi((int)((lit + 0.5f) * 2.2f), 0, 3);
  }
  uint16_t* dst = frameBuf;
  for (int y = 0; y < H; ++y) {
    float u = py * (float)y;
    float v = gy * (float)y;
    const uint8_t* gtex = grainTex + y * W;
    for (int x = 0; x < W; ++x, u += px, v += gx) {
      float cv = u * invDu + cOff;
      int ci;
      float fr;
      if (cv < 0.0f) { ci = 0; fr = 0.0f; }
      else if (cv >= (float)(LN - 1)) { ci = LN - 2; fr = 1.0f; }
      else { ci = (int)cv; fr = cv - (float)ci; }
      const float sv = s[ci] + (s[ci + 1] - s[ci]) * fr;
      const float d = v - sv;                 // > 0: inside the sand
      if (d <= -0.5f) { *dst++ = 0x0000; continue; }
      int dl = clampi((int)d, 0, 7);
      int lc = (dl == 0) ? ((fr < 0.5f) ? cls[ci] : cls[ci + 1]) : 1;
      uint16_t c = sandLut[dl][gtex[x] >> 5][lc];
      if (d < 0.5f) c = lerp565(0, c, clampf(d + 0.5f, 0.0f, 1.0f));
      *dst++ = c;
    }
  }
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
  if (sandMode) liq.initSand(gravX, gravY);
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
  buildNoiseTile();
  buildWaterPalette();
  buildSandPalette();
  buildGrainTex();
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
      liq.setGravity(gravX, gravY);
      if (liq.stepSand()) drawFrame();   // redraw only when the sand moves
    } else {
      liq.setGravity(gravX, gravY);
      liq.step();
      drawFrame();
    }
  }
}
