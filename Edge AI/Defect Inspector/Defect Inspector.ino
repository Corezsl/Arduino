#include <Arduino.h>
#include <string.h>
#include <strings.h>
#include "esp_camera.h"

constexpr uint16_t IMG_W = 320;
constexpr uint16_t IMG_H = 240;
constexpr int N_PIX = IMG_W * IMG_H;
constexpr int PARENT_CAP = N_PIX / 2 + 2;
constexpr int MAX_REGIONS = 128;

constexpr int FG_DELTA = 18;
constexpr int FG_MIN_NEIGHBORS = 5;
constexpr uint32_t ITEM_MIN_PX = 300;
constexpr uint32_t ITEM_MAX_PX = 30000;
constexpr int INNER_RADIUS = 4;
constexpr int MEAN_RADIUS = 3;
constexpr int DEFECT_DELTA = 20;
constexpr uint32_t DEFECT_MIN_PX = 6;
constexpr uint32_t SPOT_MAX_PX = 600;
constexpr uint32_t SCRATCH_MIN_LEN = 15;
constexpr float SCRATCH_MAX_WIDTH_PX = 2.5f;

constexpr int BG_FRAMES = 8;
constexpr int WARMUP_FRAMES = 30;
constexpr int COUNT_STABLE_FRAMES = 3;
constexpr int LAYOUT_STABLE_FRAMES = 3;
constexpr int LAYOUT_TOL_PX = 3;
constexpr uint32_t WARN_INTERVAL_MS = 2000;

struct Region {
  uint16_t x0, y0, x1, y1;
  uint32_t area;
  uint16_t root;
};

uint8_t *bgImg = nullptr;
uint16_t *bgAccum = nullptr;
uint8_t *rawFg = nullptr;
uint8_t *fgMask = nullptr;
uint16_t *labelMap = nullptr;
uint16_t *parentOf = nullptr;
uint16_t *regionIdx = nullptr;

Region itemRegs[MAX_REGIONS];
Region curItems[MAX_REGIONS];
Region prevItems[MAX_REGIONS];
Region defectRegs[MAX_REGIONS];
int prevCount = 0;
uint32_t hist[256];

bool bgLearning = false;
bool bgReady = false;
int bgFramesSeen = 0;
bool forceInspect = false;
int candCount = -1;
int candOversize = -1;
int candRun = 0;
int reportedCount = -1;
int reportedOversize = -1;
int layoutRun = 0;
bool inspectedLayout = false;
uint32_t lastFrameMs = 0;
uint32_t lastWarnMs = 0;

void resetTracking() {
  candCount = -1;
  candOversize = -1;
  candRun = 0;
  reportedCount = -1;
  reportedOversize = -1;
  layoutRun = 0;
  inspectedLayout = false;
  prevCount = 0;
}

bool initCamera() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  // AI Thinker ESP32-CAM pin map, as in the core CameraWebServer example.
  config.pin_d0 = 5;
  config.pin_d1 = 18;
  config.pin_d2 = 19;
  config.pin_d3 = 21;
  config.pin_d4 = 36;
  config.pin_d5 = 39;
  config.pin_d6 = 34;
  config.pin_d7 = 35;
  config.pin_xclk = 0;
  config.pin_pclk = 22;
  config.pin_vsync = 25;
  config.pin_href = 23;
  config.pin_sccb_sda = 26;
  config.pin_sccb_scl = 27;
  config.pin_pwdn = 32;
  config.pin_reset = -1;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_GRAYSCALE;
  config.frame_size = FRAMESIZE_QVGA;
  config.fb_count = 2;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.grab_mode = CAMERA_GRAB_LATEST;

  if (esp_camera_init(&config) != ESP_OK) return false;
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return false;

  for (int i = 0; i < WARMUP_FRAMES; i++) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb) esp_camera_fb_return(fb);
  }
  // Lock exposure, gain, and white balance so the background stays valid. Lighting changes need a new BG.
  s->set_exposure_ctrl(s, 0);
  s->set_gain_ctrl(s, 0);
  s->set_whitebal(s, 0);
  return true;
}

uint16_t findRoot(uint16_t x) {
  while (parentOf[x] != x) {
    parentOf[x] = parentOf[parentOf[x]];
    x = parentOf[x];
  }
  return x;
}

void unite(uint16_t a, uint16_t b) {
  a = findRoot(a);
  b = findRoot(b);
  if (a < b) {
    parentOf[b] = a;
  } else if (b < a) {
    parentOf[a] = b;
  }
}

// Returns the number of 8-connected regions, or -1 if the label or region buffers overflow.
int labelRegions(const uint8_t *mask, Region *regions, int maxRegions) {
  memset(labelMap, 0, N_PIX * sizeof(uint16_t));
  uint32_t next = 1;
  parentOf[0] = 0;
  for (int y = 0; y < IMG_H; y++) {
    for (int x = 0; x < IMG_W; x++) {
      const int p = y * IMG_W + x;
      if (!mask[p]) continue;
      uint16_t nb[4];
      int nn = 0;
      if (x > 0 && labelMap[p - 1]) nb[nn++] = labelMap[p - 1];
      if (y > 0) {
        if (x > 0 && labelMap[p - IMG_W - 1]) nb[nn++] = labelMap[p - IMG_W - 1];
        if (labelMap[p - IMG_W]) nb[nn++] = labelMap[p - IMG_W];
        if (x < IMG_W - 1 && labelMap[p - IMG_W + 1]) nb[nn++] = labelMap[p - IMG_W + 1];
      }
      if (nn == 0) {
        if (next >= PARENT_CAP) return -1;
        parentOf[next] = (uint16_t)next;
        labelMap[p] = (uint16_t)next++;
        continue;
      }
      uint16_t m = nb[0];
      for (int i = 1; i < nn; i++) {
        if (nb[i] < m) m = nb[i];
      }
      labelMap[p] = m;
      for (int i = 0; i < nn; i++) unite(m, nb[i]);
    }
  }

  for (uint32_t L = 1; L < next; L++) {
    parentOf[L] = findRoot((uint16_t)L);
    regionIdx[L] = 0xFFFF;
  }

  int count = 0;
  for (int y = 0; y < IMG_H; y++) {
    for (int x = 0; x < IMG_W; x++) {
      const int p = y * IMG_W + x;
      if (!labelMap[p]) continue;
      const uint16_t root = parentOf[labelMap[p]];
      labelMap[p] = root;
      uint16_t idx = regionIdx[root];
      if (idx == 0xFFFF) {
        if (count >= maxRegions) return -1;
        idx = (uint16_t)count++;
        regionIdx[root] = idx;
        regions[idx] = Region{(uint16_t)x, (uint16_t)y, (uint16_t)x, (uint16_t)y, 0, root};
      }
      Region &r = regions[idx];
      if (x < r.x0) r.x0 = (uint16_t)x;
      if (x > r.x1) r.x1 = (uint16_t)x;
      if (y < r.y0) r.y0 = (uint16_t)y;
      if (y > r.y1) r.y1 = (uint16_t)y;
      r.area++;
    }
  }
  return count;
}

void buildForeground(const uint8_t *img) {
  for (int p = 0; p < N_PIX; p++) {
    rawFg[p] = abs((int)img[p] - (int)bgImg[p]) > FG_DELTA;
  }
  for (int y = 0; y < IMG_H; y++) {
    for (int x = 0; x < IMG_W; x++) {
      int votes = 0;
      for (int dy = -1; dy <= 1; dy++) {
        const int yy = y + dy;
        if (yy < 0 || yy >= IMG_H) continue;
        for (int dx = -1; dx <= 1; dx++) {
          const int xx = x + dx;
          if (xx >= 0 && xx < IMG_W) votes += rawFg[yy * IMG_W + xx];
        }
      }
      fgMask[y * IMG_W + x] = votes >= FG_MIN_NEIGHBORS;
    }
  }
}

bool isInner(int x, int y, uint16_t root) {
  if (x < INNER_RADIUS || y < INNER_RADIUS || x >= IMG_W - INNER_RADIUS || y >= IMG_H - INNER_RADIUS) {
    return false;
  }
  for (int dy = -INNER_RADIUS; dy <= INNER_RADIUS; dy++) {
    const int row = (y + dy) * IMG_W + x;
    for (int dx = -INNER_RADIUS; dx <= INNER_RADIUS; dx++) {
      if (labelMap[row + dx] != root) return false;
    }
  }
  return true;
}

int histMedian(uint32_t total) {
  uint32_t acc = 0;
  for (int v = 0; v < 256; v++) {
    acc += hist[v];
    if (acc * 2 >= total) return v;
  }
  return 255;
}

bool sameLayout(const Region *a, int na, const Region *b, int nb) {
  if (na != nb) return false;
  for (int i = 0; i < na; i++) {
    const int ax = (a[i].x0 + a[i].x1) / 2;
    const int ay = (a[i].y0 + a[i].y1) / 2;
    bool found = false;
    for (int j = 0; j < nb && !found; j++) {
      const int bx = (b[j].x0 + b[j].x1) / 2;
      const int by = (b[j].y0 + b[j].y1) / 2;
      if (abs(ax - bx) <= LAYOUT_TOL_PX && abs(ay - by) <= LAYOUT_TOL_PX) found = true;
    }
    if (!found) return false;
  }
  return true;
}

void reportCount(uint32_t t, int count, int oversize) {
  Serial.print(F("COUNT,"));
  Serial.print(t);
  Serial.print(',');
  Serial.print(count);
  Serial.print(',');
  Serial.println(oversize);
}

void inspectItems(const uint8_t *img, const Region *items, int n) {
  const uint32_t t = millis();
  // rawFg is reused as the defect mask.
  memset(rawFg, 0, N_PIX);
  for (int i = 0; i < n; i++) {
    const Region &it = items[i];
    memset(hist, 0, sizeof(hist));
    uint32_t total = 0;
    for (int y = it.y0; y <= it.y1; y++) {
      for (int x = it.x0; x <= it.x1; x++) {
        const int p = y * IMG_W + x;
        if (labelMap[p] == it.root) {
          hist[img[p]]++;
          total++;
        }
      }
    }
    const int med = histMedian(total);

    // The reference averages only pixels near the item's median, so scratches and spots don't pull it toward themselves.
    for (int y = it.y0; y <= it.y1; y++) {
      for (int x = it.x0; x <= it.x1; x++) {
        const int p = y * IMG_W + x;
        if (labelMap[p] != it.root || !isInner(x, y, it.root)) continue;
        int sum = 0;
        int cnt = 0;
        for (int dy = -MEAN_RADIUS; dy <= MEAN_RADIUS; dy++) {
          for (int dx = -MEAN_RADIUS; dx <= MEAN_RADIUS; dx++) {
            const int v = img[p + dy * IMG_W + dx];
            if (abs(v - med) <= DEFECT_DELTA) {
              sum += v;
              cnt++;
            }
          }
        }
        if (cnt > 0 && abs((int)img[p] - sum / cnt) > DEFECT_DELTA) rawFg[p] = 1;
      }
    }
  }

  const int nd = labelRegions(rawFg, defectRegs, MAX_REGIONS);
  if (nd < 0) {
    Serial.println(F("# INSPECT skipped: too many defect blobs"));
    return;
  }

  bool flagged[MAX_REGIONS];
  memset(flagged, 0, sizeof(flagged));
  int skipped = 0;
  for (int d = 0; d < nd; d++) {
    const Region &r = defectRegs[d];
    const uint32_t w = r.x1 - r.x0 + 1;
    const uint32_t h = r.y1 - r.y0 + 1;
    const uint32_t len = w > h ? w : h;
    const char *type = nullptr;
    if (len >= SCRATCH_MIN_LEN && (float)r.area <= SCRATCH_MAX_WIDTH_PX * len) {
      type = "SCRATCH";
    } else if (r.area >= DEFECT_MIN_PX && r.area <= SPOT_MAX_PX) {
      type = "SPOT";
    }
    const int cx = (r.x0 + r.x1) / 2;
    const int cy = (r.y0 + r.y1) / 2;
    int owner = -1;
    for (int i = 0; i < n && owner < 0; i++) {
      if (cx >= items[i].x0 && cx <= items[i].x1 && cy >= items[i].y0 && cy <= items[i].y1) owner = i;
    }
    if (!type || owner < 0) {
      skipped++;
      continue;
    }
    flagged[owner] = true;
    Serial.print(F("DEFECT,"));
    Serial.print(t);
    Serial.print(',');
    Serial.print(owner + 1);
    Serial.print(',');
    Serial.print(type);
    Serial.print(',');
    Serial.print(r.x0);
    Serial.print(',');
    Serial.print(r.y0);
    Serial.print(',');
    Serial.print(w);
    Serial.print(',');
    Serial.print(h);
    Serial.print(',');
    Serial.println(r.area);
  }

  int flaggedItems = 0;
  for (int i = 0; i < n; i++) {
    if (flagged[i]) flaggedItems++;
  }
  Serial.print(F("INSPECT,"));
  Serial.print(t);
  Serial.print(',');
  Serial.print(n);
  Serial.print(',');
  Serial.print(flaggedItems);
  Serial.print(',');
  Serial.println(skipped);
}

void processFrame(const uint8_t *img) {
  const uint32_t t = millis();
  buildForeground(img);
  const int n = labelRegions(fgMask, itemRegs, MAX_REGIONS);
  if (n < 0) {
    if (t - lastWarnMs >= WARN_INTERVAL_MS) {
      lastWarnMs = t;
      Serial.println(F("# frame skipped: too many blobs (check lighting)"));
    }
    return;
  }

  int count = 0;
  int oversize = 0;
  for (int i = 0; i < n; i++) {
    const uint32_t a = itemRegs[i].area;
    if (a >= ITEM_MIN_PX && a <= ITEM_MAX_PX) {
      curItems[count++] = itemRegs[i];
    } else if (a > ITEM_MAX_PX) {
      oversize++;
    }
  }

  if (count == candCount && oversize == candOversize) {
    if (candRun < COUNT_STABLE_FRAMES) candRun++;
  } else {
    candCount = count;
    candOversize = oversize;
    candRun = 1;
  }
  if (candRun >= COUNT_STABLE_FRAMES && (count != reportedCount || oversize != reportedOversize)) {
    reportedCount = count;
    reportedOversize = oversize;
    reportCount(t, count, oversize);
  }

  if (sameLayout(curItems, count, prevItems, prevCount)) {
    if (layoutRun < LAYOUT_STABLE_FRAMES) layoutRun++;
  } else {
    layoutRun = 1;
    inspectedLayout = false;
  }
  memcpy(prevItems, curItems, count * sizeof(Region));
  prevCount = count;

  if (count == 0) {
    if (forceInspect) {
      forceInspect = false;
      Serial.println(F("# INSPECT: no items in view"));
    }
    return;
  }
  if (forceInspect || (layoutRun >= LAYOUT_STABLE_FRAMES && !inspectedLayout)) {
    forceInspect = false;
    inspectedLayout = true;
    inspectItems(img, curItems, count);
  }
}

void startBackground() {
  bgLearning = true;
  bgReady = false;
  bgFramesSeen = 0;
  resetTracking();
  memset(bgAccum, 0, N_PIX * sizeof(uint16_t));
  Serial.println(F("# learning background: keep the table empty"));
}

void addBackgroundFrame(const uint8_t *img) {
  for (int p = 0; p < N_PIX; p++) bgAccum[p] += img[p];
  if (++bgFramesSeen < BG_FRAMES) return;
  for (int p = 0; p < N_PIX; p++) bgImg[p] = (uint8_t)(bgAccum[p] / BG_FRAMES);
  bgLearning = false;
  bgReady = true;
  Serial.println(F("# background learned"));
}

void printStatus() {
  Serial.print(F("# STATUS bg_ready="));
  Serial.print(bgReady ? 1 : 0);
  Serial.print(F(" items_now="));
  Serial.print(candCount);
  Serial.print(F(" oversize_now="));
  Serial.print(candOversize);
  Serial.print(F(" frame_ms="));
  Serial.println(lastFrameMs);
}

void runCommand(const char *cmd) {
  if (strcasecmp(cmd, "BG") == 0) {
    startBackground();
  } else if (strcasecmp(cmd, "INSPECT") == 0) {
    if (bgReady) {
      forceInspect = true;
    } else {
      Serial.println(F("# send BG first"));
    }
  } else if (strcasecmp(cmd, "STATUS") == 0) {
    printStatus();
  } else {
    Serial.println(F("# unknown command (BG, INSPECT, STATUS)"));
  }
}

void readSerial() {
  static char buf[32];
  static uint8_t len = 0;
  static bool overflow = false;
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (len < sizeof(buf) - 1) {
        buf[len++] = c;
      } else {
        overflow = true;
      }
      continue;
    }
    buf[len] = '\0';
    if (overflow) {
      Serial.println(F("# command too long"));
    } else {
      runCommand(buf);
    }
    len = 0;
    overflow = false;
  }
}

void setup() {
  Serial.begin(115200);
  if (!psramFound()) {
    Serial.println(F("# ERROR: PSRAM not found"));
    while (true) delay(1000);
  }

  bgImg = (uint8_t *)ps_malloc(N_PIX);
  rawFg = (uint8_t *)ps_malloc(N_PIX);
  fgMask = (uint8_t *)ps_malloc(N_PIX);
  bgAccum = (uint16_t *)ps_malloc(N_PIX * sizeof(uint16_t));
  labelMap = (uint16_t *)ps_malloc(N_PIX * sizeof(uint16_t));
  parentOf = (uint16_t *)ps_malloc(PARENT_CAP * sizeof(uint16_t));
  regionIdx = (uint16_t *)ps_malloc(PARENT_CAP * sizeof(uint16_t));
  if (!bgImg || !rawFg || !fgMask || !bgAccum || !labelMap || !parentOf || !regionIdx) {
    Serial.println(F("# ERROR: out of PSRAM"));
    while (true) delay(1000);
  }

  if (!initCamera()) {
    Serial.println(F("# ERROR: camera init failed"));
    while (true) delay(1000);
  }

  Serial.println(F("# Defect Inspector ready. Empty the table, then send BG."));
  Serial.println(F("# COUNT,t_ms,count,oversize"));
  Serial.println(F("# DEFECT,t_ms,item,type,x,y,w,h,area"));
  Serial.println(F("# INSPECT,t_ms,items,flagged,skipped"));
}

void loop() {
  readSerial();
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return;
  if (fb->width == IMG_W && fb->height == IMG_H && fb->len == N_PIX) {
    const uint32_t t0 = millis();
    if (bgLearning) {
      addBackgroundFrame(fb->buf);
    } else if (bgReady) {
      processFrame(fb->buf);
    }
    lastFrameMs = millis() - t0;
  }
  esp_camera_fb_return(fb);
}
