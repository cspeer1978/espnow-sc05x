// PanelLan SC05_X (ZX2D80CE02S) receiver  ->  mirrors Cardputer over ESP-NOW
// ST7789 on an 8-bit 8080 PARALLEL bus (not SPI). Panel config + init sequence
// ported from PanelLan's board/sc05_x. Decoder / ESP-NOW / scaling identical to
// the S3-Nano receiver.

#include <LovyanGFX.hpp>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// ---------- Panel: ST7789 over Bus_Parallel8 (from PanelLan SC05_X) ----------
class Panel_SC05X : public lgfx::Panel_ST7789 {
protected:
  const uint8_t* getInitCommands(uint8_t listno) const override {
    static constexpr uint8_t list0[] = {
      0x11, 0+CMD_INIT_DELAY, 120,
      0x36, 1, 0x00,
      0x3A, 1, 0x05,
      0xB2, 5, 0x0C, 0x0C, 0x00, 0x33, 0x33,
      0xB7, 1, 0x46,
      0xBB, 1, 0x1B,
      0xC0, 1, 0x2C,
      0xC2, 1, 0x01,
      0xC3, 1, 0x0F,
      0xC4, 1, 0x20,
      0xC6, 1, 0x0F,
      0xD0, 2, 0xA4, 0xA1,
      0xD6, 1, 0xA1,
      0xE0, 14, 0xF0, 0x00, 0x06, 0x04, 0x05, 0x05, 0x31, 0x44, 0x48, 0x36, 0x12, 0x12, 0x2B, 0x34,
      0xE1, 14, 0xF0, 0x0B, 0x0F, 0x0F, 0x0D, 0x26, 0x31, 0x43, 0x47, 0x38, 0x14, 0x14, 0x2C, 0x32,
      0x21, 0,
      0x29, 0,
      0x2C, 0,
      0xFF, 0xFF,
    };
    switch (listno) { case 0: return list0; default: return nullptr; }
  }
};

class LGFX : public lgfx::LGFX_Device {
  Panel_SC05X         _panel;
  lgfx::Bus_Parallel8 _bus;
  lgfx::Light_PWM     _light;
public:
  LGFX() {
    { auto c = _bus.config();
      c.port       = 0;
      c.freq_write = 20000000;
      c.pin_wr = 17; c.pin_rd = -1; c.pin_rs = 18;   // WR / RD / RS(D/C)
      c.pin_d0 = 16; c.pin_d1 = 40; c.pin_d2 = 15; c.pin_d3 = 7;
      c.pin_d4 = 41; c.pin_d5 = 42; c.pin_d6 = 2;  c.pin_d7 = 1;
      _bus.config(c);
      _panel.setBus(&_bus);
    }
    { auto c = _panel.config();
      c.pin_cs   = -1;
      c.pin_rst  = 3;            // BOARD_RESET_PIN
      c.pin_busy = -1;
      c.memory_width  = 240;  c.memory_height = 320;
      c.panel_width   = 240;  c.panel_height  = 320;
      c.offset_x = 0; c.offset_y = 0;
      c.offset_rotation  = 2;    // from PanelLan config
      c.dummy_read_pixel = 8;
      c.dummy_read_bits  = 1;
      c.readable   = false;
      c.invert     = true;       // SC05_X needs invert + rgb_order true
      c.rgb_order  = true;
      c.dlen_16bit = false;
      c.bus_shared = false;
      _panel.config(c);
    }
    { auto c = _light.config();
      c.pin_bl = 47; c.invert = false; c.freq = 21111; c.pwm_channel = 7;
      _light.config(c);
      _panel.setLight(&_light);
    }
    setPanel(&_panel);
  }
};

LGFX tft;
LGFX_Sprite canvas(&tft);

static const uint8_t  ESPNOW_CHANNEL = 1;
static const uint8_t  MSG_MIRROR     = 0xE5;
static const uint8_t  LOG_HDR        = 0xAA;
// Landscape target. Panel is 240x320 native; rotation 1 -> 320x240.
static const int      DST_W = 320, DST_H = 240;

enum : uint8_t {
  FILLSCREEN=0, DRAWRECT=1, FILLRECT=2, DRAWROUNDRECT=3, FILLROUNDRECT=4,
  DRAWCIRCLE=5, FILLCIRCLE=6, DRAWTRIANGLE=7, FILLTRIANGLE=8, DRAWELIPSE=9,
  FILLELIPSE=10, DRAWLINE=11, DRAWARC=12, DRAWWIDELINE=13, DRAWCENTRESTRING=14,
  DRAWRIGHTSTRING=15, DRAWSTRING=16, PRINT=17, DRAWIMAGE=18, DRAWPIXEL=19,
  DRAWFASTVLINE=20, DRAWFASTHLINE=21, SCREEN_INFO=99
};

static const size_t ASM_MAX   = 9216;
static const int    CHUNK_MAX = 240;
uint8_t  asmBuf[ASM_MAX];
volatile bool frameReady = false;
size_t   frameLen = 0;
uint8_t  workBuf[ASM_MAX];
int      curSeq = -1;
uint8_t  fragTotal = 0, fragGot = 0;
bool     fragSeen[64];
size_t   fragLen[64];

float   gScale = 1.0f;
int     gOffX = 0, gOffY = 0;
int     srcW = 240, srcH = 135;

// --- Border persistence (Option C): cache Bruce's outer border + status-bar
//     divider so a frame that dropped them (log eviction) doesn't lose them.
//     Stored in SOURCE coords, redrawn scaled. Updates whenever they arrive. ---
bool     haveBorder=false, haveDiv=false;
int      bX,bY,bW,bH,bR; uint16_t bColor;
int      dX0,dY,dX1;     uint16_t dColor;
bool     borderSeen=false, divSeen=false;

// --- Channel auto-follow: Bruce's radio moves to the router's channel when it
//     joins Wi-Fi. We hop channels until we find the stream, lock on, and
//     re-hop if it goes silent (Wi-Fi connect/disconnect changes the channel). ---
static const uint8_t HOP_CHANNELS[] = {1,6,11,2,3,4,5,7,8,9,10,12,13};
static const int     NUM_HOP = sizeof(HOP_CHANNELS)/sizeof(HOP_CHANNELS[0]);
volatile uint32_t lastRxMs   = 0;
int      hopIdx    = 0;
uint32_t lastHopMs = 0;
int      lastGoodChannel = 1;        // channel we most recently had Bruce on
bool     triedLastGood   = false;    // did we already retry it this search?
static const uint32_t HOP_DWELL_MS    = 350;   // fast sweep; priority ch catches common case
static const uint32_t LOST_TIMEOUT_MS = 1500;  // start recovering sooner after a gap

static inline void computeScale() {
  float fx = (float)DST_W / srcW;
  float fy = (float)DST_H / srcH;
  gScale = fx < fy ? fx : fy;
  gOffX = (int)((DST_W - srcW * gScale) / 2);
  gOffY = (int)((DST_H - srcH * gScale) / 2);
}
static inline int SX(int x){ return gOffX + (int)(x * gScale + 0.5f); }
static inline int SY(int y){ return gOffY + (int)(y * gScale + 0.5f); }
static inline int SC(int v){ return (int)(v * gScale + 0.5f); }
static inline uint16_t rdU16(const uint8_t*b,size_t&p){ uint16_t v=(b[p]<<8)|b[p+1]; p+=2; return v; }

int      curChannel = 1;              // channel the radio is currently parked on

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t*, const uint8_t* d, int len) {
#else
void onRecv(const uint8_t*, const uint8_t* d, int len) {
#endif
  if (len < 5 || d[0] != MSG_MIRROR) return;
  lastRxMs = millis();                 // valid frame -> this channel is correct
  lastGoodChannel = curChannel;        // remember where we found Bruce
  uint8_t seq = d[1], idx = d[2], cnt = d[3];
  const uint8_t* payload = d + 4;
  int plen = len - 4;
  if (cnt == 0 || cnt > 64 || idx >= cnt) return;
  if (seq != curSeq) { curSeq = seq; fragTotal = cnt; fragGot = 0; memset(fragSeen,0,sizeof(fragSeen)); }
  if (fragSeen[idx]) return;
  size_t off = (size_t)idx * CHUNK_MAX;
  if (off + plen > ASM_MAX) return;
  memcpy(asmBuf + off, payload, plen);
  fragSeen[idx] = true; fragLen[idx] = plen; fragGot++;
  if (fragGot == fragTotal && !frameReady) {
    size_t total = (size_t)(fragTotal - 1) * CHUNK_MAX + fragLen[fragTotal - 1];
    if (total <= ASM_MAX) { memcpy(workBuf, asmBuf, total); frameLen = total; frameReady = true; }
  }
}

bool replay(const uint8_t* b, size_t n) {
  { size_t i = 0; bool hasContent = false;
    while (i + 3 <= n) {
      if (b[i] != LOG_HDR) { i++; continue; }
      uint8_t size = b[i+1];
      if (size < 3 || i + size > n) break;
      if (b[i+2] != SCREEN_INFO) { hasContent = true; break; }
      i += size;
    }
    if (!hasContent) return false;
  }
  borderSeen = false; divSeen = false;
  size_t i = 0;
  while (i + 3 <= n) {
    if (b[i] != LOG_HDR) { i++; continue; }
    uint8_t size = b[i+1];
    uint8_t fn   = b[i+2];
    if (size < 3 || i + size > n) break;
    size_t p = i + 3;
    switch (fn) {
      case SCREEN_INFO: { srcW = rdU16(b,p); srcH = rdU16(b,p); computeScale(); canvas.fillScreen(TFT_BLACK); } break;
      case FILLSCREEN: { uint16_t c=rdU16(b,p); canvas.fillScreen(c); } break;
      case DRAWRECT: case FILLRECT: {
        int x=rdU16(b,p),y=rdU16(b,p),w=rdU16(b,p),h=rdU16(b,p); uint16_t c=rdU16(b,p);
        if (fn==FILLRECT) canvas.fillRect(SX(x),SY(y),SC(w),SC(h),c); else canvas.drawRect(SX(x),SY(y),SC(w),SC(h),c);
      } break;
      case DRAWROUNDRECT: case FILLROUNDRECT: {
        int x=rdU16(b,p),y=rdU16(b,p),w=rdU16(b,p),h=rdU16(b,p),r=rdU16(b,p); uint16_t c=rdU16(b,p);
        if (fn==FILLROUNDRECT) canvas.fillRoundRect(SX(x),SY(y),SC(w),SC(h),SC(r),c);
        else {
          canvas.drawRoundRect(SX(x),SY(y),SC(w),SC(h),SC(r),c);
          // Bruce's outer border: a rounded rect anchored a few px from the
          // top-left corner (x,y ~= 5) that spans most of the screen. Use
          // absolute corner thresholds so it matches regardless of src dims.
          if (x <= 12 && y <= 12 && w >= srcW - (srcW/4) && h >= srcH - (srcH/4)) {
            bX=x; bY=y; bW=w; bH=h; bR=r; bColor=c; haveBorder=true; borderSeen=true;
          }
        }
      } break;
      case DRAWCIRCLE: case FILLCIRCLE: {
        int x=rdU16(b,p),y=rdU16(b,p),r=rdU16(b,p); uint16_t c=rdU16(b,p);
        if (fn==FILLCIRCLE) canvas.fillCircle(SX(x),SY(y),SC(r),c); else canvas.drawCircle(SX(x),SY(y),SC(r),c);
      } break;
      case DRAWTRIANGLE: case FILLTRIANGLE: {
        int x1=rdU16(b,p),y1=rdU16(b,p),x2=rdU16(b,p),y2=rdU16(b,p),x3=rdU16(b,p),y3=rdU16(b,p); uint16_t c=rdU16(b,p);
        if (fn==FILLTRIANGLE) canvas.fillTriangle(SX(x1),SY(y1),SX(x2),SY(y2),SX(x3),SY(y3),c); else canvas.drawTriangle(SX(x1),SY(y1),SX(x2),SY(y2),SX(x3),SY(y3),c);
      } break;
      case DRAWELIPSE: case FILLELIPSE: {
        int x=rdU16(b,p),y=rdU16(b,p),rx=rdU16(b,p),ry=rdU16(b,p); uint16_t c=rdU16(b,p);
        if (fn==FILLELIPSE) canvas.fillEllipse(SX(x),SY(y),SC(rx),SC(ry),c); else canvas.drawEllipse(SX(x),SY(y),SC(rx),SC(ry),c);
      } break;
      case DRAWLINE: {
        int x=rdU16(b,p),y=rdU16(b,p),x1=rdU16(b,p),y1=rdU16(b,p); uint16_t c=rdU16(b,p);
        canvas.drawLine(SX(x),SY(y),SX(x1),SY(y1),c);
        // Status-bar divider: horizontal line near top spanning most of width.
        if (y==y1 && y >= srcH/8 && y <= srcH/3 && (x1-x) >= (srcW*7)/10) {
          dX0=x; dY=y; dX1=x1; dColor=c; haveDiv=true; divSeen=true;
        }
      } break;
      case DRAWPIXEL: {
        int x=rdU16(b,p),y=rdU16(b,p); uint16_t c=rdU16(b,p);
        int w = SC(1); if (w < 1) w = 1;
        canvas.fillRect(SX(x), SY(y), w, w, c);
      } break;
      case DRAWFASTVLINE: { int x=rdU16(b,p),y=rdU16(b,p),h=rdU16(b,p); uint16_t c=rdU16(b,p); canvas.drawFastVLine(SX(x),SY(y),SC(h),c); } break;
      case DRAWFASTHLINE: { int x=rdU16(b,p),y=rdU16(b,p),w=rdU16(b,p); uint16_t c=rdU16(b,p); canvas.drawFastHLine(SX(x),SY(y),SC(w),c); } break;
      case DRAWARC: {
        int x=rdU16(b,p),y=rdU16(b,p),r=rdU16(b,p),ir=rdU16(b,p),a0=rdU16(b,p),a1=rdU16(b,p);
        uint16_t fg=rdU16(b,p); rdU16(b,p);
        canvas.drawArc(SX(x),SY(y),SC(r),SC(ir),a0+90,a1+90,fg);   // TFT_eSPI->LovyanGFX +90
      } break;
      case DRAWWIDELINE: {
        int ax=rdU16(b,p),ay=rdU16(b,p),bx=rdU16(b,p),by=rdU16(b,p),wd=rdU16(b,p);
        uint16_t fg=rdU16(b,p); rdU16(b,p);
        canvas.drawWideLine(SX(ax),SY(ay),SX(bx),SY(by),SC(wd)<1?1:SC(wd),fg);
      } break;
      case DRAWCENTRESTRING: case DRAWRIGHTSTRING: case DRAWSTRING: case PRINT: {
        int x=rdU16(b,p),y=rdU16(b,p),ts=rdU16(b,p); uint16_t fc=rdU16(b,p),bg=rdU16(b,p);
        size_t slen=(i+size)-p; char str[96]; size_t sl=slen<95?slen:95; memcpy(str,b+p,sl); str[sl]=0;
        int ss=(int)(ts*gScale+0.5f); if(ss<1) ss=1;
        canvas.setTextSize(ss); canvas.setTextColor(fc,bg);
        if (fn==DRAWCENTRESTRING){ canvas.setTextDatum(TC_DATUM); canvas.drawString(str,SX(x),SY(y)); }
        else if (fn==DRAWRIGHTSTRING){ canvas.setTextDatum(TR_DATUM); canvas.drawString(str,SX(x),SY(y)); }
        else if (fn==DRAWSTRING){ canvas.setTextDatum(TL_DATUM); canvas.drawString(str,SX(x),SY(y)); }
        else { canvas.setTextDatum(TL_DATUM); canvas.setCursor(SX(x),SY(y)); canvas.print(str); }
      } break;
      case DRAWIMAGE: default: break;
    }
    i += size;
  }
  // If eviction dropped the border/divider this frame, redraw from cache.
  if (haveBorder && !borderSeen) canvas.drawRoundRect(SX(bX),SY(bY),SC(bW),SC(bH),SC(bR),bColor);
  if (haveDiv && !divSeen)       canvas.drawLine(SX(dX0),SY(dY),SX(dX1),SY(dY),dColor);
  return true;
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);   // never block on USB-CDC if no host is reading
  delay(800);
  Serial.println("\nSC05_X mirror receiver");

  tft.init(); tft.setRotation(1); tft.setBrightness(255);
  tft.fillScreen(TFT_BLACK);

  canvas.setPsram(true);
  canvas.setColorDepth(16);
  if (!canvas.createSprite(DST_W, DST_H)) {
    Serial.println("sprite alloc FAILED");
    tft.setTextColor(TFT_RED); tft.drawString("sprite alloc FAILED",10,10);
  }
  canvas.setTextFont(1);
  canvas.fillScreen(TFT_BLACK);
  canvas.pushSprite(0,0);

  WiFi.mode(WIFI_STA); WiFi.disconnect();
  Serial.print("STA MAC: "); Serial.println(WiFi.macAddress());
  // Set the initial channel with the safe wrap (promiscuous only momentarily).
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(HOP_CHANNELS[0], WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
  curChannel = HOP_CHANNELS[0];
  lastGoodChannel = HOP_CHANNELS[0];
  lastHopMs = millis();

  if (esp_now_init()!=ESP_OK){ Serial.println("esp_now_init FAILED"); return; }
  esp_now_register_recv_cb(onRecv);

  tft.setTextColor(TFT_WHITE); tft.drawString("waiting for Cardputer...",10,10);
  Serial.printf("ready, channel %u\n", ESPNOW_CHANNEL);
}

// SAFE channel switch: briefly toggle promiscuous around set_channel so we
// never call set_channel while promiscuous capture is active under load (that
// is the deadlock). Keep promiscuous OFF the rest of the time.
static void safeSetChannel(int ch) {
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
}

void loop() {
  // Channel auto-follow using the SAFE hop pattern (no deadlock under Wi-Fi load)
  uint32_t now = millis();
  bool searching = (now - lastRxMs > LOST_TIMEOUT_MS);
  if (searching && now - lastHopMs > HOP_DWELL_MS) {
    if (!triedLastGood) { curChannel = lastGoodChannel; triedLastGood = true; }
    else { hopIdx = (hopIdx + 1) % NUM_HOP; curChannel = HOP_CHANNELS[hopIdx]; }
    safeSetChannel(curChannel);
    lastHopMs = now;
  }
  if (!searching) triedLastGood = false;

  if (frameReady) {
    if (replay(workBuf, frameLen)) canvas.pushSprite(0,0);
    frameReady = false;
  }

  delay(2);
}
