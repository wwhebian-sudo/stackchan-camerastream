/*
 * StackChan (M5Stack CoreS3 / GC0308) 局域网 MJPEG 摄像头 + 远程转头云台
 *
 * 构建：PlatformIO  espressif32@6.10.0 / board = m5stack-cores3
 * 依赖：全部来自 Arduino-ESP32 2.0.17 内置 + 本工程 src/servo/ 下的
 *       Feetech SCSCL 驱动（来自 M5Stack/StackChan-BSP，MIT 许可）
 *
 * 画面：  /           观看页（方向按钮 + 踢下线/接管按钮，画面走 81 端口 MJPEG）
 *        /snapshot   单张 JPEG
 *        :81/stream  MJPEG 实时流（独立 httpd 实例，只允许一个观看者）
 * 观看：  /takeover?token=  把画面抢给自己，踢掉其他设备
 *        /viewer           返回当前观看者 token / 流状态（网页心跳用）
 *        /release?token=   主动释放画面
 * 云台：  /move?x=&y=  绝对角度（度）
 *        /nudge?dx=&dy= 相对步进（度）
 *        /home        归中
 *        /status      当前角度与舵机状态 JSON
 *
 * 为什么只允许一个观看者：esp_http_server 每个实例只有一个 task，81 端口的
 * /stream 是阻塞式长连接，第二个连接根本排不进队（表现为「多个设备打开就不显示」）。
 * 因此用「单一活跃观看者」模型：新设备打开页面自动接管，或点红色按钮手动抢回，
 * 旧流检测到 token 变更会立刻结束并关闭 socket，把 task 让给新设备。
 *
 * 水平范围 -90..90 度，垂直 0..85 度（比官方上限保守，避免撞机身）。
 *
 * WiFi：固件里不预置任何凭据（公开版，谁刷谁配）。首次开机直接开 AP
 *      「StackChan-Setup / 12345678」，手机连上后浏览器访问 192.168.4.1 填家里的 WiFi；
 *      凭据只存在本机 NVS 里。想换网：开机 5 秒内按住屏幕，或串口敲 forget。
 *
 * 屏幕（v1.0.1 新增）：
 *   开机 → 标题 + 自检日志（屏幕 / 舵机 / 摄像头 / WiFi）
 *   连上网 → 全屏取景画面 + 底部地址栏（手机在观看时提示被接管）
 *   没网   → 配网引导页（热点名 / 密码 / 192.168.4.1 大字提示）
 *   出错   → 红屏说明原因，不再黑屏静默重启
 *   串口 115200 命令：rot 1|3（取景方向）, swap（颜色字节序）, setup, forget, ip, status, help
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Wire.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <esp_wifi.h>
#include <M5Unified.h>
#include "img_converters.h"
#include "servo/SCSCL.h"

#define FW_VERSION "v1.0.2"

static const char *WIFI_SSID = "";   // 留空 = 首次开机进配网热点，网页里填自己的 Wi-Fi
static const char *WIFI_PASS = "";
static const char *AP_SSID   = "StackChan-Setup";
static const char *AP_PASS   = "12345678";

/* CoreS3 内置 GC0308 的 DVP 引脚（与 M5Stack 官方 CoreS3-UserDemo 一致） */
#define CAM_PIN_PWDN  (-1)
#define CAM_PIN_RESET (-1)
#define CAM_PIN_XCLK   2
#define CAM_PIN_SIOD  12
#define CAM_PIN_SIOC  11
#define CAM_PIN_D7    47
#define CAM_PIN_D6    48
#define CAM_PIN_D5    16
#define CAM_PIN_D4    15
#define CAM_PIN_D3    42
#define CAM_PIN_D2    41
#define CAM_PIN_D1    40
#define CAM_PIN_D0    39
#define CAM_PIN_VSYNC 46
#define CAM_PIN_HREF  38
#define CAM_PIN_PCLK  45

/* PY32 IO 扩展器：内部 I2C 0x6F @100kHz，SDA=12 / SCL=11，pin0 = VM EN（舵机电源） */
#define PY32_ADDR        0x6F
#define PY32_REG_VERSION 0x02
#define PY32_REG_DIR_L   0x03
#define PY32_REG_OUT_L   0x05
#define PY32_REG_PU_L    0x09
#define PY32_REG_PD_L    0x0B

/* SCS0009 舵机：UART1 @1Mbps, TX=6 / RX=7, ID1=水平 ID2=垂直 */
#define SERVO_ZERO_YAW   460
#define SERVO_ZERO_PITCH 620
#define SERVO_RAW_MIN    0
#define SERVO_RAW_MAX    1000
#define YAW_MIN_DEG     (-90)
#define YAW_MAX_DEG     90
#define PITCH_MIN_DEG   0
#define PITCH_MAX_DEG   85

static Preferences prefs;
static WebServer configServer(80);
static SCSCL scs;
static SemaphoreHandle_t servoMutex = nullptr;
static bool servoReady = false;
static int curYawDeg = 0, curPitchDeg = 0;
static int lastYawAck = 0, lastPitchAck = 0;
static const char *BOUNDARY = "stackchan";

/*
 * 单一活跃观看者状态。32 位对齐读写在 ESP32 上是原子的，volatile 足够：
 * 81 端口 httpd task 读，80 端口 httpd task 写，双方都不做「读-改-写」复合操作。
 * g_activeToken == 0 表示当前无人占用画面。
 */
#define GUEST_TOKEN 0xFFFFFFFEu          /* 旧页面/直连 :81/stream（无 token）的伪 token */
static volatile uint32_t g_activeToken = 0;
static volatile uint32_t g_epoch = 0;
static volatile bool     g_streaming = false;

/* ==========================================================================
 * 屏幕 UI
 * CoreS3 的 LCD 由 AXP2101 的 DLDO1 供电，必须走 M5Unified 初始化才有背光；
 * 初始化完立刻把内部 I2C（GPIO11/12）释放出来，交还给 PY32 与摄像头 SCCB。
 * ========================================================================== */

/* CoreS3 面板 offset_rotation=3，rotation 1 就是 320x240 横屏（StackChan 正装朝向） */
#define UI_W 320
#define UI_H 240

static uint16_t C_BG, C_CARD, C_TXT, C_MUT, C_ACC, C_OK, C_WARN, C_ERR;
static M5Canvas prevCanvas(&M5.Display);
static bool prevReady = false;
static int  previewRot = 1;        /* 1 正常 / 2 翻转 180° / 3 水平镜像 / 4 垂直镜像 */
static bool previewSwap = false;   /* 颜色字节序反了就置 true */
static uint32_t lastPrevMs = 0;
static int uiLogY = 0;
static bool uiLive = false;
static bool uiStreamBar = false;
static char uiUrl[48] = "";

static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

static void uiInit() {
  auto cfg = M5.config();
  cfg.internal_imu = false;
  cfg.internal_rtc = false;
  cfg.internal_mic = false;
  cfg.internal_spk = false;
  cfg.external_imu = false;
  cfg.external_rtc = false;
  cfg.led_brightness = 0;
  M5.begin(cfg);

  C_BG   = rgb565(8, 11, 16);
  C_CARD = rgb565(22, 27, 35);
  C_TXT  = rgb565(232, 238, 245);
  C_MUT  = rgb565(138, 152, 165);
  C_ACC  = rgb565(76, 141, 255);
  C_OK   = rgb565(61, 220, 132);
  C_WARN = rgb565(255, 180, 84);
  C_ERR  = rgb565(255, 92, 92);

  M5.Display.setRotation(1);        /* StackChan 上屏是竖着的 240x320 */
  M5.Display.setBrightness(200);
  M5.Display.fillScreen(C_BG);

  prevCanvas.setPsram(true);
  prevCanvas.setColorDepth(16);
  prevReady = (prevCanvas.createSprite(UI_W, UI_H) != nullptr);

  Serial.printf("[ui] board=%d size=%dx%d sprite=%s\n", (int)M5.Display.getBoard(),
                M5.Display.width(), M5.Display.height(), prevReady ? "ok" : "FAIL");
}

/* 触摸屏和 PY32 用的是同一根内部 I2C(GPIO11/12)，一旦交给舵机/摄像头就再也读不到触摸。
 * 所以「重新配网」的入口只能在开机最早的这几秒里做，用完立刻释放总线。 */
static void uiReleaseI2C() { M5.In_I2C.release(); }

static void wifiForget();   /* 定义在后面，串口 forget 命令要用 */

/* 开机 5 秒的选择屏：按住屏幕 1 秒 = 清掉旧 WiFi 重新配网，不管就正常启动 */
static bool uiReprovisionAsk() {
  auto& d = M5.Display;
  const int cx = UI_W / 2;
  d.fillScreen(C_BG);
  d.setTextDatum(middle_center);

  d.setFont(&fonts::efontCN_16_b);
  d.setTextColor(C_TXT);
  d.drawString("换 WiFi 就按住屏幕", cx, 84);

  d.setFont(&fonts::efontCN_12);
  d.setTextColor(C_MUT);
  d.drawString("按住进入配网，松手直接启动", cx, 110);

  d.fillRoundRect(cx - 76, 138, 152, 52, 26, C_CARD);
  d.setFont(&fonts::efontCN_16_b);
  d.setTextColor(C_ACC);
  d.drawString("按住这里", cx, 164);

  uint32_t t0 = millis(), hold = 0;
  char buf[48];
  int lastLeft = -1;
  while (millis() - t0 < 5000) {
    M5.update();
    if (M5.Touch.getCount() > 0) {
      if (!hold) hold = millis();
      if (millis() - hold >= 1000) return true;   /* 按住满 1 秒：确认重配网 */
    } else {
      hold = 0;
    }
    int left = 5 - (int)((millis() - t0) / 1000);
    if (left < 0) left = 0;
    if (left != lastLeft) {
      lastLeft = left;
      snprintf(buf, sizeof(buf), "%d 秒后自动启动", left);
      d.setFont(&fonts::efontCN_12);
      d.setTextColor(C_MUT);
      d.fillRect(cx - 80, 202, 160, 18, C_BG);
      d.drawString(buf, cx, 211);
    }
    delay(30);
  }
  return false;
}

static void uiSplash() {
  auto& d = M5.Display;
  d.fillScreen(C_BG);
  d.setTextDatum(middle_center);
  d.setFont(&fonts::efontCN_12);
  d.setTextColor(C_MUT);
  d.drawString("M5Stack CoreS3  ·  " FW_VERSION, UI_W / 2, 74);

  d.setFont(&fonts::efontCN_16_b);
  d.setTextColor(C_TXT);
  d.setTextSize(2);
  d.drawString("StackChan", UI_W / 2, 108);
  d.setTextSize(1);

  d.setFont(&fonts::efontCN_16);
  d.setTextColor(C_ACC);
  d.drawString("摄像头 · 云台", UI_W / 2, 142);

  d.setTextDatum(top_left);
  d.drawFastHLine(40, 162, UI_W - 80, C_CARD);
  uiLogY = 174;
}

/* state: 0 普通(灰) / 1 成功(绿) / 2 失败(红) */
static void uiLog(const char* txt, int state) {
  auto& d = M5.Display;
  if (uiLogY == 0) uiLogY = 174;
  if (uiLogY > UI_H - 14) return;
  d.setFont(&fonts::efontCN_12);
  d.setTextDatum(top_left);
  d.setTextColor(state == 1 ? C_OK : (state == 2 ? C_ERR : C_MUT));
  d.drawString(txt, 40, uiLogY);
  uiLogY += 14;
}

static void uiFail(const char* title, const char* hint) {
  auto& d = M5.Display;
  d.fillScreen(C_BG);
  d.fillRect(0, 0, UI_W, 4, C_ERR);
  d.setTextDatum(top_left);
  d.setFont(&fonts::efontCN_16_b);
  d.setTextColor(C_ERR);
  d.setTextSize(2);
  d.drawString(title, 20, 24);
  d.setTextSize(1);
  d.setFont(&fonts::efontCN_16);
  d.setTextColor(C_TXT);
  d.setCursor(20, 76);
  d.setTextWrap(true);
  d.print(hint);
  d.setTextWrap(false);
  d.setFont(&fonts::efontCN_12);
  d.setTextColor(C_MUT);
  d.setCursor(20, UI_H - 26);
  d.print("串口 115200 可看详细日志");
}

static void uiSetupScreen() {
  auto& d = M5.Display;
  d.fillScreen(C_BG);
  d.setTextDatum(top_left);

  d.fillRect(0, 0, UI_W, 4, C_ACC);

  d.setFont(&fonts::efontCN_12);
  d.setTextColor(C_MUT);
  d.drawString("STACKCHAN CAM  " FW_VERSION, 16, 10);

  d.setFont(&fonts::efontCN_16_b);
  d.setTextColor(C_TXT);
  d.setTextSize(2);
  d.drawString("配网模式", 16, 28);
  d.setTextSize(1);

  d.setFont(&fonts::efontCN_16);
  d.setTextColor(C_WARN);
  d.drawString("还没连上 WiFi · 用手机给它配一下", 16, 68);

  /* 步骤 1：连热点 */
  d.fillRoundRect(12, 96, 146, 84, 10, C_CARD);
  d.setFont(&fonts::efontCN_12);
  d.setTextColor(C_MUT);
  d.drawString("1  手机连这个热点", 24, 104);
  d.setFont(&fonts::efontCN_16_b);
  d.setTextColor(C_ACC);
  d.drawString(AP_SSID, 24, 122);
  d.setFont(&fonts::efontCN_12);
  d.setTextColor(C_MUT);
  d.drawString("密码", 24, 152);
  d.setTextColor(C_TXT);
  d.drawString(AP_PASS, 56, 152);

  /* 步骤 2：打开配网页 */
  d.fillRoundRect(166, 96, 142, 84, 10, C_CARD);
  d.setFont(&fonts::efontCN_12);
  d.setTextColor(C_MUT);
  d.drawString("2  浏览器打开", 178, 104);
  d.setFont(&fonts::efontCN_16_b);
  d.setTextColor(C_TXT);
  d.drawString("192.168.4.1", 178, 122);
  d.setFont(&fonts::efontCN_12);
  d.setTextColor(C_MUT);
  d.drawString("选 2.4G 的 WiFi", 178, 152);

  d.setFont(&fonts::efontCN_12);
  d.setTextColor(C_MUT);
  d.drawString("填密码保存后设备自动重启，进下一页显示取景画面", 16, 194);
  d.drawString("配网热点密码固定 12345678 · 串口 115200 可看日志", 16, 214);
}

/* 底部地址条 + 状态；isStream 表示手机正在拉流 */
template <typename D>
static void uiDrawBar(D& d, bool isStream) {
  const int y = UI_H - 52;
  d.fillRect(0, y, UI_W, 52, C_BG);
  d.drawFastHLine(0, y, UI_W, C_CARD);

  d.setFont(&fonts::efontCN_16_b);
  d.setTextColor(C_TXT);
  d.setTextDatum(top_left);
  d.drawString(uiUrl, 12, y + 6);

  d.setFont(&fonts::efontCN_12);
  if (isStream) {
    d.setTextColor(C_WARN);
    d.drawString("手机正在观看 · 画面已交给浏览器 :81/stream", 12, y + 30);
  } else if (servoReady) {
    d.setTextColor(C_OK);
    d.drawString("取景中 · 舵机正常 · 手机浏览上面的地址即可观看", 12, y + 30);
  } else {
    d.setTextColor(C_ERR);
    d.drawString("取景中 · 舵机无响应（云台不可用，画面仍可看）", 12, y + 30);
  }
}

template <typename D>
static void uiTopBadge(D& d) {
  d.fillRect(0, 0, UI_W, 20, C_BG);
  d.setFont(&fonts::efontCN_12);
  d.setTextDatum(top_left);
  d.setTextColor(C_ACC);
  d.drawString("STACKCHAN CAM", 10, 4);
  d.setTextDatum(top_right);
  d.setTextColor(C_MUT);
  d.drawString("MJPEG", UI_W - 10, 4);
  d.setTextDatum(top_left);
}

/* 取一帧 320x240 RGB565 直接铺满屏幕（可选镜像 / 字节序翻转） */
static bool previewFrame() {
  if (!prevReady || g_streaming) return false;
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return false;

  bool ok = false;
  if (fb->format == PIXFORMAT_RGB565 && fb->width == UI_W && fb->height == UI_H) {
    const uint16_t* s = (const uint16_t*)fb->buf;
    uint16_t* d = (uint16_t*)prevCanvas.getBuffer();
    if (previewRot == 1 && !previewSwap) {
      memcpy(d, s, sizeof(uint16_t) * UI_W * UI_H);       /* 最常见路径：原样 memcpy */
    } else {
      for (int y = 0; y < UI_H; y++) {
        uint16_t* drow = d + y * UI_W;
        const int sy = (previewRot == 2 || previewRot == 4) ? (UI_H - 1 - y) : y;
        const uint16_t* srow = s + sy * UI_W;
        if (previewRot == 3 || previewRot == 4) {          /* 镜像 */
          for (int x = 0; x < UI_W; x++) {
            uint16_t v = srow[UI_W - 1 - x];
            drow[x] = previewSwap ? __builtin_bswap16(v) : v;
          }
        } else if (previewSwap) {
          for (int x = 0; x < UI_W; x++) drow[x] = __builtin_bswap16(srow[x]);
        } else {
          memcpy(drow, srow, sizeof(uint16_t) * UI_W);
        }
      }
    }
    ok = true;
  }
  esp_camera_fb_return(fb);
  if (!ok) return false;

  /* 文字直接画进画布再一次性推屏，避免"先出图再叠字"造成的闪烁 */
  uiTopBadge(prevCanvas);
  uiDrawBar(prevCanvas, false);
  prevCanvas.pushSprite(0, 0);
  uiStreamBar = false;
  return true;
}

static void uiLoop() {
  if (g_streaming) {
    if (!uiStreamBar) {          /* 刚被手机接管：只改底部提示，别抢摄像头帧 */
      uiStreamBar = true;
      uiDrawBar(M5.Display, true);
    }
    return;
  }
  uint32_t now = millis();
  if (now - lastPrevMs < 150) return;   /* 约 6fps，别跟 MJPEG 抢带宽 */
  lastPrevMs = now;
  bool got = previewFrame();
  static uint32_t okN = 0, failN = 0;   /* 取景统计：串口能看出摄像头到底有没有出帧 */
  if (got) okN++; else failN++;
  if ((okN + failN) % 300 == 0) Serial.printf("[ui] preview ok=%u fail=%u\n", okN, failN);
}

/* 串口调取景方向：拿到设备插 USB 敲 rot 3 就能翻转 */
static void uiHandleCmd(const String& cmd) {
  if (cmd.startsWith("rot ")) {
    int v = cmd.charAt(4) - '0';
    if (v >= 1 && v <= 4) {
      previewRot = v;
      prefs.begin("ui", false); prefs.putInt("rot", previewRot); prefs.end();
      Serial.printf("[ui] preview mode = %d (1 正常 2 翻转 3 水平镜像 4 垂直镜像)\n", previewRot);
    }
  } else if (cmd == "swap") {
    previewSwap = !previewSwap;
    prefs.begin("ui", false); prefs.putBool("swap", previewSwap); prefs.end();
    Serial.printf("[ui] color swap = %d\n", previewSwap);
  } else if (cmd == "forget") {
    Serial.println("[cmd] clearing wifi credentials, rebooting into portal");
    wifiForget();
    delay(400);
    ESP.restart();
  } else if (cmd == "setup") {
    uiSetupScreen();          /* 只画配网页，不动 WiFi，复位即可回到取景 */
    uiLive = false;
    Serial.println("[ui] setup page preview (reset to return)");
  } else if (cmd == "ip") {
    Serial.printf("[net] %s  ip=%s  rssi=%d\n", WiFi.status() == WL_CONNECTED ? "STA" : "AP",
                  WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str()
                                                : WiFi.softAPIP().toString().c_str(),
                  WiFi.RSSI());
  } else if (cmd == "status") {
    Serial.printf("[st] servo=%d streaming=%d viewer=%lu heap=%u\n", servoReady,
                  g_streaming, (unsigned long)g_activeToken, (unsigned)ESP.getFreeHeap());
  } else if (cmd == "help") {
    Serial.println("[cmd] rot 1..4（1 正常 / 2 翻转 / 3 水平镜像 / 4 垂直镜像）| swap | setup | forget | ip | status");
  } else if (cmd.length()) {
    Serial.println("[cmd] unknown, try: rot 1|3 / swap / setup / forget / ip / status");
  }
}

static const char INDEX_HTML[] = R"rawliteral(
<!doctype html><html lang="zh"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>StackChan Camera</title>
<style>
body{margin:0;background:#111;color:#eee;font-family:system-ui,sans-serif;text-align:center}
h2{font-weight:500;font-size:16px;margin:12px}
img{max-width:100%;height:auto;display:block;margin:0 auto;min-height:120px;background:#000}
.pad{display:grid;grid-template-columns:repeat(3,64px);gap:8px;justify-content:center;margin:14px auto}
button{background:#2a2a2a;color:#eee;border:1px solid #444;border-radius:8px;font-size:15px;padding:12px 0;cursor:pointer}
button:active{background:#378add}button.home{background:#185fa5;color:#fff}
#bar{display:flex;gap:8px;justify-content:center;flex-wrap:wrap;margin:10px}
#bar button{padding:10px 14px;font-size:14px}
button.take{background:#b3261e;color:#fff;border-color:#b3261e;font-weight:600}
button.take:active{background:#d33a30}button.free{background:#333;color:#ccc}
#own{font-size:13px;padding:8px;margin:8px 12px;border-radius:6px;line-height:1.5}
#own.live{background:#12351f;color:#8fe0a8}#own.off{background:#3a2410;color:#ffc987}
select{background:#2a2a2a;color:#eee;border:1px solid #444;border-radius:6px;padding:6px;font-size:14px}
#st{font-size:13px;color:#9ad;margin:10px}a{color:#8cf}small{color:#888}
</style></head><body>
<h2>StackChan 摄像头 · 云台</h2>
<div id="own" class="off">连接中…</div>
<img id="cam" alt="live">
<div id="bar">
  <button id="take" class="take">踢掉其他设备 / 接管画面</button>
  <button id="free" class="free">释放画面</button>
</div>
<div class="pad">
  <span></span><button data-move="0,1">上</button><span></span>
  <button data-move="-1,0">左</button><button class="home" data-home="1">归中</button><button data-move="1,0">右</button>
  <span></span><button data-move="0,-1">下</button><span></span>
</div>
<div>每步 <select id="step"><option>10</option><option selected>15</option><option>30</option></select> 度</div>
<div id="st">读取状态…</div>
<p><a href="/snapshot">单张抓拍</a><br><small id="mjp"></small></p>
<script>
/*
 * 硬件上 81 端口只能同时服务一条 MJPEG 长连接，所以用「单一活跃观看者」：
 *   - 打开本页自动 /takeover，把上一个设备踢掉（解决多设备打开黑屏）
 *   - 红色按钮随时手动抢回画面
 *   - /viewer 心跳发现 token 不再是自己时，立刻断开长连接并停止快照轮询，
 *     避免旧页面继续占用 81 端口的 httpd task
 *   - MJPEG 连不上时降级为「上一张加载完才发下一张」的串行快照轮询
 */
(function(){
  var el=document.getElementById('cam'), own=document.getElementById('own');
  var BLANK='data:image/gif;base64,R0lGODlhAQABAIAAAAAAAP///yH5BAEAAAAALAAAAAABAAEAAAIBRAA7';
  var token=Math.floor(Math.random()*1000000000)+1;
  var kicked=false, released=false, streamOn=false, fbOn=false, fails=0;
  var hb=null, fbTimer=null, boot=null;
  document.getElementById('mjp').textContent=
    'MJPEG: http://'+location.hostname+':81/stream?token='+token+' （同时只允许一个观看者）';

  function say(t,c){own.textContent=t;own.className=c}
  function api(u){return fetch(u+'&_='+Date.now(),{cache:'no-store'}).then(function(r){return r.json()})}
  function streamUrl(){return 'http://'+location.hostname+':81/stream?token='+token+'&t='+Date.now()}

  function detach(){
    streamOn=false; fbOn=false;
    if(hb){clearTimeout(hb);hb=null}
    if(fbTimer){clearTimeout(fbTimer);fbTimer=null}
    if(boot){clearTimeout(boot);boot=null}
    el.onerror=null; el.src=BLANK;      /* 关键：主动断开 :81 的 MJPEG 长连接 */
  }
  function fallback(){
    if(fbOn||kicked||released)return;
    fbOn=true;
    (function tick(){
      if(kicked||released||!fbOn)return;
      var im=new Image();
      im.onload=function(){if(kicked||released||!fbOn)return;el.src=im.src;fbTimer=setTimeout(tick,40)};
      im.onerror=function(){if(kicked||released||!fbOn)return;fbTimer=setTimeout(tick,400)};
      im.src='/snapshot?token='+token+'&t='+Date.now();
    })();
  }
  function attach(){
    if(kicked||released||streamOn)return;
    streamOn=true; fbOn=false;
    el.onerror=function(){
      streamOn=false;
      if(kicked||released)return;
      if(++fails>=2) fallback();
    };
    el.src=streamUrl();
  }
  function heartbeat(){
    if(hb){clearTimeout(hb);hb=null}
    if(kicked||released)return;
    api('/viewer?x=1').then(function(j){
      if(kicked||released)return;
      if(j.active && j.active!==token){
        kicked=true; detach();
        say('已被其他设备接管（观看者 #'+j.active+'）· 点红色按钮抢回画面','off');
        return;
      }
      if(streamOn) fails=0;
      say('正在观看 · 本设备 #'+token+' · '+(streamOn?'MJPEG 已连接':'等待画面'),'live');
      if(!streamOn&&!fbOn) attach();
      hb=setTimeout(heartbeat,1200);
    }).catch(function(){
      say('设备连接中断，正在重试…','off');
      hb=setTimeout(heartbeat,1500);
    });
  }
  function takeover(){
    kicked=false; released=false; fails=0;
    detach();
    say('正在接管画面…','off');
    api('/takeover?token='+token).then(function(){
      say('已接管画面 · 本设备 #'+token,'live');
      boot=setTimeout(function(){attach();heartbeat()},250);
    }).catch(function(e){say('接管失败: '+e,'off')});
  }
  document.getElementById('take').onclick=takeover;
  document.getElementById('free').onclick=function(){
    api('/release?token='+token).catch(function(){});
    released=true; detach(); say('已释放画面 · 点红色按钮重新观看','off');
  };
  takeover();   /* 打开页面即自动接管：新设备一定能看到画面 */
})();
async function cmd(u){try{const r=await fetch(u);const j=await r.json();
document.getElementById('st').textContent=
  '水平 '+j.x+'° / 垂直 '+j.y+'° · 舵机'+(j.ok?'正常':'无响应')+' · 位置 '+j.rawX+'/'+j.rawY;
}catch(e){document.getElementById('st').textContent='请求失败: '+e}}
document.querySelectorAll('[data-move]').forEach(function(b){b.onclick=function(){
  var s=+document.getElementById('step').value;
  var p=b.dataset.move.split(',').map(Number);
  cmd('/nudge?dx='+(p[0]*s)+'&dy='+(p[1]*s));
}});
document.querySelector('[data-home]').onclick=function(){cmd('/home')};
cmd('/status');
</script></body></html>)rawliteral";

/* ---------------- PY32：舵机供电 ---------------- */

static bool py32Read(uint8_t reg, uint8_t *out) {
  Wire.beginTransmission(PY32_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)PY32_ADDR, (uint8_t)1) != 1) return false;
  *out = Wire.read();
  return true;
}

static bool py32Write(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(PY32_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool py32SetBit(uint8_t reg, uint8_t mask, bool on) {
  uint8_t v = 0;
  if (!py32Read(reg, &v)) return false;
  v = on ? (uint8_t)(v | mask) : (uint8_t)(v & ~mask);
  return py32Write(reg, v);
}

/* 必须在摄像头初始化之前调用：摄像头 SCCB 与内部 I2C 共用 GPIO11/12 */
static bool servoPowerOn() {
  if (!Wire.begin(12, 11, 100000)) {
    Serial.println("[servo] internal I2C init failed");
    return false;
  }
  delay(50);

  bool ready = false;
  for (int i = 0; i < 8; i++) {          /* PY32 上电较慢，最多等约 1.6s */
    uint8_t ver = 0;
    if (py32Read(PY32_REG_VERSION, &ver) && ver != 0 && ver != 0xFF) {
      Serial.printf("[servo] PY32 version 0x%02x\n", ver);
      ready = true;
      break;
    }
    delay(200);
  }
  if (!ready) {
    Serial.println("[servo] PY32 not responding");
    Wire.end();
    return false;
  }

  const uint8_t bit0 = 0x01;
  py32SetBit(PY32_REG_DIR_L, bit0, true);   /* pin0 输出 */
  py32SetBit(PY32_REG_PD_L, bit0, false);   /* 关下拉 */
  py32SetBit(PY32_REG_PU_L, bit0, true);    /* 开上拉 */
  bool ok = py32SetBit(PY32_REG_OUT_L, bit0, true);  /* VM EN = HIGH */
  delay(200);
  Wire.end();                               /* 释放 GPIO11/12 给摄像头 SCCB */
  Serial.printf("[servo] VM EN -> %s\n", ok ? "HIGH" : "FAILED");
  return ok;
}

/* ---------------- 舵机 ---------------- */

static bool servoInit() {
  if (!scs.begin(UART_NUM_1, 1000000, 6, 7)) {
    Serial.println("[servo] UART1 init failed");
    return false;
  }
  delay(50);
  int a1 = scs.EnableTorque(1, 1);
  int a2 = scs.EnableTorque(2, 1);
  Serial.printf("[servo] UART1 OK, torque ack %d/%d\n", a1, a2);
  return a1 > 0 && a2 > 0;
}

/* 角度单位：度。换算与官方 BSP 一致：raw = zero + (deg*10) * 16 / 5 / 10 */
static bool headMoveDeg(int yawDeg, int pitchDeg) {
  if (!servoReady || !servoMutex) return false;
  yawDeg   = constrain(yawDeg, YAW_MIN_DEG, YAW_MAX_DEG);
  pitchDeg = constrain(pitchDeg, PITCH_MIN_DEG, PITCH_MAX_DEG);
  int yaw10   = yawDeg * 10;
  int pitch10 = pitchDeg * 10;
  int yawRaw   = constrain(SERVO_ZERO_YAW   + yaw10   * 16 / 5 / 10, SERVO_RAW_MIN, SERVO_RAW_MAX);
  int pitchRaw = constrain(SERVO_ZERO_PITCH + pitch10 * 16 / 5 / 10, SERVO_RAW_MIN, SERVO_RAW_MAX);

  bool ok = false;
  if (xSemaphoreTake(servoMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
    lastYawAck   = scs.WritePos(1, (uint16_t)yawRaw, 20, 0);
    lastPitchAck = scs.WritePos(2, (uint16_t)pitchRaw, 20, 0);
    xSemaphoreGive(servoMutex);
    ok = lastYawAck > 0 && lastPitchAck > 0;
  }
  curYawDeg = yawDeg;
  curPitchDeg = pitchDeg;
  Serial.printf("[head] x=%d y=%d raw=%d/%d ack=%d/%d\n",
                yawDeg, pitchDeg, yawRaw, pitchRaw, lastYawAck, lastPitchAck);
  return ok;
}

/* ---------------- 摄像头 ---------------- */

static bool initCamera() {
  camera_config_t cfg = {};
  cfg.pin_pwdn     = CAM_PIN_PWDN;
  cfg.pin_reset    = CAM_PIN_RESET;
  cfg.pin_xclk     = CAM_PIN_XCLK;
  cfg.pin_sccb_sda = CAM_PIN_SIOD;
  cfg.pin_sccb_scl = CAM_PIN_SIOC;
  cfg.pin_d7       = CAM_PIN_D7;
  cfg.pin_d6       = CAM_PIN_D6;
  cfg.pin_d5       = CAM_PIN_D5;
  cfg.pin_d4       = CAM_PIN_D4;
  cfg.pin_d3       = CAM_PIN_D3;
  cfg.pin_d2       = CAM_PIN_D2;
  cfg.pin_d1       = CAM_PIN_D1;
  cfg.pin_d0       = CAM_PIN_D0;
  cfg.pin_vsync    = CAM_PIN_VSYNC;
  cfg.pin_href     = CAM_PIN_HREF;
  cfg.pin_pclk     = CAM_PIN_PCLK;

  cfg.xclk_freq_hz  = 20000000;
  cfg.ledc_timer    = LEDC_TIMER_0;
  cfg.ledc_channel  = LEDC_CHANNEL_0;
  cfg.pixel_format  = PIXFORMAT_RGB565;
  cfg.frame_size    = FRAMESIZE_QVGA;
  cfg.jpeg_quality  = 80;
  cfg.fb_count      = 1;   /* 单帧缓冲，降低 cam_task 事件压力 */
  cfg.fb_location   = CAMERA_FB_IN_PSRAM;
  cfg.grab_mode     = CAMERA_GRAB_WHEN_EMPTY;
  cfg.sccb_i2c_port = -1;

  esp_err_t err = esp_camera_init(&cfg);
  if (err != ESP_OK) {
    Serial.printf("[camera] init failed: 0x%x\n", err);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (s && s->set_hmirror) s->set_hmirror(s, 1);
  return true;
}

static bool grabJpeg(uint8_t **out, size_t *len) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return false;
  bool ok = frame2jpg(fb, 80, out, len);
  esp_camera_fb_return(fb);
  return ok;
}

/* ---------------- HTTP ---------------- */

static bool queryInt(httpd_req_t *req, const char *key, int *out) {
  char q[160], v[24];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) return false;
  if (httpd_query_key_value(q, key, v, sizeof(v)) != ESP_OK) return false;
  *out = atoi(v);
  return true;
}

/* 从 query 取观看者 token；没有 token 返回 0（视为旧页面 / 直接访问） */
static uint32_t queryToken(httpd_req_t *req) {
  int t = 0;
  if (!queryInt(req, "token", &t) || t <= 0) return 0;
  return (uint32_t)t;
}

static void sendJson(httpd_req_t *req, const char *json) {
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t indexHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  /* 必须禁用缓存：旧页面没有 takeover 逻辑，会继续抢 81 端口长连接 */
  httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t snapshotHandler(httpd_req_t *req) {
  /* 带 token 的请求若已被接管则拒绝，避免旧页面继续串行轮询消耗 80 端口连接池；
     不带 token 的「单张抓拍」直链始终可用。 */
  uint32_t t = queryToken(req);
  if (t && g_activeToken && g_activeToken != t) {
    httpd_resp_set_status(req, "409 Conflict");
    sendJson(req, "{\"error\":\"taken\"}");
    return ESP_OK;
  }
  uint8_t *jpg = nullptr;
  size_t len = 0;
  if (!grabJpeg(&jpg, &len)) {
    httpd_resp_set_status(req, "500 Internal Server Error");
    return httpd_resp_send(req, "camera busy", HTTPD_RESP_USE_STRLEN);
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  esp_err_t r = httpd_resp_send(req, (const char *)jpg, len);
  free(jpg);
  return r;
}

/* ---------------- 观看者接管 ---------------- */

static esp_err_t takeoverHandler(httpd_req_t *req) {
  uint32_t t = queryToken(req);
  if (!t) {
    httpd_resp_set_status(req, "400 Bad Request");
    sendJson(req, "{\"error\":\"missing token\"}");
    return ESP_OK;
  }
  uint32_t prev = g_activeToken;
  g_activeToken = t;      /* 旧流每帧检查该值，发现变更会自行结束 */
  g_epoch++;
  Serial.printf("[viewer] takeover %lu -> %lu (epoch %lu)\n",
                (unsigned long)prev, (unsigned long)t, (unsigned long)g_epoch);
  char json[96];
  snprintf(json, sizeof(json), "{\"ok\":true,\"active\":%lu,\"epoch\":%lu,\"prev\":%lu}",
           (unsigned long)t, (unsigned long)g_epoch, (unsigned long)prev);
  sendJson(req, json);
  return ESP_OK;
}

static esp_err_t viewerHandler(httpd_req_t *req) {
  char json[128];
  snprintf(json, sizeof(json),
           "{\"active\":%lu,\"epoch\":%lu,\"streaming\":%s,\"freeheap\":%u}",
           (unsigned long)g_activeToken, (unsigned long)g_epoch,
           g_streaming ? "true" : "false", (unsigned)ESP.getFreeHeap());
  sendJson(req, json);
  return ESP_OK;
}

static esp_err_t releaseHandler(httpd_req_t *req) {
  uint32_t t = queryToken(req);
  if (t && g_activeToken == t) {
    g_activeToken = 0;
    g_epoch++;
    Serial.println("[viewer] released");
  }
  char json[96];
  snprintf(json, sizeof(json), "{\"ok\":true,\"active\":%lu,\"epoch\":%lu}",
           (unsigned long)g_activeToken, (unsigned long)g_epoch);
  sendJson(req, json);
  return ESP_OK;
}

/* ---------------- MJPEG ---------------- */

static esp_err_t streamHandler(httpd_req_t *req) {
  uint32_t my = queryToken(req);
  if (!my) my = GUEST_TOKEN;                 /* 无 token 的旧页面 / 直接访问 */
  /* 只有「直连无主」时才自动登记；带 token 的页面一定先调过 /takeover，
     这里不写 g_activeToken，避免与 80 端口的接管请求产生竞态。 */
  if (my == GUEST_TOKEN && g_activeToken == 0) g_activeToken = my;
  if (g_activeToken != my) {                  /* 已有主观看者：立刻 409，别占着 task */
    httpd_resp_set_status(req, "409 Conflict");
    httpd_resp_set_hdr(req, "Connection", "close");
    sendJson(req, "{\"error\":\"taken\"}");
    /* 若不主动关，keep-alive 会把这个 socket 留在 81 端口会话表里，
       旧页面重试几次就会占满 max_open_sockets(=4)。 */
    httpd_sess_trigger_close(req->handle, httpd_req_to_sockfd(req));
    return ESP_OK;
  }

  char ct[96], part[128];
  snprintf(ct, sizeof(ct), "multipart/x-mixed-replace; boundary=%s", BOUNDARY);
  httpd_resp_set_type(req, ct);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "Connection", "close");
  g_streaming = true;
  Serial.printf("[viewer] stream start #%lu\n", (unsigned long)my);

  while (g_activeToken == my) {               /* 被接管时立刻退出，把 task 让给新流 */
    uint8_t *jpg = nullptr;
    size_t len = 0;
    if (!grabJpeg(&jpg, &len)) { delay(20); continue; }
    if (g_activeToken != my) { free(jpg); break; }
    int n = snprintf(part, sizeof(part),
                     "--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                     BOUNDARY, (unsigned)len);
    esp_err_t r = httpd_resp_send_chunk(req, part, n);
    if (r == ESP_OK) r = httpd_resp_send_chunk(req, (const char *)jpg, len);
    if (r == ESP_OK) r = httpd_resp_send_chunk(req, "\r\n", 2);
    free(jpg);
    if (r != ESP_OK) break;
    delay(33);
  }

  g_streaming = false;
  httpd_resp_send_chunk(req, nullptr, 0);     /* 正确结束 chunked 响应 */
  httpd_sess_trigger_close(req->handle, httpd_req_to_sockfd(req));  /* 确保 socket 释放 */
  Serial.printf("[viewer] stream end #%lu (active %lu)\n",
                (unsigned long)my, (unsigned long)g_activeToken);
  return ESP_OK;
}

static esp_err_t sendStatus(httpd_req_t *req) {
  int rawX = -1, rawY = -1;
  if (servoReady && servoMutex && xSemaphoreTake(servoMutex, pdMS_TO_TICKS(300)) == pdTRUE) {
    rawX = scs.ReadPos(1);
    rawY = scs.ReadPos(2);
    xSemaphoreGive(servoMutex);
  }
  char json[192];
  snprintf(json, sizeof(json),
           "{\"ok\":%s,\"x\":%d,\"y\":%d,\"rawX\":%d,\"rawY\":%d,\"ack\":[%d,%d]}",
           (servoReady && lastYawAck > 0 && lastPitchAck > 0) ? "true" : "false",
           curYawDeg, curPitchDeg, rawX, rawY, lastYawAck, lastPitchAck);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t moveHandler(httpd_req_t *req) {
  int x = curYawDeg, y = curPitchDeg, tmp;
  if (queryInt(req, "x", &tmp)) x = tmp;
  if (queryInt(req, "y", &tmp)) y = tmp;
  headMoveDeg(x, y);
  return sendStatus(req);
}

static esp_err_t nudgeHandler(httpd_req_t *req) {
  int dx = 0, dy = 0;
  queryInt(req, "dx", &dx);
  queryInt(req, "dy", &dy);
  headMoveDeg(curYawDeg + dx, curPitchDeg + dy);
  return sendStatus(req);
}

static esp_err_t homeHandler(httpd_req_t *req) {
  headMoveDeg(0, 0);
  return sendStatus(req);
}

/*
 * esp_http_server 是单 task 串行处理所有连接的：任何一个 while(true) 的
 * MJPEG handler 都会独占该 task，让控制请求永远排不进队（表现为按钮点了没反应、
 * 连 TCP 都建不上）。因此这里拆成两个独立 httpd 实例：
 *   80 端口 = 只注册短请求（控制 + 接管/心跳），保证随时可响应
 *   81 端口 = 只注册阻塞式 /stream，独占自己的 task
 * 且 81 端口同一时刻只允许一个观看者：/takeover 改 g_activeToken，
 * 旧流下一帧就会发现并结束，新流随后才有机会被这个 task 接进来。
 */
static httpd_handle_t startApiServer() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.ctrl_port = 32768;
  cfg.stack_size = 8192;
  cfg.max_uri_handlers = 12;
  cfg.max_open_sockets = 12;   /* 兜住旧页面残留的轮询连接，避免占满后按钮失效 */

  httpd_handle_t h = nullptr;
  if (httpd_start(&h, &cfg) != ESP_OK) return nullptr;

  httpd_uri_t u = {};
  u.method = HTTP_GET;
  u.uri = "/";         u.handler = indexHandler;     httpd_register_uri_handler(h, &u);
  u.uri = "/snapshot"; u.handler = snapshotHandler;  httpd_register_uri_handler(h, &u);
  u.uri = "/move";     u.handler = moveHandler;      httpd_register_uri_handler(h, &u);
  u.uri = "/nudge";    u.handler = nudgeHandler;     httpd_register_uri_handler(h, &u);
  u.uri = "/home";     u.handler = homeHandler;      httpd_register_uri_handler(h, &u);
  u.uri = "/status";   u.handler = sendStatus;       httpd_register_uri_handler(h, &u);
  u.uri = "/takeover"; u.handler = takeoverHandler;  httpd_register_uri_handler(h, &u);
  u.uri = "/viewer";   u.handler = viewerHandler;    httpd_register_uri_handler(h, &u);
  u.uri = "/release";  u.handler = releaseHandler;   httpd_register_uri_handler(h, &u);
  return h;
}

static httpd_handle_t startMjpegServer() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 81;
  cfg.ctrl_port = 32769;
  cfg.stack_size = 8192;
  cfg.max_open_sockets = 4;
  cfg.max_uri_handlers = 2;

  httpd_handle_t h = nullptr;
  if (httpd_start(&h, &cfg) != ESP_OK) return nullptr;
  httpd_uri_t u = {};
  u.method = HTTP_GET;
  u.uri = "/stream"; u.handler = streamHandler;
  httpd_register_uri_handler(h, &u);
  return h;
}

/* ---------------- 配网兜底 ---------------- */

static void handleConfigRoot() {
  int n = WiFi.scanNetworks();
  String opts;
  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    s.replace("&", "&amp;"); s.replace("<", "&lt;"); s.replace("\"", "&quot;");
    opts += "<option value=\"" + s + "\">";
  }
  if (n > 0) WiFi.scanDelete();
  String html = "<!doctype html><html lang=\"zh\"><head><meta charset=\"utf-8\">"
                "<meta name=\"viewport\" content=\"width=device-width\">"
                "<title>StackChan 配网</title><style>"
                "body{margin:0;background:#111;color:#eee;font-family:system-ui,sans-serif;text-align:center;padding:24px}"
                "h2{font-weight:500;font-size:16px}input,button{font-size:16px;padding:8px;margin:6px;width:85%;max-width:320px}"
                "button{background:#378add;color:#fff;border:0;border-radius:6px}</style></head><body>"
                "<h2>StackChan 配网</h2><form action=\"/save\" method=\"post\">"
                "<input name=\"ssid\" list=\"nets\" placeholder=\"WiFi 名称（仅 2.4GHz）\" required>"
                "<datalist id=\"nets\">" + opts + "</datalist>"
                "<input name=\"pass\" type=\"password\" placeholder=\"密码\">"
                "<button type=\"submit\">保存并重启</button></form></body></html>";
  configServer.send(200, "text/html; charset=utf-8", html);
}

static void handleConfigSave() {
  String ssid = configServer.arg("ssid");
  String pass = configServer.arg("pass");
  if (!ssid.length()) { configServer.send(400, "text/plain; charset=utf-8", "SSID 不能为空"); return; }
  prefs.begin("stackchan", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();
  configServer.send(200, "text/html; charset=utf-8", "<meta charset=\"utf-8\">已保存，正在重启…");
  delay(800);
  ESP.restart();
}

static void startConfigPortal() {
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS);
  delay(300);
  configServer.on("/", HTTP_GET, handleConfigRoot);
  configServer.on("/save", HTTP_POST, handleConfigSave);
  configServer.begin();
  Serial.printf("[setup] AP %s / %s , open http://%s/\n",
                AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());

  /* 屏幕上把热点信息挂出来，别让人对着黑屏猜 */
  bool blink = false;
  uint32_t t = millis();
  while (true) {
    configServer.handleClient();
    if (millis() - t > 700) {
      t = millis();
      blink = !blink;
      M5.Display.fillCircle(UI_W - 26, 44, 5, blink ? C_OK : C_CARD);
    }
    delay(2);
  }
}

/* WiFi 等待时在同一行刷新，避免日志刷屏 */
static void uiWifiLine(const String& ssid, int tick, int state) {
  auto& d = M5.Display;
  static const char SPIN[] = "|/-\\";
  char buf[64];
  if (state == 0)      snprintf(buf, sizeof(buf), "WiFi  %s %c", ssid.c_str(), SPIN[tick & 3]);
  else if (state == 1) snprintf(buf, sizeof(buf), "WiFi  OK  %s", WiFi.localIP().toString().c_str());
  else                 snprintf(buf, sizeof(buf), "WiFi  连不上");

  d.fillRect(30, uiLogY - 1, UI_W - 40, 14, C_BG);
  d.setFont(&fonts::efontCN_12);
  d.setTextDatum(top_left);
  d.setTextColor(state == 1 ? C_OK : (state == 2 ? C_ERR : C_MUT));
  d.drawString(buf, 40, uiLogY);
}

/* 清掉本机保存的 WiFi：自己的 NVS 记录 + ESP-IDF 底层存的那份，双清才能保证下次真的进配网 */
static void wifiForget() {
  prefs.begin("stackchan", false);
  prefs.clear();
  prefs.end();
  WiFi.persistent(false);
  WiFi.disconnect(true, true);      /* true,true = 关 WiFi 且擦除底层 AP 记录 */
  WiFi.mode(WIFI_OFF);
  esp_wifi_restore();               /* 兜底：恢复出厂 WiFi 配置 */
  delay(200);
  Serial.println("[wifi] credentials cleared");
}

static bool connectWifi() {
  prefs.begin("stackchan", false);
  String ssid = prefs.isKey("ssid") ? prefs.getString("ssid", "") : String(WIFI_SSID);
  String pass = prefs.isKey("pass") ? prefs.getString("pass", "") : String(WIFI_PASS);
  prefs.end();

  /* 公开固件里不带任何预置 WiFi：没配过网就直接进热点，不白等 20 秒 */
  if (ssid.length() == 0) {
    Serial.println("[wifi] no credentials -> config portal");
    return false;
  }

  uiWifiLine(ssid, 0, 0);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  Serial.printf("[wifi] connecting to %s\n", ssid.c_str());
  WiFi.begin(ssid.c_str(), pass.c_str());
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) {
    delay(500);
    uiWifiLine(ssid, i, 0);
  }
  if (WiFi.status() == WL_CONNECTED) { uiWifiLine(ssid, 0, 1); uiLogY += 14; return true; }

  uiWifiLine(ssid, 0, 2);
  return false;
}

void setup() {
  Serial.begin(115200);
  delay(300);

  /*
   * 关键：esp32-camera 的 cam_task 栈很小。若它成为第一个打印 ESP_LOG 的上下文，
   * vprintf 会在那个小栈上首次初始化 newlib stdout 锁（malloc + xQueueCreateMutex），
   * 直接触发 "Stack canary watchpoint triggered (cam_task)" 并反复重启。
   * 这里先在主任务（栈充足）用一次标准 printf 完成锁初始化。
   */
  printf("[boot] stdio lock warmup\n");

  /* 屏幕最先亮起来：M5.begin 里会一并打开 AXP2101 的 DLDO1 背光 */
  uiInit();
  uiSplash();

  /*
   * 公开固件不预置任何 WiFi，第一次开机就走配网热点；已经配过的想换网，
   * 只能靠这个 5 秒窗口（触摸屏和舵机抢同一根 I2C，过了这几秒就再也读不到触摸）。
   */
  bool reprovision = uiReprovisionAsk();
  uiReleaseI2C();
  if (reprovision) {
    wifiForget();
    Serial.println("[wifi] user asked to re-provision -> portal");
    uiSetupScreen();
    startConfigPortal();               /* 不返回 */
  }
  uiSplash();                          /* 抹掉选择屏，重新开始自检日志 */

  Serial.println("\n[boot] StackChan camera + pan/tilt " FW_VERSION);
  if (psramFound()) Serial.printf("[boot] PSRAM %u bytes\n", ESP.getPsramSize());
  else Serial.println("[boot] WARNING: PSRAM not enabled");
  uiLog("屏幕   OK", 1);

  prefs.begin("ui", true);
  previewRot  = prefs.getInt("rot", 1);
  previewSwap = prefs.getBool("swap", false);
  prefs.end();

  servoMutex = xSemaphoreCreateMutex();

  /* 顺序很重要：PY32 用内部 I2C(GPIO11/12)，必须先配置完再释放给摄像头 SCCB */
  bool powerOk = servoPowerOn();
  uiLog(powerOk ? "舵机供电  OK" : "舵机供电  失败", powerOk ? 1 : 2);
  servoReady = servoInit();
  uiLog(servoReady ? "舵机通信  OK" : "舵机通信  无应答", servoReady ? 1 : 2);
  if (!servoReady) Serial.println("[servo] disabled (no ACK)");

  if (!initCamera()) {
    Serial.println("[boot] camera init failed");
    uiFail("摄像头异常", "GC0308 初始化失败。\n\n检查摄像头排线和\n机身连接是否插紧，\n然后重新上电。");
    while (true) delay(1000);
  }
  uiLog("摄像头    OK", 1);
  Serial.println("[boot] camera OK");

  if (servoReady) headMoveDeg(0, 0);   /* 上电归中 */

  if (!connectWifi()) {
    Serial.println("[wifi] FAILED -> starting config portal");
    uiSetupScreen();
    startConfigPortal();               /* 不返回 */
  }
  String ip = WiFi.localIP().toString();
  snprintf(uiUrl, sizeof(uiUrl), "http://%s", ip.c_str());
  Serial.printf("[wifi] connected, IP %s\n", ip.c_str());

  bool apiOk = startApiServer();
  bool mjpOk = startMjpegServer();
  Serial.printf("[http] api(80)=%s mjpeg(81)=%s\n",
                apiOk ? "OK" : "FAIL", mjpOk ? "OK" : "FAIL");
  if (apiOk) Serial.printf("[boot] ready -> http://%s/  (takeover/viewer/release on :80)\n", ip.c_str());
  else Serial.println("[boot] httpd start failed");

  if (!apiOk) {
    uiFail("服务启动失败", "80 / 81 端口没能起来。\n\n断电重启一次，\n还不行就重刷固件。");
    while (true) delay(1000);
  }

  uiLog(mjpOk ? "服务已就绪" : "MJPEG 端口异常", mjpOk ? 1 : 2);
  delay(500);
  uiLive = true;
  lastPrevMs = 0;
}

void loop() {
  if (uiLive) uiLoop();

  static String sbuf;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      sbuf.trim();
      if (sbuf.length()) uiHandleCmd(sbuf);
      sbuf = "";
    } else if (sbuf.length() < 64) {
      sbuf += c;
    }
  }
  delay(2);
}

