/* ============================================================
 *  esp32_ctrl.ino —— 智能窗帘 ESP32 网关
 *  Arduino IDE 2.x + esp32 by Espressif Systems 3.3.x
 *  接线: ESP32 GPIO16(RX2) <- STM32 PA9 (USART1_TX)
 *        ESP32 GPIO17(TX2) -> STM32 PA10(USART1_RX)     GND 共地
 *  协议: 见 protocol.h  [AA][CMD][DATA][CHECK][55]  115200 8N1
 * ============================================================ */
#include <WiFi.h>
#include <WebServer.h>
#include "protocol.h"        // 与 SharedProtocol\protocol.h 同一份

// -------------------- 串口引脚 --------------------
static const int      UART_RX_PIN = 16;   // ESP32 RX2 <- STM32 TX
static const int      UART_TX_PIN = 17;   // ESP32 TX2 -> STM32 RX
static const uint32_t UART_BAUD   = 115200;

// protocol.h 里没有状态枚举（在 STM32 的 curtain.h 里），ESP32 本地定义
enum CurtainState : uint8_t { ST_STOPPED = 0, ST_OPENING = 1, ST_CLOSING = 2, ST_FAULT = 3 };

static const char* STATE_TEXT[4] = {"STOPPED", "OPENING", "CLOSING", "FAULT"};
static const char* STATE_CN[4]   = {"已停止", "正在打开", "正在关闭", "故障"};

// -------------------- 运行时状态 --------------------
static uint8_t  g_state       = ST_STOPPED;
static uint32_t g_lastFrameMs = 0;
static bool     g_hasFrame    = false;
static uint32_t g_lastTxMs    = 0;
static bool     g_waitAck     = false;
static uint32_t g_ackStartMs  = 0;

static const uint32_t LINK_TIMEOUT_MS = 5000;   // 3s 周期上报 → 5s 无帧算掉链
static const uint32_t ACK_TIMEOUT_MS  = 500;
static const uint32_t CMD_MIN_INTERVAL_MS = 200;

static bool linkOk() {
  return g_hasFrame && (millis() - g_lastFrameMs) < LINK_TIMEOUT_MS;
}

// 直接用 protocol.h 的 CALC_CHECK：帧头 ^ 指令 ^ 数据
static inline uint8_t frameCheck(uint8_t cmd, uint8_t data) {
  return (uint8_t)CALC_CHECK(cmd, data);
}

// -------------------- 发送 --------------------
static void sendFrame(uint8_t cmd, uint8_t data) {
  uint8_t f[5] = { FRAME_HEAD, cmd, data, frameCheck(cmd, data), FRAME_TAIL };
  Serial2.write(f, 5);
  Serial.printf("[TX] %02X %02X %02X %02X %02X\n", f[0], f[1], f[2], f[3], f[4]);
  g_lastTxMs = millis();
}

static void curtainCommand(uint8_t act) {       // CURTAIN_STOP / CURTAIN_OPEN / CURTAIN_CLOSE
  if (millis() - g_lastTxMs < CMD_MIN_INTERVAL_MS) return;   // 限流
  sendFrame(CMD_CURTAIN, act);
  g_waitAck = true;  g_ackStartMs = millis();
}

static void queryState() {
  sendFrame(CMD_QUERY, 0);
  g_waitAck = true;  g_ackStartMs = millis();
}

// -------------------- 接收：5 字节帧状态机 --------------------
enum RxStep { RX_HEAD, RX_CMD, RX_DATA, RX_CHECK, RX_TAIL };
static RxStep   rxStep = RX_HEAD;
static uint8_t  rxBuf[5];
static uint32_t rxLastMs = 0;

static void handleFrame(const uint8_t *f) {
  uint8_t cmd = f[1], data = f[2];
  if (cmd == CMD_STATUS) {
    if (data <= 3) g_state = data;
    else Serial.printf("[ERR] 非法状态值 %02X\n", data);
    g_lastFrameMs = millis();  g_hasFrame = true;
    if (g_waitAck) {
      g_waitAck = false;
      Serial.printf("[ACK] %lu ms -> %s\n",
                    (unsigned long)(millis() - g_ackStartMs), STATE_CN[g_state]);
    } else {
      Serial.printf("[RX] 状态 %s\n", STATE_CN[g_state]);   // 周期上报
    }
  } else if (cmd == CMD_FAULT) {
    g_state = ST_FAULT;  g_lastFrameMs = millis();  g_hasFrame = true;
    Serial.printf("[RX] FAULT 上报 data=%02X\n", data);
  } else {
    Serial.printf("[RX] 其它帧 cmd=%02X data=%02X\n", cmd, data);
  }
}

static void pollUart() {
  while (Serial2.available()) {
    uint32_t now = millis();
    uint8_t b = (uint8_t)Serial2.read();

    if (rxStep != RX_HEAD && now - rxLastMs > 50) rxStep = RX_HEAD;  // 半帧超时重同步
    rxLastMs = now;

    switch (rxStep) {
      case RX_HEAD:  if (b == FRAME_HEAD) { rxBuf[0] = b; rxStep = RX_CMD; } break;
      case RX_CMD:   rxBuf[1] = b; rxStep = RX_DATA;  break;
      case RX_DATA:  rxBuf[2] = b; rxStep = RX_CHECK; break;
      case RX_CHECK: rxBuf[3] = b; rxStep = RX_TAIL;  break;
      case RX_TAIL:
        rxBuf[4] = b;  rxStep = RX_HEAD;
        if (b == FRAME_TAIL && rxBuf[3] == frameCheck(rxBuf[1], rxBuf[2])) {
          handleFrame(rxBuf);
        } else {
          Serial.printf("[ERR] 校验失败: %02X %02X %02X %02X %02X\n",
                        rxBuf[0], rxBuf[1], rxBuf[2], rxBuf[3], rxBuf[4]);
          if (b == FRAME_HEAD) { rxBuf[0] = b; rxStep = RX_CMD; }   // 尾字节恰是新帧头
        }
        break;
    }
  }
}

// -------------------- Wi-Fi + Web --------------------
// 1 = AP 热点（手机直连 192.168.4.1）；2 = STA 连路由器
#define WIFI_MODE 1

static const char* AP_SSID = "SmartCurtain";
static const char* AP_PASS = "12345678";     // WPA2 至少 8 位

#if WIFI_MODE == 2
static const char* STA_SSID = "your-ssid";
static const char* STA_PASS = "your-pass";
#endif

WebServer server(80);

static const char INDEX_HTML[] = R"HTML(
<!DOCTYPE html><html lang="zh"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>智能窗帘</title>
<style>
body{font-family:sans-serif;text-align:center;padding:24px;background:#f5f6f8;color:#222}
h2{margin:8px 0 18px}
#st{font-size:28px;font-weight:700;margin:14px 0}
button{font-size:20px;padding:14px 22px;margin:8px;border:0;border-radius:10px;background:#3b82f6;color:#fff}
button.gray{background:#777}
.ok{color:#16a34a}.bad{color:#dc2626}
</style></head><body>
<h2>智能窗帘控制</h2>
<div>状态：<span id="st">--</span></div>
<div id="lk" class="bad">链路：--</div>
<p>
  <button onclick="cmd('open')">开 启</button>
  <button onclick="cmd('stop')" class="gray">停 止</button>
  <button onclick="cmd('close')">关 闭</button>
</p>
<p><button onclick="cmd('query')" class="gray">查询状态</button></p>
<script>
const CN=['已停止','正在打开','正在关闭','故障'];
function poll(){
  fetch('/api/state').then(r=>r.json()).then(j=>{
    document.getElementById('st').textContent = CN[j.state] || ('?'+j.state);
    const k = document.getElementById('lk');
    if (j.link) { k.textContent='链路：正常'; k.className='ok'; }
    else { k.textContent='链路：超时 '+j.age+'ms'; k.className='bad'; }
  }).catch(()=>{document.getElementById('lk').textContent='链路：断开';});
}
function cmd(a){ fetch('/api/cmd?c='+a).then(poll); }
setInterval(poll, 1000); poll();
</script></body></html>
)HTML";

static void handleRoot() { server.send(200, "text/html; charset=utf-8", INDEX_HTML); }

static void handleState() {
  uint32_t age = g_hasFrame ? (millis() - g_lastFrameMs) : 0xFFFFFFFFu;
  String j; j.reserve(96);
  j  = "{\"state\":"; j += String((int)g_state);
  j += ",\"link\":"; j += (linkOk() ? "true" : "false");
  j += ",\"age\":";  j += (unsigned long)age;
  j += "}";
  server.send(200, "application/json", j);
}

static void handleCmd() {
  String c = server.arg("c");
  if      (c == "open")  curtainCommand(CURTAIN_OPEN);
  else if (c == "close") curtainCommand(CURTAIN_CLOSE);
  else if (c == "stop")  curtainCommand(CURTAIN_STOP);
  else if (c == "query") queryState();
  handleState();
}

static void webSetup() {
  server.on("/", handleRoot);
  server.on("/api/state", handleState);
  server.on("/api/cmd", handleCmd);
  server.onNotFound([](){ server.send(404, "text/plain", "404"); });
  server.begin();
}

static void wifiSetup() {
#if WIFI_MODE == 1
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("[WIFI] AP \"%s\"  IP=%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
#else
  WiFi.mode(WIFI_STA);
  WiFi.begin(STA_SSID, STA_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) { delay(200); Serial.print('.'); }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED)
    Serial.printf("[WIFI] STA IP=%s\n", WiFi.localIP().toString().c_str());
  else
    Serial.println("[WIFI] STA 未连接，loop 里每 5s 重试");
#endif
}

// -------------------- setup / loop --------------------
void setup() {
  Serial.begin(115200);                 // USB 调试口 UART0
  delay(300);
  Serial.println("\n=== ESP32 Curtain Gateway ===");

  // 协议自检：三个示例帧的校验值应为 A8 / AB / A9
  Serial.printf("[PROTO] check: OPEN=%02X CLOSE=%02X STOP=%02X  (期望 A8 AB A9)\n",
                (unsigned)CALC_CHECK(CMD_CURTAIN, CURTAIN_OPEN),
                (unsigned)CALC_CHECK(CMD_CURTAIN, CURTAIN_CLOSE),
                (unsigned)CALC_CHECK(CMD_CURTAIN, CURTAIN_STOP));

  Serial2.setRxBufferSize(256);         // 先设缓冲再 begin
  Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

  wifiSetup();
  webSetup();
  queryState();                         // 开机问一次状态
  Serial.println("串口命令: o=开  c=关  s=停  q=查询");
}

void loop() {
  pollUart();
  server.handleClient();

  // USB 串口终端输入
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if      (ch == 'o' || ch == 'O') curtainCommand(CURTAIN_OPEN);
    else if (ch == 'c' || ch == 'C') curtainCommand(CURTAIN_CLOSE);
    else if (ch == 's' || ch == 'S') curtainCommand(CURTAIN_STOP);
    else if (ch == 'q' || ch == 'Q') queryState();
  }

  // 命令 ACK 超时
  if (g_waitAck && millis() - g_ackStartMs > ACK_TIMEOUT_MS) {
    g_waitAck = false;
    Serial.println("[WARN] 状态回复超时（STM32 没回）");
  }

#if WIFI_MODE == 2
  static uint32_t lastTry = 0;
  if (WiFi.status() != WL_CONNECTED && millis() - lastTry > 5000) { lastTry = millis(); WiFi.reconnect(); }
#endif

  // 每秒打印状态
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Serial.printf("[STATE] %-8s link=%s age=%lu ms\n",
                  STATE_TEXT[g_state], linkOk() ? "OK" : "LOST",
                  g_hasFrame ? (unsigned long)(millis() - g_lastFrameMs) : 0UL);
  }
}
