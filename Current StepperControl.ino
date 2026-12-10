// revised Dec 10th 2026


#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#define LGFX_USE_V1
#include <LovyanGFX.hpp>

// Defined at top of file so Arduino's auto-prototype generator sees Rect immediately
struct Rect { int x, y, w, h; };

// =========================================================================
// 1. MULTI-WIFI CONFIGURATION (Scans & connects to first available network)
// =========================================================================
struct WifiCreds {
  const char* ssid;
  const char* pass;
};

const WifiCreds nets[] = {
  { "WIFI_SSID_1", "WIFI_PASS_1" },
  { "WIFI_SSID_2", "WIFI_PASS_2" },
  { "WIFI_SSID_3", "WIFI_PASS_3" }
};
const int NUM_NETS = sizeof(nets) / sizeof(nets[0]);
const char* MDNS_NAME = "motorcontrol"; // Accessible at http://motorcontrol.local

// =========================================================================
// 2. HARDWARE PINS & MOTOR TUNING (2-USB ESP32-2432S028 + 74HCT32 + Leadshine)
// =========================================================================
const int PUL_PIN = 26;  // P3 Pin 3 (isolated IO22 pad bridged to GPIO 26) -> 74HCT32 Pin 1 -> DM422C PUL
const int DIR_PIN = 22;  // CN1 IO22 -> 74HCT32 Pin 4 -> DM422C DIR
const int ENA_PIN = 27;  // CN1 IO27 -> 74HCT32 Pin 9 -> DM422C ENA

// Leadshine DM422C DIP Switch Microstepping (Default: 1600 pulses/rev)
const long STEPS_PER_REV = 1600;

// Pulse half-period limits in microseconds (Controls max/min RPM)
const uint32_t MAX_HALF_PERIOD_US = 2500; // 1% speed   (200 Hz   = ~7.5 RPM)
const uint32_t MIN_HALF_PERIOD_US = 180;  // 100% speed (2.77 kHz = ~104 RPM)

// =========================================================================
// 3. LOVYANGFX DISPLAY & TOUCH DRIVER (2-USB CYD ST7789 + XPT2046)
// =========================================================================
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789  _panel_instance;
  lgfx::Bus_SPI       _bus_instance;
  lgfx::Light_PWM     _light_instance;
  lgfx::Touch_XPT2046 _touch_instance;

public:
  LGFX(void) {
    { // Display SPI Bus (HSPI)
      auto cfg = _bus_instance.config();
      cfg.spi_host    = HSPI_HOST;
      cfg.spi_mode    = 0;
      cfg.freq_write  = 40000000;
      cfg.freq_read   = 16000000;
      cfg.spi_3wire   = true;
      cfg.use_lock    = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk    = 14;
      cfg.pin_mosi    = 13;
      cfg.pin_miso    = 12;
      cfg.pin_dc      = 2;
      _bus_instance.config(cfg);
      _panel_instance.setBus(&_bus_instance);
    }

    { // Display Panel (ST7789 240x320)
      auto cfg = _panel_instance.config();
      cfg.pin_cs           = 15;
      cfg.pin_rst          = -1;
      cfg.pin_busy         = -1;
      cfg.panel_width      = 240;
      cfg.panel_height     = 320;
      cfg.offset_x         = 0;
      cfg.offset_y         = 0;
      cfg.offset_rotation  = 0;
      cfg.dummy_read_pixel = 8;
      cfg.dummy_read_bits  = 1;
      cfg.readable         = true;
      cfg.invert           = false; // Change to true if colors appear inverted
      cfg.rgb_order        = false;
      cfg.dlen_16bit       = false;
      cfg.bus_shared       = false;
      _panel_instance.config(cfg);
    }

    { // Backlight Control (Standard CYD Backlight on GPIO 21)
      auto cfg = _light_instance.config();
      cfg.pin_bl      = 21;
      cfg.invert      = false;
      cfg.freq        = 44100;
      cfg.pwm_channel = 7;
      _light_instance.config(cfg);
      _panel_instance.setLight(&_light_instance);
    }

    { // Touch Controller (XPT2046) - X-axis flipped to match portrait rotation
      auto cfg = _touch_instance.config();
      cfg.x_min           = 3800; // Swapped so left/right buttons align
      cfg.x_max           = 200;
      cfg.y_min           = 200;
      cfg.y_max           = 3800;
      cfg.pin_int         = 36;
      cfg.bus_shared      = false;
      cfg.offset_rotation = 0;
      cfg.spi_host        = VSPI_HOST;
      cfg.freq            = 1000000;
      cfg.pin_sclk        = 25;
      cfg.pin_mosi        = 32;
      cfg.pin_miso        = 39;
      cfg.pin_cs          = 33;
      _touch_instance.config(cfg);
      _panel_instance.setTouch(&_touch_instance);
    }

    setPanel(&_panel_instance);
  }
};

LGFX tft;
WebServer server(80);

// =========================================================================
// 4. SHARED MOTION STATE & HARDWARE STEP TIMER
// =========================================================================
enum RunMode { MODE_STOPPED, MODE_CONTINUOUS, MODE_JOG, MODE_ANGLE };

volatile RunMode currentMode    = MODE_STOPPED;
volatile bool    pulseHigh      = false;
volatile long    stepsRemaining = 0;

bool contDirCW      = true;
int  contSpeedPct   = 75;
int  jogSpeedPct    = 50;
int  angleSpeedPct  = 50;
int  targetAngleDeg = 90;
bool motorEnabled   = true; // true = Shaft Locked (ENA HIGH with +5V OPTO)
bool uiDirty        = true;
String ipText       = "Offline (Touch Ready)";

hw_timer_t *stepTimer = NULL;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;

// Fine 1-unit steps below 5 (1..5), 5-unit steps from 5 upward (5, 10, 15...)
int stepDownValue(int val, int minVal = 1) {
  if (val <= 5) return max(minVal, val - 1);
  return max(5, val - 5);
}

int stepUpValue(int val, int maxVal) {
  if (val < 5) return min(maxVal, val + 1);
  return min(maxVal, val + 5);
}

uint32_t speedPctToHalfPeriodUs(int pct) {
  pct = constrain(pct, 1, 100);
  float norm = (100 - pct) / 99.0f;
  return MIN_HALF_PERIOD_US + (uint32_t)((MAX_HALF_PERIOD_US - MIN_HALF_PERIOD_US) * norm * norm);
}

void IRAM_ATTR onStepTimer() {
  portENTER_CRITICAL_ISR(&timerMux);
  if (currentMode == MODE_STOPPED) {
    digitalWrite(PUL_PIN, LOW);
    pulseHigh = false;
    portEXIT_CRITICAL_ISR(&timerMux);
    return;
  }

  pulseHigh = !pulseHigh;
  digitalWrite(PUL_PIN, pulseHigh ? HIGH : LOW);

  if (!pulseHigh && currentMode == MODE_ANGLE) {
    if (stepsRemaining > 0) {
      stepsRemaining--;
    }
    if (stepsRemaining <= 0) {
      currentMode = MODE_STOPPED;
      uiDirty = true;
    }
  }
  portEXIT_CRITICAL_ISR(&timerMux);
}

void applyTimerSpeed(int speedPct) {
  uint32_t halfUs = speedPctToHalfPeriodUs(speedPct);
  timerAlarm(stepTimer, halfUs, true, 0);
}

// Common Anode (+5V on OPTO): HIGH turns optocoupler OFF (Locks shaft), LOW disables shaft
void applyMotorEnable() {
  digitalWrite(ENA_PIN, motorEnabled ? HIGH : LOW);
  if (!motorEnabled) {
    portENTER_CRITICAL(&timerMux);
    currentMode = MODE_STOPPED;
    digitalWrite(PUL_PIN, LOW);
    pulseHigh = false;
    portEXIT_CRITICAL(&timerMux);
  }
  uiDirty = true;
}

void stopMotor() {
  portENTER_CRITICAL(&timerMux);
  currentMode = MODE_STOPPED;
  stepsRemaining = 0;
  digitalWrite(PUL_PIN, LOW);
  pulseHigh = false;
  portEXIT_CRITICAL(&timerMux);
  uiDirty = true;
}

void startContinuous(bool clockwise) {
  if (!motorEnabled) {
    motorEnabled = true;
    applyMotorEnable();
  }
  contDirCW = clockwise;
  digitalWrite(DIR_PIN, clockwise ? LOW : HIGH);
  applyTimerSpeed(contSpeedPct);
  portENTER_CRITICAL(&timerMux);
  currentMode = MODE_CONTINUOUS;
  portEXIT_CRITICAL(&timerMux);
  uiDirty = true;
}

void startJog(bool forward) {
  if (!motorEnabled) {
    motorEnabled = true;
    applyMotorEnable();
  }
  digitalWrite(DIR_PIN, forward ? LOW : HIGH);
  applyTimerSpeed(jogSpeedPct);
  portENTER_CRITICAL(&timerMux);
  currentMode = MODE_JOG;
  portEXIT_CRITICAL(&timerMux);
  uiDirty = true;
}

void startAngleMove(bool forward) {
  if (!motorEnabled) {
    motorEnabled = true;
    applyMotorEnable();
  }
  long steps = (long)round((targetAngleDeg / 360.0) * STEPS_PER_REV);
  if (steps <= 0) return;

  digitalWrite(DIR_PIN, forward ? LOW : HIGH);
  applyTimerSpeed(angleSpeedPct);
  portENTER_CRITICAL(&timerMux);
  stepsRemaining = steps;
  currentMode = MODE_ANGLE;
  portEXIT_CRITICAL(&timerMux);
  uiDirty = true;
}

// =========================================================================
// 5. COMPACT TOUCHSCREEN UI (FITS CLEANLY IN 240x320 PORTRAIT)
// =========================================================================
// Row 1: Continuous (CW | CCW | STOP + Speed)
const Rect BTN_CW        = {   8,  36,  70, 32 };
const Rect BTN_CCW       = {  85,  36,  70, 32 };
const Rect BTN_STOP      = { 162,  36,  70, 32 };
const Rect BTN_CONT_DEC  = { 154,  73,  36, 26 };
const Rect BTN_CONT_INC  = { 196,  73,  36, 26 };

// Row 2: Hold-to-Jog (FWD | BWD + Jog Speed)
const Rect BTN_JOG_FWD   = {   8, 120, 108, 34 };
const Rect BTN_JOG_BWD   = { 124, 120, 108, 34 };
const Rect BTN_JOG_DEC   = { 154, 159,  36, 26 };
const Rect BTN_JOG_INC   = { 196, 159,  36, 26 };

// Row 3: Angle Move (- | deg | + | FWD | BWD)
const Rect BTN_ANG_DEC   = {   8, 206,  34, 30 };
const Rect BTN_ANG_INC   = { 100, 206,  34, 30 };
const Rect BTN_ANG_FWD   = { 140, 206,  44, 30 };
const Rect BTN_ANG_BWD   = { 188, 206,  44, 30 };

// Row 4: Bottom Shaft Lock / Release Button (ends at y=282, well inside 320px)
const Rect BTN_ENABLE    = {   8, 246, 224, 36 };

bool hitTest(const Rect &r, int tx, int ty) {
  return (tx >= r.x && tx <= (r.x + r.w) && ty >= r.y && ty <= (r.y + r.h));
}

void drawButton(const Rect &r, const char* label, uint16_t bg, uint16_t fg = TFT_WHITE) {
  tft.fillRoundRect(r.x, r.y, r.w, r.h, 5, bg);
  tft.drawRoundRect(r.x, r.y, r.w, r.h, 5, 0x528A);
  tft.setTextColor(fg, bg);
  tft.setTextDatum(MC_DATUM);
  tft.setTextSize(1);
  tft.drawString(label, r.x + r.w / 2, r.y + r.h / 2, 2);
}

void drawUI() {
  tft.startWrite();
  tft.fillScreen(0x10A2);

  // Header bar
  tft.fillRect(0, 0, 240, 22, 0x0841);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(0xAD55, 0x0841);
  tft.drawString(ipText, 6, 11, 1);

  tft.setTextDatum(MR_DATUM);
  if (motorEnabled) {
    tft.setTextColor(0xF800, 0x0841);
    tft.drawString("LOCKED", 234, 11, 1);
  } else {
    tft.setTextColor(0x07E0, 0x0841);
    tft.drawString("FREE", 234, 11, 1);
  }

  // Section 1: Continuous Run (CW, CCW, STOP)
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(0xBDF7, 0x10A2);
  tft.drawString("CONTINUOUS", 8, 25, 1);
  drawButton(BTN_CW,   "CW",   (currentMode == MODE_CONTINUOUS && contDirCW)  ? 0x05E0 : 0x2124);
  drawButton(BTN_CCW,  "CCW",  (currentMode == MODE_CONTINUOUS && !contDirCW) ? 0x04BF : 0x2124);
  drawButton(BTN_STOP, "STOP", (currentMode == MODE_STOPPED) ? 0x9800 : 0xC800);

  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(TFT_WHITE, 0x10A2);
  tft.drawString("Speed: " + String(contSpeedPct) + "%", 10, 86, 2);
  drawButton(BTN_CONT_DEC, "-", 0x2965);
  drawButton(BTN_CONT_INC, "+", 0x2965);

  tft.drawFastHLine(8, 104, 224, 0x3186);

  // Section 2: Hold-to-Jog
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(0xBDF7, 0x10A2);
  tft.drawString("JOG (HOLD)", 8, 108, 1);
  drawButton(BTN_JOG_FWD, "FWD", (currentMode == MODE_JOG) ? 0x04BF : 0x2124);
  drawButton(BTN_JOG_BWD, "BWD", (currentMode == MODE_JOG) ? 0x04BF : 0x2124);

  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(TFT_WHITE, 0x10A2);
  tft.drawString("Jog Spd: " + String(jogSpeedPct) + "%", 10, 172, 2);
  drawButton(BTN_JOG_DEC, "-", 0x2965);
  drawButton(BTN_JOG_INC, "+", 0x2965);

  tft.drawFastHLine(8, 190, 224, 0x3186);

  // Section 3: Angle Move
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(0xBDF7, 0x10A2);
  tft.drawString("ANGLE MOVE", 8, 194, 1);
  drawButton(BTN_ANG_DEC, "-", 0x2965);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_WHITE, 0x10A2);
  tft.drawString(String(targetAngleDeg) + "d", 71, 221, 2);
  drawButton(BTN_ANG_INC, "+", 0x2965);
  drawButton(BTN_ANG_FWD, "FWD", (currentMode == MODE_ANGLE) ? 0xD4A0 : 0x2124);
  drawButton(BTN_ANG_BWD, "BWD", (currentMode == MODE_ANGLE) ? 0xD4A0 : 0x2124);

  // Bottom Enable / Release Button
  if (motorEnabled) {
    drawButton(BTN_ENABLE, "RELEASE SHAFT", 0x9980);
  } else {
    drawButton(BTN_ENABLE, "ENGAGE SHAFT", 0x04E0);
  }

  tft.endWrite();
  uiDirty = false;
}

void handleTouch() {
  static bool wasTouched = false;
  static uint32_t lastTapMs = 0;

  uint16_t tx = 0, ty = 0;
  bool touched = tft.getTouch(&tx, &ty);

  if (touched) {
    if (!wasTouched) {
      if (hitTest(BTN_JOG_FWD, tx, ty)) {
        startJog(true);
        wasTouched = true;
        return;
      }
      if (hitTest(BTN_JOG_BWD, tx, ty)) {
        startJog(false);
        wasTouched = true;
        return;
      }
    }

    if (!wasTouched && (millis() - lastTapMs > 160)) {
      lastTapMs = millis();

      if (hitTest(BTN_CW, tx, ty)) {
        startContinuous(true);
      } else if (hitTest(BTN_CCW, tx, ty)) {
        startContinuous(false);
      } else if (hitTest(BTN_STOP, tx, ty)) {
        stopMotor();
      } else if (hitTest(BTN_CONT_DEC, tx, ty)) {
        contSpeedPct = stepDownValue(contSpeedPct, 1);
        if (currentMode == MODE_CONTINUOUS) applyTimerSpeed(contSpeedPct);
        uiDirty = true;
      } else if (hitTest(BTN_CONT_INC, tx, ty)) {
        contSpeedPct = stepUpValue(contSpeedPct, 100);
        if (currentMode == MODE_CONTINUOUS) applyTimerSpeed(contSpeedPct);
        uiDirty = true;
      } else if (hitTest(BTN_JOG_DEC, tx, ty)) {
        jogSpeedPct = stepDownValue(jogSpeedPct, 1);
        uiDirty = true;
      } else if (hitTest(BTN_JOG_INC, tx, ty)) {
        jogSpeedPct = stepUpValue(jogSpeedPct, 100);
        uiDirty = true;
      } else if (hitTest(BTN_ANG_DEC, tx, ty)) {
        targetAngleDeg = stepDownValue(targetAngleDeg, 1);
        uiDirty = true;
      } else if (hitTest(BTN_ANG_INC, tx, ty)) {
        targetAngleDeg = stepUpValue(targetAngleDeg, 3600);
        uiDirty = true;
      } else if (hitTest(BTN_ANG_FWD, tx, ty)) {
        startAngleMove(true);
      } else if (hitTest(BTN_ANG_BWD, tx, ty)) {
        startAngleMove(false);
      } else if (hitTest(BTN_ENABLE, tx, ty)) {
        motorEnabled = !motorEnabled;
        applyMotorEnable();
      }
    }
    wasTouched = true;
  } else {
    if (wasTouched && currentMode == MODE_JOG) {
      stopMotor();
    }
    wasTouched = false;
  }
}

// =========================================================================
// 6. WEB PENDANT INTERFACE
// =========================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Stepper Pendant</title>
<style>
  body{font-family:sans-serif;background:#121417;color:#f1f5f9;margin:0;padding:16px;text-align:center}
  .card{background:#1e2229;border-radius:12px;padding:14px;margin-bottom:14px;box-shadow:0 4px 10px rgba(0,0,0,.4)}
  h2{margin:0 0 10px;font-size:15px;color:#94a3b8;text-transform:uppercase;letter-spacing:1px}
  .row{display:flex;gap:10px;justify-content:center;align-items:center}
  button{flex:1;padding:14px;font-size:16px;font-weight:bold;border:none;border-radius:8px;color:#fff;background:#334155;cursor:pointer;user-select:none}
  button:active{opacity:.8}
  .green{background:#16a34a}.red{background:#dc2626}.blue{background:#2563eb}.amber{background:#d97706}
  input[type=range]{width:100%;margin:10px 0}
  input[type=number]{width:90px;padding:10px;font-size:18px;border-radius:8px;border:none;text-align:center;background:#0f172a;color:#fff}
  #st{font-size:13px;color:#38bdf8;margin-bottom:10px}
</style>
</head>
<body>
<div id="st">Connecting...</div>

<div class="card">
  <h2>Continuous Run</h2>
  <div class="row">
    <button class="green" onclick="cmd('/cw')">CW</button>
    <button class="blue" onclick="cmd('/ccw')">CCW</button>
    <button class="red" onclick="cmd('/stop')">STOP</button>
  </div>
  <input type="range" id="cs" min="1" max="100" value="75" oninput="spd('cont',this.value)">
  <div>Speed: <span id="csv">75</span>%</div>
</div>

<div class="card">
  <h2>Jog (Hold)</h2>
  <div class="row">
    <button class="blue" onpointerdown="cmd('/jog?d=1')" onpointerup="cmd('/stop')" onpointerleave="cmd('/stop')">JOG FWD</button>
    <button class="blue" onpointerdown="cmd('/jog?d=0')" onpointerup="cmd('/stop')" onpointerleave="cmd('/stop')">JOG BWD</button>
  </div>
  <input type="range" id="js" min="1" max="100" value="50" oninput="spd('jog',this.value)">
  <div>Jog Speed: <span id="jsv">50</span>%</div>
</div>

<div class="card">
  <h2>Angle Move</h2>
  <div class="row">
    <input type="number" id="ang" value="90" min="1" max="3600">
    <button class="amber" onclick="ang(1)">FWD</button>
    <button class="amber" onclick="ang(0)">BWD</button>
  </div>
</div>

<div class="card">
  <button id="enBtn" class="red" onclick="cmd('/toggle_en')">RELEASE SHAFT</button>
</div>

<script>
function cmd(u){fetch(u).then(sync)}
function spd(t,v){
  document.getElementById(t=='cont'?'csv':'jsv').innerText=v;
  fetch('/spd?t='+t+'&v='+v);
}
function ang(d){
  let a=document.getElementById('ang').value;
  fetch('/ang?d='+d+'&a='+a).then(sync);
}
function sync(){
  fetch('/status').then(r=>r.json()).then(s=>{
    document.getElementById('st').innerText='Mode: '+s.mode+' | Shaft: '+(s.en?'LOCKED':'FREE');
    let b=document.getElementById('enBtn');
    b.innerText=s.en?'RELEASE SHAFT':'ENGAGE SHAFT';
    b.className=s.en?'red':'green';
  }).catch(()=>{});
}
setInterval(sync, 800);
sync();
</script>
</body>
</html>
)rawliteral";

void setupWebRoutes() {
  server.on("/", []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/cw", []() { startContinuous(true); server.send(200, "text/plain", "OK"); });
  server.on("/ccw", []() { startContinuous(false); server.send(200, "text/plain", "OK"); });
  server.on("/stop", []() { stopMotor(); server.send(200, "text/plain", "OK"); });
  server.on("/jog", []() {
    bool fwd = server.arg("d") == "1";
    startJog(fwd);
    server.send(200, "text/plain", "OK");
  });
  server.on("/spd", []() {
    int v = constrain(server.arg("v").toInt(), 1, 100);
    if (server.arg("t") == "cont") {
      contSpeedPct = v;
      if (currentMode == MODE_CONTINUOUS) applyTimerSpeed(contSpeedPct);
    } else {
      jogSpeedPct = v;
    }
    uiDirty = true;
    server.send(200, "text/plain", "OK");
  });
  server.on("/ang", []() {
    bool fwd = server.arg("d") == "1";
    targetAngleDeg = constrain(server.arg("a").toInt(), 1, 3600);
    startAngleMove(fwd);
    server.send(200, "text/plain", "OK");
  });
  server.on("/toggle_en", []() {
    motorEnabled = !motorEnabled;
    applyMotorEnable();
    server.send(200, "text/plain", "OK");
  });
  server.on("/status", []() {
    const char* m = (currentMode == MODE_STOPPED) ? "STOPPED" :
                    (currentMode == MODE_CONTINUOUS) ? "CONTINUOUS" :
                    (currentMode == MODE_JOG) ? "JOGGING" : "ANGLE";
    String json = "{\"mode\":\"" + String(m) + "\",\"en\":" + (motorEnabled ? "true" : "false") + "}";
    server.send(200, "application/json", json);
  });
  server.begin();
}

// =========================================================================
// 7. MULTI-WIFI SCAN & CONNECT
// =========================================================================
void connectBestWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true);
  delay(100);

  int found = WiFi.scanNetworks();
  int matchedIndex = -1;

  for (int i = 0; i < NUM_NETS; i++) {
    for (int j = 0; j < found; j++) {
      if (WiFi.SSID(j) == String(nets[i].ssid)) {
        matchedIndex = i;
        break;
      }
    }
    if (matchedIndex >= 0) break;
  }
  WiFi.scanDelete();

  if (matchedIndex >= 0) {
    WiFi.begin(nets[matchedIndex].ssid, nets[matchedIndex].pass);
    uint32_t startAttempt = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 7000) {
      delay(200);
    }
    if (WiFi.status() == WL_CONNECTED) {
      ipText = WiFi.localIP().toString();
      MDNS.begin(MDNS_NAME);
    }
  }
}

// =========================================================================
// 8. SETUP & MAIN LOOP
// =========================================================================
void setup() {
  Serial.begin(115200);

  pinMode(PUL_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENA_PIN, OUTPUT);
  digitalWrite(PUL_PIN, LOW);
  digitalWrite(DIR_PIN, LOW);
  digitalWrite(ENA_PIN, HIGH); // HIGH = Shaft Locked (Common Anode +5V on OPTO)

  tft.init();
  tft.setRotation(0); // Portrait 240x320 (USB ports at top)
  tft.setBrightness(255);
  drawUI();

  stepTimer = timerBegin(1000000);
  timerAttachInterrupt(stepTimer, &onStepTimer);
  applyTimerSpeed(contSpeedPct);

  connectBestWiFi();
  setupWebRoutes();
  uiDirty = true;
}

void loop() {
  server.handleClient();
  handleTouch();
  if (uiDirty) {
    drawUI();
  }
}
