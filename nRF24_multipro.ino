#include <EEPROM.h>
#include "iface_nrf24l01.h"

#if defined(ESP8266)
  #include <ESP8266WiFi.h>
  #include <ESP8266WebServer.h>
  #include <SPI.h>
  #define GET_RANDOM_BYTE() (random(256))
#elif defined(ESP32)
  #include <esp_system.h>
  #include <WiFi.h>
  #include <WebServer.h>
  #include <SPI.h>
  #define GET_RANDOM_BYTE() (esp_random() & 0xFF)
#else
  #include <util/atomic.h>
  #define GET_RANDOM_BYTE() (random() & 0xFF)
#endif

// ##########################################
// #####   MultiProtocol nRF24L01 Tx   ######
// ##########################################

#define RF_POWER TX_POWER_80mW 

// Channel mapping
#define CHANNELS 12
enum chan_order {
    THROTTLE,
    AILERON,
    ELEVATOR,
    RUDDER,
    AUX1,  // LED / rate
    AUX2,  // Flip
    AUX3,  // Snapshot
    AUX4,  // Video
    AUX5,  // Headless
    AUX6,  // RTH / Calibrate
    AUX7,  // Emergency stop / trim
    AUX8,  // Reset / Rebind
};

#define PPM_MIN 1000
#define PPM_SAFE_THROTTLE 1050 
#define PPM_MID 1500
#define PPM_MAX 2000
#define PPM_MIN_COMMAND 1300
#define PPM_MAX_COMMAND 1700
#define GET_FLAG(ch, mask) (ppm[ch] > PPM_MAX_COMMAND ? mask : 0)
#define GET_FLAG_INV(ch, mask) (ppm[ch] < PPM_MIN_COMMAND ? mask : 0)

// Supported protocols
enum {
    PROTO_V2X2 = 0,
    PROTO_CG023,
    PROTO_CX10_BLUE,
    PROTO_CX10_GREEN,
    PROTO_H7,
    PROTO_BAYANG,
    PROTO_SYMAX5C1,
    PROTO_YD829,
    PROTO_H8_3D,
    PROTO_MJX,
    PROTO_SYMAXOLD,
    PROTO_HISKY,
    PROTO_KN,
    PROTO_YD717,
    PROTO_FQ777124,
    PROTO_E010,
    PROTO_BAYANG_SILVERWARE,
    PROTO_SYMAX_ORIGINAL,   // Syma Original SYMAX (X5C-1) - alias of PROTO_SYMAX5C1's logic, added as its own named entry
    PROTO_END
};

// EEPROM locations
enum {
    ee_PROTOCOL_ID = 0,
    ee_TXID0,
    ee_TXID1,
    ee_TXID2,
    ee_TXID3
};

struct {
    uint16_t volt1;
    uint16_t rssi;
    uint8_t updated;
    uint32_t lastUpdate;
} telemetry_data;

uint8_t transmitterID[4];
uint8_t current_protocol;
static volatile bool ppm_ok = false;
uint8_t packet[32];
static bool reset = true;
volatile uint16_t Servo_data[12];
static uint16_t ppm[12] = {PPM_MIN, PPM_MIN, PPM_MIN, PPM_MIN, PPM_MID, PPM_MID,
                           PPM_MID, PPM_MID, PPM_MID, PPM_MID, PPM_MID, PPM_MID};

// SPI pins - adjust for your board
#if defined(ESP8266)
  #define MOSI_pin  13  // D7
  #define SCK_pin   14  // D5
  #define CE_pin    5   // D1
  #define MISO_pin  12  // D6
  #define CS_pin    16  // D0
  #define ledPin    LED_BUILTIN
  
  #define MOSI_on digitalWrite(MOSI_pin, HIGH)
  #define MOSI_off digitalWrite(MOSI_pin, LOW)
  #define SCK_on digitalWrite(SCK_pin, HIGH)
  #define SCK_off digitalWrite(SCK_pin, LOW)
  #define CE_on digitalWrite(CE_pin, HIGH)
  #define CE_off digitalWrite(CE_pin, LOW)
  #define CS_on digitalWrite(CS_pin, HIGH)
  #define CS_off digitalWrite(CS_pin, LOW)
  #define MISO_on (digitalRead(MISO_pin))
  
#elif defined(ESP32)
  #define MOSI_pin  23
  #define SCK_pin   18
  #define CE_pin    4
  #define MISO_pin  19
  #define CS_pin    5
  #define ledPin    2
  
  #define MOSI_on digitalWrite(MOSI_pin, HIGH)
  #define MOSI_off digitalWrite(MOSI_pin, LOW)
  #define SCK_on digitalWrite(SCK_pin, HIGH)
  #define SCK_off digitalWrite(SCK_pin, LOW)
  #define CE_on digitalWrite(CE_pin, HIGH)
  #define CE_off digitalWrite(CE_pin, LOW)
  #define CS_on digitalWrite(CS_pin, HIGH)
  #define CS_off digitalWrite(CS_pin, LOW)
  #define MISO_on (digitalRead(MISO_pin))
#else
  // AVR
  #define MOSI_pin  3
  #define SCK_pin   4
  #define CE_pin    5
  #define MISO_pin  A0
  #define CS_pin    A1
  #define ledPin    13
  
  #define MOSI_on PORTD |= _BV(3)
  #define MOSI_off PORTD &= ~_BV(3)
  #define SCK_on PORTD |= _BV(4)
  #define SCK_off PORTD &= ~_BV(4)
  #define CE_on PORTD |= _BV(5)
  #define CE_off PORTD &= ~_BV(5)
  #define CS_on PORTC |= _BV(1)
  #define CS_off PORTC &= ~_BV(1)
  #define MISO_on (PINC & _BV(0))
#endif

// Function declarations
void set_txid(bool renew);
void selectProtocol();
void init_protocol();
void update_ppm();

// Include all protocol files

#include "frsky_telemetry.h"


#if defined(ESP8266) || defined(ESP32)
// WiFi settings
const char* ssid = "MultiPr";
const char* password = "12345678";

#if defined(ESP8266)
  ESP8266WebServer server(80);
#else
  WebServer server(80);
#endif

// HTML page with all controls
const char* htmlPage = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>MultiProtocol Controller</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; }
    body { 
      font-family: Arial, sans-serif; 
      background: #1a1a2e; 
      color: #eee; 
      padding: 10px;
      max-width: 800px;
      margin: 0 auto;
    }
    h1 { text-align: center; color: #e94560; font-size: 20px; margin: 10px 0; }
    .channel {
      background: #16213e; 
      border-radius: 8px; 
      padding: 8px 12px;
      margin: 5px 0;
      display: flex;
      align-items: center;
      gap: 10px;
    }
    .channel-label {
      min-width: 70px;
      font-weight: bold;
      font-size: 13px;
      color: #aaa;
    }
    .channel-value {
      min-width: 40px;
      text-align: center;
      font-size: 13px;
      color: #e94560;
    }
    input[type="range"] {
      flex: 1;
      height: 4px;
      -webkit-appearance: none;
      background: #0f3460;
      border-radius: 2px;
    }
    input[type="range"]::-webkit-slider-thumb {
      -webkit-appearance: none;
      width: 16px;
      height: 16px;
      border-radius: 50%;
      background: #e94560;
      cursor: pointer;
    }
    input[type="range"]::-moz-range-thumb {
      width: 16px;
      height: 16px;
      border-radius: 50%;
      background: #e94560;
      cursor: pointer;
    }
    .protocol-section {
      background: #16213e;
      border-radius: 8px;
      padding: 12px;
      margin: 10px 0;
    }
    .protocol-section label {
      display: block;
      margin: 5px 0;
      font-size: 13px;
    }
    select, button {
      width: 100%;
      padding: 10px;
      border: none;
      border-radius: 5px;
      font-size: 14px;
      background: #0f3460;
      color: #eee;
      margin: 5px 0;
    }
    select option { background: #1a1a2e; }
    button {
      background: #e94560;
      cursor: pointer;
      font-weight: bold;
    }
    button:active { opacity: 0.7; }
    .status {
      text-align: center;
      font-size: 12px;
      color: #4ecdc4;
      margin: 10px 0;
    }
    .row { display: flex; gap: 10px; }
    .row .channel { flex: 1; }
    @media (max-width: 600px) {
      .row { flex-direction: column; }
      .channel-label { min-width: 60px; font-size: 12px; }
    }
  </style>
</head>
<body>
  <h1>🛸 MultiProtocol Controller</h1>
  <div class="status" id="status">Connected</div>
  
  <div id="channels">
    <div class="channel">
      <span class="channel-label">Throttle</span>
      <input type="range" id="ch0" min="1000" max="2000" value="1000" oninput="update(0)">
      <span class="channel-value" id="v0">1000</span>
    </div>
    <div class="row">
      <div class="channel">
        <span class="channel-label">Aileron</span>
        <input type="range" id="ch1" min="1000" max="2000" value="1500" oninput="update(1)">
        <span class="channel-value" id="v1">1500</span>
      </div>
      <div class="channel">
        <span class="channel-label">Elevator</span>
        <input type="range" id="ch2" min="1000" max="2000" value="1500" oninput="update(2)">
        <span class="channel-value" id="v2">1500</span>
      </div>
    </div>
    <div class="channel">
      <span class="channel-label">Rudder</span>
      <input type="range" id="ch3" min="1000" max="2000" value="1500" oninput="update(3)">
      <span class="channel-value" id="v3">1500</span>
    </div>
    <div class="row">
      <div class="channel">
        <span class="channel-label">AUX1</span>
        <input type="range" id="ch4" min="1000" max="2000" value="1500" oninput="update(4)">
        <span class="channel-value" id="v4">1500</span>
      </div>
      <div class="channel">
        <span class="channel-label">AUX2</span>
        <input type="range" id="ch5" min="1000" max="2000" value="1500" oninput="update(5)">
        <span class="channel-value" id="v5">1500</span>
      </div>
    </div>
    <div class="row">
      <div class="channel">
        <span class="channel-label">AUX3</span>
        <input type="range" id="ch6" min="1000" max="2000" value="1500" oninput="update(6)">
        <span class="channel-value" id="v6">1500</span>
      </div>
      <div class="channel">
        <span class="channel-label">AUX4</span>
        <input type="range" id="ch7" min="1000" max="2000" value="1500" oninput="update(7)">
        <span class="channel-value" id="v7">1500</span>
      </div>
    </div>
    <div class="row">
      <div class="channel">
        <span class="channel-label">AUX5</span>
        <input type="range" id="ch8" min="1000" max="2000" value="1500" oninput="update(8)">
        <span class="channel-value" id="v8">1500</span>
      </div>
      <div class="channel">
        <span class="channel-label">AUX6</span>
        <input type="range" id="ch9" min="1000" max="2000" value="1500" oninput="update(9)">
        <span class="channel-value" id="v9">1500</span>
      </div>
    </div>
    <div class="row">
      <div class="channel">
        <span class="channel-label">AUX7</span>
        <input type="range" id="ch10" min="1000" max="2000" value="1500" oninput="update(10)">
        <span class="channel-value" id="v10">1500</span>
      </div>
      <div class="channel">
        <span class="channel-label">AUX8</span>
        <input type="range" id="ch11" min="1000" max="2000" value="1500" oninput="update(11)">
        <span class="channel-value" id="v11">1500</span>
      </div>
    </div>
  </div>

  <div class="protocol-section">
    <label>Protocol</label>
    <select id="protocol" onchange="setProtocol(this.value)">
      <option value="0">V2X2</option>
      <option value="1">CG023</option>
      <option value="2">CX10 Blue</option>
      <option value="3">CX10 Green</option>
      <option value="4">H7</option>
      <option value="5">Bayang</option>
      <option value="6">Syma X5C-1</option>
      <option value="7">YD829</option>
      <option value="8">H8 3D</option>
      <option value="9">MJX</option>
      <option value="10">Symax Old</option>
      <option value="11">HiSky</option>
      <option value="12">KN</option>
      <option value="13">YD717</option>
      <option value="14">FQ777-124</option>
      <option value="15">E010</option>
      <option value="16">Bayang Silverware</option>
      <option value="17">Syma Original (SYMAX X5C-1)</option>
    </select>
    <button onclick="rebind()">🔄 Rebind</button>
  </div>
  
  <script>
    function update(ch) {
      var val = document.getElementById('ch' + ch).value;
      document.getElementById('v' + ch).innerText = val;
      var xhr = new XMLHttpRequest();
      xhr.open('GET', '/set?ch=' + ch + '&val=' + val, true);
      xhr.send();
    }
    
    function setProtocol(p) {
      var xhr = new XMLHttpRequest();
      xhr.open('GET', '/protocol?p=' + p, true);
      xhr.send();
      document.getElementById('status').innerText = 'Protocol changed to ' + p;
    }
    
    function rebind() {
      var xhr = new XMLHttpRequest();
      xhr.open('GET', '/rebind', true);
      xhr.send();
      document.getElementById('status').innerText = 'Rebinding...';
    }
    
    // Load saved values
    function loadValues() {
      var xhr = new XMLHttpRequest();
      xhr.open('GET', '/values', true);
      xhr.onload = function() {
        if (xhr.status == 200) {
          var data = JSON.parse(xhr.responseText);
          for (var i = 0; i < 12; i++) {
            if (data[i]) {
              document.getElementById('ch' + i).value = data[i];
              document.getElementById('v' + i).innerText = data[i];
            }
          }
        }
      };
      xhr.send();
    }
    
    // Load protocol
    function loadProtocol() {
      var xhr = new XMLHttpRequest();
      xhr.open('GET', '/getprotocol', true);
      xhr.onload = function() {
        if (xhr.status == 200) {
          document.getElementById('protocol').value = xhr.responseText;
        }
      };
      xhr.send();
    }
    
    loadValues();
    loadProtocol();
  </script>
</body>
</html>
)rawliteral";

void handleRoot() {
  server.send(200, "text/html", htmlPage);
}

void handleSet() {
  if (!server.hasArg("ch") || !server.hasArg("val")) {
    server.send(400, "text/plain", "Missing parameters");
    return;
  }
  int ch = server.arg("ch").toInt();
  int val = server.arg("val").toInt();
  if (ch < 0 || ch >= CHANNELS) {
    server.send(400, "text/plain", "Invalid channel");
    return;
  }
  Servo_data[ch] = constrain(val, PPM_MIN, PPM_MAX);
  // Also store in EEPROM for persistence
  EEPROM.write(20 + ch * 2, Servo_data[ch] & 0xFF);
  EEPROM.write(20 + ch * 2 + 1, (Servo_data[ch] >> 8) & 0xFF);
#if defined(ESP8266) || defined(ESP32)
  EEPROM.commit();
#endif
  server.send(200, "text/plain", "OK");
}

void handleValues() {
  String json = "[";
  for (int i = 0; i < CHANNELS; i++) {
    json += String(Servo_data[i]);
    if (i < CHANNELS - 1) json += ",";
  }
  json += "]";
  server.send(200, "application/json", json);
}

void handleProtocol() {
  if (!server.hasArg("p")) {
    server.send(400, "text/plain", "Missing protocol");
    return;
  }
  int p = server.arg("p").toInt();
  if (p < 0 || p >= PROTO_END) {
    server.send(400, "text/plain", "Invalid protocol");
    return;
  }
  current_protocol = p;
  EEPROM.write(ee_PROTOCOL_ID, current_protocol);
#if defined(ESP8266) || defined(ESP32)
  EEPROM.commit();
#endif
  reset = true;
  server.send(200, "text/plain", "OK");
}

void handleGetProtocol() {
  server.send(200, "text/plain", String(current_protocol));
}

void handleRebind() {
  reset = true;
  server.send(200, "text/plain", "OK");
}

void setupWiFi() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password);
  Serial.println("WiFi AP started");
  Serial.print("IP address: ");
  Serial.println(WiFi.softAPIP());
  
  server.on("/", handleRoot);
  server.on("/set", handleSet);
  server.on("/values", handleValues);
  server.on("/protocol", handleProtocol);
  server.on("/getprotocol", handleGetProtocol);
  server.on("/rebind", handleRebind);
  server.begin();
}

#endif // ESP8266 || ESP32

// ================ SETUP ================

void setup() {
  Serial.begin(115200);
  
  pinMode(ledPin, OUTPUT);
  digitalWrite(ledPin, LOW);
  
  // Initialize SPI pins
  pinMode(CS_pin, OUTPUT);
  pinMode(CE_pin, OUTPUT);
  digitalWrite(CS_pin, HIGH);

#if defined(ESP8266) || defined(ESP32)
  // FIX: SPI.begin() was never called anywhere in this project. Without it
  // the hardware SPI peripheral is never actually mapped onto MOSI/MISO/SCK
  // (they stay plain GPIOs), so SPI.transfer() in softSPI.ino runs against
  // an unconfigured peripheral - this is almost certainly why the board
  // hangs/reboots as soon as the nRF protocol code runs in loop(), taking
  // the webserver down with it right after the AP comes up.
  SPI.begin();                    // ESP8266: SCK=14, MISO=12, MOSI=13 (matches MOSI_pin/SCK_pin/MISO_pin below)
  SPI.setBitOrder(MSBFIRST);
  SPI.setDataMode(SPI_MODE0);
  SPI.setFrequency(8000000);
#else
  pinMode(MOSI_pin, OUTPUT);
  pinMode(SCK_pin, OUTPUT);
  pinMode(MISO_pin, INPUT);
#endif

  // Initialize EEPROM
  EEPROM.begin(512);
  
  // Load saved channel values
  for (int i = 0; i < CHANNELS; i++) {
    uint16_t val = EEPROM.read(20 + i * 2) | (EEPROM.read(20 + i * 2 + 1) << 8);
    if (val >= PPM_MIN && val <= PPM_MAX) {
      Servo_data[i] = val;
    } else {
      Servo_data[i] = (i == 0) ? PPM_MIN : PPM_MID;
    }
    ppm[i] = Servo_data[i];
  }
  
  // Initialize random seed
#if defined(ESP8266)
  randomSeed(ESP.getCycleCount());
#elif defined(ESP32)
  // esp_random already seeded
#else
  randomSeed(analogRead(A4));
#endif
  
  set_txid(false);
  
#if defined(ESP8266) || defined(ESP32)
  setupWiFi();
#endif

  // Select protocol and bring the nRF24L01 up FIRST, while Serial is still
  // at the boot baud rate (115200), so the check/status below is readable.
  selectProtocol();
  bool nrf_ok = NRF24L01_Reset();   // NRF24L01_Reset() already returns a
                                     // pass/fail presence check - previously
                                     // its result was just discarded.
  NRF24L01_Initialize();
  init_protocol();

  // ---- Status report (prints BEFORE frskyInit() re-baud's Serial) ----
  Serial.println();
  Serial.println(F("==== MultiProtocol TX status ===="));
  Serial.print(F("nRF24L01: "));
  Serial.println(nrf_ok ? F("OK (detected)") : F("NOT DETECTED - check wiring/power (3.3V!)"));
  Serial.print(F("Protocol: "));
  Serial.println(current_protocol);
#if defined(ESP8266) || defined(ESP32)
  Serial.print(F("WiFi AP IP: "));
  Serial.println(WiFi.softAPIP());
#endif
  Serial.println(F("=================================="));

  // frskyInit() calls Serial.begin() again at 57600 for SmartPort - this
  // reuses the same UART as the debug console, so anything printed AFTER
  // this line will look garbled unless your serial monitor also switches
  // to 57600. Comment this out if you don't need FrSky telemetry and want
  // to keep clean 115200 debug output for the rest of the sketch.
  frskyInit();

  digitalWrite(ledPin, HIGH);
  Serial.println("Ready!");
}

// ================ LOOP ================

void loop() {
  uint32_t timeout = 0;
  
  // Handle reset/rebind
  if (reset || ppm[AUX8] > PPM_MAX_COMMAND) {
    reset = false;
    selectProtocol();
    NRF24L01_Reset();
    NRF24L01_Initialize();
    init_protocol();
    digitalWrite(ledPin, HIGH);
  }
  
  telemetry_data.updated = 0;
  
  // Process protocol
  switch (current_protocol) {
    case PROTO_CG023:
    case PROTO_YD829:
      timeout = process_CG023();
      break;
    case PROTO_V2X2:
      timeout = process_V2x2();
      break;
    case PROTO_CX10_GREEN:
    case PROTO_CX10_BLUE:
      timeout = process_CX10();
      break;
    case PROTO_H7:
      timeout = process_H7();
      break;
    case PROTO_BAYANG:
    case PROTO_BAYANG_SILVERWARE:
      timeout = process_Bayang();
      break;
    case PROTO_SYMAX5C1:
    case PROTO_SYMAXOLD:
    case PROTO_SYMAX_ORIGINAL:
      timeout = process_SymaX();
      break;
    case PROTO_H8_3D:
      timeout = process_H8_3D();
      break;
    case PROTO_MJX:
    case PROTO_E010:
      timeout = process_MJX();
      break;
    case PROTO_HISKY:
      timeout = process_HiSky();
      break;
    case PROTO_KN:
      timeout = process_KN();
      break;
    case PROTO_YD717:
      timeout = process_YD717();
      break;
    case PROTO_FQ777124:
      timeout = process_FQ777124();
      break;
  }
  
  // Update ppm values from Servo_data
  update_ppm();
  
  // Handle web server and telemetry
  while (micros() < timeout) {
#if defined(ESP8266) || defined(ESP32)
    server.handleClient();
#endif
    if (telemetry_data.updated) {
      frskyUpdate();
    }
    yield();
  }
  telemetry_data.updated = 0;
}

// ================ CORE FUNCTIONS ================

void set_txid(bool renew) {
  for (int i = 0; i < 4; i++) {
    transmitterID[i] = EEPROM.read(ee_TXID0 + i);
  }
  if (renew || (transmitterID[0] == 0xFF && transmitterID[1] == 0xFF)) {
    for (int i = 0; i < 4; i++) {
      transmitterID[i] = GET_RANDOM_BYTE();
      EEPROM.write(ee_TXID0 + i, transmitterID[i]);
    }
#if defined(ESP8266) || defined(ESP32)
    EEPROM.commit();
#endif
  }
}

void selectProtocol() {
  // Read last used protocol from EEPROM
  current_protocol = constrain(EEPROM.read(ee_PROTOCOL_ID), 0, PROTO_END - 1);
  
  // Update EEPROM
  EEPROM.write(ee_PROTOCOL_ID, current_protocol);
#if defined(ESP8266) || defined(ESP32)
  EEPROM.commit();
#endif
  
  // Wait for safe throttle
  while (ppm[THROTTLE] > PPM_SAFE_THROTTLE) {
    delay(100);
    update_ppm();
  }
}

void init_protocol() {
  switch (current_protocol) {
    case PROTO_CG023:
    case PROTO_YD829:
      CG023_init();
      CG023_bind();
      break;
    case PROTO_V2X2:
      V2x2_init();
      V2x2_bind();
      break;
    case PROTO_CX10_GREEN:
    case PROTO_CX10_BLUE:
      CX10_init();
      CX10_bind();
      break;
    case PROTO_H7:
      H7_init();
      H7_bind();
      break;
    case PROTO_BAYANG:
    case PROTO_BAYANG_SILVERWARE:
      Bayang_init();
      Bayang_bind();
      break;
    case PROTO_SYMAX5C1:
    case PROTO_SYMAXOLD:
    case PROTO_SYMAX_ORIGINAL:
      Symax_init();
      break;
    case PROTO_H8_3D:
      H8_3D_init();
      H8_3D_bind();
      break;
    case PROTO_MJX:
    case PROTO_E010:
      MJX_init();
      MJX_bind();
      break;
    case PROTO_HISKY:
      HiSky_init();
      break;
    case PROTO_KN:
      kn_start_tx(true);
      break;
    case PROTO_YD717:
      YD717_init();
      break;
    case PROTO_FQ777124:
      FQ777124_init();
      FQ777124_bind();
      break;
  }
}

void update_ppm() {
  for (uint8_t ch = 0; ch < CHANNELS; ch++) {
    ppm[ch] = Servo_data[ch];
  }
}