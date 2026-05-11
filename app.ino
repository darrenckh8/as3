#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

/*
  ESP32-S3 local PWM and motor-speed dashboard

  Default network mode:
    1. Fill WIFI_SSID and WIFI_PASS below.
    2. Upload the sketch and open Serial Monitor at 115200 baud.
    3. Open the router-assigned address printed by the ESP32-S3.
    4. If WiFi is not found, connect to AP_FALLBACK_SSID and open http://192.168.4.1.

  Pin roles:
    FPGA_UART_TX_PIN - ESP32-S3 TX to FPGA UART RX
    FPGA_UART_RX_PIN - ESP32-S3 RX from FPGA UART TX

  ESP32-S3 -> FPGA UART commands:
    PWM <frequency_hz> <duty_percent_x10>

  FPGA -> ESP32-S3 UART messages:
    RPM <rpm> EN <enable>
    ENABLE <enable>
    EN <enable>
    SPEED <rpm>
    MOTOR_SPEED <rpm>

  Example:
    ESP32 sends: PWM 20000 350
    Meaning: 20 kHz PWM, 35.0% duty. The FPGA hardware enable input controls output.

  Change these pins to match your ESP32-S3 and FPGA wiring.
*/

const char *WIFI_SSID = "YOUR_WIFI_SSID";
const char *WIFI_PASS = "YOUR_WIFI_PASSWORD";
const char *AP_FALLBACK_SSID = "ESP32S3-Motor";
const char *AP_FALLBACK_PASS = "12345678";

constexpr uint8_t FPGA_UART_TX_PIN = 17; // Connect to FPGA UART RX.
constexpr uint8_t FPGA_UART_RX_PIN = 18; // Connect to FPGA UART TX.

constexpr uint32_t FPGA_UART_BAUD = 115200;
constexpr size_t FPGA_UART_LINE_MAX = 96;
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 20000;
constexpr uint32_t WIFI_RECONNECT_INTERVAL_MS = 10000;

WebServer server(80);
HardwareSerial FpgaSerial(1);

enum NetworkMode {
  NETWORK_STA,
  NETWORK_AP_FALLBACK
};

uint32_t pwmTxFrequencyHz = 1000;
float pwmTxDutyPercent = 0.0f;

float motorRpm = 0.0f;
bool motorRpmValid = false;
bool fpgaEnableHigh = false;
bool fpgaEnableValid = false;
uint32_t lastMotorSpeedMs = 0;
uint32_t lastFpgaEnableMs = 0;
uint32_t lastWifiReconnectAttemptMs = 0;
NetworkMode networkMode = NETWORK_STA;
char fpgaRxLine[FPGA_UART_LINE_MAX];
size_t fpgaRxPos = 0;
String lastFpgaRx = "";
String lastFpgaTx = "";
uint32_t lastFpgaRxMs = 0;
uint32_t lastFpgaTxMs = 0;

int percentToX10(float value) {
  value = constrain(value, 0.0f, 100.0f);
  return static_cast<int>((value * 10.0f) + 0.5f);
}

void sendFpgaCommand(const String &command) {
  FpgaSerial.print(command);
  FpgaSerial.print('\n');
  lastFpgaTx = command;
  lastFpgaTxMs = millis();

  Serial.print("FPGA TX: ");
  Serial.println(command);
}

void sendFpgaPwmSettings() {
  String command;
  command.reserve(32);
  command += "PWM ";
  command += String(pwmTxFrequencyHz);
  command += " ";
  command += String(percentToX10(pwmTxDutyPercent));
  sendFpgaCommand(command);
}

void setPwmTx(uint32_t frequencyHz, float dutyPercent) {
  pwmTxFrequencyHz = constrain(frequencyHz, 1UL, 40000UL);
  pwmTxDutyPercent = constrain(dutyPercent, 0.0f, 100.0f);
  sendFpgaPwmSettings();
}

const char *valueAfterKey(const char *line, const char *key) {
  const size_t keyLen = strlen(key);
  if (strncmp(line, key, keyLen) != 0) {
    return nullptr;
  }

  const char *value = line + keyLen;
  if (*value != ' ' && *value != '=' && *value != ',' && *value != ':') {
    return nullptr;
  }

  while (*value == ' ' || *value == '=' || *value == ',' || *value == ':') {
    value++;
  }
  return *value ? value : nullptr;
}

bool parseFpgaSpeedLine(const char *line, float &rpm) {
  const char *value = valueAfterKey(line, "RPM");
  if (!value) {
    value = valueAfterKey(line, "SPEED");
  }
  if (!value) {
    value = valueAfterKey(line, "MOTOR_SPEED");
  }
  if (!value) {
    return false;
  }

  rpm = atof(value);
  return true;
}

bool parseFpgaEnableLine(const char *line, bool &enabled) {
  const char *value = valueAfterKey(line, "ENABLE");
  if (!value) {
    value = valueAfterKey(line, "EN");
  }
  if (!value) {
    value = strstr(line, " EN ");
    if (value) {
      value += 4;
    }
  }
  if (!value) {
    value = strstr(line, " EN=");
    if (value) {
      value += 4;
    }
  }
  if (!value) {
    return false;
  }

  enabled = atoi(value) != 0;
  return true;
}

void handleFpgaLine(const char *line) {
  lastFpgaRx = line;
  lastFpgaRxMs = millis();

  Serial.print("FPGA RX: ");
  Serial.println(line);

  float rpm = 0.0f;
  if (parseFpgaSpeedLine(line, rpm)) {
    motorRpm = rpm;
    motorRpmValid = true;
    lastMotorSpeedMs = lastFpgaRxMs;
  }

  bool enabled = false;
  if (parseFpgaEnableLine(line, enabled)) {
    fpgaEnableHigh = enabled;
    fpgaEnableValid = true;
    lastFpgaEnableMs = lastFpgaRxMs;
  }
}

void pollFpgaUart() {
  while (FpgaSerial.available() > 0) {
    const char c = static_cast<char>(FpgaSerial.read());

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      if (fpgaRxPos > 0) {
        fpgaRxLine[fpgaRxPos] = '\0';
        handleFpgaLine(fpgaRxLine);
        fpgaRxPos = 0;
      }
      continue;
    }

    if (fpgaRxPos < FPGA_UART_LINE_MAX - 1) {
      fpgaRxLine[fpgaRxPos++] = c;
    } else {
      fpgaRxPos = 0;
      lastFpgaRx = "UART line too long";
      lastFpgaRxMs = millis();
    }
  }
}

float argFloat(const char *name, float fallback) {
  if (!server.hasArg(name)) {
    return fallback;
  }
  return server.arg(name).toFloat();
}

uint32_t argUint(const char *name, uint32_t fallback) {
  if (!server.hasArg(name)) {
    return fallback;
  }
  const long value = server.arg(name).toInt();
  return value > 0 ? static_cast<uint32_t>(value) : fallback;
}

int argInt(const char *name, int fallback) {
  if (!server.hasArg(name)) {
    return fallback;
  }
  return server.arg(name).toInt();
}

String ipToString(IPAddress ip) {
  return String(ip[0]) + "." + String(ip[1]) + "." + String(ip[2]) + "." + String(ip[3]);
}

String jsonEscape(const String &value) {
  String escaped;
  escaped.reserve(value.length() + 8);

  for (size_t i = 0; i < value.length(); i++) {
    const char c = value[i];
    if (c == '"' || c == '\\') {
      escaped += '\\';
      escaped += c;
    } else if (c == '\n') {
      escaped += "\\n";
    } else if (c == '\r') {
      escaped += "\\r";
    } else if (c == '\t') {
      escaped += "\\t";
    } else {
      escaped += c;
    }
  }

  return escaped;
}

String statusJson() {
  pollFpgaUart();
  const uint32_t nowMs = millis();
  const int32_t motorSpeedAgeMs = motorRpmValid ? static_cast<int32_t>(nowMs - lastMotorSpeedMs) : -1;
  const int32_t fpgaEnableAgeMs = fpgaEnableValid ? static_cast<int32_t>(nowMs - lastFpgaEnableMs) : -1;
  const int32_t fpgaRxAgeMs = lastFpgaRxMs > 0 ? static_cast<int32_t>(nowMs - lastFpgaRxMs) : -1;
  const int32_t fpgaTxAgeMs = lastFpgaTxMs > 0 ? static_cast<int32_t>(nowMs - lastFpgaTxMs) : -1;

  String json;
  json.reserve(1100);
  json += "{";
  json += "\"network\":{";
  json += "\"mode\":\"";
  json += (networkMode == NETWORK_AP_FALLBACK) ? "ap_fallback" : "sta";
  json += "\",";
  json += "\"connected\":";
  json += String((WiFi.status() == WL_CONNECTED) ? "true" : "false");
  json += ",";
  json += "\"sta_ip\":\"";
  json += ipToString(WiFi.localIP());
  json += "\",";
  json += "\"ap_ip\":\"";
  json += ipToString(WiFi.softAPIP());
  json += "\",";
  json += "\"rssi_dbm\":";
  json += String((WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0);
  json += "},";
  json += "\"pins\":{";
  json += "\"fpga_uart_tx\":";
  json += String(FPGA_UART_TX_PIN);
  json += ",";
  json += "\"fpga_uart_rx\":";
  json += String(FPGA_UART_RX_PIN);
  json += "},";
  json += "\"pwm_tx\":{";
  json += "\"frequency_hz\":";
  json += String(pwmTxFrequencyHz);
  json += ",";
  json += "\"duty_percent\":";
  json += String(pwmTxDutyPercent, 2);
  json += "},";
  json += "\"motor\":{";
  json += "\"command_frequency_hz\":";
  json += String(pwmTxFrequencyHz);
  json += ",";
  json += "\"command_duty_percent\":";
  json += String(pwmTxDutyPercent, 2);
  json += ",";
  json += "\"rpm\":";
  json += String(motorRpm, 2);
  json += ",";
  json += "\"rpm_valid\":";
  json += String(motorRpmValid ? "true" : "false");
  json += ",";
  json += "\"rpm_age_ms\":";
  json += String(motorSpeedAgeMs);
  json += "},";
  json += "\"fpga\":{";
  json += "\"enable_high\":";
  json += String(fpgaEnableHigh ? "true" : "false");
  json += ",";
  json += "\"enable_valid\":";
  json += String(fpgaEnableValid ? "true" : "false");
  json += ",";
  json += "\"enable_age_ms\":";
  json += String(fpgaEnableAgeMs);
  json += "},";
  json += "\"uart\":{";
  json += "\"baud\":";
  json += String(FPGA_UART_BAUD);
  json += ",";
  json += "\"last_rx\":\"";
  json += jsonEscape(lastFpgaRx);
  json += "\",";
  json += "\"last_tx\":\"";
  json += jsonEscape(lastFpgaTx);
  json += "\",";
  json += "\"rx_age_ms\":";
  json += String(fpgaRxAgeMs);
  json += ",";
  json += "\"tx_age_ms\":";
  json += String(fpgaTxAgeMs);
  json += "}";
  json += "}";
  return json;
}

const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>ESP32-S3 PWM Motor Control</title>
  <style>
    :root {
      color-scheme: light dark;
      font-family: Arial, Helvetica, sans-serif;
      --bg: #101418;
      --panel: #171f26;
      --text: #f6f8fa;
      --muted: #a9b5bf;
      --line: #2b3945;
      --accent: #1fb6a6;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      background: var(--bg);
      color: var(--text);
      min-height: 100vh;
    }
    header {
      padding: 24px clamp(16px, 4vw, 40px) 12px;
      border-bottom: 1px solid var(--line);
    }
    h1 {
      margin: 0 0 6px;
      font-size: clamp(26px, 5vw, 42px);
      line-height: 1.05;
    }
    .sub {
      margin: 0;
      color: var(--muted);
      font-size: 15px;
    }
    main {
      width: min(1120px, 100%);
      margin: 0 auto;
      padding: 20px clamp(14px, 3vw, 28px) 32px;
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(280px, 1fr));
      gap: 16px;
    }
    section {
      background: var(--panel);
      border: 1px solid var(--line);
      border-radius: 8px;
      padding: 16px;
    }
    h2 {
      margin: 0 0 14px;
      font-size: 18px;
    }
    label {
      display: grid;
      gap: 8px;
      margin: 13px 0;
      color: var(--muted);
      font-size: 13px;
    }
    input, select, button {
      width: 100%;
      border-radius: 6px;
      border: 1px solid var(--line);
      background: #0c1116;
      color: var(--text);
      min-height: 42px;
      padding: 9px 11px;
      font-size: 15px;
    }
    input[type="range"] {
      padding: 0;
      accent-color: var(--accent);
    }
    button {
      cursor: pointer;
      border-color: transparent;
      background: var(--accent);
      color: #04110f;
      font-weight: 700;
    }
    .row {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 10px;
    }
    .stat {
      display: flex;
      align-items: baseline;
      justify-content: space-between;
      gap: 10px;
      padding: 9px 0;
      border-bottom: 1px solid var(--line);
    }
    .stat:last-child { border-bottom: 0; }
    .name {
      color: var(--muted);
      font-size: 13px;
    }
    .value {
      font-variant-numeric: tabular-nums;
      font-size: 18px;
      text-align: right;
      overflow-wrap: anywhere;
    }
    .wide { grid-column: 1 / -1; }
    @media (max-width: 640px) {
      .row { grid-template-columns: 1fr; }
      main { padding-top: 14px; }
    }
  </style>
</head>
<body>
  <header>
    <h1>ESP32-S3 PWM Motor Control</h1>
    <p class="sub">Local dashboard that sends motor PWM settings to the FPGA over UART and reads motor speed back.</p>
  </header>

  <main>
    <section>
      <h2>FPGA PWM Command</h2>
      <label>Frequency Hz
        <input id="pwmFreq" type="number" min="1" max="40000" step="1" value="1000">
      </label>
      <label>Duty <span id="pwmDutyLabel">0%</span>
        <input id="pwmDuty" type="range" min="0" max="100" step="0.1" value="0">
      </label>
      <button onclick="setPwm()">Send PWM to FPGA</button>
    </section>

    <section>
      <h2>FPGA UART RX</h2>
      <div class="stat"><span class="name">Motor RPM</span><span id="rpm" class="value">No data</span></div>
      <div class="stat"><span class="name">Enable input</span><span id="enableStatus" class="value">No data</span></div>
      <div class="stat"><span class="name">PWM command</span><span id="motorCmd" class="value">0%</span></div>
      <div class="stat"><span class="name">Last TX</span><span id="uartTx" class="value">-</span></div>
      <div class="stat"><span class="name">Last RX</span><span id="uartRx" class="value">-</span></div>
      <div class="stat"><span class="name">RX age</span><span id="uartAge" class="value">No data</span></div>
    </section>

    <section class="wide">
      <h2>Wiring</h2>
      <div class="row">
        <div class="stat"><span class="name">ESP32 UART TX to FPGA RX</span><span id="pinFpgaTx" class="value">-</span></div>
        <div class="stat"><span class="name">ESP32 UART RX from FPGA TX</span><span id="pinFpgaRx" class="value">-</span></div>
        <div class="stat"><span class="name">UART baud</span><span id="uartBaud" class="value">-</span></div>
        <div class="stat"><span class="name">Network mode</span><span id="networkMode" class="value">-</span></div>
        <div class="stat"><span class="name">Dashboard IP</span><span id="dashboardIp" class="value">-</span></div>
      </div>
    </section>
  </main>

  <script>
    const $ = (id) => document.getElementById(id);
    const dirtyInputs = new Set();
    const pwmControls = ["pwmFreq", "pwmDuty"];

    function fmt(value, digits = 2) {
      const number = Number(value);
      return Number.isFinite(number) ? number.toFixed(digits) : "0.00";
    }

    function markDirty(id) {
      dirtyInputs.add(id);
    }

    function setControl(id, value) {
      if (!dirtyInputs.has(id) && document.activeElement !== $(id)) {
        $(id).value = value;
      }
    }

    function clearDirty(ids) {
      ids.forEach((id) => dirtyInputs.delete(id));
    }

    pwmControls.forEach((id) => {
      $(id).addEventListener("input", () => markDirty(id));
      $(id).addEventListener("change", () => markDirty(id));
    });

    $("pwmDuty").addEventListener("input", () => $("pwmDutyLabel").textContent = `${$("pwmDuty").value}%`);

    async function call(path) {
      const response = await fetch(path, { cache: "no-store" });
      if (!response.ok) throw new Error(await response.text());
      return response.json();
    }

    async function setPwm() {
      const freq = encodeURIComponent($("pwmFreq").value);
      const duty = encodeURIComponent($("pwmDuty").value);
      await call(`/api/pwm?freq=${freq}&duty=${duty}`);
      clearDirty(pwmControls);
      await refresh();
    }

    async function refresh() {
      try {
        const data = await call("/api/status");
        setControl("pwmFreq", data.pwm_tx.frequency_hz);
        setControl("pwmDuty", data.pwm_tx.duty_percent);
        $("pwmDutyLabel").textContent = `${fmt($("pwmDuty").value, 1)}%`;

        $("rpm").textContent = data.motor.rpm_valid ? fmt(data.motor.rpm, 1) : "No data";
        $("enableStatus").textContent = data.fpga.enable_valid ? (data.fpga.enable_high ? "High" : "Low") : "No data";
        $("motorCmd").textContent = `${fmt(data.motor.command_duty_percent, 1)}% @ ${data.motor.command_frequency_hz} Hz`;
        $("uartTx").textContent = data.uart.last_tx || "-";
        $("uartRx").textContent = data.uart.last_rx || "-";
        $("uartAge").textContent = data.uart.rx_age_ms >= 0 ? `${data.uart.rx_age_ms} ms` : "No data";

        $("pinFpgaTx").textContent = `GPIO ${data.pins.fpga_uart_tx}`;
        $("pinFpgaRx").textContent = `GPIO ${data.pins.fpga_uart_rx}`;
        $("uartBaud").textContent = data.uart.baud;
        $("networkMode").textContent = data.network.mode === "ap_fallback" ? "Fallback AP" : "Router STA";
        $("dashboardIp").textContent = data.network.mode === "ap_fallback" ? data.network.ap_ip : data.network.sta_ip;
      } catch (error) {
        console.log(error);
      }
    }

    refresh();
    setInterval(refresh, 500);
  </script>
</body>
</html>
)HTML";

void sendJson(const String &json) {
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", json);
}

void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleStatus() {
  sendJson(statusJson());
}

void handleSetPwm() {
  const uint32_t frequencyHz = argUint("freq", pwmTxFrequencyHz);
  const float dutyPercent = argFloat("duty", pwmTxDutyPercent);
  setPwmTx(frequencyHz, dutyPercent);
  sendJson(statusJson());
}

void handleNotFound() {
  server.send(404, "text/plain", "Not found");
}

bool wifiCredentialsConfigured() {
  return strlen(WIFI_SSID) > 0 && strcmp(WIFI_SSID, "YOUR_WIFI_SSID") != 0;
}

void startAccessPointFallback() {
  if (networkMode == NETWORK_AP_FALLBACK) {
    return;
  }

  WiFi.disconnect(true, false);
  delay(100);
  WiFi.mode(WIFI_OFF);
  delay(100);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);

  const bool apStarted = WiFi.softAP(AP_FALLBACK_SSID, AP_FALLBACK_PASS);
  networkMode = NETWORK_AP_FALLBACK;

  if (apStarted) {
    Serial.print("WiFi STA unavailable. Fallback AP started: ");
    Serial.println(AP_FALLBACK_SSID);
    Serial.print("AP password: ");
    Serial.println(AP_FALLBACK_PASS);
    Serial.print("Fallback dashboard: http://");
    Serial.println(WiFi.softAPIP());
  } else {
    Serial.println("Fallback AP failed to start.");
  }
}

void stopAccessPointFallback() {
  if (networkMode != NETWORK_AP_FALLBACK) {
    return;
  }

  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  networkMode = NETWORK_STA;
  Serial.println("Fallback AP stopped. Using STA connection.");
}

bool connectWifi(uint32_t timeoutMs) {
  if (!wifiCredentialsConfigured()) {
    Serial.println("WiFi credentials not set.");
    return false;
  }

  if (networkMode == NETWORK_AP_FALLBACK) {
    return false;
  }

  if (WiFi.status() == WL_CONNECTED) {
    stopAccessPointFallback();
    return true;
  }

  WiFi.disconnect();
  delay(100);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Serial.print("Connecting to WiFi SSID: ");
  Serial.println(WIFI_SSID);
  const uint32_t startMs = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startMs < timeoutMs) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    stopAccessPointFallback();
    Serial.print("Connected. Open: http://");
    Serial.println(WiFi.localIP());
    Serial.print("RSSI: ");
    Serial.print(WiFi.RSSI());
    Serial.println(" dBm");
    return true;
  }

  Serial.println("WiFi connection failed.");
  return false;
}

void startWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  if (!connectWifi(WIFI_CONNECT_TIMEOUT_MS)) {
    startAccessPointFallback();
  }
}

void maintainWifi() {
  if (networkMode == NETWORK_AP_FALLBACK) {
    return;
  }

  if (WiFi.status() == WL_CONNECTED) {
    stopAccessPointFallback();
    return;
  }

  const uint32_t nowMs = millis();
  if (nowMs - lastWifiReconnectAttemptMs < WIFI_RECONNECT_INTERVAL_MS) {
    return;
  }

  lastWifiReconnectAttemptMs = nowMs;
  Serial.println("WiFi STA disconnected. Reconnecting...");
  if (connectWifi(5000)) {
    Serial.print("Web dashboard: http://");
    Serial.println(WiFi.localIP());
  } else {
    if (networkMode != NETWORK_AP_FALLBACK) {
      startAccessPointFallback();
    } else {
      Serial.print("STA reconnect failed. Fallback AP still available at http://");
      Serial.println(WiFi.softAPIP());
    }
  }
}

void startFpgaUart() {
  FpgaSerial.begin(FPGA_UART_BAUD, SERIAL_8N1, FPGA_UART_RX_PIN, FPGA_UART_TX_PIN);

  Serial.print("FPGA UART started at ");
  Serial.print(FPGA_UART_BAUD);
  Serial.print(" baud. ESP32 TX GPIO ");
  Serial.print(FPGA_UART_TX_PIN);
  Serial.print(" -> FPGA RX, ESP32 RX GPIO ");
  Serial.print(FPGA_UART_RX_PIN);
  Serial.println(" <- FPGA TX.");
}

void setup() {
  Serial.begin(115200);
  delay(200);

  startFpgaUart();
  setPwmTx(pwmTxFrequencyHz, pwmTxDutyPercent);

  startWifi();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/pwm", HTTP_GET, handleSetPwm);
  server.onNotFound(handleNotFound);
  server.begin();

  Serial.println("HTTP server started.");
}

void loop() {
  maintainWifi();
  pollFpgaUart();
  server.handleClient();
}
