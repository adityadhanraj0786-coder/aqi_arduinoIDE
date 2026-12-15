#include <LittleFS.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <Wire.h>
#include <time.h>

#define MQ_PIN A0

// --- CONFIG ---
const char* WIFI_SSID = "ssid of ur wifi";
const char* WIFI_PASS = "password";

const unsigned long SEND_INTERVAL_MS = 20000UL; // logging interval (ms)
const char* NTP_SERVER = "pool.ntp.org";
const long  GMT_OFFSET_SEC = 19800; // IST +5:30
const int   DAYLIGHT_OFFSET_SEC = 0;

ESP8266WebServer server(80);
unsigned long lastLogMillis = 0;

// --- BMP280 (compact driver) ---
#define BMP280_ADDR_1 0x76
#define BMP280_ADDR_2 0x77

struct BMP280_Cal {
  uint16_t dig_T1;
  int16_t  dig_T2;
  int16_t  dig_T3;
  uint16_t dig_P1;
  int16_t  dig_P2;
  int16_t  dig_P3;
  int16_t  dig_P4;
  int16_t  dig_P5;
  int16_t  dig_P6;
  int16_t  dig_P7;
  int16_t  dig_P8;
  int16_t  dig_P9;
} bmpCal;

int bmpAddr = 0;
int32_t t_fine = 0;

// I2C helpers
bool bmp_write8(uint8_t reg, uint8_t val) {
  Wire.beginTransmission((uint8_t)bmpAddr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}
bool bmp_read(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission((uint8_t)bmpAddr);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  Wire.requestFrom((uint8_t)bmpAddr, (uint8_t)len);
  uint8_t i=0;
  while (Wire.available() && i < len) buf[i++] = Wire.read();
  return (i == len);
}

// read calibration for BMP280 (0x88..0xA1) - 24 bytes
bool bmp_read_calibration() {
  uint8_t buf[24];
  if (!bmp_read(0x88, buf, 24)) return false;
  bmpCal.dig_T1 = (uint16_t)(buf[0] | (buf[1] << 8));
  bmpCal.dig_T2 = (int16_t)(buf[2] | (buf[3] << 8));
  bmpCal.dig_T3 = (int16_t)(buf[4] | (buf[5] << 8));
  bmpCal.dig_P1 = (uint16_t)(buf[6] | (buf[7] << 8));
  bmpCal.dig_P2 = (int16_t)(buf[8] | (buf[9] << 8));
  bmpCal.dig_P3 = (int16_t)(buf[10] | (buf[11] << 8));
  bmpCal.dig_P4 = (int16_t)(buf[12] | (buf[13] << 8));
  bmpCal.dig_P5 = (int16_t)(buf[14] | (buf[15] << 8));
  bmpCal.dig_P6 = (int16_t)(buf[16] | (buf[17] << 8));
  bmpCal.dig_P7 = (int16_t)(buf[18] | (buf[19] << 8));
  bmpCal.dig_P8 = (int16_t)(buf[20] | (buf[21] << 8));
  bmpCal.dig_P9 = (int16_t)(buf[22] | (buf[23] << 8));
  return true;
}

bool bmp_init() {
  for (int addr : {BMP280_ADDR_1, BMP280_ADDR_2}) {
    bmpAddr = addr;
    uint8_t id = 0;
    if (!bmp_read(0xD0, &id, 1)) continue;
    // BMP280 chip id commonly 0x58 (some variants show 0x60). Accept either.
    if (id == 0x58 || id == 0x60) {
      if (!bmp_read_calibration()) return false;
      // ctrl_meas: temp oversampling x1, pressure oversampling x1, mode normal (0x27)
      bmp_write8(0xF4, 0x27);
      // config: standby 1000ms, filter off (0xA0)
      bmp_write8(0xF5, 0xA0);
      return true;
    }
  }
  bmpAddr = 0;
  return false;
}

bool bmp_read_raw(int32_t &rawT, int32_t &rawP) {
  uint8_t d[6];
  if (!bmp_read(0xF7, d, 6)) return false;
  rawP = ((uint32_t)d[0] << 12) | ((uint32_t)d[1] << 4) | ((d[2] >> 4) & 0x0F);
  rawT = ((uint32_t)d[3] << 12) | ((uint32_t)d[4] << 4) | ((d[5] >> 4) & 0x0F);
  return true;
}

// compensation formulas (from Bosch datasheet)
float bmp_compensate_T(int32_t adc_T) {
  int64_t var1 = ((((int64_t)adc_T >> 3) - ((int64_t)bmpCal.dig_T1 << 1)) * ((int64_t)bmpCal.dig_T2)) >> 11;
  int64_t var2 = (((((int64_t)adc_T >> 4) - (int64_t)bmpCal.dig_T1) * (((int64_t)adc_T >> 4) - (int64_t)bmpCal.dig_T1)) >> 12) * ((int64_t)bmpCal.dig_T3) >> 14;
  t_fine = (int32_t)(var1 + var2);
  float T = ((t_fine * 5 + 128) >> 8) / 100.0f;
  return T;
}

float bmp_compensate_P(int32_t adc_P) {
  int64_t var1, var2, p;
  var1 = ((int64_t)t_fine) - 128000;
  var2 = var1 * var1 * (int64_t)bmpCal.dig_P6;
  var2 = var2 + ((var1*(int64_t)bmpCal.dig_P5) << 17);
  var2 = var2 + (((int64_t)bmpCal.dig_P4) << 35);
  var1 = ((var1 * var1 * (int64_t)bmpCal.dig_P3) >> 8) + ((var1 * (int64_t)bmpCal.dig_P2) << 12);
  var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)bmpCal.dig_P1) >> 33;
  if (var1 == 0) return NAN;
  p = 1048576 - adc_P;
  p = (((p << 31) - var2) * 3125) / var1;
  var1 = (((int64_t)bmpCal.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
  var2 = (((int64_t)bmpCal.dig_P8) * p) >> 19;
  p = ((p + var1 + var2) >> 8) + (((int64_t)bmpCal.dig_P7) << 4);
  return (float)p / 256.0f / 100.0f; // hPa
}

// ---------- Helpers ----------
String getTimestamp() {
  if (WiFi.status() == WL_CONNECTED) {
    time_t now = time(nullptr);
    struct tm *tm = localtime(&now);
    char buf[32];
    snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d",
             tm->tm_year + 1900, tm->tm_mon + 1, tm->tm_mday,
             tm->tm_hour, tm->tm_min, tm->tm_sec);
    return String(buf);
  } else {
    unsigned long s = millis() / 1000UL;
    char buf[32];
    snprintf(buf, sizeof(buf), "uptime_s:%lu", s);
    return String(buf);
  }
}

bool appendCSVLine(const char* line) {
  File f = LittleFS.open("/datalog.csv", "a");
  if (!f) {
    Serial.println("Open datalog.csv failed");
    return false;
  }
  f.println(line);
  f.flush();
  f.close();
  return true;
}

bool prepareStorage() {
  if (!LittleFS.begin()) {
    Serial.println("LittleFS.begin failed");
    return false;
  }
  if (!LittleFS.exists("/datalog.csv")) {
    File f = LittleFS.open("/datalog.csv", "w");
    if (!f) {
      Serial.println("Create datalog.csv failed");
      return false;
    }
    f.println("timestamp,mq_voltage_v,temperature_c,pressure_hpa"); // header
    f.close();
  }
  return true;
}

float readMQVoltage(int samples = 20, int waitMs = 5) {
  long sum = 0;
  for (int i=0;i<samples;i++){
    sum += analogRead(MQ_PIN);
    delay(waitMs);
  }
  float avg = sum / (float)samples;
  return avg * (3.3f / 1023.0f);
}

// Web handler: download file
void handleDownload() {
  if (!LittleFS.exists("/datalog.csv")) {
    server.send(404, "text/plain", "No datalog.csv found");
    return;
  }
  File f = LittleFS.open("/datalog.csv", "r");
  server.setContentLength(f.size());
  server.sendHeader("Content-Type", "text/csv");
  server.sendHeader("Content-Disposition", "attachment; filename=datalog.csv");
  server.send(200, "text/csv", ""); // send headers; body will be streamed
  const size_t bufSize = 512;
  uint8_t buf[bufSize];
  while (f.available()) {
    size_t r = f.read(buf, bufSize);
    server.client().write(buf, r);
  }
  f.close();
}

// Minimal root page
void handleRoot() {
  String s = "<html><body><h3>MQ-135 + BMP280 Logger</h3>";
  s += "<p><a href=\"/download\">Download datalog.csv</a></p>";
  s += "<p>Entries: ";
  if (LittleFS.exists("/datalog.csv")) {
    File f = LittleFS.open("/datalog.csv", "r");
    unsigned long lines = 0;
    while (f.available()) {
      if (f.read() == '\n') lines++;
    }
    f.close();
    s += String(lines);
  } else s += "0";
  s += "</p></body></html>";
  server.send(200, "text/html", s);
}

void setup() {
  Serial.begin(115200);
  delay(50);
  Serial.println();
  Serial.println("LittleFS MQ-135 + BMP280 logger starting...");

  if (!prepareStorage()) {
    Serial.println("Storage init failed. Halting.");
    while (1) delay(1000);
  } else {
    Serial.println("LittleFS ready.");
  }

  // attempt to init BMP
  Wire.begin(D2, D1); // SDA = D2, SCL = D1
  if (!bmp_init()) {
    Serial.println("BMP280 not found. BMP fields will be nan.");
    bmpAddr = 0;
  } else {
    Serial.print("BMP280 initialized at 0x");
    Serial.println(bmpAddr, HEX);
  }

  // Connect WiFi
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting WiFi");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 10000) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi connected, IP: ");
    Serial.println(WiFi.localIP());
    configTime(GMT_OFFSET_SEC, DAYLIGHT_OFFSET_SEC, NTP_SERVER);
    delay(300);
  } else {
    Serial.println("WiFi not connected. Will use uptime timestamps. Connect to download file.");
  }

  // start server
  server.on("/", handleRoot);
  server.on("/download", HTTP_GET, handleDownload);
  server.begin();
  Serial.println("HTTP server started.");

  lastLogMillis = millis();
}

void loop() {
  server.handleClient();

  if (millis() - lastLogMillis < SEND_INTERVAL_MS) {
    delay(10);
    return;
  }
  lastLogMillis = millis();

  // read MQ
  float mq = readMQVoltage(25, 4);

  // read BMP (if available)
  float temp = NAN, press = NAN;
  if (bmpAddr != 0) {
    int32_t rawT, rawP;
    if (bmp_read_raw(rawT, rawP)) {
      temp = bmp_compensate_T(rawT);
      press = bmp_compensate_P(rawP);
    } else {
      Serial.println("BMP read failed");
    }
  }

  // prepare CSV line and append
  String ts = getTimestamp();
  char line[128];
  snprintf(line, sizeof(line), "%s,%.3f,%.2f,%.2f", ts.c_str(), mq,
           isnan(temp) ? NAN : temp,
           isnan(press) ? NAN : press);

  Serial.println(line);
  if (!appendCSVLine(line)) {
    Serial.println("Failed to append line");
  }
}

