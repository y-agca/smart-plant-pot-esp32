#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <LittleFS.h>
#include <DHT.h>

// ==========================================
// 1. WIFI & SERVER SETTINGS
// ==========================================
const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

const char* SENSOR_URL       = "https://smart-plant-pot-api-group17.onrender.com/sensor-readings";
const char* WATERING_LOG_URL = "https://smart-plant-pot-api-group17.onrender.com/watering-logs";
const char* ALERT_URL        = "https://smart-plant-pot-api-group17.onrender.com/alerts";

const int PLANT_ID = 1;

// ==========================================
// 2. TEST & SIMULATION SWITCHES
// ==========================================
#define SIMULATION_MODE          true   // Gercek sensor takilinca false yap
#define CLEAR_OLD_BUFFER_ON_BOOT false  // Elektrik kesintisinde veri silinmesin

// ==========================================
// 3. HARDWARE PINS & SENSOR CONFIG
// ==========================================
const int SOIL_PIN  = 34;
const int LIGHT_PIN = 35;
const int DHT_PIN   = 27;
const int FLOAT_PIN = 18;
const int RELAY_PIN = 26;

#define DHT_TYPE DHT11
DHT dht(DHT_PIN, DHT_TYPE);

const bool RELAY_ACTIVE_LOW = true;
const int  TANK_EMPTY_STATE = HIGH;

const int DRY_ADC = 3000;
const int WET_ADC = 1400;

// ==========================================
// 4. OPTIMIZED INTERVALS & WATERING RULES (WEEK 8)
// ==========================================
// Gercek modda: 1 dk yerel sensor/guvenlik kontrolu, 15 dk sunucuya yukleme (%66.7 daha az trafik)
// Simulasyon modunda: 5 sn yerel kontrol, 15 sn sunucuya yukleme (3 yerel okuma = 1 sunucu istegi)
const unsigned long SENSOR_READ_INTERVAL_MS  = SIMULATION_MODE ? 5000UL  : 60000UL;
const unsigned long CLOUD_UPLOAD_INTERVAL_MS = SIMULATION_MODE ? 15000UL : 900000UL;
const float         SIGNIFICANT_MOIST_DELTA  = 5.0f; // >= %5 ani degisimde beklemeden yukle

const float LOWER_MOISTURE_THRESHOLD = 30.0f;
const float UPPER_MOISTURE_THRESHOLD = 45.0f;
const float FLOW_RATE_ML_PER_SEC     = 15.0f;

const unsigned long PUMP_PULSE_MS        = SIMULATION_MODE ? 3000UL  : 5000UL;
const unsigned long MAX_PUMP_RUN_MS      = 10000UL;
const unsigned long WATERING_COOLDOWN_MS = SIMULATION_MODE ? 15000UL : 600000UL;
const int           MAX_DAILY_WATERINGS  = 5;
const unsigned long DAY_RESET_MS         = 86400000UL;

// ==========================================
// 5. STATE VARIABLES, STATIC BUFFERS & HEAP MONITOR
// ==========================================
const char* BUFFER_FILE = "/offline_buffer.jsonl";
const int   MAX_BUFFER_LINES = 50;

const int FILTER_SIZE = 3;
float moistureWindow[FILTER_SIZE] = {0, 0, 0};
int   windowCount = 0;
int   windowIndex = 0;

bool          wateringRequested   = false;
bool          pumpRunning         = false;
unsigned long pumpStartMs         = 0;
unsigned long lastWateringEndMs   = 0;
unsigned long dayStartMs          = 0;
int           dailyWateringCount  = 0;
float         moistureBeforeWater = 0.0f;
float         lastUploadedMoist   = -100.0f;

char          lastSentAlertType[24] = "";
unsigned long lastReadMs            = 0;
unsigned long lastUploadMs          = 0;
unsigned long lastWiFiAttemptMs     = 0;
bool          wasOffline            = false;

// Optimizasyon & bellek sızıntısı (memory leak) sayaclari
unsigned long localReadCount   = 0;
unsigned long cloudUploadCount = 0;
unsigned long skippedUploads   = 0;
uint32_t      baselineFreeHeap = 0;
int           simStep          = 0;

// ==========================================
// HELPER FUNCTIONS (STACK-BASED, NO STRING LEAKS)
// ==========================================
void setPump(bool turnOn) {
  if (RELAY_ACTIVE_LOW) {
    digitalWrite(RELAY_PIN, turnOn ? LOW : HIGH);
  } else {
    digitalWrite(RELAY_PIN, turnOn ? HIGH : LOW);
  }
}

float filterMoisture(float val) {
  moistureWindow[windowIndex] = val;
  windowIndex = (windowIndex + 1) % FILTER_SIZE;
  if (windowCount < FILTER_SIZE) windowCount++;

  float sum = 0.0f;
  for (int i = 0; i < windowCount; i++) {
    sum += moistureWindow[i];
  }
  return sum / windowCount;
}

float adcToPercent(int rawAdc) {
  if (DRY_ADC == WET_ADC) return -1.0f;
  float pct = 100.0f * (float)(rawAdc - DRY_ADC) / (float)(WET_ADC - DRY_ADC);
  return constrain(pct, 0.0f, 100.0f);
}

bool ensureWiFi(bool isBoot = false) {
  if (WiFi.status() == WL_CONNECTED) return true;
  if (pumpRunning) return false;

  unsigned long retryWait = SIMULATION_MODE ? 8000UL : 30000UL;
  if (!isBoot && lastWiFiAttemptMs > 0 && (millis() - lastWiFiAttemptMs < retryWait)) {
    return false;
  }
  lastWiFiAttemptMs = millis();

  WiFi.disconnect(true);
  delay(150);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(true); // Modem Sleep: Paketler arasi dusuk guc modu

  Serial.print("[Wi-Fi] Connecting to ");
  Serial.print(WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  int maxAttempts = isBoot ? 25 : 8;
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < maxAttempts) {
    delay(500);
    Serial.print(".");
    attempts++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println(" CONNECTED!");
    Serial.print("[Wi-Fi] IP: ");
    Serial.print(WiFi.localIP());
    Serial.println(" | Modem Sleep: ENABLED");
    return true;
  }

  Serial.println(" FAILED (Offline mode active).");
  WiFi.disconnect(true);
  return false;
}

int countBufferedLines() {
  if (!LittleFS.exists(BUFFER_FILE)) return 0;
  File f = LittleFS.open(BUFFER_FILE, "r");
  if (!f) return 0;
  int lines = 0;
  char lineBuf[220];
  while (f.available()) {
    size_t len = f.readBytesUntil('\n', lineBuf, sizeof(lineBuf) - 1);
    if (len > 2) lines++;
  }
  f.close();
  return lines;
}

void saveToOfflineBuffer(const char* jsonPayload) {
  if (countBufferedLines() >= MAX_BUFFER_LINES) {
    Serial.println("[BUFFER] Buffer full, skipping save.");
    return;
  }
  File f = LittleFS.open(BUFFER_FILE, "a");
  if (f) {
    f.println(jsonPayload);
    f.close();
    Serial.print("[BUFFER] Saved offline record. Total buffered: ");
    Serial.println(countBufferedLines());
  }
}

bool postJson(const char* url, const char* jsonPayload, bool bufferOnFail) {
  if (WiFi.status() != WL_CONNECTED) {
    wasOffline = true;
    if (bufferOnFail) saveToOfflineBuffer(jsonPayload);
    return false;
  }

  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  http.setTimeout(10000);

  if (!http.begin(client, url)) {
    Serial.println("[HTTP] Connection init failed.");
    if (bufferOnFail) saveToOfflineBuffer(jsonPayload);
    return false;
  }

  http.addHeader("Content-Type", "application/json");
  int httpCode = http.POST((uint8_t*)jsonPayload, strlen(jsonPayload));

  bool ok = false;
  if (httpCode >= 200 && httpCode < 300) {
    Serial.print("[HTTP] POST Success (Code ");
    Serial.print(httpCode);
    Serial.print(") -> ");
    Serial.println(jsonPayload);
    Serial.print("[SERVER] Response: ");
    Serial.println(http.getString());
    ok = true;
  } else if (httpCode == 404) {
    Serial.print("[HTTP] Endpoint pending on server (Code 404) -> ");
    Serial.println(jsonPayload);
  } else {
    Serial.print("[HTTP] POST Failed (Code ");
    Serial.print(httpCode);
    Serial.println(")");
    if (bufferOnFail) saveToOfflineBuffer(jsonPayload);
  }

  http.end();
  client.stop(); // Soket ve TLS bellegini hemen serbest birak
  return ok;
}

void flushOfflineBuffer() {
  if (!LittleFS.exists(BUFFER_FILE)) return;
  int total = countBufferedLines();
  if (total == 0) return;

  Serial.print("[RECOVERY] Flushing ");
  Serial.print(total);
  Serial.println(" buffered record(s)...");

  File f = LittleFS.open(BUFFER_FILE, "r");
  if (!f) return;

  int flushed = 0;
  char lineBuf[220];
  while (f.available()) {
    size_t len = f.readBytesUntil('\n', lineBuf, sizeof(lineBuf) - 1);
    lineBuf[len] = '\0';
    while (len > 0 && (lineBuf[len - 1] == '\r' || lineBuf[len - 1] == ' ')) {
      lineBuf[--len] = '\0';
    }
    if (len > 2) {
      if (postJson(SENSOR_URL, lineBuf, false)) {
        flushed++;
      } else {
        f.close();
        return;
      }
    }
  }
  f.close();
  LittleFS.remove(BUFFER_FILE);
  Serial.print("[RECOVERY] Flushed ");
  Serial.print(flushed);
  Serial.println(" record(s). Buffer cleared.");
}

void sendAlertIfChanged(const char* alertType, const char* message) {
  if (strcmp(alertType, lastSentAlertType) == 0) return;
  strncpy(lastSentAlertType, alertType, sizeof(lastSentAlertType) - 1);
  lastSentAlertType[sizeof(lastSentAlertType) - 1] = '\0';

  Serial.print("[ALERT] ");
  Serial.print(alertType);
  Serial.print(" -> ");
  Serial.println(message);

  char alertJson[192];
  snprintf(alertJson, sizeof(alertJson),
           "{\"plant_id\":%d,\"alert_type\":\"%s\",\"message\":\"%s\"}",
           PLANT_ID, alertType, message);
  postJson(ALERT_URL, alertJson, false);
}

void startWatering(float currentMoisture) {
  pumpRunning = true;
  pumpStartMs = millis();
  moistureBeforeWater = currentMoisture;
  setPump(true);
  Serial.println("[PUMP] Autonomous watering STARTED (GPIO 26 ON).");
}

void stopWatering(const char* reason, float currentMoisture) {
  if (!pumpRunning) return;
  setPump(false);
  pumpRunning = false;

  unsigned long durationMs = millis() - pumpStartMs;
  float durationSec = durationMs / 1000.0f;
  float waterMl = durationSec * FLOW_RATE_ML_PER_SEC;

  lastWateringEndMs = millis();
  dailyWateringCount++;

  Serial.print("[PUMP] Watering STOPPED (");
  Serial.print(reason);
  Serial.print(") | Duration: ");
  Serial.print(durationSec, 1);
  Serial.print("s | Water: ");
  Serial.print(waterMl, 1);
  Serial.println(" ml");

  char logJson[220];
  snprintf(logJson, sizeof(logJson),
           "{\"plant_id\":%d,\"duration_seconds\":%.1f,\"amount_of_water\":%.1f,"
           "\"soil_moisture_before\":%.1f,\"soil_moisture_after\":%.1f,\"mode\":\"AUTO\"}",
           PLANT_ID, durationSec, waterMl, moistureBeforeWater, currentMoisture);
  postJson(WATERING_LOG_URL, logJson, false);
}

void logMemoryAndTrafficStats() {
  uint32_t freeHeap = ESP.getFreeHeap();
  uint32_t minFree  = ESP.getMinFreeHeap();
  uint32_t maxBlock = ESP.getMaxAllocHeap();

  // TCP/TLS soket havuzu isindiktan sonra (7. yuklemede) baz bellek alinir
  if (cloudUploadCount == 7 && baselineFreeHeap == 0) {
    baselineFreeHeap = freeHeap;
  }

  Serial.print("[MEMORY] FreeHeap: ");
  Serial.print(freeHeap);
  Serial.print(" B | MinFree: ");
  Serial.print(minFree);
  Serial.print(" B | MaxBlock: ");
  Serial.print(maxBlock);
  Serial.print(" B");

  if (baselineFreeHeap > 0) {
    int32_t delta = (int32_t)freeHeap - (int32_t)baselineFreeHeap;
    Serial.print(" | Delta: ");
    Serial.print(delta);
    Serial.print(" B (");
    Serial.print((delta > -1024) ? "STABLE - NO LEAK" : "CHECK LEAK");
    Serial.print(")");
  } else {
    Serial.print(" | Status: TLS WARM-UP");
  }
  Serial.println();

  float savedPct = (localReadCount > 0) ? (100.0f * skippedUploads / localReadCount) : 0.0f;
  Serial.print("[OPTIM]  CPU: ");
  Serial.print(getCpuFrequencyMhz());
  Serial.print(" MHz | Reads: ");
  Serial.print(localReadCount);
  Serial.print(" | Uploads: ");
  Serial.print(cloudUploadCount);
  Serial.print(" | Skipped: ");
  Serial.print(skippedUploads);
  Serial.print(" (Traffic saved: ");
  Serial.print(savedPct, 1);
  Serial.println("%)");
}

// ==========================================
// SETUP & LOOP
// ==========================================
void setup() {
  // Guc optimizasyonu: Wi-Fi + TLS uyumlu en dusuk kararli CPU frekansi (240 -> 80 MHz)
  setCpuFrequencyMhz(80);

  Serial.begin(115200);
  delay(500);

  pinMode(FLOAT_PIN, INPUT_PULLUP);
  pinMode(RELAY_PIN, OUTPUT);
  setPump(false);

  dht.begin();
  LittleFS.begin(true);

  if (CLEAR_OLD_BUFFER_ON_BOOT && LittleFS.exists(BUFFER_FILE)) {
    LittleFS.remove(BUFFER_FILE);
  }

  dayStartMs = millis();
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(true);

  Serial.println("===================================================");
  Serial.println("P01 Smart Plant Pot - ESP32 Firmware v1.0");
  Serial.print("[POWER] CPU Freq: ");
  Serial.print(getCpuFrequencyMhz());
  Serial.println(" MHz (Reduced from 240 MHz) | Wi-Fi Modem Sleep: ON");
  Serial.print("[SCHED] Local Read: ");
  Serial.print(SENSOR_READ_INTERVAL_MS / 1000);
  Serial.print("s | Cloud Upload: ");
  Serial.print(CLOUD_UPLOAD_INTERVAL_MS / 1000);
  Serial.println("s (Decoupled)");
  Serial.println("===================================================");

  if (ensureWiFi(true)) {
    flushOfflineBuffer();
  }
}

void loop() {
  unsigned long now = millis();

  if (now - dayStartMs >= DAY_RESET_MS) {
    dayStartMs = now;
    dailyWateringCount = 0;
  }

  // Pompa calisirken guvenlik ve sure kontrolu
  if (pumpRunning) {
    bool liveTankEmpty = (!SIMULATION_MODE) && (digitalRead(FLOAT_PIN) == TANK_EMPTY_STATE);
    if (liveTankEmpty) {
      stopWatering("SAFETY_ABORT_TANK_EMPTY", moistureBeforeWater);
      sendAlertIfChanged("TANK_EMPTY", "Water tank became empty during watering!");
    } else if (now - pumpStartMs >= PUMP_PULSE_MS || now - pumpStartMs >= MAX_PUMP_RUN_MS) {
      float afterMoisture = SIMULATION_MODE
                            ? (moistureBeforeWater + 12.0f)
                            : adcToPercent(analogRead(SOIL_PIN));
      if (afterMoisture < 0.0f) afterMoisture = moistureBeforeWater;
      stopWatering("PULSE_COMPLETED", afterMoisture);
    }
    return;
  }

  // 1. Sik yerel sensor + guvenlik kontrolu (Ag trafigi harcamadan)
  if (now - lastReadMs >= SENSOR_READ_INTERVAL_MS || lastReadMs == 0) {
    lastReadMs = now;
    localReadCount++;

    bool  tankEmpty   = false;
    bool  sensorError = false;
    float soilPct     = 0.0f;
    float tempC       = 0.0f;
    int   lightVal    = 0;

    if (SIMULATION_MODE) {
      // Kucuk dogal dalgalanmalarla kararli calisma (her 3 okumada 1 sunucu yuklemesi)
      const float simMoist[6] = {48.0f, 47.8f, 47.5f, 47.2f, 47.6f, 47.9f};
      int idx = simStep % 6;
      simStep++;
      soilPct  = simMoist[idx];
      tempC    = 24.0f + (idx % 2) * 0.1f;
      lightVal = 630 + idx;
    } else {
      tankEmpty = (digitalRead(FLOAT_PIN) == TANK_EMPTY_STATE);
      int rawSoil = analogRead(SOIL_PIN);
      lightVal = analogRead(LIGHT_PIN);
      float rawTemp = dht.readTemperature();

      bool soilInvalid = (rawSoil <= 10 || rawSoil >= 4090);
      bool tempInvalid = isnan(rawTemp);

      if (soilInvalid || tempInvalid) {
        sensorError = true;
        tempC   = tempInvalid ? 0.0f : rawTemp;
        soilPct = soilInvalid ? 0.0f : filterMoisture(adcToPercent(rawSoil));
      } else {
        tempC = rawTemp;
        float rawPct = adcToPercent(rawSoil);
        soilPct = (rawPct < 0.0f) ? 0.0f : filterMoisture(rawPct);
      }
    }

    // Yerel guvenlik ve otonom sulama karari
    if (tankEmpty) {
      setPump(false);
      pumpRunning = false;
      wateringRequested = false;
      sendAlertIfChanged("TANK_EMPTY", "Water tank is empty. Pump locked OFF.");
    } else if (sensorError) {
      setPump(false);
      pumpRunning = false;
      wateringRequested = false;
      sendAlertIfChanged("SENSOR_ERROR", "Sensor disconnected or invalid reading.");
    } else {
      lastSentAlertType[0] = '\0';
      if (soilPct < LOWER_MOISTURE_THRESHOLD) {
        wateringRequested = true;
      } else if (soilPct >= UPPER_MOISTURE_THRESHOLD) {
        wateringRequested = false;
      }

      if (wateringRequested && !pumpRunning) {
        bool cooldownActive = (lastWateringEndMs > 0) && (now - lastWateringEndMs < WATERING_COOLDOWN_MS);
        if (dailyWateringCount < MAX_DAILY_WATERINGS && !cooldownActive) {
          startWatering(soilPct);
        }
      }
    }

    // 2. Sunucuya yukleme zamani geldi mi veya ani nem degisimi (>= %5) oldu mu?
    bool uploadDue         = (lastUploadMs == 0) || (now - lastUploadMs >= CLOUD_UPLOAD_INTERVAL_MS);
    bool significantChange = (lastUploadedMoist > -50.0f) && (fabs(soilPct - lastUploadedMoist) >= SIGNIFICANT_MOIST_DELTA);

    if (uploadDue || significantChange) {
      Serial.println("---------------------------------------------------");
      lastUploadMs = now;
      lastUploadedMoist = soilPct;

      if (ensureWiFi(false)) {
        if (wasOffline || countBufferedLines() > 0) {
          wasOffline = false;
          flushOfflineBuffer();
        }
      } else {
        wasOffline = true;
      }

      char sensorJson[200];
      snprintf(sensorJson, sizeof(sensorJson),
               "{\"plant_id\":%d,\"soil_moisture\":%.1f,\"temperature\":%.1f,\"light\":%d,"
               "\"tank_status\":\"%s\",\"sensor_status\":\"%s\"}",
               PLANT_ID, soilPct, tempC, lightVal,
               tankEmpty ? "EMPTY" : "NORMAL",
               sensorError ? "ERROR" : "HEALTHY");

      if (postJson(SENSOR_URL, sensorJson, true)) {
        cloudUploadCount++;
      }
      logMemoryAndTrafficStats();
    } else {
      skippedUploads++;
      Serial.print("[LOCAL] Read #");
      Serial.print(localReadCount);
      Serial.print(" | Moisture: ");
      Serial.print(soilPct, 1);
      Serial.print("% | Upload skipped (power & traffic saved) | FreeHeap: ");
      Serial.print(ESP.getFreeHeap());
      Serial.println(" B");
    }
  }
}