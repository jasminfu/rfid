#include <WiFi.h>
#include <WebServer.h>
#include "esp_wifi.h"
#include "esp_task_wdt.h"
#include "esp_sleep.h"
#include <RTClib.h>
#include <time.h>
#include <Wire.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <OneWire.h>
#include <DallasTemperature.h>

// Define ESP32 Serial1 pins
HardwareSerial ssrfid(1);
#define RX_PIN 44
#define TX_PIN 43
#define RFID_PIN GPIO_NUM_1
#define RFID_RST GPIO_NUM_2
#define TEMP_PIN GPIO_NUM_4
#define BTN_PIN GPIO_NUM_0

// Peripherals
RTC_DS3231 rtc;
OneWire oneWire(TEMP_PIN);
DallasTemperature sensors(&oneWire);
DeviceAddress tempAddr;  // DS18B20 address found at boot: read it directly instead of searching the bus each time

// Server
WebServer server(80);
Preferences preferences;
const char* DEFAULT_SSID = "nestbox";
const char* DEFAULT_PASS = "sialis26";
const size_t SSID_MAX = 32; 
char apssid[SSID_MAX + 1];
char appassword[64];

// RFID Reader Info
const int BUFFER_SIZE = 14;  // RFID Data Frame: 1 byte head, 10 byte data, 2 byte checksum, 1 byte tail
const int DATA_TAG_SIZE = 10;
const unsigned long RESET_INTERVAL_MS = 200;  // Poll rate ONLY while a tag is in the field
const unsigned long RESET_PULSE_MS = 15;      // Active-LOW reset pulse width
const unsigned long TAG_TIMEOUT_MS = 450;     // Max gap before declaring tag out of range

// Server activation variables
volatile bool serverActive = false;
unsigned long serverStartTime = 0;
const unsigned long SERVER_WINDOW_MS = 90000;
volatile uint32_t apDeadline = 0, restartAt = 0;

// Sleep variables
float startSleep;  //hour you want to sleep set in the AP. Log temperature and presence every 30min starting from this time.
const float DEFAULT_SLEEP_START = 19.5; // Default sleep time (not set yet in AP)
float endSleep;  //hour you want to wake set in the AP. Resume full function at this hour.
const float DEFAULT_SLEEP_END = 5.5; // Default wake time (not set yet in AP)
float timeToWake = 0.5;  // hours per deep-sleep nap (0.5 = 30 min). Each wake logs temp/humidity, then re-checks the schedule.

// check variables
unsigned long lastCheck = 0;
const unsigned long checkInterval = 1800000;

char housekeeping[64];
char temperature[64];
char rfidlog[64];
bool hkInit = false;
bool tempInit = false;
bool fsInit = false;
bool rtcInit = false;
volatile bool needReset = false;
bool nestlMode = false;

const char* checkTags[] = {
  // ADD YOUR CHECK TAG IDS HERE
  "4C001C92DD",
  "4C001C4A94",
  "4C00EBE5FB",
  "4C00EAFFC0",
  "4B00826B34",
  "4C00EB7A08",
  "4C00EACA54",
};

// RFID Variables
struct TagEvent {
  char tag[DATA_TAG_SIZE + 1];
  char enter[20];  // "YYYY-MM-DD HH:MM:SS"
  char exit[20];
  uint32_t durationMs;
};
QueueHandle_t tagQueue = NULL;
volatile uint32_t droppedEvents = 0;
TaskHandle_t rfidTaskHandle = NULL;
volatile bool rfidRunning = false;
volatile bool rfidStopRequest = false;
SemaphoreHandle_t rtcMutex = NULL;  // guards the I2C bus: RTC is read from both cores

// Forward declarations (default arguments live here, not on the definitions)
void housekeepingWrite(String data);
void drainTagQueue();

// Thread-safe RTC read. Returns false if the RTC isn't running or the I2C bus
// could not be acquired within 100 ms (out is left unchanged).
bool rtcNow(DateTime& out) {
  if (!rtcInit || rtcMutex == NULL) return false;
  if (xSemaphoreTake(rtcMutex, pdMS_TO_TICKS(100)) != pdTRUE) return false;
  out = rtc.now();
  xSemaphoreGive(rtcMutex);
  return true;
}

void resetWL125() {
  pinMode(RFID_RST, OUTPUT);
  digitalWrite(RFID_RST, LOW);
  vTaskDelay(pdMS_TO_TICKS(RESET_PULSE_MS));
  pinMode(RFID_RST, INPUT);  // Release back to high-impedance (idle HIGH)
}

String rtcRead(int offsetSeconds = 0) {
  if (!rtcInit) {
    return String("0000-00-00 00:00:00");
  }

  // Try up to 3 times to get a valid reading
  for (int attempt = 0; attempt < 3; attempt++) {
    DateTime now;
    if (!rtcNow(now)) {  // bus busy: wait and retry
      delay(5);
      continue;
    }
    // Sanity check
    bool isValid = true;
    isValid &= (now.year() >= 2024 && now.year() <= 2099);
    isValid &= (now.month() >= 1 && now.month() <= 12);
    isValid &= (now.day() >= 1 && now.day() <= 31);
    isValid &= (now.hour() >= 0 && now.hour() <= 23);
    isValid &= (now.minute() >= 0 && now.minute() <= 59);
    isValid &= (now.second() >= 0 && now.second() <= 59);
    if (isValid) {
      DateTime target = now - TimeSpan(0, 0, 0, offsetSeconds);
      char timeBuffer[20];
      snprintf(timeBuffer, sizeof(timeBuffer), "%04d-%02d-%02d %02d:%02d:%02d",
               target.year(), target.month(), target.day(),
               target.hour(), target.minute(), target.second());
      return String(timeBuffer);
    }
    // If invalid, wait a bit before retrying
    delay(5);
  }
  // If all attempts failed, return last reading (even if invalid) or error
  return String("0000-00-00 00:00:00");
}

void housekeepingWrite(String data) {
  Serial.println(data);
  if (hkInit && fsInit) {
    File hkFile = LittleFS.open(housekeeping, FILE_APPEND);
    if (!hkFile) {
      Serial.println("Failed write housekeeping file");
    } else {
      String timeString = rtcRead();
      hkFile.println(timeString + "," + data);
      hkFile.close();
    }
  }
}

// Returns degrees C, or NAN if the sensor did not answer. Retries because a
// single 1-Wire read can fail a CRC check (e.g. while Wi-Fi is transmitting).
// Core 1 only (loop/web handlers): the 1-Wire bus is not shared with the RFID task.
float readTempC() {
  if (!tempInit) return NAN;
  for (int attempt = 0; attempt < 3; attempt++) {
    if (sensors.requestTemperaturesByAddress(tempAddr)) {
      float c = sensors.getTempC(tempAddr);
      // -127 = no answer / bad CRC; 85.0 = power-on value, conversion did not run
      if (c != DEVICE_DISCONNECTED_C && c != 85.0f) return c;
    }
    delay(50);
  }
  return NAN;
}

String readTemp() {  // ",23.45" or ",NA" for appending to a CSV line
  float c = readTempC();
  return isnan(c) ? String(",NA") : "," + String(c, 2);
}

void IRAM_ATTR handleButtonPress() {
  serverActive = true;
}

// ---------------------------------------------------------------------------
// RFID event queue
// ---------------------------------------------------------------------------

// Called from the RFID task
void emitTagEvent(const char* tag, const char* enterStr,
                  unsigned long durMs, unsigned long msSinceLastSeen) {
  TagEvent ev;
  strlcpy(ev.tag, tag, sizeof(ev.tag));
  strlcpy(ev.enter, enterStr, sizeof(ev.enter));
  String exitStr = rtcRead((msSinceLastSeen + 500) / 1000);
  strlcpy(ev.exit, exitStr.c_str(), sizeof(ev.exit));
  ev.durationMs = (uint32_t)durMs;
  if (xQueueSend(tagQueue, &ev, 0) != pdTRUE) droppedEvents++;
}

// Writes queued events to LittleFS.
void drainTagQueue() {
  if (tagQueue == NULL || !fsInit) return;

  if (droppedEvents > 0) {
    uint32_t d = droppedEvents;
    droppedEvents = 0;
    housekeepingWrite(String("RFID events dropped (queue full): ") + String(d));
  }

  if (uxQueueMessagesWaiting(tagQueue) == 0) return;

  // Temperature at tag exit. Read here on core 1 (normally a few ms after the
  // exit) rather than in the RFID task, so the ~750 ms conversion never stalls
  // tag reading and the 1-Wire bus is only ever used from one core.
  String exitTemp = readTemp();

  bool isNew = !LittleFS.exists(rfidlog);
  File f = LittleFS.open(rfidlog, FILE_APPEND);
  if (!f) return;  // events stay queued; retry next pass
  if (isNew) f.println("box,tag,enter_time,exit_time,duration_ms,exit_temp_c");

  TagEvent ev;
  while (xQueueReceive(tagQueue, &ev, 0) == pdTRUE) {
    f.printf("%s,%s,%s,%s,%lu%s\n", apssid, ev.tag, ev.enter, ev.exit, (unsigned long)ev.durationMs, exitTemp.c_str());
  }
  f.close();
}

// Ask the RFID task to flush any in-progress tag and exit by itself.
void stopRfidTask() {
  if (!rfidRunning) return;
  rfidStopRequest = true;
  unsigned long start = millis();
  while (rfidRunning && millis() - start < 1500) delay(10);
  if (rfidRunning && rfidTaskHandle != NULL) {  // last resort
    esp_task_wdt_delete(rfidTaskHandle);
    vTaskDelete(rfidTaskHandle);
    rfidRunning = false;
  }
  rfidTaskHandle = NULL;
}

// ---------------------------------------------------------------------------
// Sleep
// ---------------------------------------------------------------------------
void checkSleep() {
  Serial.println("Checking sleep");
  drainTagQueue();

  if (!serverActive && fsInit && tempInit) {
    File thFile = LittleFS.open(temperature, FILE_APPEND);
    if (!thFile) {
      housekeepingWrite(String("Failed write temperature"));
    } else {
      String reading = readTemp();
      String timeString = rtcRead();
      thFile.println(String(apssid) + "," + timeString + reading);
      thFile.close();
    }
  }

  DateTime now;
  if (!rtcNow(now) || now.year() < 2024) return;  // don't sleep on a bad clock
  float cur = now.hour() + now.minute() / 60.0f;

  bool wraps = startSleep > endSleep;
  bool inSleep = wraps ? (cur >= startSleep || cur < endSleep)
                       : (cur >= startSleep && cur < endSleep);
  if (startSleep == endSleep) inSleep = false;

  if (inSleep) {
    housekeepingWrite("Going to sleep");
    stopRfidTask();   // RFID task flushes its last event and exits
    drainTagQueue();  // write anything it just queued
    if (rfidTaskHandle == NULL) ssrfid.end();
    Serial.flush();
    Serial.end();
    if (fsInit) LittleFS.end();
    WiFi.mode(WIFI_OFF);
    gpio_set_level(RFID_PIN, 1);
    gpio_hold_en(RFID_PIN);
    esp_sleep_enable_timer_wakeup((uint64_t)(timeToWake * 3600.0f * 1000000.0f));
    esp_sleep_pd_config(ESP_PD_DOMAIN_MAX, ESP_PD_OPTION_OFF);
    esp_deep_sleep_start();
  }
}

void rfidTask(void* parameter) {
  esp_task_wdt_add(NULL);
  Serial.println("RFID Task is running on Core 0");

  uint8_t buffer[BUFFER_SIZE];
  int buffer_index = 0;
  bool frameComplete = false;

  // Duration & state tracking
  bool tagPresent = false;
  char activeTag[DATA_TAG_SIZE + 1] = { 0 };
  char enterStr[20] = { 0 };
  unsigned long tagEnterTime = 0;
  unsigned long lastSeenTime = 0;
  unsigned long lastResetTime = 0;

  while (true) {
    // Clean shutdown requested (before deep sleep): flush the active tag, then exit
    if (rfidStopRequest) {
      if (tagPresent) {
        unsigned long t = millis();
        emitTagEvent(activeTag, enterStr, lastSeenTime - tagEnterTime, t - lastSeenTime);
        tagPresent = false;
      }
      esp_task_wdt_delete(NULL);
      rfidRunning = false;
      vTaskDelete(NULL);  // never returns
    }

    // Read incoming UART bytes from WL-125
    while (ssrfid.available() > 0) {
      int ssvalue = ssrfid.read();
      if (ssvalue == -1) continue;

      if (ssvalue == 2) {
        // Start of frame (STX = 0x02): always re-align buffer to start
        buffer_index = 0;
        frameComplete = false;
      } else if (ssvalue == 3 && buffer_index >= DATA_TAG_SIZE + 1) {
        // End of frame (ETX = 0x03)
        frameComplete = true;
      }

      if (buffer_index >= BUFFER_SIZE) {
        // Discard corrupted/overflowing frame and wait for next STX
        buffer_index = 0;
        frameComplete = false;
        continue;
      }

      buffer[buffer_index++] = (uint8_t)ssvalue;

      // Process complete tag frame
      if (frameComplete) {
        char parsedTag[DATA_TAG_SIZE + 1];
        for (int i = 0; i < DATA_TAG_SIZE; i++) {
          parsedTag[i] = (char)buffer[i + 1];  // Skip STX at index 0
        }
        parsedTag[DATA_TAG_SIZE] = '\0';

        unsigned long now = millis();

        if (tagPresent && strncmp(activeTag, parsedTag, DATA_TAG_SIZE) == 0) {
          // Same tag still in the field -> refresh timestamps
          lastSeenTime = lastResetTime = now;
          Serial.printf("[HOLD]  Tag: %s | Elapsed: %lu ms\n", activeTag, now - tagEnterTime);
        } else {
          if (tagPresent) {
            // A different tag replaced the previous one before timeout: log the old one first
            Serial.printf("[EXIT]  Tag: %s | Total Duration: %lu ms\n", activeTag, lastSeenTime - tagEnterTime);
            emitTagEvent(activeTag, enterStr, lastSeenTime - tagEnterTime, now - lastSeenTime);
          }

          // New tag entered the field -> start continuous reset polling
          tagPresent = true;
          strlcpy(activeTag, parsedTag, sizeof(activeTag));
          rtcRead().toCharArray(enterStr, sizeof(enterStr));
          tagEnterTime = lastSeenTime = lastResetTime = now;
          Serial.printf("[ENTER] Tag detected: %s\n", activeTag);

          // Check tag -> open AP
          for (auto t : checkTags) {
            if (strcmp(activeTag, t) == 0) {
              apDeadline = millis() + SERVER_WINDOW_MS;
              serverActive = true;
              break;
            }
          }
        }

        buffer_index = 0;
        frameComplete = false;
      }
    }

    unsigned long now = millis();

    // ONLY pulse WL-125 Reset while a tag is actively in the field
    if (tagPresent && (now - lastResetTime >= RESET_INTERVAL_MS)) {
      lastResetTime = now;
      resetWL125();
    }

    // Detect tag removal -> queue the event, then clear the tag AFTER emitting
    if (tagPresent && (now - lastSeenTime >= TAG_TIMEOUT_MS)) {
      unsigned long totalDuration = lastSeenTime - tagEnterTime;

      Serial.printf("[EXIT]  Tag: %s | Total Duration: %lu ms (%.2f s)\n",
                    activeTag, totalDuration, totalDuration / 1000.0);

      emitTagEvent(activeTag, enterStr, totalDuration, now - lastSeenTime);

      tagPresent = false;

      activeTag[0] = '\0';
    }

    esp_task_wdt_reset();
    vTaskDelay(pdMS_TO_TICKS(10));  // Yield to FreeRTOS scheduler
  }
}

static void out(const char* s) {
  size_t n = strlen(s);
  if (n) server.sendContent_P(s, n);  // an empty chunk would end the response, so skip those
}

static bool safeName(const char* n) {  // files live in the root folder: letters, digits . _ -   (blocks path tricks)
  size_t len = strlen(n);
  if (len == 0 || len > 63 || n[0] == '.') return false;
  for (size_t i = 0; i < len; i++) {
    char c = n[i];
    if (!(isalnum((unsigned char)c) || c == '.' || c == '_' || c == '-')) return false;
  }
  return true;
}

static bool isProtected(const char* n) {
  return strcmp(n, rfidlog + 1) == 0;  // current RFID log
}

// SSID is also used in file names, so only allow characters safeName() accepts
static bool validSsid(const String& s) {
  if (s.length() < 1 || s.length() > SSID_MAX) return false;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (!(isalnum((unsigned char)c) || c == '_' || c == '-')) return false;
  }
  return true;
}

// WPA2 passphrase: 8-63 printable ASCII characters
static bool validPass(const String& p) {
  if (p.length() < 8 || p.length() > 63) return false;
  for (size_t i = 0; i < p.length(); i++) {
    if (p[i] < 0x20 || p[i] > 0x7E) return false;
  }
  return true;
}

static int daysIn(int y, int m) {
  static const uint8_t d[] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
  if (m == 2 && ((y % 4 == 0 && y % 100 != 0) || y % 400 == 0)) return 29;
  return d[m - 1];
}

static void timeStr(char* b, size_t n) {
  DateTime t;
  if (!rtcInit || !rtcNow(t)) {
    snprintf(b, n, "RTC unavailable");
    return;
  }
  snprintf(b, n, "%04d-%02d-%02d %02d:%02d:%02d", t.year(), t.month(), t.day(), t.hour(), t.minute(), t.second());
}

static long secsLeft() {
  int32_t ms = (int32_t)(apDeadline - millis());
  return ms > 0 ? ms / 1000 : 0;
}

static void redirectHome(const char* code) {
  char loc[24];
  snprintf(loc, sizeof loc, "/?m=%s", code);
  server.sendHeader("Location", loc);
  server.send(303, "text/plain", "");
}

static const char* bannerFor(const char* code) {
  if (!strcmp(code, "time_ok")) return "Clock updated";
  if (!strcmp(code, "time_bad")) return "Check time format or try again";
  if (!strcmp(code, "sleep_ok")) return "Sleep updated";
  if (!strcmp(code, "sleep_bad")) return "Unable to adjust sleep";
  if (!strcmp(code, "mode_ok")) return "Mode updated";
  if (!strcmp(code, "mode_bad")) return "Mode NOT updated";
  if (!strcmp(code, "del_ok")) return "File deleted";
  if (!strcmp(code, "del_bad")) return "Cannot delete file";
  if (!strcmp(code, "del_prot")) return "Wrong Wi-Fi password: protected file NOT deleted";
  if (!strcmp(code, "extended")) return "Wi-Fi extended";
  if (!strcmp(code, "wifi_bad")) return "Wi-Fi NOT updated: check the name and password rules, and that both passwords match";
  if (!strcmp(code, "wifi_same")) return "Wi-Fi unchanged";
  return nullptr;
}

static const char PAGE_HEAD[] PROGMEM =
  "<!doctype html><html><head><meta charset=utf-8>"
  "<meta name=viewport content='width=device-width,initial-scale=1'><title>Nest Box Configuration</title>"
  "</head><body>";

static const char PAGE_CLOCK[] PROGMEM =
  "<h2>Set clock</h2><form method=POST action=/settime>"
  "<input id='dt' name='dt' size=21 placeholder='YYYY-MM-DD HH:mm:ss' required> "
  "<button>Set time</button> <button type=button onclick='useNow()'>Use phone time</button></form>";

static const char PAGE_MODE[] PROGMEM =
  "<h2>Set mode</h2><form action='/setmode' method='POST'>"
  "<label><b>Mode: </b>INCUBATION"
  "<input type='range' name='mode' min='0' max='1' value='%d' style='width: 30px;'>"
  " NESTLING</label><br>"
  "<button>Change mode</button></form>";

static const char PAGE_SLEEP[] PROGMEM =
  "<h3>Set sleep</h3><form method=POST action=/setsleep>"
  "<b>Sleep Time: </b><input type='number' id='startsleep' name='startsleep' min='0' max='23' step='0.5' size=21 value='%f' required> <br>"
  "<b>Wake Time: </b><input type='number' id='endsleep' name='endsleep' min='0' max='23' step='0.5' size=21 value='%f' required> "
  "<button>Set</button></form>"
  "<p class=s>Input time to sleep and wake. For example, if desired time to sleep is 7:30pm, you would input 19.5.</p>";

static const char PAGE_WIFI[] PROGMEM =
  "<h2>Change WiFi Credentials</h2><form method=POST action=/setwifi>"
  "<b>Box ID: </b><input name='ssid' value='%s' maxlength=16 pattern='[A-Za-z0-9_\\-]{1,32}' required><br>"
  "<b>Password: </b><input type='password' name='pass' minlength=8 maxlength=40 placeholder='blank = keep current'><br>"
  "<b>Confirm password: </b><input type='password' name='pass2' minlength=8 maxlength=40><br>"
  "<button>Save and restart</button></form>"
  "<p class=s>Name: 1-16 letters, digits, _ or -. It is also the Box ID and the start of the log file names, "
  "so new logs go into new files (old files stay listed). Password: 8-40 characters. "
  "The box restarts to apply the change.</p>";

static const char PAGE_FOOT[] PROGMEM =
  "<h2>Restart</h2><form method=POST action=/restart><button>Restart now</button></form>"
  "<script>"
  "function z(n){return String(n).padStart(2,'0')}"
  "function useNow(){var d=new Date();document.getElementById('dt').value="
  "d.getFullYear()+'-'+z(d.getMonth()+1)+'-'+z(d.getDate())+' '+z(d.getHours())+':'+z(d.getMinutes())+':'+z(d.getSeconds())}"
  "function tick(){fetch('/status').then(function(r){return r.text()}).then(function(t){"
  "var p=t.split('|');document.getElementById('clk').textContent=p[0];document.getElementById('left').textContent=p[1]})"
  ".catch(function(){document.getElementById('left').textContent='closed'})}"
  "setInterval(tick,1000);"
  "</script></body></html>";

void handleRoot() {
  drainTagQueue();
  char b[512], t[24];  // fits the file-row forms with two 63-character file names
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html", "");
  out(PAGE_HEAD);

  String m = server.arg("m");  // banner (bannerFor() was never called)
  const char* msg = bannerFor(m.c_str());
  if (msg) {
    snprintf(b, sizeof b, "<p><b>%s</b></p>", msg);
    out(b);
  }

  out("<h2>RFID Nest Box</h2><b>Box ID:</b> ");
  out(apssid);
  timeStr(t, sizeof t);
  snprintf(b, sizeof b, "<p>Clock: <b id=clk>%s</b><br>Wi-Fi closes in: <b id=left>%lds</b></p>", t, secsLeft());
  out(b);
  out("<form method=POST action=/extend><button>Keep Wi-Fi on (+90 s)</button></form>");

  if (tempInit) {
    float c = readTempC();
    if (isnan(c)) {
      out("<p>Temperature: read failed (sensor found at boot, no answer now)</p>");
    } else {
      snprintf(b, sizeof b, "<p>Temperature: %.2f &deg;C</p>", c);
      out(b);
    }
  } else {
    out("<p>Temperature: sensor not found at boot</p>");
  }
  char modeBuf[512];
  snprintf_P(modeBuf, sizeof(modeBuf), PAGE_MODE, nestlMode);
  out(modeBuf);

  out("<h2>Files</h2><table><tr><th>Name<th>Bytes<th></tr>");
  if (fsInit) {
    File root = LittleFS.open("/");
    for (File f = root.openNextFile(); f; f = root.openNextFile()) {
      const char* n = f.name();
      if (n[0] == '/') n++;
      if (!safeName(n)) continue;
      snprintf(b, sizeof b, "<tr><td><a href='/download?f=%s'>%s</a><td>%u<td>", n, n, (unsigned)f.size());
      out(b);
      if (isProtected(n)) {
        snprintf(b, sizeof b,
                 "<form method=POST action='/delete?f=%s' onsubmit=\"return confirm('Delete the RFID log %s? This cannot be undone.')\">"
                 "protected <input type=password name=pw placeholder='Wi-Fi password' size=12 required> "
                 "<button>Delete</button></form>",
                 n, n);
        out(b);
      } else {
        snprintf(b, sizeof b,
                 "<form method=POST action='/delete?f=%s' onsubmit=\"return confirm('Delete %s?')\">"
                 "<button>Delete</button></form>",
                 n, n);
        out(b);
      }
      out("</tr>");
    }
    root.close();
    snprintf(b, sizeof b, "</table><p class=s>Storage: %u of %u KB used.</p>",
             (unsigned)(LittleFS.usedBytes() / 1024), (unsigned)(LittleFS.totalBytes() / 1024));
    out(b);
  } else {
    out("<tr><td>LOG ERROR</td></tr>");
  }

  out(PAGE_CLOCK);
  char sleepBuf[512];
  snprintf_P(sleepBuf, sizeof(sleepBuf), PAGE_SLEEP, startSleep, endSleep);
  out(sleepBuf);
  char wifiBuf[768];
  snprintf_P(wifiBuf, sizeof(wifiBuf), PAGE_WIFI, apssid);
  out(wifiBuf);
  out(PAGE_FOOT);
  server.sendContent("");  // zero-length chunk ends the response
}

void handleStatus() {  // polled by the page once a second
  if (!rtcInit) {
    server.send(500, "text/plain", "RTC not initialized");
    return;
  }
  char t[24], b[48];
  timeStr(t, sizeof t);
  long s = secsLeft();
  if (s < 0) snprintf(b, sizeof b, "%s|no limit", t);
  else snprintf(b, sizeof b, "%s|%lds", t, s);
  server.send(200, "text/plain", b);
}

void handleDownload() {
  drainTagQueue();
  String name = server.arg("f");
  if (!safeName(name.c_str())) {
    server.send(400, "text/plain", "Bad file name");
    return;
  }
  File f = LittleFS.open("/" + name, "r");
  if (!f) {
    server.send(404, "text/plain", "Not found");
    return;
  }
  server.sendHeader("Content-Disposition", "attachment; filename=\"" + name + "\"");
  server.streamFile(f, name.endsWith(".csv") ? "text/csv" : "application/octet-stream");  // streamed, not buffered
  f.close();
}

void handleDelete() {
  String name = server.arg("f");
  const char* code = "del_bad";
  if (safeName(name.c_str())) {
    if (isProtected(name.c_str())) {
      if (server.arg("pw") != appassword) {
        code = "del_prot";
      } else if (LittleFS.exists("/" + name) && LittleFS.remove("/" + name)) {
        code = "del_ok";
        housekeepingWrite("RFID log deleted (Wi-Fi password confirmed)");  // a new log starts with the next tag event
      }
    } else if (LittleFS.exists("/" + name) && LittleFS.remove("/" + name)) {
      code = "del_ok";
    }
  }
  redirectHome(code);
}

void handleSetMode() {
  String m = server.arg("mode");
  bool tempMode = nestlMode;
  m.trim();
  bool ok = (m == "1" || m == "0");
  if (ok) {
    if (m == "1") tempMode = true;
    if (m == "0") tempMode = false;
    preferences.begin("settings", false);
    preferences.putBool("nestlMode", tempMode);
    preferences.end();
    nestlMode = tempMode;
    if (nestlMode) {
      housekeepingWrite("NESTLING");
    } else {
      housekeepingWrite("INCUBATION");
    }
  }
  redirectHome(ok ? "mode_ok" : "mode_bad");
}

void handleSetTime() {
  String v = server.arg("dt");
  v.trim();
  int Y, M, D, h, m, s;
  bool ok = rtcInit && sscanf(v.c_str(), "%d-%d-%d %d:%d:%d", &Y, &M, &D, &h, &m, &s) == 6
            && Y >= 2024 && Y <= 2099 && M >= 1 && M <= 12 && D >= 1 && D <= daysIn(Y, M)
            && h >= 0 && h < 24 && m >= 0 && m < 60 && s >= 0 && s < 60;
  if (ok && xSemaphoreTake(rtcMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    rtc.adjust(DateTime(Y, M, D, h, m, s));
    xSemaphoreGive(rtcMutex);
    housekeepingWrite(String("RTC set: ") + rtcRead());
  } else ok = false;
  redirectHome(ok ? "time_ok" : "time_bad");
}

void handleSetSleep() {
  String s = server.arg("startsleep");
  String e = server.arg("endsleep");
  s.trim();
  e.trim();

  bool ok = true;

  if (s.length() == 0 || e.length() == 0) ok = false;

  float tempStart = s.toFloat();
  float tempEnd = e.toFloat();

  if (tempStart < 0.0f || tempStart > 24.0f || tempEnd < 0.0f || tempEnd > 24.0f) ok = false;

  if (ok) {
    startSleep = tempStart;
    endSleep = tempEnd;
    preferences.begin("settings", false);
    preferences.putFloat("startSleep", startSleep);
    preferences.putFloat("endSleep", endSleep);
    preferences.end();
    housekeepingWrite("Updated sleep: Start " + String(startSleep) + ", End " + String(endSleep));
  }
  redirectHome(ok ? "sleep_ok" : "sleep_bad");
}

void handleSetWifi() {
  String s = server.arg("ssid");
  String p = server.arg("pass");
  String p2 = server.arg("pass2");
  s.trim();
  bool changePass = p.length() > 0;  // blank password field = keep the current one

  if (!validSsid(s) || (changePass && (!validPass(p) || p != p2))) {
    redirectHome("wifi_bad");
    return;
  }
  if (s == apssid && (!changePass || p == appassword)) {
    redirectHome("wifi_same");
    return;
  }

  preferences.begin("settings", false);
  preferences.putString("ssid", s);
  if (changePass) preferences.putString("pass", p);
  preferences.end();
  // Logged to the old housekeeping file; the password itself is never logged
  housekeepingWrite("Wi-Fi changed: name " + String(apssid) + " -> " + s + (changePass ? ", new password" : ""));

  char b[384];  // s is validated (letters, digits, _ -), safe to put in HTML
  snprintf(b, sizeof b,
           "<html><head><meta name=viewport content='width=device-width,initial-scale=1'></head><body>"
           "<p><b>Saved.</b> The box is restarting.</p>"
           "<p>Next time the Wi-Fi is opened (button or check tag), join <b>%s</b>%s.</p></body></html>",
           s.c_str(), changePass ? " with the new password" : "");
  server.send(200, "text/html", b);
  restartAt = millis() + 1500;
  if (restartAt == 0) restartAt = 1;
}

void handleExtend() {
  apDeadline = millis() + 90000UL;
  redirectHome("extended");
}

void handleRestart() {
  server.send(200, "text/html", "<html><body>Restarting</body></html>");
  restartAt = millis() + 1500;
  if (restartAt == 0) restartAt = 1;
}

void setup() {
  Serial.begin(9600);
  Wire.begin();
  sensors.begin();
  delay(1000);

  tagQueue = xQueueCreate(64, sizeof(TagEvent));
  rtcMutex = xSemaphoreCreateMutex();

  esp_task_wdt_config_t wdt_config = {
    .timeout_ms = 10000,  // 10 seconds
    .idle_core_mask = 0,  // don't watch idle tasks
    .trigger_panic = true
  };
  esp_task_wdt_reconfigure(&wdt_config);

  preferences.begin("settings", false);
  String savedSsid = preferences.getString("ssid", DEFAULT_SSID);
  String savedPass = preferences.getString("pass", DEFAULT_PASS);
  preferences.end();
  if (!validSsid(savedSsid)) savedSsid = DEFAULT_SSID;
  if (!validPass(savedPass)) savedPass = DEFAULT_PASS;
  strlcpy(apssid, savedSsid.c_str(), sizeof(apssid));
  strlcpy(appassword, savedPass.c_str(), sizeof(appassword));

  snprintf(housekeeping, sizeof(housekeeping), "/%s_house.csv", apssid);
  snprintf(temperature, sizeof(temperature), "/%s_temphum.csv", apssid);
  snprintf(rfidlog, sizeof(rfidlog), "/%s_rfidlog.csv", apssid);

  gpio_hold_dis(RFID_PIN);
  gpio_config_t io_conf = {
    .pin_bit_mask = (1ULL << RFID_PIN),
    .mode = GPIO_MODE_OUTPUT,
    .pull_up_en = GPIO_PULLUP_DISABLE,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .intr_type = GPIO_INTR_DISABLE
  };
  gpio_config(&io_conf);
  gpio_set_level(RFID_PIN, 0);
  Serial.print("GPIO2 level after gpio_set_level: ");
  Serial.println(digitalRead(RFID_PIN));
  delay(500);
  pinMode(RFID_RST, INPUT);

  fsInit = LittleFS.begin(true);
  if (!fsInit) {
    Serial.println("LittleFS mount failed");
    needReset = true;
  }

  if (fsInit) {
    File hkFile = LittleFS.open(housekeeping, FILE_APPEND);
    if (!hkFile) {
      Serial.println("Failed open housekeeping file at setup");
      needReset = true;
    } else {
      hkFile.close();
      hkInit = true;
    }
  }

  if (rtc.begin()) {
    rtcInit = true;
    DateTime fallbackTime = DateTime(F(__DATE__), F(__TIME__));
    if (rtc.now() < fallbackTime) {
      housekeepingWrite("Adjusted RTC to fallback time");
      rtc.adjust(fallbackTime);
    }
    rtc.disable32K();
    housekeepingWrite(String("RTC started - Time: ") + String(rtc.now().timestamp()));
  } else {
    housekeepingWrite("No RTC");
    needReset = true;
  }


  if (sensors.getAddress(tempAddr, 0)) {
    if (!sensors.isConnected(tempAddr)) {
      housekeepingWrite("Temperature NOT connected");
    } else {
      tempInit = true;
      housekeepingWrite(sensors.isParasitePowerMode() ? "Temperature initialized (PARASITE power: VDD pin not powered)"
                                                      : "Temperature initialized");
    }
  } else {
    housekeepingWrite("Error fetching temperature sensor address");
  }

  preferences.begin("settings", false);
  startSleep = preferences.getFloat("startSleep", DEFAULT_SLEEP_START);
  endSleep = preferences.getFloat("endSleep", DEFAULT_SLEEP_END);
  nestlMode = preferences.getBool("nestlMode", false);
  preferences.end();

  pinMode(RFID_PIN, OUTPUT);
  digitalWrite(RFID_PIN, LOW);

  delay(3000);  // Wait for RFID to boot up
  ssrfid.begin(9600, SERIAL_8N1, RX_PIN, TX_PIN);

  // Start the RFID reader task on core 0
  rfidRunning = true;
  xTaskCreatePinnedToCore(
    rfidTask,
    "RFID Task",
    8192,
    NULL,
    1,
    &rfidTaskHandle,
    0
  );

  if (nestlMode) {
    housekeepingWrite("NESTLING");
  } else {
    housekeepingWrite("INCUBATION");
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/download", HTTP_GET, handleDownload);
  server.on("/delete", HTTP_POST, handleDelete);
  server.on("/settime", HTTP_POST, handleSetTime);
  server.on("/setsleep", HTTP_POST, handleSetSleep);
  server.on("/setmode", HTTP_POST, handleSetMode);
  server.on("/setwifi", HTTP_POST, handleSetWifi);
  server.on("/extend", HTTP_POST, handleExtend);
  server.on("/restart", HTTP_POST, handleRestart);
  server.onNotFound([]() {
    server.send(404, "text/plain", "Not found");
  });

  delay(2000);
  checkSleep();
  pinMode(BTN_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BTN_PIN), handleButtonPress, FALLING);
  Serial.println("Setup complete");
}

void loop() {
  if (WiFi.getMode() == WIFI_OFF && serverActive) {
    WiFi.softAP(apssid, appassword);
    Serial.print("AP IP address: ");
    Serial.println(WiFi.softAPIP());
    server.begin();
    serverStartTime = millis();
    apDeadline = millis() + SERVER_WINDOW_MS;
    Serial.println("Server activated");
  }

  if (serverActive) {
    server.handleClient();
    if ((int32_t)(millis() - apDeadline) >= 0) {
      serverActive = false;
      if (WiFi.getMode() != WIFI_OFF) {
        server.stop();
        WiFi.softAPdisconnect(true);
        delay(500);
        WiFi.mode(WIFI_OFF);
        delay(500);
      }
      Serial.println("Server deactivated");
    }
  }

  drainTagQueue();
  if (restartAt && (int32_t)(millis() - restartAt) >= 0) {
    if (serverActive) {
      server.stop();
      WiFi.softAPdisconnect(true);
      delay(500);
      WiFi.mode(WIFI_OFF);
      delay(500);
    }
    delay(100);
    ESP.restart();
  }

  if (!serverActive) {
    if (millis() - lastCheck >= checkInterval && rtcInit) {
      checkSleep();
      lastCheck = millis();
      if (needReset) ESP.restart();
    }
  }
  delay(5);
}
