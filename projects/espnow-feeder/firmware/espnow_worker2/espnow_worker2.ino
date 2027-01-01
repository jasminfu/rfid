// Sends every detection
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <WebServer.h>
#if ESP_ARDUINO_VERSION_MAJOR >= 3
#include <esp_mac.h>
#endif
#include <LittleFS.h>
#include <esp_partition.h>
#include <Wire.h>
#include <RTClib.h>
#include <Preferences.h>
#include <sys/time.h>
#include <vector>
#include <algorithm>
#include "esp_task_wdt.h"
#include <esp_heap_caps.h>
#include <new>
#include <ESP32Servo.h>

// ======================= CONFIG =======================
#define MAX_FEEDERS 16  // feeders + perches (all rows of feeders.csv)
#define MAX_BIRDS 64
#define MAX_SCHED 8
#define CRIT_CORRECT 10  // correct visits needed ...
#define CRIT_WINDOW 12   // ... within the last N visits (must be <= 16)
#define ESPNOW_CHANNEL 1
#define MAX_RESEND 10  // events resent per request

// RAM and storage limits
#define MAX_EVENTS 2000                 // detections held in RAM for the trial logic (21 bytes each)
#define DETECTIONS_WARN_BYTES 100000UL  // warn when the detections file reaches this (~1,700 rows)
#define FS_WARN_PERCENT 80              // warn when the filesystem is this full
#define HEALTH_LOG_MS 86400000UL        // memory/storage check while awake: once a day

#define SERVO_INTERVAL_MS 10000

// Which servo this feeder has:
//   false = positional (MG90S): turns to an angle and holds it
//   true  = continuous rotation (FS90R): spins. A magnet and a hall sensor mark the open position
const bool CONTINUOUS_SERVO = false;

// Positional servo
#define SERVO_OPEN_DEG 180
#define SERVO_CLOSED_DEG 0

// Continuous servo. Pulse widths in microseconds: 1500 is stop, further from 1500 is faster,
// and the side of 1500 sets the direction. If the door runs the wrong way, swap OPEN and CLOSE.
#define CONT_OPEN_US 1700
#define CONT_CLOSE_US 1300
#define CONT_STOP_US 1500
#define CONT_OPEN_TIMEOUT_MS 3000  // give up if the magnet is not seen within this time
#define CONT_CLOSE_MS 800          // there is no magnet at "closed": run back this long. Set this by testing your door
#define HALL_AT_MAGNET LOW         // the A3144 pulls its output low at the magnet

// Wi-Fi maintenance window
#define AP_PASSWORD "12345678"
#define AP_WINDOW_MS 90000UL
#define MAX_UPLOAD_BYTES 16384  // birds.csv / feeders.csv size limit

// Peripherals: pins for the wl_carrier_2 board (XIAO ESP32-S3)
#define RX_PIN 44            // D7, from WL125 TX
#define TX_PIN 43            // D6, not wired to the WL125
#define RST_PIN GPIO_NUM_7   // D8, WL125 reset
#define RFID_PIN GPIO_NUM_8  // D9, connected to mosfet (low = WL125 on). Will set when sleeping.
#define I2C_SDA -1
#define I2C_SCL -1
#define SERVO_PIN GPIO_NUM_1  // D0. GPIO 2 (D1) is wired to the servo current sensor: do not use it as an output
#define HALL_PIN GPIO_NUM_4   // D3, hall sensor on SENSOR (continuous servo only)
#define BTN_PIN GPIO_NUM_0

// ======================= MESSAGES =====================
enum : uint8_t { MSG_VISIT = 1,
                 MSG_DIGEST = 2,
                 MSG_REQUEST = 3,
                 MSG_MODE = 4,
                 MSG_TIME = 5,
                 MSG_SLEEP = 6 };

typedef struct __attribute__((packed)) {
  uint8_t type;
  uint8_t tag[5];
  uint8_t feederIdx;
  uint16_t seq;
  uint32_t unixTime;
  uint32_t durationMs;
  uint32_t cfg;  // sender's csvHash
} VisitMsg;

typedef struct __attribute__((packed)) {
  uint8_t type;                  // MSG_DIGEST
  uint8_t feederIdx;             // sender
  uint32_t csvHash;              // hash of feeders.csv + birds.csv (detect mismatched files)
  uint16_t contig[MAX_FEEDERS];  // highest seq s.t. 1..seq all present, per origin feeder
} DigestMsg;

typedef struct __attribute__((packed)) {
  uint8_t type;      // MSG_REQUEST
  uint8_t origin;    // whose events I am missing
  uint16_t fromSeq;  // send me everything with seq > fromSeq
  uint32_t cfg;      // sender's csvHash
} RequestMsg;

typedef struct __attribute__((packed)) {
  uint8_t type;  // MSG_MODE
  char mode;     // A, O, C, T or R
} ModeMsg;

typedef struct __attribute__((packed)) {
  uint8_t type;  // MSG_TIME
  uint32_t unixTime;
} TimeMsg;

typedef struct __attribute__((packed)) {
  uint8_t type;       // MSG_SLEEP
  uint16_t startMin;  // minutes after midnight (0..1440)
  uint16_t endMin;
} SleepMsg;

// ======================= STATE ========================
struct Feeder {
  char id[8];
  uint8_t mac[6];
  bool perch;  // true = perch device: detects and syncs, but never feeds and never counts in trials
};
struct Bird {
  uint8_t tag[5];
  uint8_t sched[MAX_SCHED];
  uint8_t schedLen;
};
struct BirdState {
  uint8_t stage;
  uint16_t hist;
  uint16_t reversals;
  uint16_t visits;
};

Feeder feeders[MAX_FEEDERS];
uint8_t numFeeders = 0;
Bird birds[MAX_BIRDS];
uint8_t numBirds = 0;
int8_t myIdx = -1;
bool isPerch = false;  // this device's role, from feeders.csv (set in setup)
uint32_t csvHash = 0;

std::vector<VisitMsg> events;  // kept in time order, see evLess. Never grows past eventCap
size_t eventCap = 0;           // space reserved for events[] at boot: MAX_EVENTS, or less if RAM is short
bool eventsFull = false;       // events[] full: trial state frozen, own detections still saved and sent
uint32_t lastHealth = 0;
uint16_t contig[MAX_FEEDERS] = { 0 };
uint16_t lastSeq = 0;  // highest seq this device has ever issued; kept in Preferences so it survives a lost/deleted log

char HOUSE_FILE[40] = "/house.csv";
char DETECTIONS_FILE[40] = "/detections.csv";

RTC_DS3231 rtc;
bool rtcInit;  // an RTC chip was found. Never set this true without one: rtc.now() would crash
bool logInit;

// Sleep variables: startSleep must be greater than endSleep (assuming sleep starts at night and wake up time is the following morning)
uint32_t CHECK_INTERVAL_MS = 60000;
float startSleep;  //hour to sleep
const float DEFAULT_SLEEP_START = 19.5;
float endSleep;  //hour to wake
const float DEFAULT_SLEEP_END = 5.5;
float timeToWake;  //amount of time left sleeping until wake up time

// Feeder controls
char feedMode;
volatile bool feederOpen;
volatile uint32_t feederTimer;
Servo feederServo;

Preferences preferences;

const char* checkTags[] = {
  "4C001C92DD",
  "4C001C4A94",
  "002025020F",
  "011016DE1F"
};

// Wi-Fi window state
WebServer server(80);
uint8_t myMac[6] = { 0 };
bool apActive = false, apRescue = false, configChanged = false;
const char* rescueReason = "";  // shown on the rescue page
bool espnowPaused = false;      // true while the AP is open: no ESP-NOW transmissions

// Broadcast variables
char pendingMode = 0;  // 0 = no mode change requested
bool pendingModeBroadcast = false;
bool pendingTimeBroadcast = false;
volatile bool espnowStop = false;  // config pause: ESP-NOW fully quiet (tx and rx)
char modeBeforePause = 0;
bool pendingPause = false;
uint16_t pendingPauseSecs = 120;

uint32_t apDeadline = 0, restartAt = 0;
uint32_t lastDigest = 0, lastNetPrint = 0;
void sendDigest();
void addPeers();
uint32_t curEnterUnix = 0;
bool enterValid = false;

// RFID task -> loop() queue
struct RfidMsg {
  uint8_t kind;
  char tag[11];
  uint32_t durMs;
};  // kind 0=enter 1=exit
QueueHandle_t rfidQ;

// ESP-NOW rx callback -> loop() queue
struct RxItem {
  uint8_t mac[6];
  uint8_t len;
  uint8_t data[64];
};
QueueHandle_t rxQ;
volatile uint32_t sendOk = 0, sendFail = 0;

// ======================= HELPERS ======================
static int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

bool tagStrToBytes(const char* s, uint8_t* out) {
  for (int i = 0; i < 5; i++) {
    int h = hexVal(s[2 * i]), l = hexVal(s[2 * i + 1]);
    if (h < 0 || l < 0) return false;
    out[i] = (h << 4) | l;
  }
  return true;
}

void tagToStr(const uint8_t* t, char* out /*11*/) {
  for (int i = 0; i < 5; i++) sprintf(out + 2 * i, "%02X", t[i]);
}

String fmtTime(uint32_t unixT) {  // unix -> "YYYY-MM-DD HH:MM:SS"
  DateTime dt(unixT);
  char b[20];
  snprintf(b, sizeof b, "%04d-%02d-%02d %02d:%02d:%02d",
           dt.year(), dt.month(), dt.day(), dt.hour(), dt.minute(), dt.second());
  return String(b);
}

// ======================= CLOCK ========================
// The one place the time is read and set. With an RTC chip: the RTC. Without one: the ESP32
// system clock, set by a time message (gateway or worker) or the web page. The system clock
// keeps running through deep sleep and restarts, but not through a power loss.
// Times are local time in unix seconds, the same form the RTC keeps. The system clock
// holds that same form, so no time zone is set here.
const uint32_t MIN_VALID_UNIX = 1704067200UL;  // 2024-01-01; an unset system clock starts in 1970

uint32_t nowUnix() {  // 0 = no clock yet
  if (rtcInit) return rtc.now().unixtime();
  time_t t = time(nullptr);
  return t >= (time_t)MIN_VALID_UNIX ? (uint32_t)t : 0;
}

void setClock(const DateTime& dt) {
  if (rtcInit) {
    rtc.adjust(dt);
    return;
  }
  bool first = nowUnix() == 0;
  struct timeval tv = { (time_t)dt.unixtime(), 0 };
  settimeofday(&tv, nullptr);
  if (first) Serial.println("No RTC: system clock is now set");
}

int findFeeder(const char* id) {
  for (int i = 0; i < numFeeders; i++)
    if (strcmp(feeders[i].id, id) == 0) return i;
  return -1;
}

int findFeederByMac(const uint8_t* mac) {
  for (int i = 0; i < numFeeders; i++)
    if (memcmp(feeders[i].mac, mac, 6) == 0) return i;
  return -1;
}

int birdIndex(const uint8_t* tag) {
  for (int i = 0; i < numBirds; i++)
    if (memcmp(birds[i].tag, tag, 5) == 0) return i;
  return -1;
}

const char* fid(uint8_t idx) {
  return idx < numFeeders ? feeders[idx].id : "??";
}

bool isPerchIdx(uint8_t idx) {
  return idx < numFeeders && feeders[idx].perch;
}

// ======================= CSV LOADING ==================
static bool nextLine(File& f, String& line) {
  while (f.available()) {
    line = f.readStringUntil('\n');
    line.trim();
    if (line.length() && line[0] != '#') return true;
  }
  return false;
}

static uint32_t fnvFile(const char* path, uint32_t h) {
  File f = LittleFS.open(path, "r");
  if (!f) return h;
  while (f.available()) {
    h ^= (uint8_t)f.read();
    h *= 16777619u;
  }
  return h;
}

void houseWrite(const String& description) {
  if (logInit) {
    bool isNew = !LittleFS.exists(HOUSE_FILE);
    File f = LittleFS.open(HOUSE_FILE, "a");
    if (!f) return;
    if (isNew) f.println("datetime,feeder,description");
    uint32_t nowT = nowUnix();
    String when = nowT ? fmtTime(nowT) : String("no clock");
    f.println(when + "," + fid(myIdx) + "," + description);  // myIdx may still be -1 during boot
    f.close();
  }
  Serial.println(description);
}

bool loadFeeders() {
  if (logInit) {
    File f = LittleFS.open("/feeders.csv", "r");
    if (!f) {
      Serial.println("ERROR: /feeders.csv missing");
      return false;
    }
    String line;
    while (nextLine(f, line)) {
      if (line.startsWith("feeder_id")) continue;
      int c = line.indexOf(',');
      if (c < 0 || numFeeders >= MAX_FEEDERS) continue;
      // Columns: feeder_id,mac[,type]   type = feeder | perch (missing -> feeder)
      String id = line.substring(0, c), mac = line.substring(c + 1), type = "";
      int c2 = mac.indexOf(',');
      if (c2 >= 0) {
        type = mac.substring(c2 + 1);
        mac = mac.substring(0, c2);
        int c3 = type.indexOf(',');
        if (c3 >= 0) type = type.substring(0, c3);  // ignore any extra columns
      }
      id.trim();
      mac.trim();
      type.trim();
      type.toLowerCase();
      unsigned m[6];
      if (sscanf(mac.c_str(), "%x:%x:%x:%x:%x:%x", &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6) {
        houseWrite("Bad MAC for " + id);
        continue;
      }
      bool perch = (type == "perch");
      strncpy(feeders[numFeeders].id, id.c_str(), 7);
      feeders[numFeeders].id[7] = 0;
      for (int i = 0; i < 6; i++) feeders[numFeeders].mac[i] = m[i];
      feeders[numFeeders].perch = perch;
      numFeeders++;
    }
    f.close();
    return numFeeders > 0;
  }
  return false;
}

bool loadBirds() {
  if (logInit) {
    File f = LittleFS.open("/birds.csv", "r");
    if (!f) {
      houseWrite("ERROR: /birds.csv missing");
      return false;
    }
    String line;
    while (nextLine(f, line)) {
      if (line.startsWith("tag")) continue;
      int c = line.indexOf(',');
      if (c < 0 || numBirds >= MAX_BIRDS) continue;
      String tag = line.substring(0, c);
      tag.trim();
      String sched = line.substring(c + 1);
      int c2 = sched.indexOf(',');
      if (c2 >= 0) sched = sched.substring(0, c2);
      Bird b = {};
      if (tag.length() != 10 || !tagStrToBytes(tag.c_str(), b.tag)) {
        houseWrite("Bad tag " + tag);
        continue;
      }
      int start = 0;
      while (start <= (int)sched.length()) {
        int g = sched.indexOf('>', start);
        String tok = (g < 0) ? sched.substring(start) : sched.substring(start, g);
        tok.trim();
        int fi = findFeeder(tok.c_str());
        if (fi < 0) houseWrite("Unknown feeder " + tok + " for " + tag);
        else if (feeders[fi].perch) houseWrite("Perch " + tok + " cannot be in a schedule (" + tag + "): skipped");
        else if (b.schedLen < MAX_SCHED) b.sched[b.schedLen++] = fi;
        if (g < 0) break;
        start = g + 1;
      }
      if (b.schedLen == 0) continue;
      birds[numBirds++] = b;
    }
    f.close();
    return numBirds > 0;
  }
  return false;
}

// ======================= EVENT LOG ====================
bool hasEvent(uint8_t f, uint16_t seq) {
  for (auto& e : events)
    if (e.feederIdx == f && e.seq == seq) return true;
  return false;
}

void appendLog(const VisitMsg& m) {
  if (logInit) {
    bool isNew = !LittleFS.exists(DETECTIONS_FILE);
    File f = LittleFS.open(DETECTIONS_FILE, FILE_APPEND);
    if (!f) return;
    if (isNew) f.println("unix_time,datetime,feeder,tag,duration_ms,seq");
    char t[11];
    tagToStr(m.tag, t);
    f.printf("%lu,%s,%s,%s,%lu,%u\n", (unsigned long)m.unixTime, fmtTime(m.unixTime).c_str(),
             fid(m.feederIdx), t, (unsigned long)m.durationMs, m.seq);
    f.close();
  }
}

// Own sequence counter. Stored with the csvHash it belongs to: a new config starts again at 1
// (every device archives its log on a config change), the same config never reuses a number.
void saveLastSeq() {
  preferences.begin("settings", false);
  preferences.putUShort("lastSeq", lastSeq);
  preferences.putUInt("seqCfg", csvHash);
  preferences.end();
}

void initLastSeq() {  // call after loadEvents()
  preferences.begin("settings", true);
  uint16_t stored = preferences.getUShort("lastSeq", 0);
  uint32_t cfg = preferences.getUInt("seqCfg", 0);
  preferences.end();
  if (cfg != csvHash) stored = 0;
  uint16_t fromLog = 0;
  for (auto& e : events)
    if (e.feederIdx == myIdx && e.seq > fromLog) fromLog = e.seq;
  lastSeq = max(stored, fromLog);
  if (lastSeq != stored || cfg != csvHash) saveLastSeq();
  Serial.printf("Last own seq: %u (stored %u, log %u)\n", lastSeq, stored, fromLog);
}

static bool evLess(const VisitMsg& a, const VisitMsg& b) {
  if (a.unixTime != b.unixTime) return a.unixTime < b.unixTime;
  if (a.feederIdx != b.feederIdx) return a.feederIdx < b.feederIdx;
  return a.seq < b.seq;
}

// Reserve all of events[] once, at boot. After that it never reallocates, so a short or
// fragmented heap can no longer throw std::bad_alloc. (That exception reboots the board,
// and reloading the log at boot hits it again: a reset loop.)
void reserveEvents() {
  for (size_t n = MAX_EVENTS; n >= 100; n /= 2) {
    try {
      events.reserve(n);
      eventCap = n;
      break;
    } catch (const std::bad_alloc&) {
    }
  }
  if (eventCap < MAX_EVENTS) {
    char b[96];
    snprintf(b, sizeof b, "WARNING: RAM short; room for only %u of %u events", (unsigned)eventCap, (unsigned)MAX_EVENTS);
    houseWrite(b);
  }
}

// returns false if duplicate/invalid/not kept.
// local = detected by this device: when events[] is full it is still written to the detections
// file and sent to the others (so it is never lost) but it no longer counts in the trial logic.
bool addEvent(const VisitMsg& m, bool persist, bool local) {
  if (m.feederIdx >= numFeeders || m.seq == 0) return false;
  if (hasEvent(m.feederIdx, m.seq)) return false;
  if (events.size() < eventCap) {
    events.insert(std::upper_bound(events.begin(), events.end(), m, evLess), m);  // within capacity: no allocation
    while (hasEvent(m.feederIdx, contig[m.feederIdx] + 1)) contig[m.feederIdx]++;
  } else {
    if (!eventsFull) {
      eventsFull = true;
      houseWrite("WARNING: event memory full; trial logic frozen. Change config to start a new log");
    }
    if (!local) return false;  // another device's event: its owner still has it
  }
  if (persist) {
    appendLog(m);
    // Also covers a peer handing back one of my own old events that I no longer hold.
    if (m.feederIdx == myIdx && m.seq > lastSeq) {
      lastSeq = m.seq;
      saveLastSeq();
    }
  }
  return true;
}

void loadEvents() {
  if (logInit) {
    File f = LittleFS.open(DETECTIONS_FILE, "r");
    if (!f) return;
    String line;
    while (nextLine(f, line)) {
      if (line.startsWith("unix_time")) continue;
      String col[6];
      int n = 0, start = 0;
      while (n < 6) {
        int c = line.indexOf(',', start);
        if (c < 0) {
          col[n++] = line.substring(start);
          break;
        }
        col[n++] = line.substring(start, c);
        start = c + 1;
      }
      if (n < 6) continue;
      VisitMsg m = {};
      m.type = MSG_VISIT;
      m.unixTime = strtoul(col[0].c_str(), NULL, 10);
      int fi = findFeeder(col[2].c_str());
      if (fi < 0 || col[3].length() != 10 || !tagStrToBytes(col[3].c_str(), m.tag)) continue;
      m.feederIdx = fi;
      m.durationMs = strtoul(col[4].c_str(), NULL, 10);
      m.seq = (uint16_t)col[5].toInt();
      m.cfg = csvHash;
      addEvent(m, false, false);  // rebuilds events[] and contig[]
    }
    f.close();
    Serial.printf("Loaded %u events from %s\n", (unsigned)events.size(), DETECTIONS_FILE);
  } else {
    Serial.println("Unable to load events");
  }
}

// Memory and storage report, written to the house file.
void logHealth(const char* when) {
  char b[200];
  snprintf(b, sizeof b, "Memory (%s): free %u; largest block %u; lowest free %u; PSRAM free %u; events %u of %u",
           when, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL), (unsigned)ESP.getFreePsram(),
           (unsigned)events.size(), (unsigned)eventCap);
  houseWrite(b);
  if (!logInit) return;
  size_t det = 0;
  File f = LittleFS.open(DETECTIONS_FILE, "r");
  if (f) {
    det = f.size();
    f.close();
  }
  size_t used = LittleFS.usedBytes(), total = LittleFS.totalBytes();
  unsigned pct = total ? (unsigned)((uint64_t)used * 100 / total) : 0;
  if (det >= DETECTIONS_WARN_BYTES) {
    snprintf(b, sizeof b, "WARNING: %s is %u bytes (recommended max %lu). Download it and change config to start a new log",
             DETECTIONS_FILE + 1, (unsigned)det, (unsigned long)DETECTIONS_WARN_BYTES);
    houseWrite(b);
  }
  if (eventCap && events.size() * 10 >= eventCap * 9) {
    snprintf(b, sizeof b, "WARNING: event memory %u of %u used", (unsigned)events.size(), (unsigned)eventCap);
    houseWrite(b);
  }
  if (pct >= FS_WARN_PERCENT) {
    snprintf(b, sizeof b, "WARNING: storage %u%% full (%u of %u KB). Download and delete old tl*.csv archives",
             pct, (unsigned)(used / 1024), (unsigned)(total / 1024));
    houseWrite(b);
  }
}

// ======================= TRIAL LOGIC ==================
// Deterministic replay: identical event sets => identical state on every feeder.
// Perch detections are stored and synced like any other event, but never count here.
// events[] is already in time order, so no copy or sort (and no memory allocation) is needed.
BirdState replay(int bi) {
  BirdState s = {};
  const uint16_t mask = (1u << CRIT_WINDOW) - 1;
  const Bird& b = birds[bi];
  for (auto& e : events) {
    if (isPerchIdx(e.feederIdx) || memcmp(e.tag, b.tag, 5) != 0) continue;
    s.visits++;
    uint8_t correct = b.sched[s.stage];
    if (e.feederIdx == correct) {
      s.hist = ((s.hist << 1) | 1) & mask;
      if (__builtin_popcount(s.hist) >= CRIT_CORRECT && b.schedLen > 1) {
        s.stage = (s.stage + 1) % b.schedLen;  // reversal: next feeder in schedule
        s.hist = 0;
        s.reversals++;
      }
    } else {
      s.hist = (s.hist << 1) & mask;
    }
  }
  return s;
}

// ---- Moving the door. CONTINUOUS_SERVO (at the top) picks how.
// Continuous: open = run until the hall sensor sees the magnet. Closed has no magnet, so
// close = run back for CONT_CLOSE_MS. The servo gets no signal while it rests, so it cannot creep.
bool doorAtMagnet() {
  return digitalRead(HALL_PIN) == HALL_AT_MAGNET;
}

void doorRun(int pulseUs) {
  feederServo.attach(SERVO_PIN);
  feederServo.writeMicroseconds(pulseUs);
}

void doorStop() {
  feederServo.writeMicroseconds(CONT_STOP_US);
  delay(20);  // one servo frame, so the stop is received
  feederServo.detach();
}

void doorMoveOpen() {
  if (!CONTINUOUS_SERVO) {
    feederServo.write(SERVO_OPEN_DEG);
    return;
  }
  static bool missed = false;  // so a stuck door is logged once, not at every visit
  uint32_t t0 = millis();
  if (!doorAtMagnet()) {
    doorRun(CONT_OPEN_US);
    while (!doorAtMagnet() && millis() - t0 < CONT_OPEN_TIMEOUT_MS) delay(1);
    doorStop();
  }
  bool ok = doorAtMagnet();
  if (!ok && !missed) houseWrite("Door did not reach the open magnet (jammed, or sensor/magnet problem)");
  if (ok && missed) houseWrite("Door reaches the open magnet again");
  missed = !ok;
}

void doorMoveClosed() {
  if (CONTINUOUS_SERVO) {
    doorRun(CONT_CLOSE_US);
    delay(CONT_CLOSE_MS);
    doorStop();
    return;
  }
  int step = SERVO_CLOSED_DEG < SERVO_OPEN_DEG ? -1 : 1;
  for (int pos = SERVO_OPEN_DEG; pos != SERVO_CLOSED_DEG + step; pos += step) {  // slowly, so the door does not slam
    feederServo.write(pos);
    delay(10);
  }
}

void openFeeder() {
  if (isPerch) return;  // perches have no servo
  if (apActive) {
    Serial.println("AP Active - Servo disabled");
    return;
  }
  if (!feederOpen) {
    Serial.println("   >>> OPEN <<<");
    doorMoveOpen();
    feederOpen = true;
    feederTimer = millis();
  }
}

void closeFeeder() {
  if (isPerch) return;  // perches have no servo
  if (apActive) {
    Serial.println("AP Active - Servo disabled");
    return;
  }
  if (feederOpen) {
    Serial.println("   >>> CLOSE <<<");
    doorMoveClosed();
    feederOpen = false;
    feederTimer = millis();
  }
}

void doorBegin() {
  if (!CONTINUOUS_SERVO) {
    feederServo.attach(SERVO_PIN);
    return;
  }
  pinMode(HALL_PIN, INPUT_PULLUP);
  feederOpen = false;
  openFeeder();  // find the magnet, so the door's position is known; loop() then closes it if the mode rests closed
}

void printEvent(const VisitMsg& m, const char* src) {
  char t[11];
  tagToStr(m.tag, t);
  Serial.printf("[%s] %s | %s | tag %s | %.1f s | seq %u\n",
                src, fmtTime(m.unixTime).c_str(), fid(m.feederIdx), t, m.durationMs / 1000.0, m.seq);
}

void sendToAll(const void* data, size_t len) {
  if (espnowPaused || espnowStop) return;
  for (int i = 0; i < numFeeders; i++)
    if (i != myIdx) esp_now_send(feeders[i].mac, (const uint8_t*)data, len);
}

void sendTo(uint8_t idx, const void* data, size_t len) {
  if (espnowPaused || espnowStop) return;
  esp_now_send(feeders[idx].mac, (const uint8_t*)data, len);
}

void handleVisit(const VisitMsg& m, bool local) {
  int bi = isPerchIdx(m.feederIdx) ? -1 : birdIndex(m.tag);  // perch events can't change trial state
  BirdState before = {};
  if (bi >= 0) before = replay(bi);
  if (!addEvent(m, true, local)) return;  // duplicate, invalid or not kept
  printEvent(m, local ? "LOCAL " : "REMOTE");
  if (bi >= 0) {
    BirdState after = replay(bi);
    if (after.reversals != before.reversals) {
      char buf[128];
      snprintf(buf, sizeof(buf), "*** CRITERION reached (reversal #%u). Correct feeder is now %s",
               after.reversals, fid(birds[bi].sched[after.stage]));
      String criterionMsg = buf;
      houseWrite(criterionMsg);
    }
  }
  if (local) sendToAll(&m, sizeof m);
}

void applyMode(char m, const char* src) {
  if (isPerch) return;  // perches have no feed mode
  preferences.begin("settings", false);
  preferences.putChar("feedMode", m);
  preferences.end();
  feedMode = m;
  CHECK_INTERVAL_MS = (m == 'A' || m == 'O' || m == 'C') ? 1800000 : 60000;
  houseWrite(String("Mode -> ") + m + " (" + src + ")");
  if (m == 'A') openFeeder();  // no-op while AP is open
}

void broadcastMode(char m) {
  ModeMsg mm = { MSG_MODE, m };
  for (int rep = 0; rep < 3; rep++) {
    sendToAll(&mm, sizeof mm);
    delay(30);
  }
  houseWrite(String("Broadcast mode ") + m + " to all feeders");
}

void broadcastTime() {
  uint32_t unixTime = nowUnix();
  if (unixTime) {
    TimeMsg tm = { MSG_TIME, unixTime };
    for (int rep = 0; rep < 3; rep++) {
      sendToAll(&tm, sizeof tm);
      delay(30);
    }
    houseWrite("Broadcasted time -> " + fmtTime(unixTime));
  }
}

// ======================= WI-FI MAINTENANCE WINDOW =====
// Opened by scanning a check tag
// The built-in WebServer is serviced from loop(): the same task that performs every LittleFS
// write and every RTC (I2C) access, so a web request can never overlap with them.
// Pages are streamed in small chunks from char buffers (no large String objects).
// While the window is open: ESP-NOW only RECEIVES (sending is suppressed, see espnowPaused)
// and the servo is disabled (see feedBird). Anything we did not send is healed by the
// digest/resend sync as soon as the window closes.

static void out(const char* s) {
  size_t n = strlen(s);
  if (n) server.sendContent_P(s, n);  // an empty chunk would end the response, so skip those
}

static bool safeName(const char* n) {  // flat filesystem: letters, digits . _ -   (blocks path tricks)
  size_t len = strlen(n);
  if (len == 0 || len > 31 || n[0] == '.') return false;
  for (size_t i = 0; i < len; i++) {
    char c = n[i];
    if (!(isalnum((unsigned char)c) || c == '.' || c == '_' || c == '-')) return false;
  }
  return true;
}

static bool isProtected(const char* n) {  // n has no leading slash
  return strcmp(n, DETECTIONS_FILE + 1) == 0;
}

static int daysIn(int y, int m) {
  static const uint8_t d[] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
  if (m == 2 && ((y % 4 == 0 && y % 100 != 0) || y % 400 == 0)) return 29;
  return d[m - 1];
}

static void timeStr(char* b, size_t n) {
  uint32_t t = nowUnix();
  snprintf(b, n, "%s", t ? fmtTime(t).c_str() : "no clock");
}

static long secsLeft() {  // -1 = no limit (rescue mode)
  if (apRescue) return -1;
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
  if (!strcmp(code, "time_bad")) return "Use YYYY-MM-DD HH:mm:ss";
  if (!strcmp(code, "sleep_ok")) return "Sleep updated";
  if (!strcmp(code, "sleep_bad")) return "Unable to adjust sleep";
  if (!strcmp(code, "mode_ok")) return "Mode updated: Applies when Wi-Fi closes";
  if (!strcmp(code, "mode_bad")) return "Mode NOT updated";
  if (!strcmp(code, "del_ok")) return "File deleted";
  if (!strcmp(code, "del_bad")) return "Cannot delete file";
  if (!strcmp(code, "del_prot")) return "File is protected";
  if (!strcmp(code, "up_ok")) return "Uploaded - Need to close window or restart device";
  if (!strcmp(code, "up_bad")) return "Upload failed, or the file was empty or too large";
  if (!strcmp(code, "extended")) return "Wi-Fi extended";
  if (!strcmp(code, "bc_ok")) return "Mode will be sent when Wi-Fi closes";
  return nullptr;
}

static const char PAGE_HEAD[] PROGMEM =
  "<!doctype html><html><head><meta charset=utf-8>"
  "<meta name=viewport content='width=device-width,initial-scale=1'><title>Feeder Settings</title>"
  "</head><body>";

static const char PAGE_CLOCK[] PROGMEM =
  "<h2>Set clock</h2><form method=POST action=/settime>"
  "<input id='dt' name='dt' size=21 placeholder='YYYY-MM-DD HH:mm:ss' required> "
  "<button>Set</button> <button type=button onclick='useNow()'>Use phone time</button></form>"
  "<p class=s>Changing the clock changes how events from different feeders are ordered. "
  "Set every feeder within a few seconds of each other.</p>";

static const char PAGE_SLEEP[] PROGMEM =
  "<h3>Set sleep</h3><form method=POST action=/setsleep>"
  "<b>Sleep Time: </b><input type='number' id='startsleep' name='startsleep' min='0' max='23' step='0.5' size=21 value='%f' required> <br>"
  "<b>Wake Time: </b><input type='number' id='endsleep' name='endsleep' min='0' max='23' step='0.5' size=21 value='%f' required> "
  "<button>Set</button></form>"
  "<p class=s>Input time to sleep and wake. For example, if desired time to sleep is 7:30pm, you would input 19.5.</p>";

static const char PAGE_MODE[] PROGMEM =
  "<h2>Set mode</h2>"
  "<p><b>Current Mode: </b>%c</p>"
  "%s"
  "<form method=POST action=/setmode>"
  "<select name='mode' id='mode'>"
  "<option value='' disabled selected hidden>Choose an option</option>"
  "<option value='A'>A - ALL: Feed everyone</option>"
  "<option value='O'>O - OPEN: Feed tagged birds</option>"
  "<option value='C'>C - CLOSE: Do NOT feed tagged birds</option>"
  "<option value='T'>T - TARGET: Feed tag matches</option>"
  "<option value='R'>R - RESTRICT: Do NOT feed tag matches</option>"
  "</select>"
  "<button>Set</button></form><br>";

static const char PAGE_BCAST[] PROGMEM =
  "<form method=POST action=/broadcastmode "
  "onsubmit=\"return confirm('Set ALL feeders to the current mode?')\">"
  "<button>Apply current mode to all feeders</button></form>"
  "<p class=s>Feeders that are unconfigured, asleep or out of range will not receive this. If you reuploaded feeders.csv, restart device, then broadcast.</p>";

static const char PAGE_UPLOAD[] PROGMEM =
  "<h2>Upload config</h2>"
  "<form method=POST action=/upload_birds enctype='multipart/form-data'>"
  "<input type=file name=f accept='.csv,.txt' required> <button>Upload as birds.csv</button></form><br>"
  "<form method=POST action=/upload_feeders enctype='multipart/form-data'>"
  "<input type=file name=f accept='.csv,.txt' required> <button>Upload as feeders.csv</button></form>"
  "<p class=s>Every feeder must use identical files.</p>";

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
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);  // chunked: nothing is assembled in RAM
  server.send(200, "text/html", "");
  out(PAGE_HEAD);

  char b[320], t[24], left[16];
  snprintf(b, sizeof b, "<h1>%s %s</h1>", isPerch ? "Perch" : "Feeder",
           myIdx >= 0 ? feeders[myIdx].id : "(not configured)");
  out(b);

  const char* msg = bannerFor(server.arg("m").c_str());
  if (msg) {
    snprintf(b, sizeof b, "<div class=b>%s</div>", msg);
    out(b);
  }
  if (apRescue) {
    snprintf(b, sizeof b, "<div class=b>RESCUE MODE: %s "
                          "Upload the missing/corrected file(s), then press Restart now.</div>",
             rescueReason);
    out(b);
  }
  if (configChanged) out("<div class=b>Config files changed: a restart is pending (automatic when this window closes).</div>");

  timeStr(t, sizeof t);
  long s = secsLeft();
  if (s < 0) snprintf(left, sizeof left, "no limit");
  else snprintf(left, sizeof left, "%lds", s);
  snprintf(b, sizeof b,
           "<p>Clock: <b id=clk>%s</b><br>Wi-Fi closes in: <b id=left>%s</b><br>"
           "<span class=s>MAC (station): %02X:%02X:%02X:%02X:%02X:%02X</span></p>",
           t, left, myMac[0], myMac[1], myMac[2], myMac[3], myMac[4], myMac[5]);
  out(b);
  if (!apRescue) out("<form method=POST action=/extend><button>Keep Wi-Fi on (+90 s)</button></form>");

  out("<h2>Files</h2><table><tr><th>Name<th>Bytes<th></tr>");
  if (logInit) {
    File root = LittleFS.open("/");
    for (File f = root.openNextFile(); f; f = root.openNextFile()) {
      const char* n = f.name();
      if (n[0] == '/') n++;
      if (!safeName(n)) continue;
      snprintf(b, sizeof b, "<tr><td><a href='/download?f=%s'>%s</a><td>%u<td>", n, n, (unsigned)f.size());
      out(b);
      if (isProtected(n)) {
        out("protected");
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
  out("<p class=s>The detections file cannot be deleted here: if one feeder cleared its log, the others would "
      "send every event back, and new visits could reuse old sequence numbers.</p>");

  if (isPerch) {
    out("<h2>Mode</h2><p class=s>This device is a perch: it records detections and shares them with "
        "the feeders, but never feeds and does not use a feed mode.</p>");
  } else {
    char pendBuf[96] = "";
    if (pendingMode && pendingMode != feedMode) {
      snprintf(pendBuf, sizeof pendBuf,
               "<p><b>Pending Mode: </b>%c</p>",
               pendingMode);
    }
    char modeBuf[768];
    snprintf_P(modeBuf, sizeof(modeBuf), PAGE_MODE, feedMode, pendBuf);
    out(modeBuf);
    if (pendingMode || pendingModeBroadcast) {
      snprintf(b, sizeof b, "<p class=s>Pending: %s%s</p>",
               pendingMode ? "mode change applies when Wi-Fi closes. " : "",
               pendingModeBroadcast ? "Current mode will be sent to all feeders." : "");
      out(b);
    }
    out(PAGE_BCAST);
  }
  out(PAGE_CLOCK);
  char sleepBuf[512];
  snprintf_P(sleepBuf, sizeof(sleepBuf), PAGE_SLEEP, startSleep, endSleep);
  out(sleepBuf);
  out(PAGE_UPLOAD);
  out(PAGE_FOOT);
  server.sendContent("");  // zero-length chunk ends the response
}

void handleStatus() {  // polled by the page once a second
  char t[24], b[48];
  timeStr(t, sizeof t);
  long s = secsLeft();
  if (s < 0) snprintf(b, sizeof b, "%s|no limit", t);
  else snprintf(b, sizeof b, "%s|%lds", t, s);
  server.send(200, "text/plain", b);
}

void handleDownload() {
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
      code = "del_prot";
    } else if (LittleFS.exists("/" + name) && LittleFS.remove("/" + name)) {
      code = "del_ok";
      if (name == "birds.csv" || name == "feeders.csv") configChanged = true;
    }
  }
  redirectHome(code);
}

void handleSetMode() {
  String v = server.arg("mode");
  bool ok = !isPerch && (v == "A" || v == "O" || v == "T" || v == "R" || v == "C");
  if (ok) pendingMode = v.charAt(0);
  redirectHome(ok ? "mode_ok" : "mode_bad");
}

void handleBroadcastMode() {
  if (isPerch) {
    redirectHome("mode_bad");
    return;
  }
  pendingModeBroadcast = true;
  redirectHome("bc_ok");
}

void handleSetTime() {
  String v = server.arg("dt");
  v.trim();
  int Y, M, D, h, m, s;
  bool ok = sscanf(v.c_str(), "%d-%d-%d %d:%d:%d", &Y, &M, &D, &h, &m, &s) == 6
            && Y >= 2024 && Y <= 2099 && M >= 1 && M <= 12 && D >= 1 && D <= daysIn(Y, M)
            && h >= 0 && h < 24 && m >= 0 && m < 60 && s >= 0 && s < 60;
  if (ok) {
    setClock(DateTime(Y, M, D, h, m, s));  // same task as every other RTC access
    char t[24];
    timeStr(t, sizeof t);
    Serial.printf("[AP] Clock set to %s\n", t);
    pendingTimeBroadcast = true;
  }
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
    houseWrite("Updated sleep: Start " + String(startSleep) + ", End " + String(endSleep));
  }
  redirectHome(ok ? "sleep_ok" : "sleep_bad");
}

// ---- config upload: write to a temp file, then rename, so an aborted upload never leaves a broken file
#define UP_TMP "/upload.tmp"
static File upFile;
static bool upOk = false;
static size_t upSize = 0;

void handleUploadData() {
  if (logInit) {
    HTTPUpload& up = server.upload();
    if (up.status == UPLOAD_FILE_START) {
      upOk = false;
      upSize = 0;
      if (LittleFS.exists(UP_TMP)) LittleFS.remove(UP_TMP);
      upFile = LittleFS.open(UP_TMP, "w");
      upOk = (bool)upFile;
    } else if (up.status == UPLOAD_FILE_WRITE) {
      if (upOk) {
        upSize += up.currentSize;
        if (upSize > MAX_UPLOAD_BYTES || upFile.write(up.buf, up.currentSize) != up.currentSize) upOk = false;
      }
    } else if (up.status == UPLOAD_FILE_END) {
      if (upFile) upFile.close();
    } else if (up.status == UPLOAD_FILE_ABORTED) {
      upOk = false;
      if (upFile) upFile.close();
      LittleFS.remove(UP_TMP);
    }
  }
}

void handleUploadDone() {
  const char* target = (server.uri() == "/upload_birds") ? "/birds.csv" : "/feeders.csv";
  bool ok = upOk && upSize > 0;
  if (ok) {
    if (LittleFS.exists(target)) LittleFS.remove(target);
    ok = LittleFS.rename(UP_TMP, target);
  } else {
    LittleFS.remove(UP_TMP);
  }
  upOk = false;
  if (ok) configChanged = true;
  Serial.printf("[AP] upload %s: %s\n", target, ok ? "ok" : "FAILED");
  redirectHome(ok ? "up_ok" : "up_bad");
}


void handleExtend() {
  apDeadline = millis() + AP_WINDOW_MS;
  redirectHome("extended");
}

void handleRestart() {
  server.send(200, "text/html", "<html><body>Restarting. Reconnect to the feeder Wi-Fi if it is open again.</body></html>");
  restartAt = millis() + 1500;
  if (restartAt == 0) restartAt = 1;
}

void checkRestart() {
  if (restartAt && (int32_t)(millis() - restartAt) >= 0) {
    if (apActive && !apRescue) stopAP();
    delay(100);
    ESP.restart();
  }
}

void startAP(bool rescue) {
  char ssid[16];
  if (myIdx >= 0) snprintf(ssid, sizeof ssid, "%s", feeders[myIdx].id);  // SSID = feeder ID
  else snprintf(ssid, sizeof ssid, "FEEDER-%02X%02X", myMac[4], myMac[5]);
  apRescue = rescue;
  espnowPaused = true;  // stop transmitting; receiving continues into rxQ
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(ssid, AP_PASSWORD, ESPNOW_CHANNEL, 0, 2);  // AP on the ESP-NOW channel (one radio, one channel)
  server.begin();
  apActive = true;
  apDeadline = millis() + AP_WINDOW_MS;
  Serial.printf("[AP] open: SSID %s, password %s, http://%s/ %s\n", ssid, AP_PASSWORD,
                WiFi.softAPIP().toString().c_str(), rescue ? "(rescue mode: stays on)" : "(closes automatically)");
}

void stopAP() {
  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  apActive = false;
  Serial.println("[AP] closed");

  addPeers();  // no-op if the peers survived the mode change
  espnowPaused = false;
  if (pendingMode && pendingMode != feedMode) applyMode(pendingMode, "web");
  pendingMode = 0;
  if (pendingModeBroadcast) {
    pendingModeBroadcast = false;
    delay(100); // let the radio settle after the Wi-Fi mode change
    broadcastMode(feedMode);  // sends the final mode, including any change just applied
  }
  if (pendingTimeBroadcast) {
    pendingTimeBroadcast = false;
    delay(100);
    broadcastTime();
  }
  sendDigest();  // announce what we hold; peers send what we missed
  lastDigest = millis();
  if (configChanged) {
    if (logInit && LittleFS.exists(DETECTIONS_FILE)) {
      char name[32];
      uint32_t nowT = nowUnix();
      if (nowT) {
        DateTime t(nowT);
        snprintf(name, sizeof name, "/tl%04d%02d%02d_%02d%02d%02d.csv",
                 t.year(), t.month(), t.day(), t.hour(), t.minute(), t.second());
      } else {
        snprintf(name, sizeof name, "/tl_%lu.csv", (unsigned long)millis());
      }
      if (LittleFS.rename(DETECTIONS_FILE, name)) houseWrite(String("Config changed: archived log -> ") + name);
      else houseWrite("Config changed: archive FAILED");
    }
    delay(200);
    ESP.restart();
  }
}

// ======================= RFID EVENTS ==================
void onEnter(const char* tagStr) {
  uint8_t t[5];
  if (!tagStrToBytes(tagStr, t)) return;
  curEnterUnix = nowUnix();
  enterValid = true;
  Serial.printf("[ENTER] %s \n", tagStr);
  if (isPerch) return;  // perch: record the visit only, no feeding decision
  if (feedMode == 'A' && !feederOpen) openFeeder();
  if (feedMode == 'O') openFeeder();
  if (feedMode == 'C') closeFeeder();
  if (feedMode == 'T' || feedMode == 'R') {
    int bi = birdIndex(t);
    if (bi < 0) {
      if (feedMode == 'T') closeFeeder();
      if (feedMode == 'R') openFeeder();
    } else {
      BirdState s = replay(bi);
      uint8_t correct = birds[bi].sched[s.stage];
      Serial.printf("[ENTER] %s at %s | feeder match %s\n", tagStr, fid(myIdx), fid(correct));
      if (correct == myIdx) {
        if (feedMode == 'T') openFeeder();
        if (feedMode == 'R') closeFeeder();
      }
    }
  }
}

void onExit(const char* tagStr, uint32_t durMs) {
  VisitMsg m = {};

  if (!tagStrToBytes(tagStr, m.tag)) return;
  uint32_t enterT = enterValid ? curEnterUnix : 0;
  if (!enterT) {  // missed the enter, or the clock was only set during this visit
    uint32_t nowT = nowUnix();
    if (nowT) enterT = nowT - durMs / 1000;
  }
  enterValid = false;

  m.type = MSG_VISIT;
  m.feederIdx = myIdx;
  m.seq = lastSeq + 1;  // 0 after 65535 events: addEvent() rejects it
  m.unixTime = enterT;
  m.durationMs = durMs;
  m.cfg = csvHash;
  handleVisit(m, true);

  for (auto t : checkTags) {
    if (strcmp(tagStr, t) == 0) {
      if (apActive) apDeadline = millis() + AP_WINDOW_MS;
      else startAP(false);
      break;  // matched: no need to check the rest
    }
  }
}

void postRfid(uint8_t kind, const char* tag, uint32_t dur) {
  RfidMsg m;
  m.kind = kind;
  strncpy(m.tag, tag, 10);
  m.tag[10] = 0;
  m.durMs = dur;
  xQueueSend(rfidQ, &m, 0);
}

// ======================= ESP-NOW ======================
static void rxPush(const uint8_t* mac, const uint8_t* data, int len) {
  if (len <= 0 || len > 64) return;
  RxItem it;
  memcpy(it.mac, mac, 6);
  it.len = len;
  memcpy(it.data, data, len);
  xQueueSend(rxQ, &it, 0);
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  rxPush(info->src_addr, data, len);
}
#else
void onRecv(const uint8_t* mac, const uint8_t* data, int len) {
  rxPush(mac, data, len);
}
#endif

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 3, 0)
void onSent(const wifi_tx_info_t*, esp_now_send_status_t st) {
  if (st == ESP_NOW_SEND_SUCCESS) sendOk++;
  else sendFail++;
}
#else
void onSent(const uint8_t*, esp_now_send_status_t st) {
  if (st == ESP_NOW_SEND_SUCCESS) sendOk++;
  else sendFail++;
}
#endif

void addPeers() {  // idempotent: safe to call again after a Wi-Fi mode change
  for (int i = 0; i < numFeeders; i++) {
    if (i == myIdx) continue;
    if (esp_now_is_peer_exist(feeders[i].mac)) continue;
    esp_now_peer_info_t p = {};
    memcpy(p.peer_addr, feeders[i].mac, 6);
    p.channel = ESPNOW_CHANNEL;
    p.ifidx = WIFI_IF_STA;  // always send from the station interface
    p.encrypt = false;
    if (esp_now_add_peer(&p) != ESP_OK) {
      char buf[64];
      snprintf(buf, sizeof(buf), "Can't add peer %s", fid(i));
      houseWrite(buf);
    }
  }
}

void sendDigest() {
  DigestMsg d = {};
  d.type = MSG_DIGEST;
  d.feederIdx = myIdx;
  d.csvHash = csvHash;
  for (int i = 0; i < MAX_FEEDERS; i++) d.contig[i] = contig[i];
  sendToAll(&d, sizeof d);
}

void processRx(const RxItem& r) {
  switch (r.data[0]) {
    case MSG_VISIT:
      if (r.len == sizeof(VisitMsg)) {
        VisitMsg m;
        memcpy(&m, r.data, sizeof m);
        if (m.cfg != csvHash) break;  // different config: ignore
        handleVisit(m, false);
      }
      break;

    case MSG_DIGEST:
      if (r.len == sizeof(DigestMsg)) {
        DigestMsg d;
        memcpy(&d, r.data, sizeof d);
        if (d.feederIdx >= numFeeders) break;
        if (d.csvHash != csvHash) {
          Serial.printf("[CFG] %s is on a different config (%08X vs mine %08X): ignoring\n",
                        fid(d.feederIdx), d.csvHash, csvHash);
          break;  // no requests to a mismatched peer
        }
        for (int f = 0; f < numFeeders; f++) {
          if (d.contig[f] > contig[f]) {
            RequestMsg q = { MSG_REQUEST, (uint8_t)f, contig[f], csvHash };
            sendTo(d.feederIdx, &q, sizeof q);
            Serial.printf("[SYNC] requesting %s events > %u from %s\n", fid(f), contig[f], fid(d.feederIdx));
          }
        }
      }
      break;

    case MSG_REQUEST:
      if (r.len == sizeof(RequestMsg)) {
        RequestMsg q;
        memcpy(&q, r.data, sizeof q);
        if (q.cfg != csvHash) break;
        int to = findFeederByMac(r.mac);
        if (to < 0) break;
        // Resend in ascending seq order starting at fromSeq + 1 (events[] is in time order, not
        // seq order, so each pass picks the lowest seq not yet sent).
        int sent = 0;
        uint32_t after = q.fromSeq;
        while (sent < MAX_RESEND) {
          const VisitMsg* next = nullptr;
          for (auto& e : events)
            if (e.feederIdx == q.origin && e.seq > after && (!next || e.seq < next->seq)) next = &e;
          if (!next) break;
          sendTo(to, next, sizeof *next);
          delay(3);
          after = next->seq;
          sent++;
        }
        if (sent) Serial.printf("[SYNC] resent %d events to %s\n", sent, fid(to));
      }
      break;

    case MSG_MODE:
      {
        if (r.len != sizeof(ModeMsg)) {
          Serial.printf("[MODE] ignored: bad length %u\n", r.len);
          break;
        }
        int from = findFeederByMac(r.mac);
        if (from < 0) {
          Serial.println("[MODE] ignored: sender MAC not in feeders.csv");
          break;
        }
        if (isPerch) {
          Serial.printf("[MODE] ignored: this device is a perch (from %s)\n", fid(from));
          break;
        }
        ModeMsg mm;
        memcpy(&mm, r.data, sizeof mm);
        if (mm.mode == 0 || !strchr("AOCTR", mm.mode)) {
          Serial.printf("[MODE] ignored: invalid mode 0x%02X from %s\n", (uint8_t)mm.mode, fid(from));
          break;
        }
        Serial.printf("[MODE] received '%c' from %s (current '%c')\n", mm.mode, fid(from), feedMode);
        if (mm.mode == feedMode) {
          Serial.println("[MODE] already in this mode, no change");
        } else if (apActive) {
          feedMode = mm.mode;  // AP open: don't touch flash/servo now
          Serial.printf("[MODE] AP active: mode set to '%c' in RAM only\n", mm.mode);
        } else {
          applyMode(mm.mode, "remote");
          Serial.printf("[MODE] CONFIRMED: now in mode '%c'\n", feedMode);
        }
      }
      break;

    case MSG_TIME:
      {
        if (r.len != sizeof(TimeMsg)) {
          Serial.printf("[TIME] ignored: bad length %u\n", r.len);
          break;
        }
        TimeMsg tm;
        memcpy(&tm, r.data, sizeof tm);
        DateTime dt(tm.unixTime);
        bool validTime = tm.unixTime > 0 && dt.isValid()
                         && dt.year() >= 2024 && dt.year() <= 2099
                         && dt.month() >= 1 && dt.month() <= 12
                         && dt.day() >= 1 && dt.day() <= daysIn(dt.year(), dt.month())
                         && dt.hour() >= 0 && dt.hour() < 24
                         && dt.minute() >= 0 && dt.minute() < 60
                         && dt.second() >= 0 && dt.second() < 60;
        if (!validTime) {
          Serial.printf("[TIME] ignored: invalid unixTime %lu\n", (unsigned long)tm.unixTime);
          break;
        }
        setClock(dt);  // the RTC if there is one, otherwise the system clock
        if (myIdx >= 0) {
          houseWrite("[REMOTE] Time -> " + fmtTime(tm.unixTime));
        }
      }
      break;
    case MSG_SLEEP:
      {
        if (r.len != sizeof(SleepMsg) || findFeederByMac(r.mac) < 0) break;
        SleepMsg sm;
        memcpy(&sm, r.data, sizeof sm);
        if (sm.startMin > 1440 || sm.endMin > 1440) break;
        float s = sm.startMin / 60.0f, e = sm.endMin / 60.0f;
        if (s != startSleep || e != endSleep) {
          startSleep = s;
          endSleep = e;
          preferences.begin("settings", false);
          preferences.putFloat("startSleep", startSleep);
          preferences.putFloat("endSleep", endSleep);
          preferences.end();
          houseWrite("[REMOTE] Sleep: Start " + String(startSleep) + ", End " + String(endSleep));
        }
      }
      break;
  }
}


// ======================= RFID TASK ====================
HardwareSerial ssrfid(1);
const int BUFFER_SIZE = 14;
const int DATA_TAG_SIZE = 10;
const unsigned long RESET_INTERVAL_MS = 200;
const unsigned long RESET_PULSE_MS = 15;
const unsigned long TAG_TIMEOUT_MS = 450;

void resetWL125() {
  pinMode(RST_PIN, OUTPUT);
  digitalWrite(RST_PIN, LOW);
  vTaskDelay(pdMS_TO_TICKS(RESET_PULSE_MS));
  pinMode(RST_PIN, INPUT);
}

void rfidTask(void* parameter) {
  esp_task_wdt_add(NULL);
  uint8_t buffer[BUFFER_SIZE];
  int buffer_index = 0;
  bool call_extract_tag = false;
  bool tagPresent = false;
  char activeTag[DATA_TAG_SIZE + 1] = { 0 };
  unsigned long tagEnterTime = 0, lastSeenTime = 0, lastResetTime = 0;

  while (true) {
    while (ssrfid.available() > 0) {
      int ssvalue = ssrfid.read();
      if (ssvalue == -1) continue;

      if (ssvalue == 2) {
        buffer_index = 0;
        call_extract_tag = false;
      } else if (ssvalue == 3 && buffer_index >= DATA_TAG_SIZE + 1) {
        call_extract_tag = true;
      }

      if (buffer_index >= BUFFER_SIZE) {
        buffer_index = 0;
        call_extract_tag = false;
        continue;
      }
      buffer[buffer_index++] = (uint8_t)ssvalue;

      if (call_extract_tag) {
        char parsedTag[DATA_TAG_SIZE + 1];
        for (int i = 0; i < DATA_TAG_SIZE; i++) parsedTag[i] = (char)buffer[i + 1];
        parsedTag[DATA_TAG_SIZE] = '\0';
        unsigned long now = millis();

        if (!tagPresent) {
          tagPresent = true;
          strncpy(activeTag, parsedTag, DATA_TAG_SIZE + 1);
          tagEnterTime = lastSeenTime = lastResetTime = now;
          postRfid(0, activeTag, 0);  // ENTER
        } else if (strncmp(activeTag, parsedTag, DATA_TAG_SIZE) == 0) {
          lastSeenTime = lastResetTime = now;  // HOLD
        } else {
          postRfid(1, activeTag, lastSeenTime - tagEnterTime);  // EXIT old tag
          strncpy(activeTag, parsedTag, DATA_TAG_SIZE + 1);
          tagEnterTime = lastSeenTime = lastResetTime = now;
          postRfid(0, activeTag, 0);  // ENTER new tag
        }
        buffer_index = 0;
        call_extract_tag = false;
      }
    }

    unsigned long now = millis();
    if (tagPresent && (now - lastResetTime >= RESET_INTERVAL_MS)) {
      lastResetTime = now;
      resetWL125();
    }

    if (tagPresent && (now - lastSeenTime >= TAG_TIMEOUT_MS)) {
      postRfid(1, activeTag, lastSeenTime - tagEnterTime);  // EXIT
      tagPresent = false;
      activeTag[0] = '\0';
    }

    esp_task_wdt_reset();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void checkSleep() {
  uint32_t nowT = nowUnix();
  if (apActive || !nowT) return;

  DateTime now(nowT);
  float cur = now.hour() + now.minute() / 60.0f;

  bool wraps = startSleep > endSleep;  // e.g. 23 -> 7
  bool inSleep = wraps ? (cur >= startSleep || cur < endSleep)
                       : (cur >= startSleep && cur < endSleep);  // e.g. 1 -> 7
  if (startSleep == endSleep) inSleep = false;                   // treat as "never sleep"
  if (!inSleep) return;

  float hours = endSleep - cur;
  if (hours <= 0) hours += 24.0f;  // wake time is tomorrow
  hours += 0.05f;                  // small margin past the wake time

  logHealth("before sleep");
  char logBuf[64];
  snprintf(logBuf, sizeof(logBuf), "Going to sleep. SEND Success: %u, SEND Fail: %u", sendOk, sendFail);
  houseWrite(logBuf);

  uint64_t sleepUs = (uint64_t)(hours * 3600.0f) * 1000000ULL;
  ssrfid.end();
  Serial.flush();
  Serial.end();
  WiFi.mode(WIFI_OFF);
  gpio_set_level(RFID_PIN, 1);
  gpio_hold_en(RFID_PIN);
  pinMode(RST_PIN, OUTPUT);
  digitalWrite(RST_PIN, LOW);
  esp_sleep_enable_timer_wakeup(sleepUs);
  esp_sleep_pd_config(ESP_PD_DOMAIN_MAX, ESP_PD_OPTION_OFF);
  esp_deep_sleep_start();
}

// ======================= SETUP / LOOP =================
void registerRoutes() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/download", HTTP_GET, handleDownload);
  server.on("/delete", HTTP_POST, handleDelete);
  server.on("/settime", HTTP_POST, handleSetTime);
  server.on("/setsleep", HTTP_POST, handleSetSleep);
  server.on("/setmode", HTTP_POST, handleSetMode);
  server.on("/extend", HTTP_POST, handleExtend);
  server.on("/restart", HTTP_POST, handleRestart);
  server.on("/upload_birds", HTTP_POST, handleUploadDone, handleUploadData);
  server.on("/upload_feeders", HTTP_POST, handleUploadDone, handleUploadData);
  server.on("/broadcastmode", HTTP_POST, handleBroadcastMode);
  server.onNotFound([]() {
    server.send(404, "text/plain", "Not found");
  });
}

void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(RST_PIN, INPUT);
  Wire.begin(I2C_SDA, I2C_SCL);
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
  Serial.print("RFID power pin level after gpio_set_level: ");
  Serial.println(digitalRead(RFID_PIN));
  pinMode(RFID_PIN, OUTPUT);
  digitalWrite(RFID_PIN, LOW);
  Serial.print("RFID power pin level after pinMode: ");
  Serial.println(digitalRead(RFID_PIN));
  delay(500);

  // Use whichever data partition the selected partition scheme provides:
  // "spiffs" (default schemes) or "ffat" (TinyUF2 schemes). Formats on first use.
  const char* fsLabel = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "spiffs")
                          ? "spiffs"
                          : "ffat";
  if (!LittleFS.begin(true, "/littlefs", 10, fsLabel)) {
    Serial.printf("ERROR: LittleFS mount failed (partition %s)\n", fsLabel);
  } else {
    Serial.printf("LittleFS mounted on partition %s\n", fsLabel);
    logInit = true;
  }

  rtcInit = rtc.begin();  // before anything that may call houseWrite() (it reads the RTC)
  if (!rtcInit) houseWrite(nowUnix() ? "RTC not found: using system clock" : "RTC not found: waiting for a time message");
  else if (rtc.lostPower()) {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));  // fallback: sketch compile time (approximate!)
    houseWrite("RTC lost power");
  }

  bool feedersOk = loadFeeders();
  bool birdsOk = loadBirds();
  csvHash = fnvFile("/birds.csv", fnvFile("/feeders.csv", 2166136261u));
  Serial.printf("%u feeders, %u birds, csv hash %08X\n", numFeeders, numBirds, csvHash);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_read_mac(myMac, ESP_MAC_WIFI_STA);
  Serial.printf("My MAC: %02X:%02X:%02X:%02X:%02X:%02X\n", myMac[0], myMac[1], myMac[2], myMac[3], myMac[4], myMac[5]);
  myIdx = findFeederByMac(myMac);

  registerRoutes();  // the rescue AP needs the web pages too

  if (!feedersOk) rescueReason = "feeders.csv is missing or has no valid rows.";
  else if (myIdx < 0) rescueReason = "this board's MAC is not listed in feeders.csv.";
  else if (!birdsOk) rescueReason = "birds.csv is missing or has no valid birds.";

  if (!feedersOk || myIdx < 0 || !birdsOk) {
    houseWrite(String("Config problem: ") + rescueReason + " -> rescue AP starting");
    startAP(true);
    while (true) {
      server.handleClient();
      checkRestart();
      delay(2);
    }
  } else {
    const char* id = (myIdx >= 0) ? feeders[myIdx].id : "UNK";
    snprintf(HOUSE_FILE, sizeof HOUSE_FILE, "/%s_house.csv", id);
    snprintf(DETECTIONS_FILE, sizeof DETECTIONS_FILE, "/%s_detections.csv", id);
    isPerch = feeders[myIdx].perch;
    Serial.printf("I am %s %s (index %d)\n", isPerch ? "PERCH" : "FEEDER", fid(myIdx), myIdx);
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println("ERROR: esp_now_init");
    while (true) delay(1000);
  }
  esp_now_register_recv_cb(onRecv);
  esp_now_register_send_cb(onSent);
  addPeers();

  rfidQ = xQueueCreate(16, sizeof(RfidMsg));
  rxQ = xQueueCreate(32, sizeof(RxItem));
  reserveEvents();  // before loadEvents()
  loadEvents();
  initLastSeq();
  logHealth("boot");
  lastHealth = millis();

  ssrfid.begin(9600, SERIAL_8N1, RX_PIN, TX_PIN);
  xTaskCreatePinnedToCore(rfidTask, "RFID Task", 6000, NULL, 1, NULL, 1);
  preferences.begin("settings", false);
  feedMode = preferences.getChar("feedMode", 'A');
  startSleep = preferences.getFloat("startSleep", DEFAULT_SLEEP_START);
  endSleep = preferences.getFloat("endSleep", DEFAULT_SLEEP_END);
  preferences.end();
  if (!isPerch) {
    doorBegin();
    if (feedMode == 'A') openFeeder();
    houseWrite("FEEDER Mode " + String(feedMode));
    if (feedMode == 'A' || feedMode == 'O' || feedMode == 'C') CHECK_INTERVAL_MS = 300000;
  }

  Serial.println("Ready.");
}

void loop() {
  RfidMsg rm;
  while (xQueueReceive(rfidQ, &rm, 0) == pdTRUE) {
    if (rm.kind == 0) onEnter(rm.tag);
    else onExit(rm.tag, rm.durMs);
  }

  RxItem it;
  while (xQueueReceive(rxQ, &it, 0) == pdTRUE) processRx(it);

  if (apActive) {
    server.handleClient();  // web requests run here, in the loop task
    if (!apRescue && (int32_t)(millis() - apDeadline) >= 0) stopAP();
  }
  checkRestart();

  uint32_t now = millis();
  if (!isPerch && !apActive && now - feederTimer >= SERVO_INTERVAL_MS) {
    if (!feederOpen && (feedMode == 'C' || feedMode == 'R' || feedMode == 'A')) {
      Serial.println("Reopening feeder");
      openFeeder();
    }
    if (feederOpen && (feedMode == 'T' || feedMode == 'O')) {
      Serial.println("Shutting feeder");
      closeFeeder();
    }
  }
  if (!espnowPaused && now - lastDigest >= CHECK_INTERVAL_MS) {
    lastDigest = now;
    sendDigest();
    if (now - lastHealth >= HEALTH_LOG_MS) {  // for devices that stay awake for days
      lastHealth = now;
      logHealth("daily");
    }
    checkSleep();
  }
  delay(apActive ? 1 : 5);
}