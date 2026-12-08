#include <Wire.h>
#include <Preferences.h>
#include <LittleFS.h>
#include <esp_system.h>
#include <Adafruit_BNO08x.h>
#include "PipoCam.h"

constexpr uint32_t I2C_HZ = 100000;

constexpr uint8_t PCF_HEAD = 0x23;
constexpr uint8_t PCF_TAIL = 0x27;

constexpr int ENC_PIN_A[2] = {D0, D2};
constexpr int ENC_PIN_B[2] = {D1, D3};

constexpr float ACT_MIN_MM = 3.0f;
constexpr float ACT_MAX_MM = 47.0f;
constexpr float ACT_STROKE_MM = 50.0f;
constexpr float ACT_SPEED_EXTEND = 9.5f;
constexpr float ACT_SPEED_RETRACT = 9.5f;
constexpr unsigned long ACT_HOME_MS = 6500;
constexpr float ACT_TOL_MM = 0.3f;

constexpr long DEFAULT_MAX_OPEN = 1500;

constexpr bool SIMULATE_PIPE = false;
constexpr float SIM_PIPE_MM = 100.0f;
constexpr float LEG_FULL_OPEN_DEG = 74.0f;
constexpr float LEG_DEG[] = {0, 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60, 64, 68, 72, 74};
constexpr float LEG_PIPE_MM[] = {75.0,  79.1,  83.6,  88.0,  92.4,  96.7,  100.9, 105.0, 109.0, 112.9,
                                 116.7, 120.4, 123.9, 127.3, 130.6, 133.7, 136.7, 139.6, 142.3, 143.6};
constexpr int LEG_TABLE_N = sizeof(LEG_DEG) / sizeof(LEG_DEG[0]);
constexpr unsigned long LEG_TIMEOUT_MS = 4000;
constexpr unsigned long STALL_GRACE_MS = 300;
constexpr unsigned long STALL_WIN_MS = 100;
constexpr uint32_t STALL_EDGES = 4;

constexpr unsigned long STEP_REST_MS = 300;

constexpr unsigned long PLACE_DELAY_MS = 2000;
constexpr int MAX_STEPS = 0;
constexpr bool HOME_HEAD_BY_STALL = false;
constexpr bool HOME_TAIL_BY_STALL = true;

constexpr uint8_t IMU_ADDR[2] = {0x4A, 0x4B};
constexpr uint32_t IMU_REPORT_US = 20000;
constexpr float FORWARD_AXIS[3] = {1.0f, 0.0f, 0.0f};

enum Motor { HEAD = 0, TAIL = 1, ACT = 2 };

enum Result { MV_OK, MV_STALL, MV_LIMIT, MV_TIMEOUT, MV_ABORT, MV_I2C, MV_NOHOME };

constexpr const char* ANCHOR_NAME[2] = {"head", "tail"};
constexpr const char* RESULT_NAME[] = {
    "ok", "stall", "limit", "timeout", "stopped", "I2C error", "actuator not homed"};

Preferences prefs;

uint8_t headByte = 0xFF;
uint8_t tailByte = 0xFF;

volatile uint32_t encEdges[2] = {0, 0};
long legPos[2] = {0, 0};
bool homed[2] = {false, false};
bool gripped[2] = {false, false};

int openFwd[2] = {-1, -1};
long maxOpen[2] = {DEFAULT_MAX_OPEN, DEFAULT_MAX_OPEN};
bool actExtendFwd = true;
bool actHomed = false;
float actPos = 0.0f;

bool stopNow = false;
long stepCount = 0;

void IRAM_ATTR isrHead() {
  encEdges[HEAD] = encEdges[HEAD] + 1;
}

void IRAM_ATTR isrTail() {
  encEdges[TAIL] = encEdges[TAIL] + 1;
}

bool devicePresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool pcfWrite(uint8_t addr, uint8_t value) {
  for (int attempt = 0; attempt < 5; attempt++) {
    Wire.beginTransmission(addr);
    Wire.write(value);
    if (Wire.endTransmission() == 0) {
      if (Wire.requestFrom(addr, (uint8_t)1) == 1 && Wire.read() == value) {
        return true;
      }
    }
    delay(2);
  }
  return false;
}

void setInputs(uint8_t& reg, int in1Bit, int in2Bit, int cmd) {
  reg |= (1 << in1Bit) | (1 << in2Bit);
  if (cmd > 0) {
    reg &= ~(1 << in2Bit);
  }
  if (cmd < 0) {
    reg &= ~(1 << in1Bit);
  }
}

bool drive(int motor, int cmd) {
  if (motor == HEAD) {
    setInputs(headByte, 1, 0, cmd);
    return pcfWrite(PCF_HEAD, headByte);
  }
  if (motor == TAIL) {
    setInputs(tailByte, 2, 3, cmd);
    return pcfWrite(PCF_TAIL, tailByte);
  }
  setInputs(tailByte, 1, 0, cmd);
  return pcfWrite(PCF_TAIL, tailByte);
}

void stopAll() {
  headByte = 0xFF;
  tailByte = 0xFF;
  for (int i = 0; i < 3; i++) {
    pcfWrite(PCF_HEAD, headByte);
    pcfWrite(PCF_TAIL, tailByte);
  }
}

bool abortRequested() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\r' && c != '\n' && c != ' ') {
      stopNow = true;
    }
  }
  return stopNow;
}

void loadSettings() {
  prefs.begin("pipobot", true);
  openFwd[HEAD] = prefs.getInt("open0", -1);
  openFwd[TAIL] = prefs.getInt("open1", -1);
  maxOpen[HEAD] = prefs.getLong("max0", DEFAULT_MAX_OPEN);
  maxOpen[TAIL] = prefs.getLong("max1", DEFAULT_MAX_OPEN);
  actExtendFwd = prefs.getBool("actfwd", true);
  prefs.end();
}

void printSettings() {
  Serial.println("Settings:");
  for (int a = 0; a < 2; a++) {
    Serial.printf("  %s legs open with: %s, open limit: %ld counts\n", ANCHOR_NAME[a],
                  openFwd[a] < 0 ? "NOT SET" : (openFwd[a] ? "forward" : "reverse"), maxOpen[a]);
  }
  Serial.printf("  actuator extends with: %s (setact)\n", actExtendFwd ? "forward" : "reverse");
}

Result legsMove(int a, int dir, long limit, bool homing) {
  if (openFwd[a] < 0) {
    Serial.printf("Set the %s open direction first (setopen)\n", ANCHOR_NAME[a]);
    return MV_I2C;
  }
  int cmd = ((dir > 0) == (openFwd[a] == 1)) ? 1 : -1;
  uint32_t e0 = encEdges[a];
  uint32_t eWin = e0;
  long p0 = legPos[a];
  unsigned long t0 = millis();
  unsigned long tWin = t0;
  if (!drive(a, cmd)) {
    drive(a, 0);
    return MV_I2C;
  }
  Result r = MV_TIMEOUT;
  while (millis() - t0 < LEG_TIMEOUT_MS) {
    long moved = (long)(encEdges[a] - e0);
    legPos[a] = p0 + dir * moved;
    if (dir > 0 && legPos[a] >= limit) {
      r = MV_LIMIT;
      break;
    }
    if (dir < 0 && !homing && legPos[a] <= limit) {
      r = MV_OK;
      break;
    }
    if (dir < 0 && homing && moved > limit) {
      r = MV_LIMIT;
      break;
    }
    if (millis() - tWin >= STALL_WIN_MS) {
      if (millis() - t0 > STALL_GRACE_MS && encEdges[a] - eWin < STALL_EDGES) {
        r = MV_STALL;
        break;
      }
      eWin = encEdges[a];
      tWin = millis();
    }
    if (abortRequested()) {
      r = MV_ABORT;
      break;
    }
    delay(2);
  }
  drive(a, 0);
  delay(40);
  legPos[a] = p0 + dir * (long)(encEdges[a] - e0);
  return r;
}

bool homeLegs(int a) {
  Result r = legsMove(a, -1, maxOpen[a] + 200, true);
  if (r == MV_STALL) {
    legPos[a] = 0;
    homed[a] = true;
    gripped[a] = false;
    Serial.printf("%s legs homed\n", ANCHOR_NAME[a]);
    return true;
  }
  Serial.printf("%s homing failed (%s)\n", ANCHOR_NAME[a], RESULT_NAME[r]);
  if (r == MV_LIMIT) {
    Serial.println("  Legs never stopped: open direction is probably wrong (setopen)");
  }
  if (r == MV_TIMEOUT) {
    Serial.println("  Motor did not move or never stopped: check VM and encoder wiring");
  }
  return false;
}

float legDegForPipe(float mm) {
  if (mm <= LEG_PIPE_MM[0]) {
    return 0.0f;
  }
  for (int i = 1; i < LEG_TABLE_N; i++) {
    if (mm <= LEG_PIPE_MM[i]) {
      float f = (mm - LEG_PIPE_MM[i - 1]) / (LEG_PIPE_MM[i] - LEG_PIPE_MM[i - 1]);
      return LEG_DEG[i - 1] + f * (LEG_DEG[i] - LEG_DEG[i - 1]);
    }
  }
  return LEG_FULL_OPEN_DEG;
}

long simGripCount(int a) {
  return (long)(maxOpen[a] * legDegForPipe(SIM_PIPE_MM) / LEG_FULL_OPEN_DEG + 0.5f);
}

bool grip(int a) {
  if (!homed[a]) {
    Serial.printf("%s legs not homed\n", ANCHOR_NAME[a]);
    return false;
  }
  if (SIMULATE_PIPE) {
    long target = simGripCount(a);
    if (legPos[a] >= target) {
      gripped[a] = true;
      return true;
    }
    Result r = legsMove(a, +1, target, false);
    gripped[a] = (r == MV_LIMIT || r == MV_STALL);
    if (!gripped[a]) {
      Serial.printf("%s grip failed (%s at %ld counts)\n", ANCHOR_NAME[a], RESULT_NAME[r], legPos[a]);
    }
    return gripped[a];
  }
  Result r = legsMove(a, +1, maxOpen[a], false);
  gripped[a] = (r == MV_STALL);
  if (!gripped[a]) {
    Serial.printf("%s grip failed (%s at %ld counts)\n", ANCHOR_NAME[a], RESULT_NAME[r], legPos[a]);
  }
  return gripped[a];
}

bool release(int a) {
  if (!homed[a]) {
    Serial.printf("%s legs not homed\n", ANCHOR_NAME[a]);
    return false;
  }
  gripped[a] = false;
  if (legPos[a] <= 0) {
    return true;
  }
  Result r = legsMove(a, -1, 0, false);
  if (r == MV_OK) {
    return true;
  }
  if (r == MV_STALL && legPos[a] < maxOpen[a] / 4) {
    legPos[a] = 0;
    return true;
  }
  Serial.printf("%s release failed (%s at %ld counts)\n", ANCHOR_NAME[a], RESULT_NAME[r], legPos[a]);
  return false;
}

Result actRun(int dir, unsigned long ms) {
  int cmd = ((dir > 0) == actExtendFwd) ? 1 : -1;
  if (!drive(ACT, cmd)) {
    drive(ACT, 0);
    return MV_I2C;
  }
  unsigned long t0 = millis();
  Result r = MV_OK;
  while (millis() - t0 < ms) {
    if (abortRequested()) {
      r = MV_ABORT;
      break;
    }
    delay(5);
  }
  unsigned long ran = millis() - t0;
  drive(ACT, 0);
  float speed = dir > 0 ? ACT_SPEED_EXTEND : ACT_SPEED_RETRACT;
  actPos = constrain(actPos + dir * speed * ran / 1000.0f, 0.0f, ACT_STROKE_MM);
  return r;
}

Result actHome() {
  Serial.println("Actuator homing: fully retracting...");
  actHomed = false;
  Result r = actRun(-1, ACT_HOME_MS);
  if (r != MV_OK) {
    Serial.printf("actuator homing %s\n", RESULT_NAME[r]);
    return r;
  }
  actPos = 0.0f;
  actHomed = true;
  Serial.println("actuator homed, position = 0 mm");
  return MV_OK;
}

Result actMoveTo(float target) {
  if (!actHomed) {
    return MV_NOHOME;
  }
  target = constrain(target, 0.0f, ACT_STROKE_MM);
  float delta = target - actPos;
  if (fabs(delta) <= ACT_TOL_MM) {
    return MV_OK;
  }
  int dir = delta > 0 ? 1 : -1;
  float speed = dir > 0 ? ACT_SPEED_EXTEND : ACT_SPEED_RETRACT;
  return actRun(dir, (unsigned long)(fabs(delta) / speed * 1000.0f));
}

Adafruit_BNO08x bno(-1);
sh2_SensorValue_t imuValue;
bool imuOk = false;
float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
float pitchDeg = 0.0f;
float rollDeg = 0.0f;
float yawDeg = 0.0f;

bool fsOk = false;
char logName[24] = "";
float pos[3] = {0.0f, 0.0f, 0.0f};
float distanceMm = 0.0f;
bool endOfPipe = false;

void imuBegin() {
  for (uint8_t addr : IMU_ADDR) {
    if (devicePresent(addr) && bno.begin_I2C(addr, &Wire)) {
      Wire.setClock(I2C_HZ);
      imuOk = bno.enableReport(SH2_GAME_ROTATION_VECTOR, IMU_REPORT_US);
      break;
    }
  }
  Wire.setClock(I2C_HZ);
  Serial.printf("IMU: %s\n", imuOk ? "OK" : "NOT FOUND (map will be straight)");
}

int imuUpdate() {
  if (!imuOk) {
    return 0;
  }
  if (bno.wasReset()) {
    bno.enableReport(SH2_GAME_ROTATION_VECTOR, IMU_REPORT_US);
  }
  int got = 0;
  while (got < 16 && bno.getSensorEvent(&imuValue)) {
    got++;
    if (imuValue.sensorId != SH2_GAME_ROTATION_VECTOR) {
      continue;
    }
    float r = imuValue.un.gameRotationVector.real;
    float i = imuValue.un.gameRotationVector.i;
    float j = imuValue.un.gameRotationVector.j;
    float k = imuValue.un.gameRotationVector.k;
    quat[0] = r;
    quat[1] = i;
    quat[2] = j;
    quat[3] = k;
    yawDeg = atan2f(2 * (r * k + i * j), 1 - 2 * (j * j + k * k)) * RAD_TO_DEG;
    pitchDeg = asinf(constrain(2 * (r * j - k * i), -1.0f, 1.0f)) * RAD_TO_DEG;
    rollDeg = atan2f(2 * (r * i + j * k), 1 - 2 * (i * i + j * j)) * RAD_TO_DEG;
  }
  return got;
}

void imuFresh() {
  unsigned long t0 = millis();
  while (millis() - t0 < 1500) {
    if (imuUpdate() == 0 && millis() - t0 > 150) {
      break;
    }
    delay(5);
  }
}

void rotateByQuat(const float v[3], float out[3]) {
  float w = quat[0];
  float x = quat[1];
  float y = quat[2];
  float z = quat[3];
  float tx = 2 * (y * v[2] - z * v[1]);
  float ty = 2 * (z * v[0] - x * v[2]);
  float tz = 2 * (x * v[1] - y * v[0]);
  out[0] = v[0] + w * tx + (y * tz - z * ty);
  out[1] = v[1] + w * ty + (z * tx - x * tz);
  out[2] = v[2] + w * tz + (x * ty - y * tx);
}

float pipeFromCount(int a, long count) {
  if (count <= 0 || maxOpen[a] <= 0) {
    return NAN;
  }
  float deg = (float)count / maxOpen[a] * LEG_FULL_OPEN_DEG;
  if (deg >= LEG_FULL_OPEN_DEG) {
    return LEG_PIPE_MM[LEG_TABLE_N - 1];
  }
  for (int i = 1; i < LEG_TABLE_N; i++) {
    if (deg <= LEG_DEG[i]) {
      float f = (deg - LEG_DEG[i - 1]) / (LEG_DEG[i] - LEG_DEG[i - 1]);
      return LEG_PIPE_MM[i - 1] + f * (LEG_PIPE_MM[i] - LEG_PIPE_MM[i - 1]);
    }
  }
  return NAN;
}

void fsBegin() {
  fsOk = LittleFS.begin(true);
  if (!fsOk) {
    Serial.println("Flash storage: NOT AVAILABLE (data only on Serial)");
    return;
  }
  Serial.printf("Flash storage: %u kB used of %u kB\n", (unsigned)(LittleFS.usedBytes() / 1024),
                (unsigned)(LittleFS.totalBytes() / 1024));
}

int lastRunNumber() {
  int last = 0;
  for (int n = 1; n < 1000; n++) {
    char name[24];
    snprintf(name, sizeof(name), "/pipe_%03d.csv", n);
    if (LittleFS.exists(name)) {
      last = n;
    }
  }
  return last;
}

void startLog() {
  if (!fsOk) {
    return;
  }
  snprintf(logName, sizeof(logName), "/pipe_%03d.csv", lastRunNumber() + 1);
  File f = LittleFS.open(logName, FILE_WRITE);
  if (!f) {
    fsOk = false;
    Serial.println("Flash storage: cannot create file");
    return;
  }
  f.println(
      "step,dist_mm,x_mm,y_mm,z_mm,pitch_deg,roll_deg,yaw_deg,head_cnt,tail_cnt,d_head_mm,d_tail_mm,event");
  f.close();
  Serial.printf("Logging to %s\n", logName);
}

void listRuns() {
  Serial.println("Saved runs:");
  int count = 0;
  for (int n = 1; n < 1000; n++) {
    char name[24];
    snprintf(name, sizeof(name), "/pipe_%03d.csv", n);
    if (!LittleFS.exists(name)) {
      continue;
    }
    File f = LittleFS.open(name, FILE_READ);
    int lines = 0;
    while (f.available()) {
      if (f.read() == '\n') {
        lines++;
      }
    }
    f.close();
    Serial.printf("  run %d: %s, %d steps logged\n", n, name, max(0, lines - 1));
    count++;
  }
  if (count == 0) {
    Serial.println("  none");
  }
}

void dumpRun(int n) {
  if (n <= 0) {
    n = lastRunNumber();
  }
  char name[24];
  snprintf(name, sizeof(name), "/pipe_%03d.csv", n);
  File f = LittleFS.open(name, FILE_READ);
  if (!f) {
    Serial.println("No such run. Type list.");
    return;
  }
  Serial.println("----- copy from the next line -----");
  while (f.available()) {
    Serial.write(f.read());
  }
  f.close();
  Serial.println("----- copy up to the line above -----");
}

void clearRuns() {
  for (int n = 1; n < 1000; n++) {
    char name[24];
    snprintf(name, sizeof(name), "/pipe_%03d.csv", n);
    if (LittleFS.exists(name)) {
      LittleFS.remove(name);
    }
  }
  Serial.println("All runs deleted.");
}

const char* resetName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:
      return "POWER_ON (normal switch-on)";
    case ESP_RST_BROWNOUT:
      return "BROWNOUT (supply voltage dropped too low)";
    case ESP_RST_SW:
      return "SOFTWARE (restart by code / upload)";
    case ESP_RST_PANIC:
      return "CRASH (program error)";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:
      return "WATCHDOG (program froze)";
    case ESP_RST_EXT:
      return "RESET_PIN (reset button)";
    case ESP_RST_DEEPSLEEP:
      return "DEEP_SLEEP";
    default:
      return "OTHER / UNKNOWN";
  }
}

void recordReset() {
  esp_reset_reason_t r = esp_reset_reason();
  Serial.printf("Start reason: %s\n", resetName(r));
  if (!fsOk) {
    return;
  }
  File f = LittleFS.open("/resets.txt", FILE_APPEND);
  if (f) {
    f.printf("%s\n", resetName(r));
    f.close();
  }
}

void printResets() {
  File f = LittleFS.open("/resets.txt", FILE_READ);
  if (!f) {
    Serial.println("No start reasons recorded.");
    return;
  }
  Serial.println("Start reasons, oldest first:");
  int n = 0;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    Serial.printf("  %d: %s\n", ++n, line.c_str());
  }
  f.close();
}

void dataMode() {
  stopAll();
  Serial.println("\nDATA MODE (the robot will not walk)");
  Serial.println("  list       show saved runs");
  Serial.println("  dump       print the newest run");
  Serial.println("  dump 3     print run 3");
  Serial.println("  clear      delete all runs");
  Serial.println("  resets     show why the XIAO restarted (power dip, crash...)");
  Serial.println("  clearresets  delete that list");
  Serial.println("Paste the printed lines into the PipoBot pipe map page.");
  String line;
  while (true) {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\n' || c == '\r') {
        line.trim();
        line.toLowerCase();
        if (line == "list") {
          listRuns();
        } else if (line.startsWith("dump")) {
          dumpRun(line.length() > 4 ? line.substring(4).toInt() : 0);
        } else if (line == "clear") {
          clearRuns();
        } else if (line == "resets") {
          printResets();
        } else if (line == "clearresets") {
          LittleFS.remove("/resets.txt");
          Serial.println("Start reason list deleted.");
        } else if (line.length()) {
          Serial.println("use: list, dump, dump <n>, clear, resets, clearresets");
        }
        line = "";
      } else {
        line += c;
      }
    }
    delay(10);
  }
}

void logRow(const char* event) {
  char line[200];
  snprintf(line, sizeof(line), "%ld,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%ld,%ld,%.1f,%.1f,%s", stepCount,
           distanceMm, pos[0], pos[1], pos[2], pitchDeg, rollDeg, yawDeg, gripped[HEAD] ? legPos[HEAD] : 0L,
           gripped[TAIL] ? legPos[TAIL] : 0L, gripped[HEAD] ? pipeFromCount(HEAD, legPos[HEAD]) : NAN,
           gripped[TAIL] ? pipeFromCount(TAIL, legPos[TAIL]) : NAN, event);
  Serial.println(line);
  if (fsOk && logName[0]) {
    File f = LittleFS.open(logName, FILE_APPEND);
    if (f) {
      f.println(line);
      f.close();
    }
  }
}

void advanceMap(float strokeMm) {
  imuFresh();
  float dir[3];
  rotateByQuat(FORWARD_AXIS, dir);
  for (int i = 0; i < 3; i++) {
    pos[i] += dir[i] * strokeMm;
  }
  distanceMm += strokeMm;
}

void goHome(const char* reason) {
  stopAll();
  Serial.printf("Going home: %s\n", reason);
  release(HEAD);
  release(TAIL);
  actHome();
  stopAll();
}

bool gripOrHome(int a) {
  if (grip(a)) {
    return true;
  }
  bool noWall = legPos[a] >= maxOpen[a];
  if (noWall) {
    endOfPipe = true;
  }
  imuFresh();
  logRow(noWall ? (a == HEAD ? "END_NO_WALL_HEAD" : "END_NO_WALL_TAIL") : "GRIP_FAILED");
  goHome(noWall ? "no wall within the open limit" : "grip failed");
  return false;
}

bool stepForward() {
  if (!gripped[TAIL] && !gripOrHome(TAIL)) {
    return false;
  }
  if (!release(HEAD)) {
    goHome("head could not release");
    return false;
  }
  float stroke = ACT_MAX_MM - actPos;
  if (actMoveTo(ACT_MAX_MM) != MV_OK) {
    goHome("actuator error");
    return false;
  }
  if (!gripOrHome(HEAD)) {
    return false;
  }
  stepCount++;
  advanceMap(stroke);
  logRow("STEP");
  if (!release(TAIL)) {
    goHome("tail could not release");
    return false;
  }
  if (actMoveTo(ACT_MIN_MM) != MV_OK) {
    goHome("actuator error");
    return false;
  }
  return gripOrHome(TAIL);
}

bool settingsReady() {
  bool ok = true;
  for (int a = 0; a < 2; a++) {
    if (openFwd[a] < 0 || maxOpen[a] == DEFAULT_MAX_OPEN) {
      Serial.printf("%s setup missing: run pipobot_pipe once (setopen, setmax)\n", ANCHOR_NAME[a]);
      ok = false;
    }
  }
  return ok;
}

bool homeAnchor(int a, bool byStall) {
  if (byStall) {
    return homeLegs(a);
  }
  legPos[a] = 0;
  homed[a] = true;
  gripped[a] = false;
  Serial.printf("%s legs assumed closed\n", ANCHOR_NAME[a]);
  return true;
}

bool placeDelay() {
  while (Serial.available()) {
    Serial.read();
  }
  Serial.printf("Place the robot in the pipe: starting in %lu s (press any key for data mode)\n",
                PLACE_DELAY_MS / 1000);
  for (unsigned long sec = PLACE_DELAY_MS / 1000; sec > 0; sec--) {
    Serial.printf("  %lu\n", sec);
    unsigned long t0 = millis();
    while (millis() - t0 < 1000) {
      imuUpdate();
      if (Serial.available()) {
        return false;
      }
      delay(10);
    }
  }
  return true;
}

void runMission() {
  if (actHome() != MV_OK) {
    stopAll();
    return;
  }
  if (!settingsReady()) {
    if (!placeDelay()) {
      dataMode();
    }
    return;
  }
  if (!homeAnchor(TAIL, HOME_TAIL_BY_STALL) || !homeAnchor(HEAD, HOME_HEAD_BY_STALL)) {
    stopAll();
    Serial.println("Leg homing failed");
    return;
  }
  if (!placeDelay()) {
    dataMode();
  }
  startLog();
  stepCount = 0;
  distanceMm = 0.0f;
  pos[0] = pos[1] = pos[2] = 0.0f;
  if (!gripOrHome(HEAD)) {
    return;
  }
  if (!gripOrHome(TAIL)) {
    return;
  }
  imuFresh();
  logRow("START");
  while (MAX_STEPS == 0 || stepCount < MAX_STEPS) {
    if (!stepForward()) {
      break;
    }
    delay(STEP_REST_MS);
  }
  if (MAX_STEPS != 0 && stepCount >= MAX_STEPS) {
    logRow("MAX_STEPS");
    goHome("step limit reached");
  }
  Serial.printf("Finished: %ld steps, %.0f mm, %s\n", stepCount, distanceMm,
                endOfPipe ? "end of pipe" : "stopped");
}

void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println("\nPipoBot v7 mission + pipe map");

  Wire.begin(D4, D5);
  Wire.setClock(I2C_HZ);
  Wire.setTimeOut(1000);
  pcfWrite(PCF_HEAD, headByte);
  pcfWrite(PCF_TAIL, tailByte);

  for (int a = 0; a < 2; a++) {
    pinMode(ENC_PIN_A[a], INPUT_PULLUP);
    pinMode(ENC_PIN_B[a], INPUT_PULLUP);
  }
  attachInterrupt(digitalPinToInterrupt(ENC_PIN_A[HEAD]), isrHead, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_PIN_A[TAIL]), isrTail, CHANGE);

  loadSettings();
  if (!devicePresent(PCF_HEAD) || !devicePresent(PCF_TAIL)) {
    Serial.println("PCF8574 missing: check wiring");
    return;
  }
  imuBegin();
  fsBegin();
  recordReset();
  PipoCam::begin();
  runMission();
}

void loop() {
  static unsigned long lastHint = 0;
  if (Serial.available()) {
    dataMode();
  }
  if (millis() - lastHint > 10000) {
    lastHint = millis();
    Serial.println("Idle. Type any letter + Enter for data mode (list, dump, clear).");
  }
  imuUpdate();
  delay(20);
}
