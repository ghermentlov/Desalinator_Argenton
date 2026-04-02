#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <RTC2.h>
#include <SPI.h>
#include "SD.h"
#include <RS485.h>
#include "RS485Probes.h"

// =====================================================================
//  CONSTANTS & PIN MAPPING
// =====================================================================

const char* ssid = "DESALINATOR";
const char* password = "DESALINATOR06230";

DNSServer dnsServer;
WebServer server(80);

const float VOLT_PER_BIT = 10.0 / 2047.0;
const float SENSE_RESISTOR_OHMS = 463.0;
const int SD_CS = 13;
const int MAX_AVG = 120;

int analogPins[] = {I0_7, I0_8, I0_9, I0_10, I0_11, I0_12};
int outputPins[] = {A0_5, A0_7};
float outValues[] = {0.0, 0.0};

const int pinRelayHPPump = Q0_3;
const int pinEnable = Q0_0;
const int pinDir    = Q0_1;
const int pinStep   = Q0_2;

// =====================================================================
//  SENSOR ROW DEFINITIONS
// =====================================================================

enum Row {
  SW_P = 0, SW_F, SW_C, SW_T, SW_S,
  HP_P, HP_F,
  BR_P, BR_F, BR_C, BR_T, BR_S,
  NUM_ROWS
};

const int rowToAnalog[NUM_ROWS] = {4,1,-1,-1,-1, 0,3, 5,2,-1,-1,-1};

const char* rowNames[NUM_ROWS] = {
  "Pressure","Flow","Conductivity","Temperature","Salinity",
  "Pressure","Flow",
  "Pressure","Flow","Conductivity","Temperature","Salinity"
};
const char* rowUnits[NUM_ROWS] = {
  "bar","L/min","uS/cm","C","PSU",
  "bar","L/min",
  "bar","L/min","uS/cm","C","PSU"
};

struct SensorGroup { const char* title; int startRow; int count; };
const SensorGroup groups[] = {
  {"INCOMING SEA WATER", SW_P, 5},
  {"HIGH PRESSURE WATER", HP_P, 2},
  {"BRINE", BR_P, 5}
};

// =====================================================================
//  ROLLING AVERAGE BUFFERS
// =====================================================================

float sensorBuf[NUM_ROWS][MAX_AVG];
int   sensorBufIdx[NUM_ROWS];
int   sensorBufCount[NUM_ROWS];

// =====================================================================
//  SAVED PARAMETERS
// =====================================================================

struct SavedParams {
  uint32_t magic;
  int avgPts[NUM_ROWS];

  float hpKp, hpKi, hpKd;
  float hpTarget, hpDeadband;

  float hpInstThresh;
  float hpAvgThresh;
  float hpWarnThresh;

  // NEW: additional cutoff thresholds
  float swPressureMin;    // min avg SW_in pressure (bar)
  float hpFlowMin;        // min avg HP pump flow (L/min)
  int   hpInstMinCount;   // how many samples over inst thresh to trigger (>=2)
  int   flowAlarmDelay;   // seconds after pump-on before checking flow (ramp-up time)

  float brKp, brKi, brKd;
  bool  forceValveBrine;
  float forcedBrineVal;

  float salKp, salKi, salKd;
  float salTarget;
  bool  forceValveFeedback;
  float forcedFeedbackVal;
};

SavedParams params;

void defaultParams() {
  params.magic = 0xDE5A;
  for (int i = 0; i < NUM_ROWS; i++) params.avgPts[i] = 5;
  params.hpKp = 1.0; params.hpKi = 1.0; params.hpKd = 1.0;
  params.hpTarget = 1.0; params.hpDeadband = 1.0;
  params.hpInstThresh = 100.0; params.hpAvgThresh = 100.0; params.hpWarnThresh = 100.0;
  params.swPressureMin = 0.2;
  params.hpFlowMin = 9.0;
  params.hpInstMinCount = 2;
  params.flowAlarmDelay = 10;
  params.brKp = 1.0; params.brKi = 1.0; params.brKd = 1.0;
  params.forceValveBrine = true; params.forcedBrineVal = 0.0;
  params.salKp = 1.0; params.salKi = 1.0; params.salKd = 1.0;
  params.salTarget = 1.0;
  params.forceValveFeedback = true; params.forcedFeedbackVal = 0.0;
}

void loadParams() {
  // Start with safe defaults — any new fields not present in an older
  // (smaller) param file will keep these values after the partial read.
  defaultParams();

  File f = SD.open("/params.bin", FILE_READ);
  if (f) {
    size_t fileSize = f.size();
    size_t toRead = min(fileSize, sizeof(SavedParams));
    f.read((uint8_t*)&params, toRead);
    f.close();

    if (params.magic == 0xDE5A) {
      // Clamp values that could be garbage from a shorter old file
      for (int i = 0; i < NUM_ROWS; i++)
        params.avgPts[i] = constrain(params.avgPts[i], 1, MAX_AVG);
      params.hpInstMinCount = constrain(params.hpInstMinCount, 2, MAX_AVG);
      params.flowAlarmDelay = constrain(params.flowAlarmDelay, 0, 300);

      Serial.printf("Parameters loaded from SD (%d/%d bytes).\n", toRead, sizeof(SavedParams));
      if (fileSize < sizeof(SavedParams)) {
        Serial.println("  -> Old file detected, new fields use defaults. Save to update.");
      }
      return;
    }
    // Magic mismatch — fall through to defaults
    Serial.println("Param file magic mismatch, using defaults.");
    defaultParams();
    return;
  }
  Serial.println("No param file found, using defaults.");
}

void saveParams() {
  SD.remove("/params.bin");
  File f = SD.open("/params.bin", FILE_WRITE);
  if (f) { f.write((uint8_t*)&params, sizeof(SavedParams)); f.close(); Serial.println("Params saved."); }
}

// =====================================================================
//  RS485 PROBES
// =====================================================================

Probe probe1(1);
Probe probe2(2);
unsigned long lastRS485Time = 0;
int currentProbeID = 1;
bool readCondState = true;

void updateProbes() {
  if (millis() - lastRS485Time < 1000) return;
  uint16_t reg = readCondState ? ADDR_COND : ADDR_TEMP;
  Probe* p = (currentProbeID == 1) ? &probe1 : &probe2;
  Probe::sendRequest(currentProbeID, reg);
  float val = 0;
  if (Probe::getResponse(currentProbeID, val)) {
    if (readCondState) p->conductivity = val;
    else { p->temperature = val; p->updateSalinity(); }
  } else { p->setDisconnected(); }
  if (!readCondState) currentProbeID = (currentProbeID == 1) ? 2 : 1;
  readCondState = !readCondState;
  lastRS485Time = millis();
}

// =====================================================================
//  ANALOG READING
// =====================================================================

float readAnalogSensor(int pinIdx) {
  int rawADC = analogRead(analogPins[pinIdx]);
  float voltage = rawADC * VOLT_PER_BIT;
  float current_mA = (voltage / SENSE_RESISTOR_OHMS) * 1000.0;
  float result = 0.0;
  if (pinIdx == 0)                     result = (voltage / 10.0) * 100.0;
  else if (pinIdx == 1)                result = rawADC * 7.5 / 1120.0 - 2.5;
  else if (pinIdx >= 2 && pinIdx <= 3) result = rawADC * 7.5 / 887.0 - 2.5;
  else if (pinIdx >= 4)                result = (current_mA - 4.0) * (4.0 / 16.0);
  return max(0.0f, result);
}

// =====================================================================
//  ADC MUTEX
// =====================================================================

SemaphoreHandle_t adcMutex;

float safeAnalogRead(int pinIdx) {
  xSemaphoreTake(adcMutex, portMAX_DELAY);
  float val = readAnalogSensor(pinIdx);
  xSemaphoreGive(adcMutex);
  return val;
}

// =====================================================================
//  BUFFER HELPERS
// =====================================================================

float instVal[NUM_ROWS];

void pushSample(int row, float val) {
  if (isnan(val)) return;
  int maxN = params.avgPts[row];
  sensorBuf[row][sensorBufIdx[row]] = val;
  sensorBufIdx[row] = (sensorBufIdx[row] + 1) % maxN;
  if (sensorBufCount[row] < maxN) sensorBufCount[row]++;
}

float getAverage(int row) {
  int n = sensorBufCount[row];
  if (n == 0) return 0.0;
  float sum = 0;
  for (int i = 0; i < n; i++) sum += sensorBuf[row][i];
  return sum / n;
}

float getMax(int row) {
  int n = sensorBufCount[row];
  if (n == 0) return 0.0;
  float mx = sensorBuf[row][0];
  for (int i = 1; i < n; i++) if (sensorBuf[row][i] > mx) mx = sensorBuf[row][i];
  return mx;
}

// Count how many samples in the buffer exceed a threshold
int countAbove(int row, float thresh) {
  int n = sensorBufCount[row];
  int cnt = 0;
  for (int i = 0; i < n; i++) if (sensorBuf[row][i] > thresh) cnt++;
  return cnt;
}

void resetBuffer(int row) { sensorBufIdx[row] = 0; sensorBufCount[row] = 0; }

int percentToDAC(float pct) {
  float voltage = 2.0 + (constrain(pct, 0, 100) * 0.08);
  return (int)((voltage / 10.0) * 4095.0);
}

String sf(float v) { return isnan(v) ? "null" : String(v, 2); }

// =====================================================================
//  ALARM STATE
// =====================================================================

volatile bool hpPumpState   = false;
volatile bool hpAlarmActive = false;
volatile bool hpWarning     = false;
volatile unsigned long pumpOnTime = 0;  // millis() when pump was last turned on

// Individual alarm flags & diagnostic values
volatile bool  alarmHPInst     = false;
volatile float alarmHPInstVal  = 0;
volatile int   alarmHPInstCnt  = 0;  // how many samples exceeded
volatile bool  alarmHPAvg      = false;
volatile float alarmHPAvgVal   = 0;
volatile bool  alarmLowSW      = false;
volatile float alarmLowSWVal   = 0;
volatile bool  alarmLowFlow    = false;
volatile float alarmLowFlowVal = 0;

volatile bool hpMonitorReady = false;
SemaphoreHandle_t hpMutex;

// =====================================================================
//  HP STEPPER PID
// =====================================================================

bool hpRegulating = false;
bool manualStepperMode = true;
float hpPrevError = 0, hpPrevPrevError = 0;

bool stepperEnabled = false;
bool stepperDir = true;
long stepperTargetSteps = 0;
long stepperCurrentSteps = 0;
unsigned long lastStepMicros = 0;
const int stepDelayMicroseconds = 2500;
bool stepPinState = false;

void handleStepper() {
  if (!stepperEnabled || stepperCurrentSteps >= stepperTargetSteps) return;
  unsigned long now = micros();
  if (now - lastStepMicros >= (unsigned long)stepDelayMicroseconds) {
    lastStepMicros = now;
    stepPinState = !stepPinState;
    digitalWrite(pinStep, stepPinState ? HIGH : LOW);
    if (!stepPinState) {
      stepperCurrentSteps++;
      if (stepperCurrentSteps >= stepperTargetSteps) {
        stepperTargetSteps = 0;
        stepperCurrentSteps = 0;
        stepperEnabled = false;
        digitalWrite(pinEnable, HIGH);
      }
    }
  }
}

unsigned long lastHPPIDTime = 0;

void computeHPPID() {
  if (!hpRegulating || hpAlarmActive || manualStepperMode) return;
  if (millis() - lastHPPIDTime < 1000) return;
  lastHPPIDTime = millis();

  float avg;
  xSemaphoreTake(hpMutex, portMAX_DELAY);
  avg = getAverage(HP_P);
  xSemaphoreGive(hpMutex);

  float error = params.hpTarget - avg;
  if (fabs(error) <= params.hpDeadband) {
    stepperEnabled = false;
    digitalWrite(pinEnable, HIGH);
    return;
  }

  float dU = params.hpKp * (error - hpPrevError)
           + params.hpKi * error
           + params.hpKd * (error - 2.0f * hpPrevError + hpPrevPrevError);
  hpPrevPrevError = hpPrevError;
  hpPrevError = error;

  int steps = constrain((int)round(dU), -50, 50);
  if (steps == 0) return;

  if (steps > 0) stepperDir = false; // CW = increase
  else { stepperDir = true; steps = -steps; }

  stepperEnabled = true;
  digitalWrite(pinEnable, LOW);
  digitalWrite(pinDir, stepperDir ? HIGH : LOW);
  stepperTargetSteps = steps;
  stepperCurrentSteps = 0;
}

// =====================================================================
//  BRINE PRESSURE PID
// =====================================================================

float brLastError = 0, brIntegralSum = 0, brPidOutput = 0;
unsigned long lastBrPIDTime = 0;

void computeBrinePID() {
  if (params.forceValveBrine || !hpPumpState) return;
  unsigned long now = millis();
  float dt = (now - lastBrPIDTime) / 1000.0;
  if (dt <= 0.1) return;
  lastBrPIDTime = now;
  float setpoint = getAverage(SW_P);
  float input    = getAverage(BR_P);
  float error    = input - setpoint;
  brIntegralSum = constrain(brIntegralSum + error * dt, -50.0f, 50.0f);
  float deriv = (error - brLastError) / dt;
  brPidOutput = constrain(params.brKp * error + params.brKi * brIntegralSum + params.brKd * deriv, 0.0f, 100.0f);
  brLastError = error;
  outValues[0] = brPidOutput;
  analogWrite(outputPins[0], percentToDAC(outValues[0]));
}

// =====================================================================
//  BRINE SALINITY PID
// =====================================================================

float salLastError = 0, salIntegralSum = 0, salPidOutput = 0;
unsigned long lastSalPIDTime = 0;

void computeSalinityPID() {
  if (params.forceValveFeedback || !hpPumpState) return;
  unsigned long now = millis();
  float dt = (now - lastSalPIDTime) / 1000.0;
  if (dt <= 0.1) return;
  lastSalPIDTime = now;
  float input = getAverage(BR_S);
  if (isnan(input) || sensorBufCount[BR_S] == 0) return;
  float error = params.salTarget - input;
  salIntegralSum = constrain(salIntegralSum + error * dt, -50.0f, 50.0f);
  float deriv = (error - salLastError) / dt;
  salPidOutput = constrain(params.salKp * error + params.salKi * salIntegralSum + params.salKd * deriv, 0.0f, 100.0f);
  salLastError = error;
  outValues[1] = salPidOutput;
  analogWrite(outputPins[1], percentToDAC(outValues[1]));
}

// =====================================================================
//  CORE 0 — HP SAFETY MONITOR (10 Hz)
// =====================================================================

const int HP_WARMUP_SAMPLES = 20;
volatile int hpWarmupCount = 0;

// Called whenever the pump goes OFF for ANY reason (alarm, user toggle, etc.)
// Stops HP regulation, disengages stepper, and forces brine valves to hold.
void stopAllRegulation() {
  hpRegulating = false;
  manualStepperMode = true;
  stepperEnabled = false;
  digitalWrite(pinEnable, HIGH);
  // Reset PID integrators so they don't wind up while stopped
  brIntegralSum = 0; brLastError = 0;
  salIntegralSum = 0; salLastError = 0;
  hpPrevError = 0; hpPrevPrevError = 0;
}

void killPump() {
  if (hpPumpState) {
    hpPumpState = false;
    digitalWrite(pinRelayHPPump, LOW);
    stopAllRegulation();

    // Pressure drop: rotate 400 steps CCW to relieve pressure
    stepperDir = true;
    digitalWrite(pinDir, HIGH);
    stepperEnabled = true;
    digitalWrite(pinEnable, LOW);
    stepperTargetSteps = 400;
    stepperCurrentSteps = 0;
  }
}

void hpMonitorTask(void* pvParam) {
  while (!hpMonitorReady) { vTaskDelay(pdMS_TO_TICKS(50)); }
  TickType_t xLast = xTaskGetTickCount();
  while (true) {
    float hp = safeAnalogRead(0);

    if (xSemaphoreTake(hpMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      instVal[HP_P] = hp;
      pushSample(HP_P, hp);

      float avg = getAverage(HP_P);
      float mx  = getMax(HP_P);

      if (hpWarmupCount < HP_WARMUP_SAMPLES) {
        hpWarmupCount++;
      } else {
        // --- HP instantaneous: need >= hpInstMinCount samples over threshold ---
        int overCount = countAbove(HP_P, params.hpInstThresh);
        if (overCount >= params.hpInstMinCount) {
          alarmHPInst = true;
          hpAlarmActive = true;
          alarmHPInstVal = hp;
          alarmHPInstCnt = overCount;
        }

        // --- HP average ---
        if (avg > params.hpAvgThresh) {
          alarmHPAvg = true;
          hpAlarmActive = true;
          alarmHPAvgVal = avg;
        }

        // --- Warning on max ---
        hpWarning = (mx > params.hpWarnThresh);
      }

      // --- SW pressure too low (check avg from Core 1 buffer — safe under mutex) ---
      if (hpPumpState && sensorBufCount[SW_P] >= 3) {
        float swAvg = getAverage(SW_P);
        if (swAvg < params.swPressureMin) {
          alarmLowSW = true;
          hpAlarmActive = true;
          alarmLowSWVal = swAvg;
        }
      }

      // --- HP flow too low (check avg from Core 1 buffer) ---
      // Skip during ramp-up period after pump start
      if (hpPumpState && sensorBufCount[HP_F] >= 3
          && (millis() - pumpOnTime) >= (unsigned long)(params.flowAlarmDelay * 1000)) {
        float hpFlowAvg = getAverage(HP_F);
        if (hpFlowAvg < params.hpFlowMin) {
          alarmLowFlow = true;
          hpAlarmActive = true;
          alarmLowFlowVal = hpFlowAvg;
        }
      }

      if (hpAlarmActive) killPump();

      xSemaphoreGive(hpMutex);
    }
    vTaskDelayUntil(&xLast, pdMS_TO_TICKS(100));
  }
}

// =====================================================================
//  TIMING
// =====================================================================

unsigned long lastSensorTime  = 0;
unsigned long lastSerialTime  = 0;
unsigned long lastLogTime     = 0;
const unsigned long sensorInterval  = 1000;
const unsigned long serialInterval  = 5000;
const unsigned long logInterval     = 60000;

// =====================================================================
//  SERIAL REPORT
// =====================================================================

void printSerialReport() {
  Serial.println();
  Serial.println(F("========================================================================"));
  Serial.println(F("                     DESALINATOR STATUS REPORT                          "));
  Serial.println(F("========================================================================"));
  Serial.printf("  %-24s %8s  %8s  %4s\n", "Sensor", "Inst.", "Avg", "Pts");
  Serial.println(F("------------------------------------------------------------------------"));

  for (int g = 0; g < 3; g++) {
    Serial.printf("  [ %s ]\n", groups[g].title);
    for (int i = 0; i < groups[g].count; i++) {
      int r = groups[g].startRow + i;
      char label[30];
      snprintf(label, sizeof(label), "  %s (%s)", rowNames[r], rowUnits[r]);
      if (r == HP_P) {
        float avg, mx;
        xSemaphoreTake(hpMutex, portMAX_DELAY);
        avg = getAverage(HP_P); mx = getMax(HP_P);
        xSemaphoreGive(hpMutex);
        Serial.printf("  %-24s %8.2f  %8.2f  %3d   Max: %6.2f\n",
                       label, instVal[r], avg, sensorBufCount[r], mx);
      } else {
        Serial.printf("  %-24s %8.2f  %8.2f  %3d\n",
                       label, instVal[r], getAverage(r), sensorBufCount[r]);
      }
    }
    // After HP section, print computed fresh water flow
    if (g == 1) {
      float fwInst = instVal[HP_F] - instVal[BR_F];
      float fwAvg  = getAverage(HP_F) - getAverage(BR_F);
      Serial.printf("  %-24s %8.2f  %8.2f  (computed)\n", "  Fresh water (L/min)", fwInst, fwAvg);
    }
    Serial.println(F("------------------------------------------------------------------------"));
  }

  Serial.printf("  HP Pump: %-4s | Alarm: %-3s | Regulating: %-3s | Manual: %-3s\n",
    hpPumpState?"ON":"OFF", hpAlarmActive?"YES":"NO",
    hpRegulating?"YES":"NO", manualStepperMode?"YES":"NO");
  Serial.printf("  Brine Valve: %5.1f%%   Feedback Valve: %5.1f%%\n", outValues[0], outValues[1]);
  if (hpWarning) Serial.println(F("  >>> WARNING: HP Max pressure above warning threshold! <<<"));
  if (alarmHPInst) Serial.printf("  >>> ALARM HP INST: %d samples > %.1f bar (last: %.2f) <<<\n",
    alarmHPInstCnt, params.hpInstThresh, alarmHPInstVal);
  if (alarmHPAvg) Serial.printf("  >>> ALARM HP AVG: %.2f bar > %.1f bar <<<\n",
    alarmHPAvgVal, params.hpAvgThresh);
  if (alarmLowSW) Serial.printf("  >>> ALARM LOW SW PRESSURE: avg %.2f bar < %.1f bar <<<\n",
    alarmLowSWVal, params.swPressureMin);
  if (alarmLowFlow) Serial.printf("  >>> ALARM LOW HP FLOW: avg %.2f L/min < %.1f L/min <<<\n",
    alarmLowFlowVal, params.hpFlowMin);
  Serial.println(F("========================================================================\n"));
}

// =====================================================================
//  SETUP
// =====================================================================

void setup() {
  delay(1500);
  Serial.begin(115200);
  RS485.begin(19200, HALFDUPLEX);
  analogReadResolution(11);

  for (int i = 0; i < 2; i++) { pinMode(outputPins[i], OUTPUT); analogWrite(outputPins[i], percentToDAC(0)); }
  for (int i = 0; i < 6; i++) pinMode(analogPins[i], INPUT);
  pinMode(pinRelayHPPump, OUTPUT); digitalWrite(pinRelayHPPump, LOW);
  pinMode(pinEnable, OUTPUT); digitalWrite(pinEnable, HIGH);
  pinMode(pinDir, OUTPUT);    digitalWrite(pinDir, HIGH);
  pinMode(pinStep, OUTPUT);   digitalWrite(pinStep, LOW);

  memset(sensorBuf, 0, sizeof(sensorBuf));
  memset(sensorBufIdx, 0, sizeof(sensorBufIdx));
  memset(sensorBufCount, 0, sizeof(sensorBufCount));
  memset(instVal, 0, sizeof(instVal));

  if (SD.begin(SD_CS)) {
    Serial.println("SD Card ready.");
    if (!SD.exists("/logs")) SD.mkdir("/logs");
    loadParams();
  } else {
    Serial.println("SD Card FAILED. Using defaults.");
    defaultParams();
  }

  if (params.forceValveBrine) {
    outValues[0] = params.forcedBrineVal;
    analogWrite(outputPins[0], percentToDAC(outValues[0]));
  }
  if (params.forceValveFeedback) {
    outValues[1] = params.forcedFeedbackVal;
    analogWrite(outputPins[1], percentToDAC(outValues[1]));
  }

  hpMutex  = xSemaphoreCreateMutex();
  adcMutex = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(hpMonitorTask, "HP_Safety", 4096, NULL, 2, NULL, 0);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password);
  MDNS.begin("desalinator");
  dnsServer.start(53, "*", WiFi.softAPIP());

  server.on("/",            handleRoot);
  server.on("/getdata",     handleGetData);
  server.on("/saveparams",  HTTP_POST, handleSaveParams);
  server.on("/togglepump",  HTTP_POST, handleTogglePump);
  server.on("/clearalarm",  HTTP_POST, handleClearAlarm);
  server.on("/togglereg",   HTTP_POST, handleToggleReg);
  server.on("/manualmode",  HTTP_POST, handleManualMode);
  server.on("/setstepper",  HTTP_POST, handleSetStepper);
  server.on("/droppressure", HTTP_POST, handleDropPressure);
  server.on("/listlogs",    handleListLogs);
  server.on("/download",    handleDownload);
  server.begin();

  hpMonitorReady = true;
  Serial.println("Desalinator system running.");
}

// =====================================================================
//  MAIN LOOP
// =====================================================================

void loop() {
  dnsServer.processNextRequest();
  server.handleClient();
  handleStepper();
  updateProbes();
  computeHPPID();
  computeBrinePID();
  computeSalinityPID();

  if (millis() - lastSensorTime >= sensorInterval) {
    lastSensorTime = millis();
    for (int r = 0; r < NUM_ROWS; r++) {
      if (r == HP_P) continue;
      int ai = rowToAnalog[r];
      if (ai >= 0) { float v = safeAnalogRead(ai); instVal[r] = v; pushSample(r, v); }
    }
    instVal[SW_C] = probe2.conductivity; pushSample(SW_C, probe2.conductivity);
    instVal[SW_T] = probe2.temperature;  pushSample(SW_T, probe2.temperature);
    instVal[SW_S] = probe2.salinity;     pushSample(SW_S, probe2.salinity);
    instVal[BR_C] = probe1.conductivity; pushSample(BR_C, probe1.conductivity);
    instVal[BR_T] = probe1.temperature;  pushSample(BR_T, probe1.temperature);
    instVal[BR_S] = probe1.salinity;     pushSample(BR_S, probe1.salinity);
  }

  if (millis() - lastSerialTime >= serialInterval) { lastSerialTime = millis(); printSerialReport(); }
  if (millis() - lastLogTime >= logInterval) { lastLogTime = millis(); logToSD(); }
}

// =====================================================================
//  WEB HANDLERS
// =====================================================================

void handleGetData() {
  RTC.read();
  char ts[25];
  sprintf(ts, "%04d-%02d-%02d %02d:%02d:%02d",
    RTC.getYear(), RTC.getMonth(), RTC.getMonthDay(),
    RTC.getHour(), RTC.getMinute(), RTC.getSecond());

  String j = "{\"time\":\"" + String(ts) + "\",";
  j += "\"pump\":" + String(hpPumpState?"true":"false") + ",";

  // Alarm object with all types
  j += "\"alarm\":{\"active\":" + String(hpAlarmActive?"true":"false");
  j += ",\"hpInst\":" + String(alarmHPInst?"true":"false") + ",\"hpInstVal\":" + String(alarmHPInstVal,2) + ",\"hpInstCnt\":" + String(alarmHPInstCnt);
  j += ",\"hpAvg\":" + String(alarmHPAvg?"true":"false") + ",\"hpAvgVal\":" + String(alarmHPAvgVal,2);
  j += ",\"lowSW\":" + String(alarmLowSW?"true":"false") + ",\"lowSWVal\":" + String(alarmLowSWVal,2);
  j += ",\"lowFlow\":" + String(alarmLowFlow?"true":"false") + ",\"lowFlowVal\":" + String(alarmLowFlowVal,2);
  j += "},";
  j += "\"warning\":" + String(hpWarning?"true":"false") + ",";

  j += "\"hpReg\":" + String(hpRegulating?"true":"false") + ",";
  j += "\"manStep\":" + String(manualStepperMode?"true":"false") + ",";
  j += "\"stepper\":{\"en\":" + String(stepperEnabled?"true":"false");
  j += ",\"dir\":" + String(stepperDir?"true":"false");
  j += ",\"rem\":" + String(max(0L, stepperTargetSteps - stepperCurrentSteps)) + "},";

  j += "\"rows\":[";
  for (int r = 0; r < NUM_ROWS; r++) {
    float avg;
    if (r == HP_P) {
      xSemaphoreTake(hpMutex, portMAX_DELAY);
      avg = getAverage(HP_P); float mx = getMax(HP_P);
      xSemaphoreGive(hpMutex);
      j += "{\"i\":" + sf(instVal[r]) + ",\"a\":" + sf(avg) + ",\"p\":" + String(params.avgPts[r])
         + ",\"n\":" + String(sensorBufCount[r]) + ",\"mx\":" + sf(mx) + "}";
    } else {
      avg = getAverage(r);
      j += "{\"i\":" + sf(instVal[r]) + ",\"a\":" + sf(avg) + ",\"p\":" + String(params.avgPts[r])
         + ",\"n\":" + String(sensorBufCount[r]) + "}";
    }
    if (r < NUM_ROWS - 1) j += ",";
  }
  j += "],";

  j += "\"hpPid\":{\"kp\":" + String(params.hpKp,3) + ",\"ki\":" + String(params.hpKi,3)
     + ",\"kd\":" + String(params.hpKd,3) + ",\"tgt\":" + String(params.hpTarget,2)
     + ",\"db\":" + String(params.hpDeadband,2) + "},";

  j += "\"hpTh\":{\"inst\":" + String(params.hpInstThresh,2) + ",\"avg\":" + String(params.hpAvgThresh,2)
     + ",\"warn\":" + String(params.hpWarnThresh,2)
     + ",\"swMin\":" + String(params.swPressureMin,2) + ",\"flowMin\":" + String(params.hpFlowMin,2)
     + ",\"instCnt\":" + String(params.hpInstMinCount)
     + ",\"flowDly\":" + String(params.flowAlarmDelay) + "},";

  j += "\"brPid\":{\"kp\":" + String(params.brKp,3) + ",\"ki\":" + String(params.brKi,3)
     + ",\"kd\":" + String(params.brKd,3) + ",\"force\":" + String(params.forceValveBrine?"true":"false")
     + ",\"fval\":" + String(params.forcedBrineVal,1) + ",\"out\":" + String(brPidOutput,1) + "},";

  j += "\"salPid\":{\"kp\":" + String(params.salKp,3) + ",\"ki\":" + String(params.salKi,3)
     + ",\"kd\":" + String(params.salKd,3) + ",\"tgt\":" + String(params.salTarget,2)
     + ",\"force\":" + String(params.forceValveFeedback?"true":"false")
     + ",\"fval\":" + String(params.forcedFeedbackVal,1) + ",\"out\":" + String(salPidOutput,1) + "},";

  j += "\"valves\":{\"a5\":" + String(outValues[0],1) + ",\"a7\":" + String(outValues[1],1) + "}}";

  server.send(200, "application/json", j);
}

void handleSaveParams() {
  for (int r = 0; r < NUM_ROWS; r++) {
    String key = "ap" + String(r);
    if (server.hasArg(key)) {
      int nv = constrain(server.arg(key).toInt(), 1, MAX_AVG);
      if (nv != params.avgPts[r]) { params.avgPts[r] = nv; resetBuffer(r); if (r == HP_P) hpWarmupCount = 0; }
    }
  }

  if (server.hasArg("hpKp")) params.hpKp = server.arg("hpKp").toFloat();
  if (server.hasArg("hpKi")) params.hpKi = server.arg("hpKi").toFloat();
  if (server.hasArg("hpKd")) params.hpKd = server.arg("hpKd").toFloat();
  if (server.hasArg("hpTgt")) params.hpTarget = server.arg("hpTgt").toFloat();
  if (server.hasArg("hpDb")) params.hpDeadband = server.arg("hpDb").toFloat();
  if (server.hasArg("hpIT")) params.hpInstThresh = server.arg("hpIT").toFloat();
  if (server.hasArg("hpAT")) params.hpAvgThresh = server.arg("hpAT").toFloat();
  if (server.hasArg("hpWT")) params.hpWarnThresh = server.arg("hpWT").toFloat();
  if (server.hasArg("swMin")) params.swPressureMin = server.arg("swMin").toFloat();
  if (server.hasArg("flowMin")) params.hpFlowMin = server.arg("flowMin").toFloat();
  if (server.hasArg("instCnt")) params.hpInstMinCount = constrain(server.arg("instCnt").toInt(), 2, MAX_AVG);
  if (server.hasArg("flowDly")) params.flowAlarmDelay = constrain(server.arg("flowDly").toInt(), 0, 300);

  if (server.hasArg("brKp")) params.brKp = server.arg("brKp").toFloat();
  if (server.hasArg("brKi")) params.brKi = server.arg("brKi").toFloat();
  if (server.hasArg("brKd")) params.brKd = server.arg("brKd").toFloat();
  params.forceValveBrine = server.hasArg("brForce");
  if (params.forceValveBrine && server.hasArg("brFVal")) {
    params.forcedBrineVal = server.arg("brFVal").toFloat();
    outValues[0] = params.forcedBrineVal;
    analogWrite(outputPins[0], percentToDAC(outValues[0]));
  }

  if (server.hasArg("salKp")) params.salKp = server.arg("salKp").toFloat();
  if (server.hasArg("salKi")) params.salKi = server.arg("salKi").toFloat();
  if (server.hasArg("salKd")) params.salKd = server.arg("salKd").toFloat();
  if (server.hasArg("salTgt")) params.salTarget = server.arg("salTgt").toFloat();
  params.forceValveFeedback = server.hasArg("salForce");
  if (params.forceValveFeedback && server.hasArg("salFVal")) {
    params.forcedFeedbackVal = server.arg("salFVal").toFloat();
    outValues[1] = params.forcedFeedbackVal;
    analogWrite(outputPins[1], percentToDAC(outValues[1]));
  }

  saveParams();
  server.send(200, "text/plain", "OK");
}

void handleTogglePump() {
  if (hpAlarmActive) { server.send(200, "text/plain", "ALARM"); return; }
  hpPumpState = !hpPumpState;
  if (hpPumpState) {
    pumpOnTime = millis();
  } else {
    stopAllRegulation();
  }
  digitalWrite(pinRelayHPPump, hpPumpState ? HIGH : LOW);
  server.send(200, "text/plain", hpPumpState ? "1" : "0");
}

void handleClearAlarm() {
  alarmHPInst = false; alarmHPAvg = false;
  alarmLowSW = false; alarmLowFlow = false;
  hpAlarmActive = false; hpWarning = false;
  alarmHPInstVal = 0; alarmHPAvgVal = 0;
  alarmLowSWVal = 0; alarmLowFlowVal = 0;
  alarmHPInstCnt = 0;
  hpWarmupCount = 0;
  server.send(200, "text/plain", "OK");
}

void handleToggleReg() {
  if (manualStepperMode) manualStepperMode = false;
  hpRegulating = !hpRegulating;
  if (hpRegulating) { hpPrevError = 0; hpPrevPrevError = 0; }
  else { stepperEnabled = false; digitalWrite(pinEnable, HIGH); }
  server.send(200, "text/plain", hpRegulating ? "1" : "0");
}

void handleManualMode() {
  hpRegulating = false;
  manualStepperMode = true;
  stepperEnabled = false;
  digitalWrite(pinEnable, HIGH);
  server.send(200, "text/plain", "OK");
}

void handleSetStepper() {
  if (!manualStepperMode) { server.send(200, "text/plain", "NOT_MANUAL"); return; }
  if (server.hasArg("enable")) { stepperEnabled = (server.arg("enable") == "1"); digitalWrite(pinEnable, stepperEnabled ? LOW : HIGH); }
  if (server.hasArg("dir")) { stepperDir = (server.arg("dir") == "1"); digitalWrite(pinDir, stepperDir ? HIGH : LOW); }
  if (server.hasArg("steps")) { long s = server.arg("steps").toInt(); if (s > 0 && stepperEnabled) { stepperTargetSteps = s; stepperCurrentSteps = 0; } }
  server.send(200, "text/plain", "OK");
}

void handleDropPressure() {
  // Emergency pressure drop: stop any ongoing regulation, then rotate 400 steps CCW
  hpRegulating = false;
  manualStepperMode = true;

  // Force direction CCW (forward = decrease pressure) and run 400 steps
  stepperDir = true;
  digitalWrite(pinDir, HIGH);
  stepperEnabled = true;
  digitalWrite(pinEnable, LOW);
  stepperTargetSteps = 400;
  stepperCurrentSteps = 0;

  server.send(200, "text/plain", "OK");
}

// =====================================================================
//  SD LOGGING — daily CSV, semicolon-separated, with full header
// =====================================================================

String getDailyLogPath() {
  RTC.read();
  char path[40];
  sprintf(path, "/logs/%04d-%02d-%02d_datalog.csv", RTC.getYear(), RTC.getMonth(), RTC.getMonthDay());
  return String(path);
}

void logToSD() {
  String path = getDailyLogPath();
  bool isNew = !SD.exists(path.c_str());
  File f = SD.open(path.c_str(), FILE_APPEND);
  if (!f) return;

  if (isNew) {
    f.println("timestamp;sw_pressure_bar;sw_flow_Lmin;sw_cond_uScm;sw_temp_C;sw_sal_PSU;"
              "hp_pressure_bar;hp_flow_Lmin;fw_flow_Lmin;"
              "br_pressure_bar;br_flow_Lmin;br_cond_uScm;br_temp_C;br_sal_PSU;"
              "brine_valve_pct;brine_PID_out;brine_mode;brine_target;"
              "feedback_valve_pct;sal_PID_out;feedback_mode;sal_target;"
              "hp_PID_mode;hp_target;"
              "warning;alarm;alarm_cause");
  }

  RTC.read();
  char ts[25];
  sprintf(ts, "%04d-%02d-%02d %02d:%02d:%02d",
    RTC.getYear(), RTC.getMonth(), RTC.getMonthDay(),
    RTC.getHour(), RTC.getMinute(), RTC.getSecond());

  // Sensor averages + computed fresh water flow
  float fwFlow = getAverage(HP_F) - getAverage(BR_F);
  f.printf("%s;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f",
    ts,
    getAverage(SW_P), getAverage(SW_F), getAverage(SW_C), getAverage(SW_T), getAverage(SW_S),
    getAverage(HP_P), getAverage(HP_F), fwFlow,
    getAverage(BR_P), getAverage(BR_F), getAverage(BR_C), getAverage(BR_T), getAverage(BR_S));

  // Brine pressure valve + target
  f.printf(";%.1f;%.1f;%s;%.2f",
    outValues[0], brPidOutput,
    params.forceValveBrine ? "FORCED" : "PID",
    params.forceValveBrine ? params.forcedBrineVal : getAverage(SW_P));  // setpoint is SW_P avg when PID

  // Feedback valve + salinity target
  f.printf(";%.1f;%.1f;%s;%.2f",
    outValues[1], salPidOutput,
    params.forceValveFeedback ? "FORCED" : "PID",
    params.salTarget);

  // HP stepper PID + target
  f.printf(";%s;%.2f",
    hpRegulating ? "REG" : (manualStepperMode ? "MANUAL" : "OFF"),
    params.hpTarget);

  // Warning
  f.printf(";%s", hpWarning ? "ON" : "OFF");

  // Alarm status + cause
  if (hpAlarmActive) {
    String cause = "";
    if (alarmHPInst)  cause += "HP_INST(" + String(alarmHPInstVal,1) + "bar/" + String(alarmHPInstCnt) + "samples) ";
    if (alarmHPAvg)   cause += "HP_AVG(" + String(alarmHPAvgVal,1) + "bar) ";
    if (alarmLowSW)   cause += "LOW_SW(" + String(alarmLowSWVal,2) + "bar) ";
    if (alarmLowFlow) cause += "LOW_FLOW(" + String(alarmLowFlowVal,1) + "L/min) ";
    cause.trim();
    f.printf(";ALARM;%s", cause.c_str());
  } else {
    f.print(";OFF;");
  }

  f.println();
  f.close();
}

// =====================================================================
//  LOG FILE LISTING & DOWNLOAD
// =====================================================================

void handleListLogs() {
  String j = "[";
  File dir = SD.open("/logs");
  bool first = true;
  if (dir && dir.isDirectory()) {
    File entry = dir.openNextFile();
    while (entry) {
      if (!entry.isDirectory()) {
        if (!first) j += ",";
        j += "\"" + String(entry.name()) + "\"";
        first = false;
      }
      entry = dir.openNextFile();
    }
  }
  j += "]";
  server.send(200, "application/json", j);
}

void handleDownload() {
  if (!server.hasArg("file")) { server.send(400, "text/plain", "No file specified"); return; }
  String fname = server.arg("file");
  // Security: strip any path traversal, only allow files in /logs/
  if (fname.indexOf("..") >= 0) { server.send(403, "text/plain", "Forbidden"); return; }
  String fullPath = "/logs/" + fname;
  File f = SD.open(fullPath.c_str(), FILE_READ);
  if (!f) { server.send(404, "text/plain", "File not found"); return; }
  server.sendHeader("Content-Disposition", "attachment; filename=\"" + fname + "\"");
  server.streamFile(f, "text/csv");
  f.close();
}

// =====================================================================
//  HTML DASHBOARD
// =====================================================================

void handleRoot() {
  String html = R"=====(
<!DOCTYPE html><html><head>
<meta charset='UTF-8'><meta name='viewport' content='width=device-width,initial-scale=1.0'>
<title>Desalinator</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:'Segoe UI',sans-serif;background:#e9eff5;padding:10px;display:flex;justify-content:center}
.wrap{width:100%;max-width:720px}
.card{background:#fff;padding:14px;border-radius:10px;box-shadow:0 2px 8px rgba(0,0,0,.12);margin-bottom:12px}
h3{font-size:1.05rem;margin-bottom:8px;color:#2c3e50}
table{width:100%;border-collapse:collapse;font-size:.78rem}
th,td{padding:4px 5px;text-align:right;border-bottom:1px solid #eee}
th{font-weight:600;color:#555;border-bottom:2px solid #3498db}
td:first-child,th:first-child{text-align:left}
.grp{background:#f0f7ff;font-weight:700;color:#2c3e50;text-align:left!important;font-size:.82rem}
.mono{font-family:monospace}
.val{color:#7f8c8d}
.avg{color:#2980b9}
.bld .val,.bld .avg{font-weight:700}
.mx{color:#e67e22;font-weight:700}
input[type=number]{width:52px;padding:3px;border:1px solid #ccc;border-radius:3px;font-size:.78rem;text-align:center}
.sm-inp{width:60px}
button,.btn{display:inline-block;padding:8px 14px;border:none;border-radius:5px;cursor:pointer;font-weight:600;font-size:.82rem;color:#fff;transition:background .2s}
.btn-red{background:#e74c3c}.btn-green{background:#27ae60}.btn-blue{background:#3498db}
.btn-gray{background:#95a5a6}.btn-orange{background:#e67e22}
.btn-block{display:block;width:100%;padding:10px;margin-top:8px}
.row-flex{display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin:6px 0}
.row-flex label{font-size:.8rem;color:#555;min-width:30px}
.alarm-box{background:#e74c3c;color:#fff;padding:10px;border-radius:6px;margin:8px 0;font-weight:700;text-align:center;font-size:.82rem;display:none}
.warn-box{background:#f39c12;color:#fff;padding:8px;border-radius:6px;margin:8px 0;font-weight:700;text-align:center;display:none}
.status-line{font-size:.78rem;color:#7f8c8d;margin:3px 0}
hr{border:none;border-top:1px solid #e0e0e0;margin:10px 0}
.sec-title{font-size:.88rem;font-weight:700;color:#2c3e50;margin:8px 0 4px}
#espTime{text-align:center;font-family:monospace;font-size:.75rem;color:#888;padding:6px}
.log-list{max-height:180px;overflow-y:auto;font-size:.78rem;margin-top:6px}
.log-list a{display:block;padding:4px 6px;color:#2980b9;text-decoration:none;border-bottom:1px solid #eee}
.log-list a:hover{background:#ecf0f1}
</style>
</head><body>
<div class='wrap'>

<!-- SENSOR TABLE -->
<div class='card'>
<h3>Desalinator Dashboard</h3>
<table>
<tr><th style='text-align:left'>Sensor</th><th>Inst.</th><th>Avg</th><th>Avg pts</th><th>New pts</th><th></th></tr>

<tr><td class='grp' colspan='6'>Incoming Sea Water</td></tr>
<tr><td>Pressure (bar)</td><td class='mono val' id='v0'>--</td><td class='mono avg' id='a0'>--</td><td class='mono' id='p0'>-</td><td><input type='number' id='ap0' min='1' max='120'></td><td></td></tr>
<tr class='bld'><td>Flow (L/min)</td><td class='mono val' id='v1'>--</td><td class='mono avg' id='a1'>--</td><td class='mono' id='p1'>-</td><td><input type='number' id='ap1' min='1' max='120'></td><td></td></tr>
<tr><td>Conductivity (&micro;S/cm)</td><td class='mono val' id='v2'>--</td><td class='mono avg' id='a2'>--</td><td class='mono' id='p2'>-</td><td><input type='number' id='ap2' min='1' max='120'></td><td></td></tr>
<tr class='bld'><td>Temperature (&deg;C)</td><td class='mono val' id='v3'>--</td><td class='mono avg' id='a3'>--</td><td class='mono' id='p3'>-</td><td><input type='number' id='ap3' min='1' max='120'></td><td></td></tr>
<tr class='bld'><td>Salinity (PSU)</td><td class='mono val' id='v4'>--</td><td class='mono avg' id='a4'>--</td><td class='mono' id='p4'>-</td><td><input type='number' id='ap4' min='1' max='120'></td><td></td></tr>

<tr><td class='grp' colspan='6'>High Pressure Water</td></tr>
<tr class='bld'><td>Pressure (bar)</td><td class='mono val' id='v5'>--</td><td class='mono avg' id='a5'>--</td><td class='mono' id='p5'>-</td><td><input type='number' id='ap5' min='1' max='120'></td><td class='mono mx' id='mx5'>--</td></tr>
<tr class='bld'><td>Flow (L/min)</td><td class='mono val' id='v6'>--</td><td class='mono avg' id='a6'>--</td><td class='mono' id='p6'>-</td><td><input type='number' id='ap6' min='1' max='120'></td><td></td></tr>
<tr class='bld'><td>Fresh water flow (L/min)</td><td class='mono val' id='vFW'>--</td><td class='mono avg' id='aFW'>--</td><td class='mono' colspan='2' style='text-align:center;color:#888;font-style:italic'>computed</td><td></td></tr>

<tr><td class='grp' colspan='6'>Brine</td></tr>
<tr><td>Pressure (bar)</td><td class='mono val' id='v7'>--</td><td class='mono avg' id='a7'>--</td><td class='mono' id='p7'>-</td><td><input type='number' id='ap7' min='1' max='120'></td><td></td></tr>
<tr class='bld'><td>Flow (L/min)</td><td class='mono val' id='v8'>--</td><td class='mono avg' id='a8'>--</td><td class='mono' id='p8'>-</td><td><input type='number' id='ap8' min='1' max='120'></td><td></td></tr>
<tr><td>Conductivity (&micro;S/cm)</td><td class='mono val' id='v9'>--</td><td class='mono avg' id='a9'>--</td><td class='mono' id='p9'>-</td><td><input type='number' id='ap9' min='1' max='120'></td><td></td></tr>
<tr class='bld'><td>Temperature (&deg;C)</td><td class='mono val' id='v10'>--</td><td class='mono avg' id='a10'>--</td><td class='mono' id='p10'>-</td><td><input type='number' id='ap10' min='1' max='120'></td><td></td></tr>
<tr class='bld'><td>Salinity (PSU)</td><td class='mono val' id='v11'>--</td><td class='mono avg' id='a11'>--</td><td class='mono' id='p11'>-</td><td><input type='number' id='ap11' min='1' max='120'></td><td></td></tr>
</table>
</div>

<!-- ALARMS & PUMP -->
<div class='card'>
<div class='alarm-box' id='alarmBox'><span id='alarmText'></span><br>
  <button class='btn' style='background:#fff;color:#e74c3c;margin-top:6px' onclick='clearAlarm()'>Clear Alarm</button>
</div>
<div class='warn-box' id='warnBox'>WARNING: HP max pressure above warning threshold!</div>

<button id='pumpBtn' class='btn btn-red btn-block' onclick='togglePump()'>HP Pump: OFF</button>
<button class='btn btn-orange btn-block' onclick='dropPressure()' style='margin-top:6px'>Drop Pressure (400 steps CCW)</button>

<hr>
<div class='sec-title'>HP Safety Thresholds</div>
<div class='row-flex'>
  <label>Warning:</label><input type='number' step='0.1' id='hpWT' class='sm-inp'>
  <label>Inst. kill:</label><input type='number' step='0.1' id='hpIT' class='sm-inp'>
  <label>Min samples:</label><input type='number' step='1' id='instCnt' class='sm-inp' min='2'>
</div>
<div class='row-flex'>
  <label>Avg kill:</label><input type='number' step='0.1' id='hpAT' class='sm-inp'>
  <label>Min SW press.:</label><input type='number' step='0.01' id='swMin' class='sm-inp'>
  <label>Min HP flow:</label><input type='number' step='0.1' id='flowMin' class='sm-inp'>
  <label>Flow delay (s):</label><input type='number' step='1' id='flowDly' class='sm-inp' min='0'>
</div>

<hr>
<div class='sec-title'>HP Pressure Regulation (Stepper PID)</div>
<div class='row-flex'>
  <label>Target:</label><input type='number' step='0.1' id='hpTgt' class='sm-inp'>
  <label>Deadband:</label><input type='number' step='0.1' id='hpDb' class='sm-inp'>
</div>
<div class='row-flex'>
  <label>Kp:</label><input type='number' step='0.001' id='hpKp' class='sm-inp'>
  <label>Ki:</label><input type='number' step='0.001' id='hpKi' class='sm-inp'>
  <label>Kd:</label><input type='number' step='0.001' id='hpKd' class='sm-inp'>
</div>
<div class='row-flex' style='margin-top:6px'>
  <button id='regBtn' class='btn btn-gray' onclick='toggleReg()'>Regulation: OFF</button>
  <button id='manBtn' class='btn btn-orange' onclick='goManual()'>Manual stepper control</button>
</div>
<div class='status-line' id='regStatus'></div>

<div id='manualPanel' style='display:none;background:#fdf2e9;padding:10px;border-radius:6px;margin-top:8px'>
  <div class='sec-title'>Manual Stepper</div>
  <div class='row-flex'>
    <button id='stepEnBtn' class='btn btn-red' onclick='toggleStepEn()'>Motor: OFF</button>
    <button id='stepDirBtn' class='btn btn-gray' onclick='toggleStepDir()'>Counter-clockwise</button>
  </div>
  <div class='row-flex'>
    <label>Steps:</label><input type='number' id='stepCount' value='1' style='width:70px'>
    <button class='btn btn-blue' onclick='runStepper()'>Run</button>
    <span class='status-line' id='stepRem'>Remaining: 0</span>
  </div>
</div>
</div>

<!-- BRINE PIDS -->
<div class='card'>
<div class='sec-title'>Brine Pressure PID (Valve A0_5)</div>
<div class='row-flex'>
  <label>Kp:</label><input type='number' step='0.001' id='brKp' class='sm-inp'>
  <label>Ki:</label><input type='number' step='0.001' id='brKi' class='sm-inp'>
  <label>Kd:</label><input type='number' step='0.001' id='brKd' class='sm-inp'>
</div>
<div class='row-flex'>
  <label><input type='checkbox' id='brForce'> Force valve (%)</label>
  <input type='number' step='0.1' id='brFVal' class='sm-inp'>
  <span class='status-line' id='brOut'>Output: --</span>
</div>
<hr>
<div class='sec-title'>Brine Salinity PID (Valve A0_7)</div>
<div class='row-flex'>
  <label>Target PSU:</label><input type='number' step='0.1' id='salTgt' class='sm-inp'>
</div>
<div class='row-flex'>
  <label>Kp:</label><input type='number' step='0.001' id='salKp' class='sm-inp'>
  <label>Ki:</label><input type='number' step='0.001' id='salKi' class='sm-inp'>
  <label>Kd:</label><input type='number' step='0.001' id='salKd' class='sm-inp'>
</div>
<div class='row-flex'>
  <label><input type='checkbox' id='salForce'> Force valve (%)</label>
  <input type='number' step='0.1' id='salFVal' class='sm-inp'>
  <span class='status-line' id='salOut'>Output: --</span>
</div>
</div>

<!-- SAVE, LOGS, TIME -->
<div class='card' style='text-align:center'>
  <button class='btn btn-blue btn-block' onclick='saveAll()'>Save All Parameters</button>
  <div style='margin-top:12px'>
    <div class='sec-title' style='text-align:left'>CSV Log Files</div>
    <div class='log-list' id='logList'><em>Loading...</em></div>
  </div>
  <div id='espTime'>...</div>
</div>

</div>

<script>
let init=true, s_en=false, s_dir=true, manMode=true;
let cooldownUntil=0;
function startCooldown(){cooldownUntil=Date.now()+3000;}
function inCooldown(){return Date.now()<cooldownUntil;}
function fmt(v){return(v===null||v===undefined||isNaN(v))?'--':v.toFixed(2);}

function togglePump(){
  startCooldown();
  fetch('/togglepump',{method:'POST'}).then(r=>r.text()).then(t=>{
    if(t==='ALARM'){alert('Cannot start — clear alarm first!');return;}
    updPumpUI(t==='1');
  });
}
function updPumpUI(on){
  const b=document.getElementById('pumpBtn');
  b.className='btn btn-block '+(on?'btn-green':'btn-red');
  b.innerText=on?'HP Pump: ON':'HP Pump: OFF';
}
function clearAlarm(){fetch('/clearalarm',{method:'POST'});}
function dropPressure(){
  if(!confirm('Drop pressure? This will stop regulation and rotate 400 steps CCW.')) return;
  startCooldown();
  fetch('/droppressure',{method:'POST'});
}

function toggleReg(){
  startCooldown();
  fetch('/togglereg',{method:'POST'}).then(r=>r.text()).then(t=>{
    if(t==='1') manMode=false;
    updRegUI(t==='1');
  });
}
function updRegUI(on){
  const b=document.getElementById('regBtn');
  b.className='btn '+(on?'btn-green':'btn-gray');
  b.innerText=on?'Regulation: ON':'Regulation: OFF';
  document.getElementById('manualPanel').style.display=on?'none':(manMode?'block':'none');
}
function goManual(){
  startCooldown();
  fetch('/manualmode',{method:'POST'}).then(()=>{
    manMode=true; s_en=false;
    updRegUI(false);
    document.getElementById('manualPanel').style.display='block';
    updStepUI();
  });
}

function toggleStepEn(){if(!manMode)return;startCooldown();s_en=!s_en;fetch('/setstepper?enable='+(s_en?1:0),{method:'POST'});updStepUI();}
function toggleStepDir(){if(!manMode)return;startCooldown();s_dir=!s_dir;fetch('/setstepper?dir='+(s_dir?1:0),{method:'POST'});updStepUI();}
function runStepper(){if(!manMode||!s_en)return;fetch('/setstepper?steps='+(document.getElementById('stepCount').value||1),{method:'POST'});}
function updStepUI(){
  const eb=document.getElementById('stepEnBtn');
  eb.className='btn '+(s_en?'btn-green':'btn-red');
  eb.innerText=s_en?'Motor: ON':'Motor: OFF';
  document.getElementById('stepDirBtn').innerText=s_dir?'Counter-clockwise':'Clockwise';
}

function saveAll(){
  let fd=new URLSearchParams();
  for(let r=0;r<12;r++){let el=document.getElementById('ap'+r);if(el)fd.append('ap'+r,el.value);}
  fd.append('hpKp',document.getElementById('hpKp').value);
  fd.append('hpKi',document.getElementById('hpKi').value);
  fd.append('hpKd',document.getElementById('hpKd').value);
  fd.append('hpTgt',document.getElementById('hpTgt').value);
  fd.append('hpDb',document.getElementById('hpDb').value);
  fd.append('hpIT',document.getElementById('hpIT').value);
  fd.append('hpAT',document.getElementById('hpAT').value);
  fd.append('hpWT',document.getElementById('hpWT').value);
  fd.append('swMin',document.getElementById('swMin').value);
  fd.append('flowMin',document.getElementById('flowMin').value);
  fd.append('instCnt',document.getElementById('instCnt').value);
  fd.append('flowDly',document.getElementById('flowDly').value);
  fd.append('brKp',document.getElementById('brKp').value);
  fd.append('brKi',document.getElementById('brKi').value);
  fd.append('brKd',document.getElementById('brKd').value);
  if(document.getElementById('brForce').checked)fd.append('brForce','on');
  fd.append('brFVal',document.getElementById('brFVal').value);
  fd.append('salKp',document.getElementById('salKp').value);
  fd.append('salKi',document.getElementById('salKi').value);
  fd.append('salKd',document.getElementById('salKd').value);
  fd.append('salTgt',document.getElementById('salTgt').value);
  if(document.getElementById('salForce').checked)fd.append('salForce','on');
  fd.append('salFVal',document.getElementById('salFVal').value);
  fetch('/saveparams',{method:'POST',body:fd}).then(r=>r.text()).then(t=>{
    alert(t==='OK'?'Parameters saved!':'Save failed.');
  });
}

// Load log file list
function loadLogs(){
  fetch('/listlogs').then(r=>r.json()).then(files=>{
    const el=document.getElementById('logList');
    if(!files.length){el.innerHTML='<em>No log files yet.</em>';return;}
    // Sort descending (newest first)
    files.sort().reverse();
    el.innerHTML=files.map(f=>"<a href='/download?file="+encodeURIComponent(f)+"' download>"+f+"</a>").join('');
  }).catch(()=>{document.getElementById('logList').innerHTML='<em>Error loading.</em>';});
}
loadLogs();
setInterval(loadLogs, 30000); // refresh list every 30s

// Polling loop
setInterval(()=>{
  fetch('/getdata').then(r=>r.json()).then(d=>{
    document.getElementById('espTime').innerText=d.time;

    for(let r=0;r<12;r++){
      const row=d.rows[r];
      document.getElementById('v'+r).innerText=fmt(row.i);
      document.getElementById('a'+r).innerText=fmt(row.a);
      document.getElementById('p'+r).innerText=row.p;
    }
    if(d.rows[5].mx!==undefined) document.getElementById('mx5').innerText=fmt(d.rows[5].mx);

    // Fresh water flow = HP pump flow - Brine flow
    var fwInst = (d.rows[6].i !== null && d.rows[8].i !== null) ? d.rows[6].i - d.rows[8].i : null;
    var fwAvg  = (d.rows[6].a !== null && d.rows[8].a !== null) ? d.rows[6].a - d.rows[8].a : null;
    document.getElementById('vFW').innerText = fmt(fwInst);
    document.getElementById('aFW').innerText = fmt(fwAvg);

    // --- Alarm display with detailed causes ---
    const al=d.alarm;
    document.getElementById('alarmBox').style.display=al.active?'block':'none';
    document.getElementById('warnBox').style.display=(d.warning&&!al.active)?'block':'none';
    if(al.active){
      let lines=[];
      if(al.hpInst) lines.push('HP Instantaneous: '+al.hpInstCnt+' samples > threshold (last: '+al.hpInstVal.toFixed(2)+' bar)');
      if(al.hpAvg) lines.push('HP Average: '+al.hpAvgVal.toFixed(2)+' bar > threshold');
      if(al.lowSW) lines.push('SW Pressure too low: avg '+al.lowSWVal.toFixed(2)+' bar');
      if(al.lowFlow) lines.push('HP Flow too low: avg '+al.lowFlowVal.toFixed(2)+' L/min');
      document.getElementById('alarmText').innerText='ALARM — Pump disabled!\n'+lines.join('\n');
    }

    if(!inCooldown()){
      updPumpUI(d.pump);
      manMode=d.manStep;
      updRegUI(d.hpReg);
      document.getElementById('manualPanel').style.display=manMode?'block':'none';
      s_en=d.stepper.en; s_dir=d.stepper.dir;
      updStepUI();
    }

    document.getElementById('stepRem').innerText='Remaining: '+Math.max(0,d.stepper.rem);
    document.getElementById('regStatus').innerText=d.hpReg
      ?('PID active — Avg HP: '+fmt(d.rows[5].a)+' bar | Target: '+d.hpPid.tgt+' bar'):'';
    document.getElementById('brOut').innerText='Output: '+d.valves.a5.toFixed(1)+'%';
    document.getElementById('salOut').innerText='Output: '+d.valves.a7.toFixed(1)+'%';

    if(init){
      for(let r=0;r<12;r++) document.getElementById('ap'+r).value=d.rows[r].p;
      document.getElementById('hpKp').value=d.hpPid.kp;
      document.getElementById('hpKi').value=d.hpPid.ki;
      document.getElementById('hpKd').value=d.hpPid.kd;
      document.getElementById('hpTgt').value=d.hpPid.tgt;
      document.getElementById('hpDb').value=d.hpPid.db;
      document.getElementById('hpIT').value=d.hpTh.inst;
      document.getElementById('hpAT').value=d.hpTh.avg;
      document.getElementById('hpWT').value=d.hpTh.warn;
      document.getElementById('swMin').value=d.hpTh.swMin;
      document.getElementById('flowMin').value=d.hpTh.flowMin;
      document.getElementById('instCnt').value=d.hpTh.instCnt;
      document.getElementById('flowDly').value=d.hpTh.flowDly;
      document.getElementById('brKp').value=d.brPid.kp;
      document.getElementById('brKi').value=d.brPid.ki;
      document.getElementById('brKd').value=d.brPid.kd;
      document.getElementById('brForce').checked=d.brPid.force;
      document.getElementById('brFVal').value=d.brPid.fval;
      document.getElementById('salKp').value=d.salPid.kp;
      document.getElementById('salKi').value=d.salPid.ki;
      document.getElementById('salKd').value=d.salPid.kd;
      document.getElementById('salTgt').value=d.salPid.tgt;
      document.getElementById('salForce').checked=d.salPid.force;
      document.getElementById('salFVal').value=d.salPid.fval;
      init=false;
    }
  }).catch(e=>console.log('Fetch error:',e));
},2000);
</script>
</body></html>
)=====";
  server.send(200, "text/html", html);
}
