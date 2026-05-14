#include <SD.h>
#include <SPI.h>
#include <IntervalTimer.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------- OLED display ----------
#define OLED_WIDTH   128
#define OLED_HEIGHT   64
#define OLED_ADDR   0x3C   // most common; try 0x3D if blank

Adafruit_SSD1306 oled(OLED_WIDTH, OLED_HEIGHT, &Wire2, -1); // &Wire2 for i2c 2

// ---------- Pin definitions ----------

//----- External Inturrupt -----
constexpr uint8_t PICKUPCOIL_PIN    = 2;

//----- Digital Input -----
constexpr uint8_t IGNITION_PIN = 22;

//----- Digital Output -----
constexpr uint8_t INJECTOR_PIN = 4;


//----- PWM Output -----
constexpr uint8_t FUELPUMP_PIN = 7;
constexpr uint8_t O2HEATER_PIN = 8;

//----- Analog Input -----
constexpr uint8_t TPS_PIN      = A0;
constexpr uint8_t MAP_PIN      = A1;
constexpr uint8_t IATS_PIN     = A2;
constexpr uint8_t ETS_PIN      = A3;
constexpr uint8_t VSENSE_PIN   = A4;
constexpr uint8_t O2SENSE_PIN  = A5;
constexpr uint8_t CSENSE_PIN   = A13;

//---------- ISCV control ----------
constexpr uint8_t DIR_PIN = 10;   // Direction pin for ISCV control
constexpr uint8_t STEP_PIN = 11;  // Step pin for ISCV control
constexpr uint8_t EN_PIN = 12;    // Enable pin for ISCV control (enabled when pulled down)

constexpr const uint8_t STEPS_PER_REV     = 200;    // motor steps per full revolution
constexpr const uint8_t VALVE_RANGE_STEPS = 100;    // total travel: 0 = closed, 100 = fully open
constexpr const float   STEP_PULSE_US     = 5.0f;   // STEP pulse width (≥1 µs for A4988)

constexpr const float ISCV_KP = 0.08f;  // proportional gain  (steps per RPM error)
constexpr const float ISCV_KI = 0.01f;  // integral gain
constexpr const float ISCV_KD = 0.02f;  // derivative gain

constexpr const float TARGET_RPM    = 850.0f;  // desired idle RPM
constexpr const float RPM_DEADBAND  = 20.0f;   // ±RPM before PID acts
constexpr const float RPM_TIMEOUT_MS = 500.0f; // declare engine stopped after this

bool IsIdleState = true;

int currentStep = 0;   // absolute position (0 = fully closed)
constexpr const float Min_plate_angle = 5.62f;

float pidIntegral    = 0.0f;
float pidLastError   = 0.0f;
uint32_t pidLastMs   = 0;

static const uint32_t PID_INTERVAL_MS = 100;
static uint32_t lastPidRun = 0;

// ---------- Engine constants ----------
constexpr float ENGINE_DISPLACEMENT_L       = 0.125f;   // 125 cc
constexpr float INJECTOR_FLOW_CC_MIN        = 120.0f;   // cc/min at 3 bar
constexpr float STOICH_AFR                  = 14.7f;
constexpr float TARGET_AFR                  = 13.2f;    // slight rich for power

// ---------- Map Array Definition ----------

constexpr uint8_t RPM_BINS  = 17;
constexpr uint8_t LOAD_BINS = 17;

float rpmAxis[RPM_BINS];
float loadAxis[LOAD_BINS];// kPa absolute (MAP) or % TPS
float VEMap[RPM_BINS][LOAD_BINS];

// ---------- Runtime state ----------
volatile uint32_t lastCrankMicros = 0;
volatile uint32_t crankPeriodUs   = 0;
volatile uint32_t crankCount      = 0;
volatile bool     newCrankPulse   = false;

// ---------- Variable Definition ----------
float currentRPM    = 0.0f;
float currentMAP    = 90.0f;    // kPa
float currentTPS    = 5.6f;     // deg
float currentETS    = 80.0f;    // C
float currentIATS   = 25.0f;    // C
float currentVBAT   = 14.0f;    // V
float currentCcoil  = 1.0f;     // A

float injectorPulseMs = 0.0f;

IntervalTimer injectorOffTimer;

bool CheckEngine = false;
bool MAPErr = false;
bool TPSErr = false;
bool O2_Active = false;

uint8_t CL_State = 0;

constexpr float O2_R_Target = 40.0f;
// ---------- Close Loop PI controller gains ----------
constexpr float CL_KP = 0.03f;   // 3 % correction per unit lambda error
constexpr float CL_KI = 0.005f;  // integrator rate per update tick

// --- Trim limits (multiplicative, applied to open-loop pulse width) ---
constexpr float TRIM_MIN = 0.75f;   // allow up to -25% trim
constexpr float TRIM_MAX = 1.25f;   // allow up to +25% trim

constexpr int16_t NB_RICH_THRESHOLD_ADC = 1240; // 0.5v converted into ADC value

// --- Conditions that disable closed-loop ---
constexpr float heater_coil_R = 40.0f;   // below this value O2 sensor is not reliable
constexpr float CL_MIN_RPM    = 600.0f;  // below this RPM -> open loop (idle stability)

bool CL_rst = false;

// --- PI state ---
float lambdaTrim      = 1.0f;   // current trim multiplier (output of PI)
float clIntegrator    = 0.0f;   // PI integrator accumulator
float currentLambda   = 1.0f;   // measured lambda (or binary estimate for NB)
bool  closedLoopActive = false;

constexpr uint32_t Prime_Time = 5000; // millisecond



// ============================================================================
//  NON-BLOCKING STEPPER STATE MACHINE
// ============================================================================
namespace ISCV {
  enum State : uint8_t { IDLE, STEP_HIGH, STEP_LOW };

  State    state      = IDLE;
  int      target     = 10;       // desired absolute position
  uint32_t lastUs     = 0;

  // Timing constants (µs)
  constexpr uint32_t PULSE_HIGH_US = 5;    // A4988 min pulse width
  constexpr uint32_t PULSE_LOW_US  = 795;  // inter-step gap (was delayMicroseconds(800))

  void setTarget(int t) {
    target = constrain(t, 0, VALVE_RANGE_STEPS);
  }

  bool isBusy() { return state != IDLE || currentStep != target; }

  // Call this every loop() iteration — returns immediately every time
  void update() {
    uint32_t now = micros();

    switch (state) {

      case IDLE:
        if (currentStep == target) return;
        // Set direction
        digitalWrite(DIR_PIN, (target > currentStep) ? HIGH : LOW);
        delayMicroseconds(2);          // A4988 DIR setup time — only 2µs, acceptable
        digitalWrite(EN_PIN, LOW);     // enable driver
        // Start the STEP pulse
        digitalWrite(STEP_PIN, HIGH);
        lastUs = now;
        state  = STEP_HIGH;
        break;

      case STEP_HIGH:
        if (now - lastUs < PULSE_HIGH_US) return;
        digitalWrite(STEP_PIN, LOW);
        // Update position now that the step is committed
        currentStep += (target > currentStep) ? 1 : -1;
        lastUs = now;
        state  = STEP_LOW;
        break;

      case STEP_LOW:
        if (now - lastUs < PULSE_LOW_US) return;
        if (currentStep == target) {
          digitalWrite(EN_PIN, HIGH);  // disable driver to save power/heat
          state = IDLE;
        } else {
          // More steps needed — immediately start next pulse
          digitalWrite(STEP_PIN, HIGH);
          lastUs = now;
          state  = STEP_HIGH;
        }
        break;
    }
  }
}


// ============================================================================
// Idle speed control valve
// ============================================================================
void homeValve() {
  Serial.println("Homing valve to closed position...");
  digitalWrite(DIR_PIN, LOW);   // close direction
  for (int i = 0; i < VALVE_RANGE_STEPS + 10; i++) {
    // Extra 10 steps ensures we hit the stop even if we overshot
    stepOnce();
    delayMicroseconds(1500);
  }
  currentStep = 0;
  // Park at a minimal crack-open so engine can start
  ISCV::setTarget(10);   // keep namespace state in sync
  Serial.println("Homing done. Position = 10 steps (crack open).");
}

void stepOnce() {
  digitalWrite(EN_PIN, LOW);
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds((int)STEP_PULSE_US);
  digitalWrite(STEP_PIN, LOW);
  delayMicroseconds((int)STEP_PULSE_US);
  digitalWrite(EN_PIN, HIGH);
}

int pidUpdate(float rpm) {
  uint32_t now     = millis();
  float    dt      = (now - pidLastMs) / 1000.0f;  // seconds
  pidLastMs        = now;
  if (dt <= 0.0f || dt > 1.0f) dt = 0.1f;  // sanity clamp

  float error = TARGET_RPM - rpm;

  // Deadband: don't fidget inside ±20 RPM
  if (fabsf(error) < RPM_DEADBAND) error = 0.0f;

  pidIntegral  += error * dt;
  // Anti-windup: clamp integral to ±half the valve range
  pidIntegral   = constrain(pidIntegral, -(float)VALVE_RANGE_STEPS / 2.0f, (float)VALVE_RANGE_STEPS / 2.0f);

  float derivative = (error - pidLastError) / dt;
  pidLastError     = error;

  float output = ISCV_KP * error + ISCV_KI * pidIntegral + ISCV_KD * derivative;

  // Convert PID output to absolute step target centred around mid-range
  int target = currentStep + (int)output;
  return constrain(target, 0, VALVE_RANGE_STEPS);
}




// ============================================================================
// Sensor tests at startup
// ============================================================================

void StartupSelfTest(){
  float MAP_Voltage    = analogRead(MAP_PIN)*5.0f/8192.0f;
  float TPS_Voltage    = analogRead(TPS_PIN)*5.0f/8192.0f;
  float VSense_Voltage = analogRead(VSENSE_PIN)*5.0f/8192.0f;
  float CSense_Voltage = analogRead(CSENSE_PIN)*5.0f/8192.0f;

  if (0.2 < MAP_Voltage && MAP_Voltage < 4.8) {
  MAPErr = false;
  }else {
  MAPErr = true;
  CheckEngine = true;
  Serial.println(F("Map sensor Error!"));
  oled.clearDisplay();
  oled.setCursor(0, 28);
  oled.println(F("Map sensor Error!"));
  oled.display();
  delay(1000);
  }

  if (0.2 <  TPS_Voltage && TPS_Voltage < 4.8) {
  TPSErr = false;
  }else {
  TPSErr = true;
  CheckEngine = true;
  Serial.println(F("TPS sensor Error!"));
  oled.clearDisplay();
  oled.setCursor(0, 28);
  oled.println(F("TPS sensor Error!"));
  oled.display();
  delay(1000);
  }

  if (0.2 > VSense_Voltage || VSense_Voltage > 4.8) {
  CheckEngine = true;
  Serial.println(F("Voltage sensor Error!"));
  oled.clearDisplay();
  oled.setCursor(0, 28);
  oled.println(F("Voltage sensor Error!"));
  oled.display();
  delay(1000);
  }

  if (0.2 > CSense_Voltage || CSense_Voltage > 4.8) {
  CheckEngine = true;
  Serial.println(F("Current sensor Error!"));
  oled.clearDisplay();
  oled.setCursor(0, 28);
  oled.println(F("Current sensor Error!"));
  oled.display();
  delay(1000);
  }

  if (!CheckEngine) {
  Serial.println(F("All sensor ok!"));
  oled.clearDisplay();
  oled.setCursor(0, 28);
  oled.println(F("All sensor ok!"));
  oled.display();
  delay(1000);
  }
}

// ============================================================================
// load VE map from SD card
// ============================================================================
bool loadFuelMap() {
  if (!SD.begin(BUILTIN_SDCARD)) {
    Serial.println(F("ERROR: SD card init failed"));
    oled.clearDisplay();
    oled.setCursor(0, 28);
    oled.println(F("ERROR: SD card init failed"));
    oled.display();
    delay(2000);
    return false;
  }

  File f;
  if (MAPErr && TPSErr) {
    return false;
  }else if (!MAPErr && TPSErr) {
    f = SD.open("VEMap_M.csv");
    if (!f) {
      Serial.println(F("Cannot open VEMap_M.csv"));
      return false;
    }else {
      Serial.println(F("VEMap_M.csv Opened"));
    }
  }else if (MAPErr && !TPSErr) {
    f = SD.open("VEMap_T.csv");
    if (!f) {
      Serial.println(F("Cannot open VEMap_T.csv"));
      return false;
    }else {
      Serial.println(F("VEMap_T.csv Opened"));
    }
  }else {
    f = SD.open("VEMap_M.csv");
    if (!f) {
      Serial.println(F("Cannot open VEMap_M.csv"));
      Serial.println(F("Opening VEMap_T.csv ....."));
      f = SD.open("VEMap_T.csv");
      if (!f) {
        Serial.println(F("Cannot open VEMap_T.csv"));
        return false;
      }else {
        Serial.println(F("VEMap_T.csv Opened"));
      }
    }else {
      Serial.println(F("VEMap_M.csv Opened"));
    }
  }
  
  // Read header line -> load axis (skip first empty cell)
  String header = f.readStringUntil('\n');
  int idx = header.indexOf(',');
  uint8_t col = 0;
  while (idx >= 0 && col < LOAD_BINS) {
    int next = header.indexOf(',', idx + 1);
    String tok = (next < 0) ? header.substring(idx + 1)
                            : header.substring(idx + 1, next);
    loadAxis[col++] = tok.toFloat();
    idx = next;
  }
  // Read data rows
  uint8_t row = 0;
  while (f.available() && row < RPM_BINS) {
    String line = f.readStringUntil('\n');
    if (line.length() < 3) continue;

    int p = line.indexOf(',');
    rpmAxis[row] = line.substring(0, p).toFloat();

    uint8_t c = 0;
    while (p >= 0 && c < LOAD_BINS) {
      int next = line.indexOf(',', p + 1);
      String tok = (next < 0) ? line.substring(p + 1)
                              : line.substring(p + 1, next);
      VEMap[row][c++] = tok.toFloat();
      p = next;
    }
    row++;
  }
  f.close();

  Serial.print(F("Fuel map loaded: "));
  Serial.print(row); Serial.print(F(" rows x "));
  Serial.print(LOAD_BINS); Serial.println(F(" cols"));
  return row == RPM_BINS;
}

// ============================================================================
//  Fuel Pump CONTROL
// ============================================================================
void Prime_Fuel_Pump (){
  oled.clearDisplay();
  oled.setCursor(0, 28);
  oled.println(F("Priming Fuel pump ..."));
  oled.display();
  analogWrite(FUELPUMP_PIN, 8192);
  delay(Prime_Time);
  analogWrite(FUELPUMP_PIN, 0);
  oled.setCursor(0, 39);
  oled.println(F("Fuel Pump Primed!"));
  oled.display();
  delay(1000);
}

void Fuel_Pump_PWM (){
  uint16_t PWM_Duty = (uint16_t)constrain(
    ((currentRPM * currentMAP )- 0.0f) / (950000.0f - 0.0f) * (6000.0f - 0.0f) + 0.0f,
    0.0f, 8192.0f);
    analogWrite(FUELPUMP_PIN, PWM_Duty);
}
// ============================================================================
//  INJECTOR CONTROL
// ============================================================================
void injectorOff() {
  digitalWriteFast(INJECTOR_PIN, LOW);
  injectorOffTimer.end();
}

void fireInjector(float pulseMs) {
  if (pulseMs < 0.5f) return;                   // too short to bother
  if (pulseMs > 20.0f) pulseMs = 20.0f;         // safety clamp
  digitalWriteFast(INJECTOR_PIN, HIGH);
  injectorOffTimer.begin(injectorOff, (uint32_t)(pulseMs * 1000.0f));
}

// ============================================================================
//  CRANK TRIGGER ISR
// ============================================================================
void crankISR() {
  uint32_t now = micros();
  uint32_t dt  = now - lastCrankMicros;
  if (dt > 1500) {                  // basic debounce: ignore < ~40k RPM noise
    crankPeriodUs   = dt;
    lastCrankMicros = now;
    crankCount++;
    newCrankPulse   = true;
  }
}
// ============================================================================
//  INJECTION SCHEDULER
// ============================================================================
void handleCrankEvent() {
  static uint32_t lastFiredCount = 0;
  if ((crankCount - lastFiredCount) >= 2) {           // every other rev
    lastFiredCount = crankCount;
    injectorPulseMs = computePulseWidth();
    fireInjector(injectorPulseMs);
  }
}
// ============================================================================
//  PULSE WIDTH CALCULATION (speed-density)
// ============================================================================
float computePulseWidth() {
  if (currentRPM < 200.0f) return 0.0f;     // not running

  float ve = interpolate2D(currentRPM, currentMAP); // %   
  ve = constrain(ve, 10.0f, 130.0f);

  // Air mass per intake stroke (g) using ideal gas at MAP & IAT
  // m_air = (P * V) / (R_specific * T)
  // R_specific for air = 0.287 kJ/kg.K = 287 J/kg.K
  float P_pa = currentMAP * 1000.0f;                  // kPa -> Pa
  float V_m3 = ENGINE_DISPLACEMENT_L * 1e-3f;
  float T_k  = currentIATS + 273.15f;
  float airMass_g = ((P_pa * V_m3) / (287.0f * T_k)) * 1000.0f * (ve / 100.0f);

  // Fuel mass needed (g)
  float fuelMass_g = airMass_g / TARGET_AFR;

  // Convert to injector pulse:
  // injector flow cc/min -> g/ms (gasoline density ~0.745 g/cc)
  float flow_g_per_ms = (INJECTOR_FLOW_CC_MIN * 0.745f) / 60000.0f;
  float openMs = fuelMass_g / flow_g_per_ms;

  // Apply open-loop corrections
  openMs *= warmupEnrichment(currentETS);
  openMs *= iatCorrection(currentIATS);

  // Apply closed-loop lambda trim BEFORE deadtime so deadtime is never scaled
  openMs *= lambdaTrim;

  // Deadtime is a fixed hardware offset; always add after scaling
  openMs += deadtimeMs(currentVBAT);

  return openMs;
}


// ============================================================================
//  2D BILINEAR INTERPOLATION
// ============================================================================
float interpolate2D(float rpm, float load) {
  // Find bracketing indices on each axis
  uint8_t ri = 0, li = 0;
  for (ri = 0; ri < RPM_BINS - 1; ri++)
    if (rpm < rpmAxis[ri + 1]) break;
  for (li = 0; li < LOAD_BINS - 1; li++)
    if (load < loadAxis[li + 1]) break;

  float r0 = rpmAxis[ri],   r1 = rpmAxis[ri + 1];
  float l0 = loadAxis[li],  l1 = loadAxis[li + 1];

  float rFrac = (r1 != r0) ? (rpm  - r0) / (r1 - r0) : 0.0f;
  float lFrac = (l1 != l0) ? (load - l0) / (l1 - l0) : 0.0f;
  rFrac = constrain(rFrac, 0.0f, 1.0f);
  lFrac = constrain(lFrac, 0.0f, 1.0f);

  float v00 = VEMap[ri    ][li    ];
  float v01 = VEMap[ri    ][li + 1];
  float v10 = VEMap[ri + 1][li    ];
  float v11 = VEMap[ri + 1][li + 1];

  float a = v00 + (v01 - v00) * lFrac;
  float b = v10 + (v11 - v10) * lFrac;
  return a + (b - a) * rFrac;
}

// ============================================================================
//  SENSOR READING
// ============================================================================
void readSensors() {
  
  currentMAP    = ((analogRead(MAP_PIN) *5.0f/8192.0f)-0.4f)  /(4.65f-0.4f)   *(115.0f-10.0f)          +10.0f;
  currentTPS    = ((analogRead(TPS_PIN) *5.0f/8192.0f)-0.4f)  /(4.65f-0.4f)   *(90.0f-Min_plate_angle) +Min_plate_angle;
  currentETS    = ((analogRead(ETS_PIN) *5.0f/8192.0f)-2.89f) /(0.90f-2.89f)  *(90.0f-24.0f)           +24.0f;
  currentIATS   = ((analogRead(IATS_PIN)*5.0f/8192.0f)-3.534f)/(1.001f-3.534f)*(80.0f-15.0f)           +15.0f;
  currentVBAT   =     analogRead(VSENSE_PIN)/495.0f;
  currentCcoil  =(4112.0f-analogRead(CSENSE_PIN))/104.0f;

  // RPM from crank period (assuming 1 pulse per revolution; halve if 2/rev)
  noInterrupts();
  uint32_t period = crankPeriodUs;
  uint32_t age    = micros() - lastCrankMicros;
  interrupts();
  if (age > 500000UL) {            // > 0.5 s since last pulse -> stalled
    currentRPM = 0.0f;
  } else if (period > 0) {
    currentRPM = 60000000.0f / (float)period;
  }

  if (currentTPS < (Min_plate_angle + 1)) {
  IsIdleState = true;
  }else {
  IsIdleState = false;
  }
}

// ============================================================================
//                  O2 sensor heater coil pwm signal control
// ============================================================================
void O2HEATER_Coil_PWM(){
  static bool startRecorded = false;
  float R;
  if (currentCcoil <= 0) {
    R = 12;
  }else {
    R = currentVBAT/currentCcoil;
  }
  if (!startRecorded && currentRPM > CL_MIN_RPM) {
    startRecorded = true;
  }

  if (startRecorded) {
    uint16_t PWM_Duty = (uint16_t)constrain(
    (R - 12.0f) / (40.0f - 12.0f) * (180.0f - 8192.0f) + 8192.0f,
    180.0f, 8192.0f);
    PWM_Duty = constrain(PWM_Duty, 180 , 8192);
    analogWrite(O2HEATER_PIN, PWM_Duty);

    if (R >= O2_R_Target) {
    O2_Active = true;
    }

  }else {
    analogWrite(O2HEATER_PIN, 0);
    O2_Active = false;

  }
}

float readLambda() {
  int raw = analogRead(O2SENSE_PIN);

  if (raw > NB_RICH_THRESHOLD_ADC) {
    return 0.90f;  // rich side estimate
  } else {
    return 1.10f;  // lean side estimate
  }
  
}

// ============================================================================
//  CLOSED-LOOP LAMBDA PI CONTROLLER
//  Call at a fixed rate (tied to the 200 Hz sensor loop = every 5 ms).
// ============================================================================
void updateClosedLoop() {

  if (!O2_Active) {
    // Slowly decay integrator toward neutral while open-loop so we don't
    // wake up with a large stale correction when CL re-enables.
    clIntegrator *= 0.99f;
    lambdaTrim    = 1.0f + clIntegrator;
    lambdaTrim    = constrain(lambdaTrim, TRIM_MIN, TRIM_MAX);
    CL_State = 0;
    CL_rst = true;
    return;
  }
  if (CL_rst) {
    clIntegrator = 0.0f;
    CL_rst = false;
  }
  CL_State = 1;
  // --- Read sensor and compute error ---
  currentLambda = readLambda();
  // Error: positive = we are lean (lambda too high) -> need more fuel (trim > 1)
  //        negative = we are rich (lambda too low)  -> need less fuel (trim < 1)
  float error = 1.0f - currentLambda;

  // --- Integrator with anti-windup clamp ---
  clIntegrator += CL_KI * error;
  clIntegrator  = constrain(clIntegrator, TRIM_MIN - 1.0f, TRIM_MAX - 1.0f);

  // --- PI output ---
  float trim = 1.0f + (CL_KP * error) + clIntegrator;
  lambdaTrim  = constrain(trim, TRIM_MIN, TRIM_MAX);
}
// ============================================================================
//  CORRECTION FACTORS
// ============================================================================
float warmupEnrichment(float cltC) {
  // Cold start enrichment: +50% at -10C, taper to 0% by 70C
  if (cltC >= 70.0f) return 1.0f;
  if (cltC <= -10.0f) return 1.50f;
  return 1.50f - (cltC + 10.0f) * (0.50f / 80.0f);
}

float iatCorrection(float iatC) {
  // Air density correction: cooler air = denser = more fuel
  return (273.15f + 25.0f) / (273.15f + iatC);
}

float deadtimeMs(float vbat) {
  float dt = (2663.5f-(122.87f*vbat))/1000.0f;  // formula derived from experiment
  return constrain(dt, 0.4f, 2.5f);
}

// ============================================================================
//  OLED DISPLAY HELPERS
// ============================================================================

// Draw a labelled value row:  "LABEL  value unit"
// y: top pixel of the row. Uses textSize(1) = 8px tall.
void oledRow(uint8_t y, const __FlashStringHelper* label,
             float value, uint8_t decimals,
             const __FlashStringHelper* unit) {
  oled.setCursor(0, y);
  oled.print(label);
  oled.print(value, decimals);
  oled.print(unit);
}

// ============================================================================
//  MAIN DISPLAY UPDATE — call on a timed basis from loop()
// ============================================================================
void updateDisplay() {
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  // Large RPM across the top
  oled.setTextSize(2);
  oled.setCursor(0, 0);
  oled.print(F("RPM "));
  oled.print((uint16_t)currentRPM);

  // Thin divider
  oled.drawFastHLine(0, 17, 128, SSD1306_WHITE);

  oled.setTextSize(1);
  oledRow(21, F("MAP : "), currentMAP, 1, F(" kPa"));
  oledRow(32, F("TPS : "), currentTPS, 1, F(" deg"));
  oledRow(43, F("ETS : "), currentETS,   1, F(" C"));
  oledRow(54, F("IATS: "), currentIATS,  1, F(" C"));
  oled.setCursor(95, 43);
  oled.print(currentVBAT , 1);
  oled.print(F("V"));
  oled.setCursor(95, 54);
  oled.print(F("CL: "));
  oled.print(CL_State);
  oled.display();
}

void print_map(){
  Serial.print("          ");
  for (uint8_t i = 0; i < LOAD_BINS;  i++) {
    Serial.print(loadAxis[i]);
    Serial.print("  ");
  }
  Serial.println("");
  for (uint8_t i = 0; i < RPM_BINS; i++){
    Serial.print(rpmAxis[i]);
    for (uint8_t j = 0; j < LOAD_BINS; j++){
      Serial.print(VEMap[i][j]);
      Serial.print("  ");
    }
    Serial.println("");
  }
}

// ============================================================================
//  SETUP / LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println(F("=== Teensy 4.1 Motorcycle ECU ==="));

  // --- OLED init ---
  Wire2.begin();
  Wire2.setClock(400000);  // 400 kHz fast-mode
  if (!oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println(F("ERROR: SSD1306 OLED not found. Check wiring/address."));
    while (true) { delay(500); }   // halt
  }
  oled.setRotation(2);
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(0, 20);
  oled.println(F("    Motorcycle ECU"));
  oled.setCursor(0, 32);
  oled.println(F("      Teensy 4.1"));
  oled.display();
  delay(1500);


  pinMode(INJECTOR_PIN, OUTPUT); digitalWriteFast(INJECTOR_PIN, LOW);

  //---------- PWM Pin Setup ----------
  pinMode(FUELPUMP_PIN, OUTPUT); digitalWriteFast(FUELPUMP_PIN, LOW);
  pinMode(O2HEATER_PIN, OUTPUT); digitalWriteFast(O2HEATER_PIN, LOW);
  analogWriteFrequency(FUELPUMP_PIN, 25000);
  analogWriteResolution(13);

  pinMode(DIR_PIN, OUTPUT);      digitalWriteFast(DIR_PIN, LOW);
  pinMode(STEP_PIN, OUTPUT);     digitalWriteFast(STEP_PIN, LOW);
  pinMode(EN_PIN, OUTPUT);       digitalWriteFast(EN_PIN, HIGH);

  pinMode(IGNITION_PIN, INPUT_PULLDOWN);
  pinMode(PICKUPCOIL_PIN, INPUT_PULLDOWN);

  analogReadResolution(13);
  analogReadAveraging(4);

  StartupSelfTest();

  // --- Load fuel map ---
  oled.clearDisplay();
  oled.setCursor(0, 28);
  oled.print(F("Loading fuel map..."));
  oled.display();

  if (!loadFuelMap() || (MAPErr && TPSErr)) {
    Serial.println(F("FATAL: fuel map missing - using safe default 75%"));
    for (uint8_t i = 0; i < RPM_BINS; i++)  rpmAxis[i]  = 1000 + i * 600;
    for (uint8_t j = 0; j < LOAD_BINS; j++) loadAxis[j] = 20 + j * 6;
    for (uint8_t i = 0; i < RPM_BINS; i++)
      for (uint8_t j = 0; j < LOAD_BINS; j++)
        VEMap[i][j] = 75.0f;

    oled.clearDisplay();
    oled.setCursor(0, 20);
    oled.println(F("! MAP LOAD FAILED"));
    oled.setCursor(0, 32);
    oled.println(F("  Using 75% default"));
    oled.display();
    delay(2000);
  } else {
    oled.clearDisplay();
    oled.setCursor(0, 28);
    oled.println(F("Fuel map OK"));
    oled.display();
    delay(1500);
  }
  print_map();
  Prime_Fuel_Pump ();
  homeValve();

  attachInterrupt(digitalPinToInterrupt(PICKUPCOIL_PIN), crankISR, RISING);
  Serial.println(F("ECU running."));

  pidLastMs = millis();
}

void loop() {
  static uint32_t lastSensor = 0, lastDisplay = 0;
  uint32_t now = millis();

  ISCV::update(); 

  if (now - lastSensor >= 5) {       // 200 Hz sensor update + CL controller
    readSensors();
    updateClosedLoop();              // PI runs at same 200 Hz rate
    O2HEATER_Coil_PWM();
    Fuel_Pump_PWM ();
    lastSensor = now;
  }
  if (now - lastPidRun >= PID_INTERVAL_MS) {
    lastPidRun = now;
    if (currentRPM < 100.0f) {
      pidIntegral  = 0.0f;
      pidLastError = 0.0f;
      ISCV::setTarget(10);
    } else if (IsIdleState && currentRPM > 400) {
      int targetStep = pidUpdate(currentRPM);
      ISCV::setTarget(targetStep);
    }
  }

  if (newCrankPulse) {
    newCrankPulse = false;
    handleCrankEvent();
  }

  if (now - lastDisplay >= 100) {    // 10 Hz display refresh (smooth enough, low I2C load)
    updateDisplay();
    lastDisplay = now;
  }
}
