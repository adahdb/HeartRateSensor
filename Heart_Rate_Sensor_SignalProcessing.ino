// ================================================================
// HEART RATE SENSOR PROJECT - ESP32 - FINAL UNIFIED SKETCH
// Pulse Sensor -> GPIO35 (ADC1_CH7)
// 0.91" SSD1306 128x32 I2C OLED -> SDA=GPIO21, SCL=GPIO22
//
// This single sketch covers Tasks 2, 3, and 4 end-to-end:
//
//   TASK 2  - Reading the sensor and printing to console is done by
//             the debug Serial.print block at the end of loop().
//             (The original Task 2 sketch used a simple analogRead()
//             + delay() loop without timer/filtering; that logic is
//             superseded here by the 1ms interrupt-driven version.)
//
//   TASK 3  - Threshold-based beat detection (3.1-3.2) and the BPM
//             equation (3.4) are the same technique used in 4.10,
//             just applied to the FILTERED signal instead of the
//             raw one. OLED display (3.3/3.5) is implemented below
//             and carried through unchanged into Task 4's display.
//
//   TASK 4  - Full sub-parts 4.6-4.10, labeled in their own sections
//             below.
//
// Each section is labeled with its task/sub-task so snippets can be
// pulled directly into the project report's code appendix.
// ================================================================

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

const int PULSE_PIN = 35;
bool offsetInitialized = false;
bool systemReady = false;
int printCounter = 0;


// ================================================================
// TASK 4.6 & 4.7 - Timer interrupt initialization + ISR
// Initializes a hardware timer to fire an interrupt every 1ms.
// The ISR takes one analog reading each time it fires.
// ================================================================

hw_timer_t *timer = NULL;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;

volatile int rawSample = 0;
volatile bool newSampleReady = false;

void IRAM_ATTR onTimer() {
  // ISR kept minimal by design: just reads the ADC and raises a flag.
  // Heavier processing (normalization, filtering) happens in loop().
  portENTER_CRITICAL_ISR(&timerMux);
  rawSample = analogRead(PULSE_PIN);
  newSampleReady = true;
  portEXIT_CRITICAL_ISR(&timerMux);
}


// ================================================================
// TASK 4.8 - Offset removal and normalization
// Averages every 300 readings to estimate a DC offset, then
// subtracts it from each new sample so the signal is centered at 0.
// ================================================================

const int OFFSET_WINDOW = 300;
long offsetSum = 0;
int offsetCount = 0;
float dcOffset = 0;
float normalizedSample = 0;


// ================================================================
// TASK 4.9 - Cascaded 3rd-order Butterworth band-pass filter
// Low-pass corner: 5 Hz | High-pass corner: 0.8 Hz | fs = 1000 Hz
// Implemented as two cascaded Direct Form I IIR difference equations.
// Coefficients generated via scipy.signal.butter(3, fc, btype=...).
// ================================================================

const double lp_b[4] = {3.75683802e-06, 1.12705141e-05, 1.12705141e-05, 3.75683802e-06};
const double lp_a[4] = {1.0, -2.93717073, 2.87629972, -0.93909894};
const double hp_b[4] = {0.99498606, -2.98495818, 2.98495818, -0.99498606};
const double hp_a[4] = {1.0, -2.98994691, 2.9799443, -0.98999726};

double lp_x[4] = {0, 0, 0, 0};
double lp_y[4] = {0, 0, 0, 0};
double hp_x[4] = {0, 0, 0, 0};
double hp_y[4] = {0, 0, 0, 0};

double applyLowPass(double newInput) {
  lp_x[3] = lp_x[2]; lp_x[2] = lp_x[1]; lp_x[1] = lp_x[0]; lp_x[0] = newInput;
  lp_y[3] = lp_y[2]; lp_y[2] = lp_y[1]; lp_y[1] = lp_y[0];

  double output = lp_b[0]*lp_x[0] + lp_b[1]*lp_x[1] + lp_b[2]*lp_x[2] + lp_b[3]*lp_x[3]
                 - lp_a[1]*lp_y[1] - lp_a[2]*lp_y[2] - lp_a[3]*lp_y[3];

  lp_y[0] = output;
  return output;
}

double applyHighPass(double newInput) {
  hp_x[3] = hp_x[2]; hp_x[2] = hp_x[1]; hp_x[1] = hp_x[0]; hp_x[0] = newInput;
  hp_y[3] = hp_y[2]; hp_y[2] = hp_y[1]; hp_y[1] = hp_y[0];

  double output = hp_b[0]*hp_x[0] + hp_b[1]*hp_x[1] + hp_b[2]*hp_x[2] + hp_b[3]*hp_x[3]
                 - hp_a[1]*hp_y[1] - hp_a[2]*hp_y[2] - hp_a[3]*hp_y[3];

  hp_y[0] = output;
  return output;
}

double applyBandPassFilter(double normalizedInput) {
  double lowPassed = applyLowPass(normalizedInput);
  double bandPassed = applyHighPass(lowPassed);
  return bandPassed;
}


// ================================================================
// TASK 4.10 - Beat detection + BPM calculation from filtered signal
// Uses a rolling max/min window with hysteresis (75% on / 50% off)
// and a 300ms refractory period to reject false double-triggers.
// Beat checks run every 20ms; BPM is averaged over the last 10 beats.
// ================================================================

const int FILT_WINDOW = 200;
double filtSamples[FILT_WINDOW];
int filtIndex = 0;
bool filtWindowFilled = false;

bool beatActive4 = false;
unsigned long lastBeatTime4 = 0;
const unsigned long REFRACTORY_MS = 300;

unsigned long beatTimestamps[10];
int beatCount = 0;
float avgBPM = 0;

unsigned long lastCheckTime = 0;
const unsigned long CHECK_INTERVAL_MS = 20;

void checkBeat4_10(double filteredSample) {
  unsigned long now = millis();
  if (now - lastCheckTime < CHECK_INTERVAL_MS) return;
  lastCheckTime = now;

  filtSamples[filtIndex] = filteredSample;
  filtIndex = (filtIndex + 1) % FILT_WINDOW;
  if (filtIndex == 0) filtWindowFilled = true;

  int countToUse = filtWindowFilled ? FILT_WINDOW : filtIndex;
  if (countToUse < 2) return;

  double maxV = filtSamples[0], minV = filtSamples[0];
  for (int i = 1; i < countToUse; i++) {
    if (filtSamples[i] > maxV) maxV = filtSamples[i];
    if (filtSamples[i] < minV) minV = filtSamples[i];
  }

  double range = maxV - minV;
  if (range < 1) range = 1;
  double threshOn  = minV + 0.75 * range;
  double threshOff = minV + 0.50 * range;

  if (!beatActive4 && filteredSample > threshOn && (now - lastBeatTime4) > REFRACTORY_MS) {
    beatActive4 = true;
    lastBeatTime4 = now;

    for (int i = 0; i < 9; i++) beatTimestamps[i] = beatTimestamps[i + 1];
    beatTimestamps[9] = now;
    if (beatCount < 10) beatCount++;

    if (beatCount >= 3) {
      systemReady = true;

      unsigned long totalSpan = beatTimestamps[9] - beatTimestamps[10 - beatCount];
      float avgIntervalMs = (float)totalSpan / (beatCount - 1);
      avgBPM = 60000.0 / avgIntervalMs;   // BPM = 60000 / interval(ms), per Task 3.4's equation

      Serial.print("BPM (avg over ");
      Serial.print(beatCount);
      Serial.print(" beats): ");
      Serial.println(avgBPM);
    }
  } else if (beatActive4 && filteredSample < threshOff) {
    beatActive4 = false;
  }
}


// ================================================================
// TASK 3.3 & 3.5 (carried forward) - OLED waveform + BPM display
// Scrolls the filtered signal across the screen and overlays the
// live BPM reading. Shows "Warming up..." until enough beats have
// been collected for a trustworthy average.
// ================================================================

int waveBuffer[SCREEN_WIDTH];
int waveIndex = 0;

unsigned long lastDisplayUpdate = 0;
const unsigned long DISPLAY_INTERVAL_MS = 33;  // throttled to ~30fps

void updateDisplay(double filteredSample) {
  int mappedY = map((int)filteredSample, -700, 700, SCREEN_HEIGHT - 1, 0);
  mappedY = constrain(mappedY, 0, SCREEN_HEIGHT - 1);
  waveBuffer[waveIndex] = mappedY;
  waveIndex = (waveIndex + 1) % SCREEN_WIDTH;

  display.clearDisplay();

  for (int x = 0; x < SCREEN_WIDTH - 1; x++) {
    int idx1 = (waveIndex + x) % SCREEN_WIDTH;
    int idx2 = (waveIndex + x + 1) % SCREEN_WIDTH;
    display.drawLine(x, waveBuffer[idx1], x + 1, waveBuffer[idx2], SSD1306_WHITE);
  }

  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);

  if (!systemReady) {
    display.print("Warming up...");
  } else {
    display.print((int)avgBPM);
    display.print(" BPM");
  }

  display.display();
}


// ================================================================
// SETUP
// ================================================================

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);   // ESP32 ADC: 12-bit resolution, 0-4095

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED not found - check wiring/address");
    while (true) { delay(10); }
  }
  display.clearDisplay();
  display.display();

  for (int i = 0; i < SCREEN_WIDTH; i++) waveBuffer[i] = SCREEN_HEIGHT / 2;

  // --- Task 4.6/4.7: start the 1ms hardware timer interrupt ---
  timer = timerBegin(1000000);            // 1 MHz timer resolution (1 tick = 1us)
  timerAttachInterrupt(timer, &onTimer);
  timerAlarm(timer, 1000, true, 0);       // fire every 1000us = 1ms, auto-reload

  Serial.println("Full Task 4 pipeline started (sampling + filter + BPM + OLED).");
}


// ================================================================
// MAIN LOOP
// Pulls each new sample from the ISR and runs it through the full
// pipeline in order: saturation check -> normalize (4.8) ->
// filter (4.9) -> beat detect/BPM (4.10) -> display (3.3/3.5).
// ================================================================

void loop() {
  if (newSampleReady) {
    int sample;

    portENTER_CRITICAL(&timerMux);
    sample = rawSample;
    newSampleReady = false;
    portEXIT_CRITICAL(&timerMux);

    // Reject saturated/invalid readings before they corrupt the filter
    if (sample >= 4090 || sample <= 5) {
      return;
    }

    // --- Task 4.8 ---
    offsetSum += sample;
    offsetCount++;

    if (offsetCount >= OFFSET_WINDOW) {
      dcOffset = (float)offsetSum / OFFSET_WINDOW;
      offsetSum = 0;
      offsetCount = 0;
      offsetInitialized = true;
    }

    if (!offsetInitialized) {
      return;   // wait for a real offset before filtering anything
    }

    normalizedSample = sample - dcOffset;

    // --- Task 4.9 ---
    double filteredSample = applyBandPassFilter(normalizedSample);

    // --- Task 4.10 ---
    checkBeat4_10(filteredSample);

    // --- Task 3.3/3.5 (OLED), throttled to ~30fps ---
    unsigned long nowMs = millis();
    if (nowMs - lastDisplayUpdate >= DISPLAY_INTERVAL_MS) {
      lastDisplayUpdate = nowMs;
      updateDisplay(filteredSample);
    }

    // --- Task 2 (satisfied here): captured sensor value printed to console ---
    // Throttled to every 10th sample so Serial transmission doesn't stall
    // the 1ms sampling loop (see earlier troubleshooting notes in report).
    printCounter++;
    if (printCounter >= 10) {
      printCounter = 0;
      Serial.print("Raw: ");
      Serial.print(sample);
      Serial.print("  Filtered: ");
      Serial.print(filteredSample);
      Serial.print("  BPM: ");
      Serial.println(avgBPM);
    }
  }
}
