// ================================================================
// HEART RATE SENSOR PROJECT - ESP32 (Tasks 1-4.8)
// Pulse Sensor -> GPIO35 (ADC1_CH7)
// 0.91" SSD1306 128x32 I2C OLED -> SDA=GPIO21, SCL=GPIO22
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

// ---------------- Task 4.6 & 4.7: Timer interrupt sampling ----------------
hw_timer_t *timer = NULL;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;

volatile int rawSample = 0;
volatile bool newSampleReady = false;

void IRAM_ATTR onTimer() {
  portENTER_CRITICAL_ISR(&timerMux);
  rawSample = analogRead(PULSE_PIN);
  newSampleReady = true;
  portEXIT_CRITICAL_ISR(&timerMux);
}

// ---------------- Task 4.8: Offset / normalization ----------------
const int OFFSET_WINDOW = 300;
long offsetSum = 0;
int offsetCount = 0;
float dcOffset = 0;
float normalizedSample = 0;

// ---------------- Task 3.1/3.2/3.4: Beat detection + BPM ----------------
const int WINDOW_SIZE = 250;
float samples[WINDOW_SIZE];
int sampleIndex = 0;
bool windowFilled = false;

bool beatActive = false;
unsigned long lastBeatTime = 0;
const unsigned long REFRACTORY_MS = 300;

unsigned long beatTimestamps[10];
int beatCount = 0;
float avgBPM = 0;

void checkBeat(float value) {
  samples[sampleIndex] = value;
  sampleIndex = (sampleIndex + 1) % WINDOW_SIZE;
  if (sampleIndex == 0) windowFilled = true;

  int countToUse = windowFilled ? WINDOW_SIZE : sampleIndex;
  if (countToUse < 2) return;

  float maxV = samples[0], minV = samples[0];
  for (int i = 1; i < countToUse; i++) {
    if (samples[i] > maxV) maxV = samples[i];
    if (samples[i] < minV) minV = samples[i];
  }

  float range = maxV - minV;
  if (range < 1) range = 1;
  float threshOn  = minV + 0.75 * range;
  float threshOff = minV + 0.50 * range;

  unsigned long now = millis();

  if (!beatActive && value > threshOn && (now - lastBeatTime) > REFRACTORY_MS) {
    beatActive = true;
    lastBeatTime = now;

    for (int i = 0; i < 9; i++) beatTimestamps[i] = beatTimestamps[i + 1];
    beatTimestamps[9] = now;
    if (beatCount < 10) beatCount++;

    if (beatCount >= 3) {
      systemReady = true;

      unsigned long totalSpan = beatTimestamps[9] - beatTimestamps[10 - beatCount];
      float avgIntervalMs = (float)totalSpan / (beatCount - 1);
      avgBPM = 60000.0 / avgIntervalMs;

      Serial.print("BPM (avg over ");
      Serial.print(beatCount);
      Serial.print(" beats): ");
      Serial.println(avgBPM);
    }
  } else if (beatActive && value < threshOff) {
    beatActive = false;
  }
}

// ---------------- Task 3.3/3.5: OLED display ----------------
int waveBuffer[SCREEN_WIDTH];
int waveIndex = 0;

unsigned long lastDisplayUpdate = 0;
const unsigned long DISPLAY_INTERVAL_MS = 33;

void updateDisplay(float value) {
  int mappedY = map((int)value, -500, 500, SCREEN_HEIGHT - 1, 0);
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

// ---------------- Setup ----------------
void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED not found - check wiring/address");
    while (true) { delay(10); }
  }
  display.clearDisplay();
  display.display();

  for (int i = 0; i < SCREEN_WIDTH; i++) waveBuffer[i] = SCREEN_HEIGHT / 2;

  timer = timerBegin(1000000);
  timerAttachInterrupt(timer, &onTimer);
  timerAlarm(timer, 1000, true, 0);

  Serial.println("Pipeline started (sampling + normalization + BPM + OLED).");
}

// ---------------- Main loop ----------------
void loop() {
  if (newSampleReady) {
    int sample;

    portENTER_CRITICAL(&timerMux);
    sample = rawSample;
    newSampleReady = false;
    portEXIT_CRITICAL(&timerMux);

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
      return;
    }

    normalizedSample = sample - dcOffset;

    // --- Task 3.1/3.2/3.4 ---
    checkBeat(normalizedSample);

    // --- Task 3.3/3.5 (OLED) ---
    unsigned long nowMs = millis();
    if (nowMs - lastDisplayUpdate >= DISPLAY_INTERVAL_MS) {
      lastDisplayUpdate = nowMs;
      updateDisplay(normalizedSample);
    }

    // --- Task 2 ---
    //int signalValue = analogRead(PULSE_PIN);
    //Serial.println(signalValue);   // plain number only - Plotter needs this format
    //delay(10);


    printCounter++;
    if (printCounter >= 10) {
      printCounter = 0;
      Serial.print("Raw: ");
      Serial.print(sample);
      Serial.print("  Normalized: ");
      Serial.print(normalizedSample);
      Serial.print("  BPM: ");
      Serial.println(avgBPM);
    }
  }
}