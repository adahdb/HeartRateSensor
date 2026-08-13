// TASK 3.3 & 3.5: Add OLED display of heart signal + BPM to beat detection sketch

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define OLED_RESET -1        // no dedicated reset pin
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

const int PULSE_PIN = 35;

const int WINDOW_SIZE = 250;
int samples[WINDOW_SIZE];
int sampleIndex = 0;

bool beatActive = false;
unsigned long lastBeatTime = 0;
unsigned long beatIntervalMs = 0;
float bpm = 0;
const unsigned long REFRACTORY_PERIOD_MS = 300;

// --- Waveform trace buffer for OLED (one column per pixel) ---
int waveBuffer[SCREEN_WIDTH];
int waveIndex = 0;

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {  // 0x3C is the common I2C address
    Serial.println("OLED not found - check wiring/address");
    while (true) {
      delay(10);
    }
  }
  display.clearDisplay();
  display.display();

  for (int i = 0; i < WINDOW_SIZE; i++) {
    samples[i] = analogRead(PULSE_PIN);
    delay(2);
  }
  for (int i = 0; i < SCREEN_WIDTH; i++) waveBuffer[i] = SCREEN_HEIGHT / 2;

  Serial.println("Place finger on sensor. Starting...");
  delay(1000);
}

void loop() {
  int signalValue = analogRead(PULSE_PIN);

  samples[sampleIndex] = signalValue;
  sampleIndex = (sampleIndex + 1) % WINDOW_SIZE;

  int maxVal = samples[0];
  int minVal = samples[0];
  for (int i = 1; i < WINDOW_SIZE; i++) {
    if (samples[i] > maxVal) maxVal = samples[i];
    if (samples[i] < minVal) minVal = samples[i];
  }

  int range = maxVal - minVal;
  if (range < 1) range = 1;  // avoid divide-by-zero if signal is flat
  int thresholdOn  = minVal + (int)(0.75 * range);
  int thresholdOff = minVal + (int)(0.50 * range);

  unsigned long now = millis();

  if (!beatActive
      && signalValue > thresholdOn
      && (now - lastBeatTime) > REFRACTORY_PERIOD_MS) {
    beatActive = true;
    beatIntervalMs = now - lastBeatTime;
    lastBeatTime = now;

    if (beatIntervalMs > 0 && beatIntervalMs < 3000) {
      bpm = 60000.0 / beatIntervalMs;
      Serial.print("BEAT! BPM: ");
      Serial.println(bpm);
    }
  } else if (beatActive && signalValue < thresholdOff) {
    beatActive = false;
  }

  // --- Map current signal value into a 0-31 pixel row for the waveform trace ---
  int mappedY = map(signalValue, minVal, maxVal, SCREEN_HEIGHT - 1, 0);
  mappedY = constrain(mappedY, 0, SCREEN_HEIGHT - 1);
  waveBuffer[waveIndex] = mappedY;
  waveIndex = (waveIndex + 1) % SCREEN_WIDTH;

  // --- Draw to OLED every loop (fast enough at 10ms delay) ---
  display.clearDisplay();

  // Draw waveform as connected line segments across the screen
  for (int x = 0; x < SCREEN_WIDTH - 1; x++) {
    int idx1 = (waveIndex + x) % SCREEN_WIDTH;
    int idx2 = (waveIndex + x + 1) % SCREEN_WIDTH;
    display.drawLine(x, waveBuffer[idx1], x + 1, waveBuffer[idx2], SSD1306_WHITE);
  }

  // Draw BPM text in the top-left corner, overlaid on the waveform
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.print((int)bpm);
  display.print(" BPM");

  display.display();

  delay(10);
}