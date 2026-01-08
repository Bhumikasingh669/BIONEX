// Final stable EMG ON/OFF controller for your Patchy + ESP32
// Uses measured relax ≈ 3.7707 V and flex peak 5.1135 V (from your data)
// Computed thresholds:
//   OPEN_THRESHOLD  = 4.17 V  (relax + 0.30*delta)
//   CLOSE_THRESHOLD = 4.58 V  (relax + 0.60*delta)

#include <Arduino.h>

// Uncomment to enable servo output (and attach a servo to SERVO_PIN)
// #define USE_SERVO

#ifdef USE_SERVO
  #include <Servo.h>
  Servo myServo;
  const int SERVO_PIN = 26;      // change if needed
  const int SERVO_OPEN_ANGLE = 0;
  const int SERVO_CLOSE_ANGLE = 90;
#endif

// ADC and divider
const int ADC_PIN = 34;
const float VREF = 3.3f;
const int ADC_MAX = 4095;
const float DIV_SCALE = 22.2f / (12.2f + 22.2f);

// Thresholds (from your measured data)
const float OPEN_THRESHOLD  = 4.1735f;  // relax + 0.30*delta
const float CLOSE_THRESHOLD = 4.5764f;  // relax + 0.60*delta

// Runtime tuning knobs
const int ADC_SAMPLES = 12;           // readings averaged per sample
const int N_CONSEC_CLOSE = 3;         // small run-in to avoid spikes for CLOSE
const unsigned long OPEN_HOLD_MS = 900; // time below OPEN_TH required to open (ms)
const unsigned long SAMPLE_INTERVAL_MS = 10; // main loop delay

// State
bool isClosed = false;
int consecAboveCount = 0;
unsigned long lowSince = 0;

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(ADC_PIN, ADC_11db);

  #ifdef USE_SERVO
    myServo.attach(SERVO_PIN);
    myServo.write(SERVO_OPEN_ANGLE);
  #endif

  delay(200);
  Serial.println();
  Serial.println("EMG controller started.");
  Serial.print("OPEN_TH = "); Serial.println(OPEN_THRESHOLD, 4);
  Serial.print("CLOSE_TH = "); Serial.println(CLOSE_THRESHOLD, 4);
  Serial.println("System ready. (prints only HAND CLOSED / HAND OPEN)");
  Serial.println();
  // start in OPEN state
  isClosed = false;
  consecAboveCount = 0;
  lowSince = 0;
}

void loop() {
  float v = readVpatchy();

  // --- INSTANT CLOSE logic (few consecutive reads above threshold) ---
  if (!isClosed) {
    if (v >= CLOSE_THRESHOLD) {
      consecAboveCount++;
      if (consecAboveCount >= N_CONSEC_CLOSE) {
        isClosed = true;
        consecAboveCount = 0;
        lowSince = 0;
        Serial.println("HAND CLOSED");
        #ifdef USE_SERVO
          myServo.write(SERVO_CLOSE_ANGLE);
        #endif
      }
    } else {
      consecAboveCount = 0;
    }
  } else {
    // --- SLOW OPEN logic (must stay below OPEN_THRESHOLD for OPEN_HOLD_MS) ---
    if (v <= OPEN_THRESHOLD) {
      if (lowSince == 0) lowSince = millis();
      else if (millis() - lowSince >= OPEN_HOLD_MS) {
        isClosed = false;
        lowSince = 0;
        consecAboveCount = 0;
        Serial.println("HAND OPEN");
        #ifdef USE_SERVO
          myServo.write(SERVO_OPEN_ANGLE);
        #endif
      }
    } else {
      // signal rose again, cancel open timer
      lowSince = 0;
    }
  }

  // allow small idle
  delay(SAMPLE_INTERVAL_MS);
}

// read and convert ADC->patchy voltage (after divider correction)
float readVpatchy() {
  long sum = 0;
  for (int i = 0; i < ADC_SAMPLES; ++i) {
    sum += analogRead(ADC_PIN);
    delayMicroseconds(40);
  }
  float raw = (float)sum / (float)ADC_SAMPLES;
  float v_adc = raw * (VREF / (float)ADC_MAX);
  float v_patchy = v_adc / DIV_SCALE;
  return v_patchy;
}