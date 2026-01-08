/*
   ESP32 EMG + 5 Servo controller
   Compatible with Arduino Core v3.x (ESP-IDF v5)
   Uses correct LEDC channel types (ledc_channel_t)
*/

#include <Arduino.h>
#include "driver/ledc.h"

// ------------------- SERVO CONFIG -------------------
const int SERVO_PINS[5] = {13, 12, 14, 4, 2};
const ledc_channel_t SERVO_CHANNELS[5] = {
  LEDC_CHANNEL_0,
  LEDC_CHANNEL_1,
  LEDC_CHANNEL_2,
  LEDC_CHANNEL_3,
  LEDC_CHANNEL_4
};

const ledc_mode_t LEDC_MODE = LEDC_LOW_SPEED_MODE;
const ledc_timer_t LEDC_TIMER = LEDC_TIMER_0;

const int PWM_FREQ = 50;
const int PWM_BITS = 16;

const int SERVO_MIN_US = 500;     // 0°
const int SERVO_MAX_US = 2400;    // 180°

int currentAngle[5] = {0,0,0,0,0};

// ------------------- EMG CONFIG -------------------
const int ADC_PIN = 34;
const float VREF = 3.3;
const int ADC_MAX = 4095;
const float DIV_SCALE = 22.2f/(12.2f+22.2f);

float RELAX_V = 0, FLEX_V = 0;
float OPEN_TH = 0, CLOSE_TH = 0;
bool isClosed = false;

// ------------------- FUNCTIONS -------------------

uint32_t pulseToDuty(int pulse_us) {
  float period = 1000000.0f / PWM_FREQ;  // e.g., 20,000us for 50Hz
  float ratio = pulse_us / period;
  uint32_t maxDuty = (1 << PWM_BITS) - 1;
  return (uint32_t)(ratio * maxDuty);
}

void setAngle(int id, int angle) {
  if(angle < 0) angle = 0;
  if(angle > 180) angle = 180;

  int pulse = SERVO_MIN_US + (SERVO_MAX_US - SERVO_MIN_US) * angle / 180;
  uint32_t duty = pulseToDuty(pulse);

  ledc_set_duty(LEDC_MODE, SERVO_CHANNELS[id], duty);
  ledc_update_duty(LEDC_MODE, SERVO_CHANNELS[id]);

  currentAngle[id] = angle;
}

void moveSmooth(int target) {
  for(int step=0; step<50; step++){
    for(int i=0;i<5;i++){
      int diff = target - currentAngle[i];
      if(abs(diff)>1){
        currentAngle[i] += (diff>0 ? 2 : -2);
        setAngle(i, currentAngle[i]);
      }
    }
    delay(15);
  }
}

float readEMG() {
  long sum=0;
  for(int i=0;i<10;i++){
    sum += analogRead(ADC_PIN);
    delayMicroseconds(40);
  }
  float avg = sum / 10.0;
  float v_adc = avg * (VREF/ADC_MAX);
  return v_adc / DIV_SCALE;
}

// ------------------- SETUP -------------------
void setup() {
  Serial.begin(115200);
  delay(500);

  analogReadResolution(12);
  analogSetPinAttenuation(ADC_PIN, ADC_11db);

  // TIMER CONFIG
  ledc_timer_config_t tc = {
    .speed_mode = LEDC_MODE,
    .duty_resolution = (ledc_timer_bit_t)PWM_BITS,
    .timer_num = LEDC_TIMER,
    .freq_hz = PWM_FREQ,
    .clk_cfg = LEDC_AUTO_CLK
  };
  ledc_timer_config(&tc);

  // CHANNEL CONFIG
  for(int i=0;i<5;i++){
    ledc_channel_config_t ch = {
      .gpio_num   = SERVO_PINS[i],
      .speed_mode = LEDC_MODE,
      .channel    = SERVO_CHANNELS[i],
      .intr_type  = LEDC_INTR_DISABLE,
      .timer_sel  = LEDC_TIMER,
      .duty       = 0,
      .hpoint     = 0
    };
    ledc_channel_config(&ch);
    setAngle(i, 0);   // start open
  }

  // ---- EMG calibration ----
  Serial.println("RELAX...");
  delay(2000);
  RELAX_V = readEMG();
  Serial.println(RELAX_V,4);

  Serial.println("FLEX...");
  delay(2000);
  FLEX_V = readEMG();
  Serial.println(FLEX_V,4);

  float delta = FLEX_V - RELAX_V;
  if(delta < 0.10){
    Serial.println("ERROR: weak EMG");
    while(1) delay(10);
  }

  OPEN_TH  = RELAX_V + 0.30*delta;
  CLOSE_TH = RELAX_V + 0.60*delta;

  Serial.print("OPEN_TH = "); Serial.println(OPEN_TH,4);
  Serial.print("CLOSE_TH = "); Serial.println(CLOSE_TH,4);
}

// ------------------- LOOP -------------------
void loop() {
  float v = readEMG();

  if(!isClosed && v > CLOSE_TH){
    Serial.println("HAND CLOSED");
    moveSmooth(90);
    isClosed = true;
  }

  if(isClosed && v < OPEN_TH){
    Serial.println("HAND OPEN");
    moveSmooth(0);
    isClosed = false;
  }

  delay(10);
}