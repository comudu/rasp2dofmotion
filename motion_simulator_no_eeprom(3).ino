/*
 * RP2040 Motion Simulator v2.1 - USB Audio Speaker (MD30C R2 Simple Version)
 * 
 * Modified for MD30C R2 Motor Driver (PWM + DIR control, No EN pin)
 * Simplified version - No GUI, No Test functions, No EEPROM
 * 
 * Features:
 * - Angle-based motion control
 * - USB Stereo Audio Speaker (16kHz)
 * - MD30C R2 motor driver support
 * - Power-on position as center
 */

#include <Arduino.h>
#include "Adafruit_TinyUSB.h"

// ========== 핀 정의 (MD30C R2) ==========
#define M1_PWM   2   // Motor 1 PWM
#define M1_DIR   3   // Motor 1 Direction

#define M2_PWM   6   // Motor 2 PWM
#define M2_DIR   7   // Motor 2 Direction

#define ENC1_A   10
#define ENC1_B   11

#define ENC2_A   13
#define ENC2_B   14

#define LED_PIN  25

// ========== 기본 설정 ==========
#define SERIAL_BAUD     115200
#define PWM_FREQ        20000
#define MAX_PWM         255

// USB Audio 설정
#define AUDIO_SAMPLE_RATE   16000
#define AUDIO_CHANNELS      2
#define AUDIO_BITS          16

// ========== 하드코딩된 설정값 ==========
#define ENCODER_CPR       7200
#define MOTOR_TEETH       40
#define ENCODER_TEETH     20

#define ANGLE_MIN         -10.0f
#define ANGLE_MAX         10.0f

#define KP                1.0f
#define KI                0.0f
#define KD                0.0f

#define AUDIO_GAIN        40
#define AUDIO_ENABLED     true

#define ENC1_DIRECTION    1
#define ENC2_DIRECTION    1
#define MOTOR1_DIRECTION  1
#define MOTOR2_DIRECTION  1

// ========== USB Audio ==========
Adafruit_USBD_Audio usb_audio;

// 오디오 버퍼
volatile int16_t current_audio_left = 0;
volatile int16_t current_audio_right = 0;
volatile bool audio_data_ready = false;

// ========== 계산된 값 ==========
float gear_ratio;
float motor_cpr;
float counts_per_degree;

void updateCalculatedValues() {
  gear_ratio = (float)MOTOR_TEETH / (float)ENCODER_TEETH;
  motor_cpr = ENCODER_CPR * gear_ratio;
  counts_per_degree = motor_cpr / 360.0f;
}

// ========== 전역 변수 ==========
volatile long encoder1_count = 0;
volatile long encoder2_count = 0;

long center_count1 = 0;  // 전원 ON 시점의 위치
long center_count2 = 0;

float target_angle1 = 0.0f;
float target_angle2 = 0.0f;

float pid1_integral = 0, pid1_prev_error = 0;
float pid2_integral = 0, pid2_prev_error = 0;

String serial_buffer = "";
uint32_t last_serial_time = 0;

// ========== USB Audio 콜백 ==========
size_t audio_write_callback(const uint8_t* data, size_t len, Adafruit_USBD_Audio& ref) {
  int16_t* samples = (int16_t*)data;
  int sample_count = len / 2;
  
  if (sample_count >= 2) {
    current_audio_left = samples[sample_count - 2];
    current_audio_right = samples[sample_count - 1];
    audio_data_ready = true;
  }
  
  return len;
}

// ========== 각도 변환 ==========
float simtoolsToAngle(int value) {
  if (value <= 511) {
    return map(value, 0, 511, ANGLE_MIN * 100, 0) / 100.0f;
  } else {
    return map(value, 511, 1024, 0, ANGLE_MAX * 100) / 100.0f;
  }
}

long angleToEncoderCount(float angle, long center) {
  return center + (long)(angle * counts_per_degree);
}

float encoderCountToAngle(long count, long center) {
  return (count - center) / counts_per_degree;
}

// ========== 엔코더 인터럽트 ==========
void encoder1_isr() {
  bool a = digitalRead(ENC1_A);
  bool b = digitalRead(ENC1_B);
  encoder1_count += ((a == b) ? -1 : 1) * ENC1_DIRECTION;
}

void encoder2_isr() {
  bool a = digitalRead(ENC2_A);
  bool b = digitalRead(ENC2_B);
  encoder2_count += ((a == b) ? -1 : 1) * ENC2_DIRECTION;
}

// ========== MD30C 모터 제어 ==========
void setMotorMD30C(uint8_t pwm_pin, uint8_t dir_pin, int pwm, int8_t direction) {
  pwm = pwm * direction;
  pwm = constrain(pwm, -MAX_PWM, MAX_PWM);
  
  if (pwm > 0) {
    digitalWrite(dir_pin, HIGH);
    analogWrite(pwm_pin, pwm);
  } else if (pwm < 0) {
    digitalWrite(dir_pin, LOW);
    analogWrite(pwm_pin, -pwm);
  } else {
    analogWrite(pwm_pin, 0);
  }
}

// ========== PID 제어 ==========
int computePID(float error, float &integral, float &prev_error) {
  float p = KP * error;
  
  integral += error * 0.005f;
  integral = constrain(integral, -1000, 1000);
  float i = KI * integral;
  
  float d = KD * (error - prev_error) / 0.005f;
  prev_error = error;
  
  return (int)constrain(p + i + d, -MAX_PWM, MAX_PWM);
}

// ========== SimTools 파싱 ==========
void parseSimToolsData(String data) {
  int val1 = 0, val2 = 0;
  bool foundA = false, foundB = false;
  bool negative = false;
  int current_val = 0;
  
  for (size_t i = 0; i < data.length(); i++) {
    char c = data.charAt(i);
    
    if (c == 'A') {
      foundA = true;
      foundB = false;
      current_val = 0;
      negative = false;
    }
    else if (c == 'B') {
      if (foundA) {
        val1 = negative ? -current_val : current_val;
        foundB = true;
        current_val = 0;
        negative = false;
      }
    }
    else if (c == '-') {
      negative = true;
    }
    else if (c >= '0' && c <= '9') {
      current_val = current_val * 10 + (c - '0');
    }
  }
  
  if (foundB) {
    val2 = negative ? -current_val : current_val;
    target_angle1 = simtoolsToAngle(val1);
    target_angle2 = simtoolsToAngle(val2);
  }
}

// ========== 초기화 ==========
void setup() {
  // TinyUSB 초기화
  if (!TinyUSBDevice.isInitialized()) {
    TinyUSBDevice.begin(0);
  }
  
  // 시리얼 초기화
  Serial.begin(SERIAL_BAUD);
  delay(1000);
  
  Serial.println("Motion Simulator v2.1 - MD30C R2 (No EEPROM)");
  
  // 계산된 값 업데이트
  updateCalculatedValues();
  
  // MD30C R2 모터 핀 설정
  pinMode(M1_PWM, OUTPUT);
  pinMode(M1_DIR, OUTPUT);
  pinMode(M2_PWM, OUTPUT);
  pinMode(M2_DIR, OUTPUT);
  
  // PWM 설정
  analogWriteFreq(PWM_FREQ);
  analogWriteResolution(8);
  
  // 초기 상태: 모터 정지
  analogWrite(M1_PWM, 0);
  analogWrite(M2_PWM, 0);
  digitalWrite(M1_DIR, LOW);
  digitalWrite(M2_DIR, LOW);
  
  // 엔코더 핀
  pinMode(ENC1_A, INPUT_PULLUP);
  pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(ENC2_A, INPUT_PULLUP);
  pinMode(ENC2_B, INPUT_PULLUP);
  
  pinMode(LED_PIN, OUTPUT);
  
  // 인터럽트
  attachInterrupt(digitalPinToInterrupt(ENC1_A), encoder1_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), encoder2_isr, CHANGE);
  
  // 전원 ON 위치를 중심으로 설정
  noInterrupts();
  encoder1_count = 0;
  encoder2_count = 0;
  center_count1 = 0;
  center_count2 = 0;
  interrupts();
  
  // USB Audio 초기화
  usb_audio.setWriteCallback(audio_write_callback);
  
  if (!usb_audio.begin(AUDIO_SAMPLE_RATE, AUDIO_CHANNELS, AUDIO_BITS)) {
    Serial.println("USB Audio init failed!");
  } else {
    Serial.println("USB Audio OK");
  }
  
  // 재열거
  if (TinyUSBDevice.mounted()) {
    TinyUSBDevice.detach();
    delay(10);
    TinyUSBDevice.attach();
  }
  
  Serial.println("READY");
  Serial.println("Power-on position set as center");
  
  digitalWrite(LED_PIN, HIGH);
  delay(200);
  digitalWrite(LED_PIN, LOW);
}

// ========== 메인 루프 ==========
void loop() {
  // TinyUSB 폴링
  #ifdef TINYUSB_NEED_POLLING_TASK
  TinyUSBDevice.task();
  #endif
  
  // 시리얼 수신 (SimTools 데이터만)
  while (Serial.available()) {
    char c = Serial.read();
    serial_buffer += c;
    last_serial_time = millis();
    
    if (c == '\n') {
      String cmd = serial_buffer;
      cmd.trim();
      
      // SimTools 데이터만 파싱
      if (cmd.indexOf('A') >= 0 && cmd.indexOf('B') >= 0) {
        parseSimToolsData(cmd);
      }
      
      serial_buffer = "";
    }
  }
  
  // 타임아웃 파싱
  if (serial_buffer.length() > 0 && (millis() - last_serial_time > 5)) {
    if (serial_buffer.indexOf('A') >= 0 && serial_buffer.indexOf('B') >= 0) {
      parseSimToolsData(serial_buffer);
    }
    serial_buffer = "";
  }
  
  // 엔코더 읽기
  noInterrupts();
  long enc1 = encoder1_count;
  long enc2 = encoder2_count;
  interrupts();
  
  // 각도 계산
  float current_angle1 = encoderCountToAngle(enc1, center_count1);
  float current_angle2 = encoderCountToAngle(enc2, center_count2);
  
  // 목표 카운트
  long target_count1 = angleToEncoderCount(target_angle1, center_count1);
  long target_count2 = angleToEncoderCount(target_angle2, center_count2);
  
  // 오차
  int16_t error1 = target_count1 - enc1;
  int16_t error2 = target_count2 - enc2;
  
  // PID
  int pwm1 = computePID(error1, pid1_integral, pid1_prev_error);
  int pwm2 = computePID(error2, pid2_integral, pid2_prev_error);
  
  // USB 오디오 믹싱
  int audio_left = 0;
  int audio_right = 0;
  
  if (AUDIO_ENABLED && audio_data_ready) {
    audio_left = map(current_audio_left, -32768, 32767, -AUDIO_GAIN, AUDIO_GAIN);
    audio_right = map(current_audio_right, -32768, 32767, -AUDIO_GAIN, AUDIO_GAIN);
  }
  
  // MD30C 모터 출력 (모션 + 스테레오 오디오)
  setMotorMD30C(M1_PWM, M1_DIR, pwm1 + audio_left, MOTOR1_DIRECTION);
  setMotorMD30C(M2_PWM, M2_DIR, pwm2 + audio_right, MOTOR2_DIRECTION);
  
  // LED (USB Audio 상태 표시)
  if (usb_audio.updateLED()) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  }
  
  delayMicroseconds(5000);
}
