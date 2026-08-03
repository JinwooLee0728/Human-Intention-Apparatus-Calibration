/*
 * HX711 x4 (로드셀 4개) : 보정 -> 영점 -> 측정  [멈춤 방지 + ROS2 출력 버전]
 * 보드     : Arduino Nano
 * 라이브러리: "HX711 Arduino Library" (bogde / Bogdan Necula)
 *
 * 배선 (로드셀마다 HX711 모듈이 1개씩 필요!)
 *   셀1 -> HX711 -> Nano :  VCC->5V, GND->GND, DT->D2, SCK->D3
 *   셀2 -> HX711 -> Nano :  VCC->5V, GND->GND, DT->D4, SCK->D5
 *   셀3 -> HX711 -> Nano :  VCC->5V, GND->GND, DT->D6, SCK->D7
 *   셀4 -> HX711 -> Nano :  VCC->5V, GND->GND, DT->D8, SCK->D9
 *
 * ROS2: 매 측정마다 "DATA,millis,c1,c2,c3,c4,total" 한 줄을 추가로 출력.
 *       실패한 셀은 nan 으로 나갑니다.
 */

#include "HX711.h"

// ===== 셀 개수 & 핀 설정 =====
const int NUM_CELLS = 4;
const int DOUT_PINS[NUM_CELLS] = {2, 4, 6, 8};
const int SCK_PINS[NUM_CELLS]  = {3, 5, 7, 9};

// ===== 측정 설정 =====
const byte AVG_SAMPLES   = 1;     // 측정 1회당 평균 샘플 (불안정하면 1로)
const int  SAMPLE_TIMEOUT = 500;  // 샘플 1개당 최대 대기(ms). 넘으면 그 셀은 실패 처리

// ===== 자동 시작 (ROS2/헤드리스용) =====
// true 면 Enter 입력 프롬프트를 건너뛰고 부팅 후 자동으로 영점을 잡습니다.
#define AUTO_START true

// ===== 저장된 보정값 사용 (선택) =====
#define USE_SAVED_FACTOR true
const float SAVED_FACTORS[NUM_CELLS] = {
  -8812.0000f,   // 셀1 (D2/D3)
  -8812.0000f,   // 셀2 (D4/D5)
  -8812.0000f,   // 셀3 (D6/D7)
  -8812.0000f    // 셀4 (D8/D9)
};

HX711 scales[NUM_CELLS];
float cal[NUM_CELLS];

// ----- 보조 함수 선언 -----
void  waitForEnter();
void  startPause();
float readNumberFromSerial();
void  printCellLabel(int i);
bool  waitReady(int i);
bool  readRawAvg(int i, byte times, long &avgOut);
bool  tareCell(int i, byte times);
void  tareAll(byte times);
float calibrateOne(int i);
void  diagnosticLoop();

// Announced early, before the slow HX711 checks, so a probe does not
// have to wait out the whole startup to learn what this board is.
void printIdentity() {
  Serial.println(F("#ID,A,4,0"));
}

void setup() {
  Serial.begin(115200);

  // Repeated because the first bytes after a reset are easily missed.
  for (uint8_t i = 0; i < 3; i++) { delay(120); printIdentity(); }
  delay(300);

  Serial.println(F("================================================"));
  Serial.println(F("   HX711 x4 로드셀 : 보정/측정 (ROS2)"));
  Serial.println(F("================================================"));

  for (int i = 0; i < NUM_CELLS; i++) {
    scales[i].begin(DOUT_PINS[i], SCK_PINS[i]);
  }

  bool allOk = true;
  for (int i = 0; i < NUM_CELLS; i++) {
    if (!waitReady(i)) allOk = false;
  }
  if (!allOk) {
    Serial.println(F("한 개 이상 응답 없음 -> 진단 모드로 진입합니다."));
    diagnosticLoop();
  }

  if (USE_SAVED_FACTOR) {
    for (int i = 0; i < NUM_CELLS; i++) {
      cal[i] = SAVED_FACTORS[i];
      scales[i].set_scale(cal[i]);
    }
    Serial.println();
    Serial.println(F("[저장된 보정값 사용]"));
    for (int i = 0; i < NUM_CELLS; i++) {
      Serial.print(F("  ")); printCellLabel(i);
      Serial.print(F(" factor = ")); Serial.println(cal[i], 4);
    }
    Serial.println(F("모든 로드셀 위 하중을 치우세요 -> 영점."));
    startPause();
    Serial.println(F("영점 측정 중..."));
    tareAll(20);
    Serial.println(F("영점 완료 -> 측정 시작!"));

  } else {
    Serial.println();
    Serial.println(F("[1] 영점 - 모든 로드셀 위 하중을 치우세요."));
    startPause();
    for (int i = 0; i < NUM_CELLS; i++) scales[i].set_scale();   // raw 모드
    Serial.println(F("    영점 측정 중..."));
    tareAll(20);
    Serial.println(F("    영점 완료"));

    for (int i = 0; i < NUM_CELLS; i++) {
      cal[i] = calibrateOne(i);
      scales[i].set_scale(cal[i]);
    }

    Serial.println();
    Serial.println(F("최종 보정값:"));
    for (int i = 0; i < NUM_CELLS; i++) {
      Serial.print(F("  ")); printCellLabel(i);
      Serial.print(F(" = ")); Serial.println(cal[i], 4);
    }
    Serial.println(F("위 값들을 SAVED_FACTORS[] 에 순서대로 넣고"));
    Serial.println(F("USE_SAVED_FACTOR=true 로 바꾸면 다음부터 보정을 건너뜁니다."));

    Serial.println();
    Serial.println(F("    모든 기준 추를 제거한 뒤 측정 시작."));
    startPause();
    tareAll(20);
    Serial.println(F("    측정 시작!"));
  }

  Serial.println(F("(측정 중 't' 입력 시 모든 로드셀 영점 재설정)"));
  Serial.println();
}

void loop() {
  float total = 0.0f;
  bool  anyOk = false;
  float w[NUM_CELLS];
  bool  ok[NUM_CELLS];

  for (int i = 0; i < NUM_CELLS; i++) {
    long avg;
    ok[i] = readRawAvg(i, AVG_SAMPLES, avg);
    if (ok[i]) {
      w[i] = (float)(((double)avg - (double)scales[i].get_offset()) / (double)cal[i]);
      total += w[i];
      anyOk = true;
    } else {
      w[i] = 0.0f;
    }
  }

  // --- 사람용 출력 (시리얼 모니터) ---
  for (int i = 0; i < NUM_CELLS; i++) {
    Serial.print(F("셀")); Serial.print(i + 1); Serial.print(F(": "));
    if (ok[i]) { Serial.print(w[i], 3); Serial.print(F("kg")); }
    else       { Serial.print(F("응답없음")); }
    if (i < NUM_CELLS - 1) Serial.print(F("  |  "));
  }
  if (anyOk) { Serial.print(F("   ==> 합계: ")); Serial.print(total, 3); Serial.print(F(" kg")); }
  Serial.println();

  // --- ROS2 노드용 기계 출력: DATA,millis,c1,c2,c3,c4,total ---
  Serial.print(F("DATA,"));
  Serial.print(millis());       // board clock, for drift analysis on the PC
  for (int i = 0; i < NUM_CELLS; i++) {
    Serial.print(',');
    if (ok[i]) Serial.print(w[i], 3);
    else       Serial.print(F("nan"));
  }
  Serial.print(','); Serial.println(total, 3);

  // 't' 입력 -> 모든 셀 영점 재설정
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 't' || c == 'T') {
      Serial.println(F(">> 영점 재설정 중..."));
      tareAll(20);
      Serial.println(F(">> 완료"));
    }
  }
}

// ====== 보조 함수 ======

// AUTO_START=true 면 잠깐 대기, false 면 Enter 입력 대기
void startPause() {
  if (AUTO_START) {
    Serial.println(F("자동 시작: 2초 후 진행..."));
    delay(2000);
  } else {
    Serial.println(F("(아무거나 입력 후 Enter)"));
    waitForEnter();
  }
}

void printCellLabel(int i) {
  Serial.print(F("셀")); Serial.print(i + 1);
  Serial.print(F(" (D")); Serial.print(DOUT_PINS[i]);
  Serial.print(F("/D"));  Serial.print(SCK_PINS[i]);
  Serial.print(F(")"));
}

bool waitReady(int i) {
  Serial.print(F("연결 확인: ")); printCellLabel(i); Serial.print(F(" "));
  unsigned long start = millis();
  while (!scales[i].is_ready()) {
    Serial.print(F("."));
    delay(200);
    if (millis() - start > 5000) {
      Serial.println(F(" -> 응답 없음!"));
      return false;
    }
  }
  Serial.println(F(" -> OK"));
  return true;
}

// times번 평균한 raw 값. 한 샘플이라도 timeout 나면 false (그 셀 끊김).
bool readRawAvg(int i, byte times, long &avgOut) {
  long sum = 0;
  for (byte t = 0; t < times; t++) {
    if (!scales[i].wait_ready_timeout(SAMPLE_TIMEOUT)) return false;
    sum += scales[i].read();
  }
  avgOut = sum / times;
  return true;
}

bool tareCell(int i, byte times) {
  long avg;
  if (!readRawAvg(i, times, avg)) return false;
  scales[i].set_offset(avg);
  return true;
}

void tareAll(byte times) {
  for (int i = 0; i < NUM_CELLS; i++) {
    if (!tareCell(i, times)) {
      Serial.print(F("  [경고] ")); printCellLabel(i);
      Serial.println(F(" 영점 실패(응답 끊김) -> 배선/전원 확인!"));
    }
  }
}

float calibrateOne(int i) {
  Serial.println();
  Serial.print(F("[보정] ")); printCellLabel(i); Serial.println();
  Serial.print(F("  기준 추를 ")); printCellLabel(i);
  Serial.println(F(" 위에 올리고, 무게를 kg 숫자로 입력 후 Enter (예: 10):"));

  float known = readNumberFromSerial();
  Serial.print(F("  기준 무게 = ")); Serial.print(known, 3); Serial.println(F(" kg"));

  if (known <= 0.0f) {
    Serial.println(F("  [오류] 0 이하 입력. RESET 후 다시 시도하세요."));
    while (true) { delay(1000); }
  }

  Serial.print(F("  보정 측정 중..."));
  long avg;
  if (!readRawAvg(i, 20, avg)) {
    Serial.println(F(" 실패(응답 끊김)! 전원/배선 확인 후 RESET."));
    while (true) { delay(1000); }
  }
  Serial.println(F(" 완료"));

  double netRaw = (double)avg - (double)scales[i].get_offset();
  float factor = (float)(netRaw / known);
  Serial.print(F("  -> factor = ")); Serial.println(factor, 4);

  Serial.print(F("  기준 추를 ")); printCellLabel(i); Serial.println(F(" 에서 제거한 뒤 Enter."));
  waitForEnter();
  return factor;
}

void diagnosticLoop() {
  Serial.println(F(">>> 진단 모드: 배선/전원을 고치면서 상태를 확인하세요."));
  while (true) {
    for (int i = 0; i < NUM_CELLS; i++) {
      Serial.print(F("셀")); Serial.print(i + 1); Serial.print(F(":"));
      Serial.print(scales[i].wait_ready_timeout(250) ? F("OK") : F("없음"));
      Serial.print(F("   "));
    }
    Serial.println();
    delay(300);
  }
}

void waitForEnter() {
  while (Serial.available()) Serial.read();
  while (Serial.available() == 0) { delay(10); }
  while (Serial.available()) Serial.read();
}

float readNumberFromSerial() {
  while (Serial.available()) Serial.read();
  while (Serial.available() == 0) { delay(10); }
  String str = Serial.readStringUntil('\n');
  str.trim();
  return str.toFloat();
}