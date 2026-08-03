/*
 * BOARD B  -  2 load cells + 2 SE360A encoders
 *
 * Emits the same convention board A uses, so one ROS2 node handles both:
 *
 *     DATA,<millis>,<kg1>,<kg2>,<deg1>,<deg2>
 *
 * A channel that fails to read is sent as "nan".
 *
 * Commands, single characters, no line ending needed:
 *     't'   tare both load cells
 *     'z'   zero both encoders at their current position
 *     'd'   dump raw encoder words, repeatedly, for diagnosis
 *     's'   stop the dump
 *     'i'   print the identity line
 *
 * IDENTITY
 * The board announces itself as
 *
 *     #ID,B,2,2          name, load cell count, encoder count
 *
 * a few times immediately after reset, and again whenever 'i' arrives.
 * The launch file probes each port for this, so which board lands on
 * which /dev/ttyUSB no longer matters.
 *
 * ================= WIRING =================
 *  Encoders - WHT/YEL/BLU shared, only CSN differs:
 *      RED -> 5V         BLK -> GND
 *      WHT (MOSI) -> D11   YEL (MISO) -> D12   BLU (CLK) -> D13
 *      GRN (CSN)  -> D6 for encoder 1 , D7 for encoder 2
 *
 *  HX711 #1: DT -> D2 , SCK -> D3      HX711 #2: DT -> D4 , SCK -> D5
 *
 *  Load cell (Curiotec CSBA) -> HX711:
 *      RED = EX+ -> E+     WHITE = EX- -> E-
 *      GREEN = SIG+ -> A+  BLUE  = SIG- -> A-     SHIELD -> GND
 *
 * ================= ENCODER TIMING =================
 * Three details in softSpiTransfer16 are load-bearing and must not be
 * "tidied": the ~55.6 kHz clock (hardware SPI cannot go this slow on a
 * 16 MHz AVR), the two-frame 0xFFFF then 0x0000 sequence with CS released
 * between them, and the mode-1 edge timing.
 */

#include <Arduino.h>
#include <HX711.h>
#include <avr/io.h>
#include <avr/interrupt.h>

// Counts per kg. Theoretical for a Curiotec CSBA-50L at HX711 gain 128:
//   2147483 x 3.0 mV/V / 50 kg = 128849
// Calibrate with a known mass and replace these.
float cal_factor_1 = -128849.0f;
float cal_factor_2 = -128849.0f;

// Encoder zero positions in 14-bit counts, applied at startup.
uint16_t encoder1ZeroDefault = 0;
uint16_t encoder2ZeroDefault = 0;

const uint32_t PRINT_INTERVAL_MS = 100UL;      // 10 rows per second
constexpr uint8_t SOFT_SPI_HALF_PERIOD_US = 9;

constexpr uint8_t ENC1_CS = 6;
constexpr uint8_t ENC2_CS = 7;
constexpr uint8_t LC1_DT  = 2, LC1_SCK = 3;
constexpr uint8_t LC2_DT  = 4, LC2_SCK = 5;

// D11 = PB3 = MOSI , D12 = PB4 = MISO , D13 = PB5 = CLK
static inline void clkLow()   { PORTB &= (uint8_t)~_BV(PB5); }
static inline void clkHigh()  { PORTB |=  _BV(PB5); }
static inline void mosiLow()  { PORTB &= (uint8_t)~_BV(PB3); }
static inline void mosiHigh() { PORTB |=  _BV(PB3); }
static inline bool misoHigh() { return (PINB & _BV(PB4)) != 0; }

HX711 cell1, cell2;
float weight1 = 0.0f, weight2 = 0.0f;
uint32_t lastCell1 = 0, lastCell2 = 0;
uint16_t enc1Zero = 0, enc2Zero = 0;

uint16_t softSpiTransfer16(uint8_t csPin, uint16_t txWord) {
  uint16_t rx = 0;
  uint8_t savedSREG = SREG;
  cli();

  clkLow();
  digitalWrite(csPin, LOW);
  delayMicroseconds(3);

  for (uint8_t bit = 0; bit < 16; ++bit) {
    clkHigh();
    if ((txWord & 0x8000U) != 0U) mosiHigh(); else mosiLow();
    txWord <<= 1;
    delayMicroseconds(SOFT_SPI_HALF_PERIOD_US);

    clkLow();
    rx <<= 1;
    if (misoHigh()) rx |= 0x0001U;
    delayMicroseconds(SOFT_SPI_HALF_PERIOD_US);
  }

  delayMicroseconds(3);
  digitalWrite(csPin, HIGH);
  mosiLow();

  SREG = savedSREG;
  delayMicroseconds(10);
  return rx;
}

uint16_t readEncoderRaw(uint8_t csPin) {
  (void)softSpiTransfer16(csPin, 0xFFFFU);
  return softSpiTransfer16(csPin, 0x0000U);
}

float encoderDegrees(uint16_t raw, uint16_t zero) {
  uint16_t count = (uint16_t)(((raw & 0x3FFFU) - zero) & 0x3FFFU);
  return (float)count * (360.0F / 16384.0F);
}

void zeroEncoders() {
  enc1Zero = readEncoderRaw(ENC1_CS) & 0x3FFFU;
  enc2Zero = readEncoderRaw(ENC2_CS) & 0x3FFFU;
  Serial.print(F("# encoders zeroed, offsets "));
  Serial.print(enc1Zero);
  Serial.print('/');
  Serial.println(enc2Zero);
}

// Raw diagnostic. 0 degrees and a raw word of 0x0000 are completely
// different faults: the first can be a legitimate reading at the zero
// reference, the second means nothing came back over SPI at all.
//
// Read while turning a shaft by hand:
//   raw changes            -> the encoder is fine
//   raw stuck at 0x0000    -> no data. MISO contention between the two
//                             encoders, or an unpowered encoder.
//   raw stuck at 0xFFFF    -> line idles high, nothing answering
//   only one encoder moves -> that unit or its CSN wire
bool dumping = false;

void dumpRaw() {
  uint16_t r1 = readEncoderRaw(ENC1_CS);
  uint16_t r2 = readEncoderRaw(ENC2_CS);
  Serial.print(F("# RAW enc1=0x"));
  if (r1 < 0x1000) Serial.print('0');
  if (r1 < 0x0100) Serial.print('0');
  if (r1 < 0x0010) Serial.print('0');
  Serial.print(r1, HEX);
  Serial.print(F(" count="));
  Serial.print(r1 & 0x3FFF);
  Serial.print(F("   enc2=0x"));
  if (r2 < 0x1000) Serial.print('0');
  if (r2 < 0x0100) Serial.print('0');
  if (r2 < 0x0010) Serial.print('0');
  Serial.print(r2, HEX);
  Serial.print(F(" count="));
  Serial.println(r2 & 0x3FFF);
}

// tare(20) blocks for about two seconds per channel while it collects
// its samples, so loop() cannot refresh the freshness timestamps during
// that time. Without the refresh below, the channel tared LAST has just
// finished a conversion when tareAll returns, is not ready for the next
// one yet, and gets reported as "nan" - despite having just completed
// twenty successful reads. Twenty good reads is exactly the proof that
// the channel is alive, so stamp it.
void tareAll() {
  Serial.println(F("# taring load cells"));

  if (cell1.wait_ready_timeout(1000)) {
    cell1.tare(20);
    weight1 = 0.0f;
    lastCell1 = millis();
  } else {
    Serial.println(F("# cell 1 NO RESPONSE"));
  }

  if (cell2.wait_ready_timeout(1000)) {
    cell2.tare(20);
    weight2 = 0.0f;
    lastCell2 = millis();
  } else {
    Serial.println(F("# cell 2 NO RESPONSE"));
  }

  Serial.println(F("# tare done"));
}

// Announced early, before the slow HX711 checks, so a probe does not
// have to wait out the whole startup to learn what this board is.
void printIdentity() {
  Serial.println(F("#ID,B,2,2"));
}

void setup() {
  Serial.begin(115200);

  // Repeated because the first bytes after a reset are easily missed.
  for (uint8_t i = 0; i < 3; i++) { delay(120); printIdentity(); }

  pinMode(ENC1_CS, OUTPUT); digitalWrite(ENC1_CS, HIGH);
  pinMode(ENC2_CS, OUTPUT); digitalWrite(ENC2_CS, HIGH);

  DDRB |=  _BV(PB3) | _BV(PB5);
  DDRB &= (uint8_t)~_BV(PB4);
  clkLow();
  mosiLow();

  cell1.begin(LC1_DT, LC1_SCK);
  cell2.begin(LC2_DT, LC2_SCK);
  cell1.set_scale(cal_factor_1);
  cell2.set_scale(cal_factor_2);

  enc1Zero = encoder1ZeroDefault;
  enc2Zero = encoder2ZeroDefault;

  delay(500);
  Serial.println(F("# board B: 2 load cells + 2 encoders"));
  Serial.print(F("# cell 1"));
  Serial.println(cell1.wait_ready_timeout(1500) ? F(" ok") : F(" NO RESPONSE"));
  Serial.print(F("# cell 2"));
  Serial.println(cell2.wait_ready_timeout(1500) ? F(" ok") : F(" NO RESPONSE"));

  // Auto-tare rather than waiting for a keypress, so the ROS2 node can
  // bring the board up unattended.
  Serial.println(F("# auto-tare in 3 s, remove all load"));
  delay(3000);
  tareAll();

  Serial.println(F("# columns: DATA,millis,kg1,kg2,deg1,deg2"));
}

void loop() {
  uint32_t now = millis();

  if (cell1.is_ready()) { weight1 = cell1.get_units(1); lastCell1 = now; }
  if (cell2.is_ready()) { weight2 = cell2.get_units(1); lastCell2 = now; }

  static uint32_t lastPrint = 0;
  if (now - lastPrint >= PRINT_INTERVAL_MS) {
    lastPrint = now;

    if (dumping) { dumpRaw(); }

    float deg1 = encoderDegrees(readEncoderRaw(ENC1_CS), enc1Zero);
    float deg2 = encoderDegrees(readEncoderRaw(ENC2_CS), enc2Zero);

    Serial.print(F("DATA,"));
    Serial.print(now);            // board clock, for drift analysis on the PC
    Serial.print(',');
    if (now - lastCell1 > 1000) Serial.print(F("nan")); else Serial.print(weight1, 3);
    Serial.print(',');
    if (now - lastCell2 > 1000) Serial.print(F("nan")); else Serial.print(weight2, 3);
    Serial.print(',');
    Serial.print(deg1, 3);
    Serial.print(',');
    Serial.println(deg2, 3);
  }

  if (Serial.available()) {
    char c = Serial.read();
    if      (c == 't' || c == 'T') tareAll();
    else if (c == 'z' || c == 'Z') zeroEncoders();
    else if (c == 'd' || c == 'D') { dumping = true;  Serial.println(F("# raw dump on")); }
    else if (c == 's' || c == 'S') { dumping = false; Serial.println(F("# raw dump off")); }
    else if (c == 'i' || c == 'I') printIdentity();
  }
}