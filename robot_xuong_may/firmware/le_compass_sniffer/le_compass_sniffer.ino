/*
 * =====================================================================
 *  BẢN CHẨN ĐOÁN LA BÀN LE COMPASS V2 – KHÔNG PHẢI FIRMWARE ROBOT
 * =====================================================================
 *  Mục đích: đo tín hiệu chân TX của la bàn (nối vào A4 của Arduino UNO) để
 *  XÁC ĐỊNH tốc độ baud và khung dữ liệu – khi chưa có tài liệu nhà sản xuất.
 *  Sketch chỉ GHI THỜI ĐIỂM các cạnh xung trên A4 (Timer1, bước 0,5 µs, làm tròn 1 µs)
 *  rồi gửi nguyên về Raspberry Pi; việc phân tích làm ở tools/le_compass_probe.py.
 *  Không giải mã, không tính góc, không giả định giao thức.
 *
 *  AN TOÀN:
 *   * Mọi chân điều khiển L298N đặt LOW ngay khi khởi động -> động cơ KHÔNG quay.
 *   * Không dùng I2C (A4/A5), không dùng D0/D1 (USB tới Pi), không xuất tín hiệu ra la bàn.
 *   * A4 là ngõ vào (có điện trở kéo lên trong chip); chân RX của la bàn KHÔNG nối.
 *
 *  Nạp:   python flash_arduino.py --sniffer      (ROBOT MENU mục 10 -> 1 làm hộ)
 *  Trả về firmware robot:  python flash_arduino.py   (ROBOT MENU mục 8)
 *
 *  GIAO THỨC với Pi (USB, 115200 8N1, dòng kết thúc '\n'):
 *   ?            -> I,LE_SNIFFER,1.0,00000000,0,0,0
 *   L            -> L,<số lần ngắt đổi mức trong 1 s>,<mức chân A4 hiện tại>
 *   M,<ms>       -> ghi tối đa <ms> mili giây (10..8000, hoặc tới khi đầy bộ nhớ) rồi gửi:
 *                   S,<số giá trị>,<mức A4 lúc bắt đầu>,<thời gian đã ghi, đơn vị 0,5 µs>,<1 = đầy bộ nhớ>,
 *                     <số cạnh bị bỏ: 2 cạnh quá sát nhau gộp làm 1 lần ngắt (xung quá ngắn / nhiễu)>
 *                   D,<v>,<v>,...   (tối đa 16 giá trị / dòng)
 *                   Z
 *     Mỗi giá trị v = khoảng thời gian (đơn vị 0,5 µs) từ cạnh trước (hoặc lúc bắt đầu) tới cạnh này.
 *     v >= 32768 là khoảng dài, chiếm 2 giá trị: ((v1 & 0x7FFF) << 15) | v2.
 *   (Chữ lệnh khác firmware robot: lỡ gửi lệnh robot W/O/S/C... tới bản này chỉ nhận A,ERR,CMD.)
 *
 *  THIẾT KẾ để đo được tới 115200 baud (1 bit = 8,7 µs = 139 chu kỳ máy):
 *   * Ngắt đổi mức chỉ chép (mức A4, TCNT1, byte thấp số lần tràn) vào bộ nhớ (~100 chu kỳ).
 *   * Lúc ghi tắt ngắt Timer0 (millis) để không làm trễ ngắt đổi mức; tính toán để SAU khi ghi xong.
 * =====================================================================
 */
#include <Arduino.h>
#include <avr/wdt.h>

#define SNIFFER_VERSION "1.0"
#define N_REC 450                                    // 450 cạnh × 3 byte = 1350 byte RAM (chừa ngăn xếp)
#define MAX_MS 8000UL                                // < 256 lần tràn Timer1 -> byte thấp số lần tràn đủ dùng

static const uint8_t MOTOR_PINS[] = {5, 6, 9, 10, 4, 8, 12, A0, 7, 11, 13, A1};   // EN + IN của 2 L298N

volatile uint16_t recT[N_REC];                       // TCNT1 lúc có cạnh, bit 0 thay bằng mức A4 sau cạnh
volatile uint8_t recO[N_REC];                        // byte thấp của số lần tràn Timer1 lúc đó
volatile uint16_t nRec = N_REC;                      // = N_REC khi KHÔNG ghi (ngắt chỉ đếm)
volatile uint16_t edgeCnt = 0;                       // số lần ngắt khi không ghi (cho lệnh L)
volatile uint16_t ovf = 0;                           // số lần tràn Timer1 (mỗi 32,768 ms)

static inline uint32_t ticksNow() {                  // thời gian 32 bit, đơn vị 0,5 µs (gọi khi đã tắt ngắt)
  uint16_t lo = TCNT1;
  uint16_t hi = ovf;
  if ((TIFR1 & _BV(TOV1)) && lo < 0x8000) hi++;
  return ((uint32_t)hi << 16) | lo;
}

ISR(TIMER1_OVF_vect) { ovf++; }

// Ngắt đổi mức A4: làm ÍT NHẤT có thể.
ISR(PCINT1_vect) {
  uint8_t p = PINC;                                  // mức A4 (PC4) ngay sau cạnh
  uint16_t t = TCNT1;
  uint8_t o = *(volatile uint8_t*)&ovf;              // byte thấp (1 lệnh đọc, không bị xé đôi)
  if ((TIFR1 & _BV(TOV1)) && !(t & 0x8000)) o++;     // Timer1 vừa tràn nhưng ngắt tràn chưa kịp chạy
  uint16_t n = nRec;
  if (n >= N_REC) { edgeCnt++; return; }
  recT[n] = (t & 0xFFFE) | ((p >> 4) & 1);
  recO[n] = o;
  nRec = n + 1;
}

// ---------------------------------------------------------------------
// Sau khi ghi: đổi thời điểm (16 bit + byte tràn) -> khoảng thời gian giữa các cạnh, gửi về Pi
// ---------------------------------------------------------------------
static uint16_t dumpPass(bool send, uint16_t n, uint8_t lvl0, uint32_t t0, uint16_t* dropped, uint32_t* lastOut) {
  uint16_t epoch = (uint16_t)(t0 >> 16);
  uint32_t last = t0;
  uint8_t lv = lvl0;
  uint16_t count = 0, drop = 0;
  uint8_t col = 0;
  for (uint16_t i = 0; i < n; i++) {
    uint16_t raw = recT[i];
    epoch += (uint8_t)(recO[i] - (uint8_t)epoch);    // tiến số lần tràn (2 cạnh cách nhau < 8 s)
    uint32_t t = ((uint32_t)epoch << 16) | (raw & 0xFFFE);
    uint8_t l = raw & 1;
    if (l == lv) { drop++; continue; }               // 2 cạnh gộp 1 lần ngắt -> bỏ cả cặp (mức không đổi)
    lv = l;
    uint32_t d = t - last;
    last = t;
    uint16_t v[2];
    uint8_t k = 0;
    if (d < 0x8000UL) {
      v[k++] = (uint16_t)d;
    } else {
      v[k++] = 0x8000 | (uint16_t)((d >> 15) & 0x7FFF);
      v[k++] = (uint16_t)(d & 0x7FFF);
    }
    for (uint8_t j = 0; j < k; j++) {
      count++;
      if (!send) continue;
      if (col == 0) Serial.print('D');
      Serial.print(',');
      Serial.print(v[j]);
      if (++col == 16) { Serial.println(); col = 0; wdt_reset(); }
    }
  }
  if (send && col) Serial.println();
  *dropped = drop;
  *lastOut = last;
  return count;
}

static void capture(uint32_t ms) {
  if (ms < 10) ms = 10;
  if (ms > MAX_MS) ms = MAX_MS;
  uint16_t nOvf = (uint16_t)((ms * 1000UL + 32767UL) / 32768UL);   // thời hạn tính theo số lần tràn Timer1
  Serial.flush();                                    // gửi hết dữ liệu cũ trước khi ghi
  uint8_t timsk0 = TIMSK0;
  noInterrupts();
  TIMSK0 = 0;                                        // tắt ngắt Timer0 trong lúc ghi
  uint8_t lvl0 = (PINC >> 4) & 1;
  uint32_t t0 = ticksNow() & 0xFFFFFFFEUL;           // bit 0 = 0 như thời điểm các cạnh
  uint16_t o0 = ovf;
  nRec = 0;                                          // bắt đầu ghi
  interrupts();
  uint16_t n;
  while (true) {
    wdt_reset();
    noInterrupts(); uint16_t o = ovf; n = nRec; interrupts();
    if (n >= N_REC || (uint16_t)(o - o0) >= nOvf) break;
  }
  noInterrupts();
  n = nRec;
  nRec = N_REC;                                      // dừng ghi
  uint32_t tEnd = ticksNow();
  TIMSK0 = timsk0;
  interrupts();
  bool full = n >= N_REC;
  uint16_t dropped;
  uint32_t last;
  uint16_t count = dumpPass(false, n, lvl0, t0, &dropped, &last);
  uint32_t elapsed = full ? (last - t0) : (tEnd - t0);   // đầy bộ nhớ: thời gian ghi = tới cạnh cuối
  Serial.print(F("S,")); Serial.print(count); Serial.print(',');
  Serial.print(lvl0); Serial.print(','); Serial.print(elapsed); Serial.print(',');
  Serial.print(full ? 1 : 0); Serial.print(',');
  Serial.println(dropped);
  dumpPass(true, n, lvl0, t0, &dropped, &last);
  Serial.println('Z');
}

static char line[24];
static uint8_t lineLen = 0;

static void handleLine(char* s) {
  if (s[0] == '?') {
    Serial.println(F("I,LE_SNIFFER," SNIFFER_VERSION ",00000000,0,0,0"));
  } else if (s[0] == 'L') {
    uint32_t total = 0;
    noInterrupts(); uint16_t prev = edgeCnt; interrupts();
    uint32_t start = millis();
    while (millis() - start < 1000) {
      wdt_reset();
      noInterrupts(); uint16_t c = edgeCnt; interrupts();
      total += (uint16_t)(c - prev);
      prev = c;
    }
    Serial.print(F("L,")); Serial.print(total); Serial.print(','); Serial.println((PINC >> 4) & 1);
  } else if (s[0] == 'M') {
    uint32_t ms = (s[1] == ',') ? strtoul(s + 2, NULL, 10) : 3000UL;
    capture(ms);
  } else if (s[0] != 0) {
    Serial.println(F("A,ERR,CMD"));
  }
}

void setup() {
  MCUSR = 0;
  wdt_disable();
  for (uint8_t i = 0; i < sizeof(MOTOR_PINS); i++) {   // L298N: tắt hết -> động cơ không quay
    pinMode(MOTOR_PINS[i], OUTPUT);
    digitalWrite(MOTOR_PINS[i], LOW);
  }
  pinMode(A4, INPUT_PULLUP);                            // TX la bàn -> A4 (không nối thì A4 ở mức 1)
  pinMode(A5, INPUT);                                   // không dùng
  // Timer1: đếm tự do, chia 8 -> 0,5 µs / bước (không dùng PWM D9/D10 vì động cơ tắt)
  TCCR1A = 0;
  TCCR1B = _BV(CS11);
  TCNT1 = 0;
  TIFR1 = _BV(TOV1);
  TIMSK1 = _BV(TOIE1);
  // Ngắt đổi mức chỉ trên A4 (PCINT12)
  PCMSK1 = _BV(PCINT12);
  PCIFR = _BV(PCIF1);
  PCICR |= _BV(PCIE1);
  Serial.begin(115200);
  Serial.println(F("I,LE_SNIFFER," SNIFFER_VERSION ",00000000,0,0,0"));
  wdt_enable(WDTO_2S);
}

void loop() {
  wdt_reset();
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      line[lineLen] = 0;
      if (lineLen) handleLine(line);
      lineLen = 0;
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = c;
    }
  }
}
