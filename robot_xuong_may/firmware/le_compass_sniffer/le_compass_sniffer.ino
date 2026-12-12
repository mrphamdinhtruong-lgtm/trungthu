/*
 * =====================================================================
 *  BẢN CHẨN ĐOÁN LA BÀN LE COMPASS V2 – KHÔNG PHẢI FIRMWARE ROBOT
 * =====================================================================
 *  Mục đích: đo tín hiệu chân TX của la bàn (nối vào A4 của Arduino UNO) để
 *  XÁC ĐỊNH tốc độ baud và khung dữ liệu – khi chưa có tài liệu nhà sản xuất.
 *  Sketch chỉ GHI THỜI ĐIỂM các cạnh xung trên A4 (Timer1, bước 0,5 µs, làm tròn 1 µs)
 *  rồi gửi nguyên về Raspberry Pi; việc phân tích làm ở tools/le_compass_probe.py.
 *  Không giải mã, không tính góc. Chỉ gửi ra la bàn khi Pi ra lệnh T (bản 1.1).
 *
 *  AN TOÀN:
 *   * Mọi chân điều khiển L298N đặt LOW ngay khi khởi động -> động cơ KHÔNG quay.
 *   * Không dùng I2C (A4/A5), không dùng D0/D1 (USB tới Pi).
 *   * A4 là ngõ vào (có điện trở kéo lên trong chip) <- TX la bàn qua điện trở nối tiếp.
 *   * A5 = ngõ ra UART phần mềm tới RX la bàn, BẮT BUỘC qua cầu chia áp 4,7k / (4,7k + 4,7k) xuống GND
 *     (mức cao ~3,2 V, chân RX la bàn chưa rõ chịu 5 V). Nghỉ ở mức 1; chỉ phát khi có lệnh T.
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
 *   T,<hex>,<baud>,<ms>[,<n>,<cách ms>]  (bản 1.1) -> bắt đầu ghi A4 như M, trong lúc ghi phát <n> lần (1..20)
 *                   các byte <hex> (1..4 byte, vd 7A = 'z') ra A5 kiểu 8N1 ở <baud> (1200..115200), cách nhau
 *                   <cách ms> (2..1000); lần đầu sau 2 ms. Trả về thêm (trước dòng S):
 *                   W,<số lần đã phát>,<thời điểm lịch lần đầu>,<khoảng cách>,<trễ 0>,<trễ 1>,...
 *                     (đơn vị 0,5 µs, tính từ lúc bắt đầu ghi; trễ = thời điểm phát thật - lịch, tối đa 255)
 *                   Sai tham số -> A,ERR,ARG.
 *   (Chữ lệnh khác firmware robot: lỡ gửi lệnh robot W/O/S/C... tới bản này chỉ nhận A,ERR,CMD.)
 *
 *  THIẾT KẾ để đo được tới 115200 baud (1 bit = 8,7 µs = 139 chu kỳ máy):
 *   * Ngắt đổi mức chỉ chép (mức A4, TCNT1, byte thấp số lần tràn) vào bộ nhớ (~100 chu kỳ).
 *   * Lúc ghi tắt ngắt Timer0 (millis) để không làm trễ ngắt đổi mức; tính toán để SAU khi ghi xong.
 * =====================================================================
 */
#include <Arduino.h>
#include <avr/wdt.h>

#define SNIFFER_VERSION "1.1"
#define N_REC 450                                    // 450 cạnh × 3 byte = 1350 byte RAM (chừa ngăn xếp)
#define MAX_MS 8000UL                                // < 256 lần tràn Timer1 -> byte thấp số lần tràn đủ dùng
#define MAX_SEND 20                                  // số lần phát tối đa trong 1 lệnh T
#define MAX_TX 4                                     // số byte tối đa mỗi lần phát

static const uint8_t MOTOR_PINS[] = {5, 6, 9, 10, 4, 8, 12, A0, 7, 11, 13, A1};   // EN + IN của 2 L298N

volatile uint16_t recT[N_REC];                       // TCNT1 lúc có cạnh, bit 0 thay bằng mức A4 sau cạnh
volatile uint8_t recO[N_REC];                        // byte thấp của số lần tràn Timer1 lúc đó
volatile uint16_t nRec = N_REC;                      // = N_REC khi KHÔNG ghi (ngắt chỉ đếm)
volatile uint16_t edgeCnt = 0;                       // số lần ngắt khi không ghi (cho lệnh L)
volatile uint16_t ovf = 0;                           // số lần tràn Timer1 (mỗi 32,768 ms)
static uint8_t txBuf[MAX_TX];                        // byte phát ra A5 (lệnh T)
static uint8_t txLen = 0;
static uint8_t sendDev[MAX_SEND];                    // trễ thật so với lịch phát (0,5 µs)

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

// ---------------------------------------------------------------------
// Phát UART phần mềm ra A5 (PC5), 8N1, định thời bằng Timer1 (0,5 µs) – bitQ8 = số bước 0,5 µs / bit × 256.
// Tắt ngắt từ bit start tới hết bit 7 (cạnh đúng giờ); bật lại trong bit stop để kịp ghi la bàn trả lời ngay.
// ---------------------------------------------------------------------
static uint16_t txBytes(uint32_t bitQ8) {             // -> TCNT1 lúc bắt đầu bit start của byte đầu
  uint16_t tFirst = 0;
  for (uint8_t k = 0; k < txLen; k++) {
    uint8_t b = txBuf[k];
    uint8_t sreg = SREG;
    noInterrupts();
    uint16_t t0 = TCNT1;
    PORTC &= ~_BV(5);                                // bit start
    if (k == 0) tFirst = t0;
    uint32_t acc = 0;
    for (uint8_t i = 0; i < 8; i++) {
      acc += bitQ8;
      uint16_t target = t0 + (uint16_t)(acc >> 8);
      bool one = (b >> i) & 1;
      while ((int16_t)(TCNT1 - target) < 0) {}
      if (one) PORTC |= _BV(5); else PORTC &= ~_BV(5);
    }
    acc += bitQ8;
    uint16_t target = t0 + (uint16_t)(acc >> 8);
    while ((int16_t)(TCNT1 - target) < 0) {}
    PORTC |= _BV(5);                                 // bit stop
    SREG = sreg;
    acc += bitQ8;
    target = t0 + (uint16_t)(acc >> 8);
    while ((int16_t)(TCNT1 - target) < 0) {}
  }
  return tFirst;
}

static void capture(uint32_t ms, uint8_t nSend = 0, uint32_t gapMs = 0, uint32_t bitQ8 = 0) {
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
  const uint32_t first = 4000UL, gapT = gapMs * 2000UL;   // lần phát đầu sau 2 ms
  uint32_t nextT = t0 + first;
  uint8_t sent = 0;
  while (true) {
    wdt_reset();
    noInterrupts(); uint16_t o = ovf; n = nRec; interrupts();
    if (n >= N_REC || (uint16_t)(o - o0) >= nOvf) break;
    if (sent < nSend) {
      // chỉ CHÉP số đo khi tắt ngắt (vài chu kỳ), tính toán sau -> không làm trễ ngắt ghi cạnh xung
      noInterrupts(); uint16_t lo = TCNT1; uint16_t hi = ovf; uint8_t tf = TIFR1; interrupts();
      if ((tf & _BV(TOV1)) && lo < 0x8000) hi++;
      uint32_t now = ((uint32_t)hi << 16) | lo;
      if ((int32_t)(now - nextT) >= 0) {
        uint16_t dev = txBytes(bitQ8) - (uint16_t)nextT;      // trễ thật của bit start so với lịch
        sendDev[sent++] = dev > 255 ? 255 : (uint8_t)dev;
        nextT += gapT;
      }
    }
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
  if (nSend) {
    Serial.print(F("W,")); Serial.print(sent); Serial.print(','); Serial.print(first); Serial.print(',');
    Serial.print(gapT);
    for (uint8_t i = 0; i < sent; i++) { Serial.print(','); Serial.print(sendDev[i]); }
    Serial.println();
  }
  Serial.print(F("S,")); Serial.print(count); Serial.print(',');
  Serial.print(lvl0); Serial.print(','); Serial.print(elapsed); Serial.print(',');
  Serial.print(full ? 1 : 0); Serial.print(',');
  Serial.println(dropped);
  dumpPass(true, n, lvl0, t0, &dropped, &last);
  Serial.println('Z');
}

static char line[32];
static uint8_t lineLen = 0;

static int8_t hexv(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  c |= 0x20;
  return (c >= 'a' && c <= 'f') ? c - 'a' + 10 : -1;
}

// T,<hex>,<baud>,<ms>[,<n>,<cách ms>]
static bool cmdSend(char* p) {
  txLen = 0;
  while (txLen < MAX_TX && hexv(p[0]) >= 0 && hexv(p[1]) >= 0) {
    txBuf[txLen++] = (uint8_t)((hexv(p[0]) << 4) | hexv(p[1]));
    p += 2;
  }
  if (txLen == 0 || *p != ',') return false;
  uint32_t baud = strtoul(p + 1, &p, 10);
  if (*p != ',') return false;
  uint32_t ms = strtoul(p + 1, &p, 10);
  uint32_t nS = 1, gap = 20;
  if (*p == ',') {
    nS = strtoul(p + 1, &p, 10);
    if (*p == ',') gap = strtoul(p + 1, &p, 10);
  }
  if (*p != 0 || baud < 1200 || baud > 115200 || nS < 1 || nS > MAX_SEND || gap < 2 || gap > 1000) return false;
  if (txLen * 10UL * 1000UL >= gap * baud) return false;            // các byte phải phát xong trước lần sau
  capture(ms, (uint8_t)nS, gap, (2000000UL * 256UL + baud / 2) / baud);
  return true;
}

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
  } else if (s[0] == 'T' && s[1] == ',') {
    if (!cmdSend(s + 2)) Serial.println(F("A,ERR,ARG"));
  } else if (s[0] != 0) {
    Serial.println(F("A,ERR,CMD"));
  }
}

void setup() {
  MCUSR = 0;
  wdt_disable();
  PORTC |= _BV(5);                                      // A5 = mức nghỉ 1 của UART tới RX la bàn (càng sớm càng tốt)
  DDRC |= _BV(5);
  for (uint8_t i = 0; i < sizeof(MOTOR_PINS); i++) {   // L298N: tắt hết -> động cơ không quay
    pinMode(MOTOR_PINS[i], OUTPUT);
    digitalWrite(MOTOR_PINS[i], LOW);
  }
  pinMode(A4, INPUT_PULLUP);                            // TX la bàn -> A4 (không nối thì A4 ở mức 1)
  // A5: ngõ ra UART tới RX la bàn (qua cầu chia áp), đã đặt mức 1 ở trên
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
