/* Chạy robot_firmware.elf (biên dịch với Arduino AVR core thật) trên ATmega328P mô phỏng (simavr)
 * + mô hình 4 động cơ / encoder đọc PWM & chân chiều quay thật
 * + con quay MPU-6050 giả trên I2C (A4/A5, địa chỉ 0x68). Dùng bởi tests/test_firmware_sim.py.
 *   hil robot_firmware.elf          -> có MPU-6050
 *   hil robot_firmware.elf --no-imu -> KHÔNG gắn MPU (firmware phải vẫn chạy bình thường)
 *   hil robot_firmware.elf --le-compass -> LA BÀN GIẢ LE COMPASS V2 (UART hỏi 'z' trên A5 – đáp 2 byte trên A4,
 *        đúng như đo trên mạch thật: 115200 8N1, trả sau ~8 µs, 1/5 số lần bận trả sau 300 µs, giá trị cộng dồn
 *        16 bit tăng khi quay trái) + lỗi giả: 1 lần trả rác, la bàn tự đổi mốc, 0,6 s không trả lời.
 *        In thêm: "CMP z=.. rep=.. busy=.. fe=.. jit=.." và "CLI_MAX us" (đoạn khóa ngắt dài nhất).
 * In: "t -> lệnh" (Pi gửi), "t <- dòng" (Arduino trả), "[động cơ vật lý RPM ...]", "OFFSET x". */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <simavr/sim_avr.h>
#include <simavr/sim_elf.h>
#include <simavr/avr_uart.h>
#include <simavr/avr_ioport.h>
#include <simavr/avr_twi.h>

static avr_t *avr;
static char line[256]; static int ln = 0;
static double now(void) { return (double)avr->cycle / 16e6; }
static void uart_out(struct avr_irq_t *irq, uint32_t v, void *p) {
  (void)irq; (void)p;
  if (v == '\n') { line[ln] = 0; printf("%.3f <- %s\n", now(), line); ln = 0; }
  else if (v != '\r' && ln < 255) line[ln++] = (char)v;
}
/* lịch gửi lệnh: (thời điểm, dòng) */
typedef struct { double t; const char *s; } cmd_t;
static cmd_t cmds[800]; static int ncmd = 0;
static double T0 = 0.0;                          /* lệch thời gian: chờ firmware đo con quay lúc khởi động */
static void add(double t, const char *s) { cmds[ncmd].t = t + T0; cmds[ncmd].s = s; ncmd++; }

/* ---------------- MPU-6050 giả (slave I2C 0x68) ---------------- */
#define MPU_ADDR8 0xD0                            /* 0x68 << 1 */
static avr_irq_t *mpu_irq;
static uint8_t mpu_reg[128]; static uint8_t mpu_ptr = 0; static int mpu_sel = 0, mpu_idx = 0;
static double gz_dps(double t) {                  /* tốc độ quay thật của robot (°/s) theo kịch bản */
  if (t >= 1.0 + T0 && t < 2.0 + T0) return 30.0; /* đang chạy W,50: quay trái 30°/s trong 1 s -> +30° */
  return 0.0;
}
static double gz_bias(double t) { return t < 3.0 + T0 ? 50.0 : 90.0; }   /* độ lệch 0 (LSB), trôi sau 3 s */
static void mpu_hook(struct avr_irq_t *irq, uint32_t value, void *param) {
  (void)irq; (void)param;
  avr_twi_msg_irq_t v; v.u.v = value;
  if (v.u.twi.msg & TWI_COND_STOP) { mpu_sel = 0; mpu_idx = 0; }
  if (v.u.twi.msg & TWI_COND_START) {
    mpu_sel = 0; mpu_idx = 0;
    if ((v.u.twi.addr & 0xFE) == MPU_ADDR8) {
      mpu_sel = v.u.twi.addr;
      avr_raise_irq(mpu_irq + TWI_IRQ_INPUT, avr_twi_irq_msg(TWI_COND_ACK, mpu_sel, 1));
    }
  }
  if (!mpu_sel) return;
  if (v.u.twi.msg & TWI_COND_WRITE) {
    avr_raise_irq(mpu_irq + TWI_IRQ_INPUT, avr_twi_irq_msg(TWI_COND_ACK, mpu_sel, 1));
    if (mpu_idx == 0) mpu_ptr = v.u.twi.data & 0x7F;
    else { mpu_reg[mpu_ptr] = v.u.twi.data; if (mpu_ptr == 0x6B) printf("%.3f    [MPU ghi PWR_MGMT_1=0x%02X]\n", now(), v.u.twi.data); mpu_ptr = (mpu_ptr + 1) & 0x7F; }
    mpu_idx++;
  }
  if (v.u.twi.msg & TWI_COND_READ) {
    double t = now();
    int16_t gz = (int16_t)lround(gz_bias(t) + 131.0 * gz_dps(t));
    mpu_reg[0x47] = (uint8_t)((uint16_t)gz >> 8); mpu_reg[0x48] = (uint8_t)(gz & 0xFF);
    mpu_reg[0x75] = 0x68;
    avr_raise_irq(mpu_irq + TWI_IRQ_INPUT, avr_twi_irq_msg(TWI_COND_READ, mpu_sel, mpu_reg[mpu_ptr]));
    mpu_ptr = (mpu_ptr + 1) & 0x7F; mpu_idx++;
  }
}
static const char *mpu_names[2] = { "mpu.in", "mpu.out" };

/* ---------------- La bàn LE COMPASS V2 giả (UART hỏi – đáp) ---------------- */
typedef struct { uint64_t cyc; uint8_t lvl; } edge_t;
static edge_t cedges[4096]; static size_t cn = 0, ci_ = 0; static int clvl = 1;
static void cpush(uint64_t cyc, uint8_t lvl) {
  if (lvl == clvl) return;
  if (cn >= 4096) { memmove(cedges, cedges + ci_, (cn - ci_) * sizeof(edge_t)); cn -= ci_; ci_ = 0; }
  if (cn < 4096) { cedges[cn].cyc = cyc; cedges[cn].lvl = lvl; cn++; clvl = lvl; }
}
static void csend(double *t, uint8_t v, double bit) {
  int bits[10]; bits[0] = 0;
  for (int k = 0; k < 8; k++) bits[1 + k] = (v >> k) & 1;
  bits[9] = 1;
  for (int k = 0; k < 10; k++) { cpush((uint64_t)(*t + 0.5), (uint8_t)bits[k]); *t += bit; }
}
static double cmp_yaw_true(double t) {           /* góc thật (độ, dương = quay trái) */
  if (t < 1.0) return 0.0;
  if (t < 2.0) return 30.0 * (t - 1.0);           /* quay trái 30 °/s trong 1 s */
  return 30.0;
}
static uint16_t cmp_raw(double t) {               /* giá trị la bàn: 0,1°/đơn vị, cộng dồn, tràn 16 bit */
  double v = 32500.0 + 10.0 * cmp_yaw_true(t);    /* 32500 + 300 -> vượt 32767 -> tràn sang số âm */
  if (t >= 3.0) v -= 20000.0;                     /* la bàn tự đổi mốc (vd khởi động lại) lúc 3.0 s */
  return (uint16_t)(int32_t)lround(v);
}

int main(int argc, char **argv) {
  elf_firmware_t f; memset(&f, 0, sizeof f);
  if (elf_read_firmware(argv[1], &f)) { printf("không đọc được ELF\n"); return 1; }
  strcpy(f.mmcu, "atmega328p"); f.frequency = 16000000;
  avr = avr_make_mcu_by_name("atmega328p"); avr_init(avr); avr_load_firmware(avr, &f);
  uint32_t fl = 0; avr_ioctl(avr, AVR_IOCTL_UART_GET_FLAGS('0'), &fl);
  fl &= ~AVR_UART_FLAG_STDIO; avr_ioctl(avr, AVR_IOCTL_UART_SET_FLAGS('0'), &fl);
  avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_OUTPUT), uart_out, NULL);
  avr_irq_t *uin = avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_INPUT);
  /* chân encoder kênh A: D2=PD2, D3=PD3, A2=PC2, A3=PC3 */
  avr_irq_t *enc[4] = { avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('D'), 2), avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('D'), 3),
                        avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('C'), 2), avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('C'), 3) };
  int encv[4] = {1,1,1,1}; double phase[4] = {0}, rpm[4] = {0};
  for (int i = 0; i < 4; i++) avr_raise_irq(enc[i], 1);
  int le_cmp = (argc > 2 && strcmp(argv[2], "--le-compass") == 0);
  int stop_test = (argc > 2 && strcmp(argv[2], "--stop") == 0);   /* bài dừng sau vòng hở / đảo chiều */
  int with_imu = !(argc > 2 && (strcmp(argv[2], "--no-imu") == 0 || le_cmp || stop_test));
  avr_irq_t *a4 = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('C'), 4);
  if (le_cmp) {
    avr_raise_irq(a4, 1);
    avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('D'), 0), 1);   /* RX từ Pi: mức nghỉ 1 */
  }
  if (with_imu) {
    mpu_irq = avr_alloc_irq(&avr->irq_pool, 0, 2, mpu_names);
    avr_irq_register_notify(mpu_irq + TWI_IRQ_OUTPUT, mpu_hook, NULL);
    avr_connect_irq(mpu_irq + TWI_IRQ_INPUT, avr_io_getirq(avr, AVR_IOCTL_TWI_GETIRQ(0), TWI_IRQ_INPUT));
    avr_connect_irq(avr_io_getirq(avr, AVR_IOCTL_TWI_GETIRQ(0), TWI_IRQ_OUTPUT), mpu_irq + TWI_IRQ_OUTPUT);
    T0 = 1.0;
  }
  printf("OFFSET %.3f\n", T0);

  /* kịch bản lệnh giống Raspberry Pi */
  add(0.30, "?");
  static char wbuf[200][32];
  int k = 0;
  double T_END = 6.2 + T0;
  if (stop_test) {
    /* A) như motor_test dir/enc: vòng hở 30% cả 4 bánh 2 s, rồi S và ngừng gửi lệnh (bánh kê, không tải) */
    for (double t = 0.40; t < 2.40; t += 0.05) add(t, "O,0.3,0.3,0.3,0.3");
    add(2.45, "S");
    /* B) vòng kín 60 RPM rồi đặt 0 (robot dừng bình thường) */
    for (double t = 4.50; t < 5.50; t += 0.05) add(t, "W,60,60,60,60");
    for (double t = 5.50; t < 6.50; t += 0.05) add(t, "W,0,0,0,0");
    /* C) đảo chiều đột ngột +60 -> -60, rồi S */
    for (double t = 6.50; t < 7.30; t += 0.05) add(t, "W,60,-60,60,-60");
    for (double t = 7.30; t < 8.30; t += 0.05) add(t, "W,-60,60,-60,60");
    add(8.30, "S");
    /* D) vòng hở LÙI 30% rồi S */
    for (double t = 9.50; t < 11.0; t += 0.05) add(t, "O,-0.3,-0.3,-0.3,-0.3");
    add(11.05, "S");
    T_END = 13.0;
  } else {
  for (double t = 0.40; t < 2.40; t += 0.05) { snprintf(wbuf[k], 32, "W,50,50,50,50"); add(t, wbuf[k++]); }
  add(1.00, "D,0"); add(1.25, "D,-1");
  add(2.45, "P,gie,7"); add(2.50, "Q");
  /* 2.4 s ngừng gửi -> 2.9 s Arduino phải tự dừng */
  for (double t = 3.60; t < 4.60; t += 0.05) { snprintf(wbuf[k], 32, "W,-40,40,-40,40"); add(t, wbuf[k++]); }
  add(4.10, "E,1"); add(4.70, "E,0"); add(4.75, "S"); add(4.80, "X,bad"); add(4.85, "W,1,2");
  add(5.30, "G");                                   /* đo lại con quay khi đứng yên -> góc về 0 */
  if (le_cmp) {                                     /* chạy nhanh 100 RPM để đo số xung encoder bị mất */
    for (double t = 6.30; t < 7.40; t += 0.05) { snprintf(wbuf[k], 32, "W,100,100,100,100"); add(t, wbuf[k++]); }
    T_END = 7.40;
  }
  }
  for (int i = 1; i < ncmd; i++)                 /* sắp xếp lệnh theo thời gian */
    for (int j = i; j > 0 && cmds[j].t < cmds[j - 1].t; j--) { cmd_t tmp = cmds[j]; cmds[j] = cmds[j - 1]; cmds[j - 1] = tmp; }

  int ci = 0, cj = 0; double next_char = 0;
  /* la bàn giả: bộ nhận UART trên A5 */
  const double cbit = 16e6 / 115200.0;
  int a5_prev = 1, rx_on = 0, rx_k = 0, rx_v = 0; uint64_t rx_t0 = 0; double jit = 0;
  int n_z = 0, n_rep = 0, n_busy = 0, n_fe = 0, drive = 1, garbage_done = 0;
  uint64_t cli_start = 0, cli_max = 0; int cli_on = 0;
  long enc_edges = 0, enc_lost = 0; int enc_in_cli[4] = {0, 0, 0, 0};   /* cạnh encoder rơi vào lúc khóa ngắt */
  /* thanh ghi: OCR0A 0x47 (D6) OCR0B 0x48 (D5) OCR1AL 0x88 (D9) OCR1BL 0x8A (D10); TCCR0A 0x44, TCCR1A 0x80 */
  /* PORTB 0x25 PORTC 0x28 PORTD 0x2B */
  while (now() < T_END) {
    avr_run(avr);
    double t = now();
    if (avr->state == cpu_Done || avr->state == cpu_Crashed) { printf("CPU dừng/crash ở %.3f\n", t); return 2; }
    if (le_cmp) {
      uint64_t c = avr->cycle;
      /* đoạn khóa ngắt dài nhất (sau khởi động) */
      if (!avr->sreg[S_I]) { if (!cli_on) { cli_on = 1; cli_start = c; } }
      else if (cli_on) {
        cli_on = 0; if (t > 0.2 && c - cli_start > cli_max) cli_max = c - cli_start;
        for (int i = 0; i < 4; i++) {               /* INT0/INT1 chốt 1 cờ; PCINT so mức: chẵn lần = mất hết */
          int n = enc_in_cli[i];
          if (n > 0) enc_lost += (i < 2) ? (n - 1) : ((n % 2) ? n - 1 : n);
          enc_in_cli[i] = 0;
        }
      }
      while (ci_ < cn && cedges[ci_].cyc <= c) { drive = cedges[ci_].lvl; avr_raise_irq(a4, drive); ci_++; }
      if (((avr->data[0x26] >> 4) & 1) != drive) avr_raise_irq(a4, drive);   /* pull-up ghi đè mức đang lái */
      uint8_t *dd = avr->data;
      int a5 = (dd[0x27] & 0x20) ? ((dd[0x28] >> 5) & 1) : 0;   /* A5 chưa là ngõ ra -> cầu chia áp kéo về 0 */
      if (a5 != a5_prev) {
        if (rx_on) { double kk = (double)(c - rx_t0) / cbit; double e = fabs(kk - floor(kk + 0.5)); if (e > jit) jit = e; }
        if (!rx_on && a5 == 0) { rx_on = 1; rx_t0 = c; rx_k = 0; rx_v = 0; }
        a5_prev = a5;
      }
      if (rx_on) {
        double pos = (double)(c - rx_t0) / cbit;
        if (rx_k < 8 && pos >= 1.5 + rx_k) { rx_v |= a5 << rx_k; rx_k++; }
        else if (rx_k == 8 && pos >= 9.5) {
          rx_on = 0;
          if (!a5) { if (t > 0.05) n_fe++; }
          else if (rx_v == 0x7A) {
            n_z++;
            int silent = (t >= 4.0 && t < 4.6);              /* rút dây / la bàn treo 0,6 s */
            if (!silent) {
              int busy = (n_z % 5 == 0);
              double tt = (double)c + (busy ? 300.0 : 8.0) * 16.0;
              uint16_t v = cmp_raw(t);
              if (!garbage_done && t >= 2.5) { v ^= 0x4000; garbage_done = 1; }   /* 1 lần trả rác */
              csend(&tt, (uint8_t)(v >> 8), cbit); csend(&tt, (uint8_t)(v & 0xFF), cbit);
              cpush((uint64_t)(tt + 0.5), 1);
              n_rep++; n_busy += busy;
            }
          }
        }
      }
    }
    /* gửi ký tự lệnh: 1 ký tự / 100 µs */
    if (ci < ncmd && t >= cmds[ci].t && t >= next_char) {
      const char *s = cmds[ci].s; int L = strlen(s);
      if (cj < L) { avr_raise_irq(uin, (uint8_t)s[cj++]); }
      else { avr_raise_irq(uin, '\n'); if (cj == L) printf("%.3f -> %s\n", t, s); cj = 0; ci++; }
      next_char = t + 100e-6;
    }
    /* mô hình động cơ cập nhật mỗi 50 µs */
    static double last = 0; double dt = t - last; if (dt < 50e-6) continue; last = t;
    uint8_t *d = avr->data;
    uint8_t tccr0a = d[0x44], tccr1a = d[0x80], pb = d[0x25], pc = d[0x28], pdd = d[0x2B];
    double duty[4];
    /* FL: EN D5 (OC0B, COM0B1 bit5), IN1 D4 PD4, IN2 D7 PD7 */
    duty[0] = (tccr0a & 0x20) ? d[0x48] / 255.0 : ((pdd >> 5) & 1);
    /* FR: EN D6 (OC0A, COM0A1 bit7), IN3 D8 PB0, IN4 D11 PB3 */
    duty[1] = (tccr0a & 0x80) ? d[0x47] / 255.0 : ((pdd >> 6) & 1);
    /* RL: EN D9 (OC1A, COM1A1 bit7), IN1 D12 PB4, IN2 D13 PB5 */
    duty[2] = (tccr1a & 0x80) ? d[0x88] / 255.0 : ((pb >> 1) & 1);
    /* RR: EN D10 (OC1B, COM1B1 bit5), IN3 A0 PC0, IN4 A1 PC1 */
    duty[3] = (tccr1a & 0x20) ? d[0x8A] / 255.0 : ((pb >> 2) & 1);
    int a[4] = { (pdd >> 4) & 1, pb & 1, (pb >> 4) & 1, pc & 1 };
    int b[4] = { (pdd >> 7) & 1, (pb >> 3) & 1, (pb >> 5) & 1, (pc >> 1) & 1 };
    for (int i = 0; i < 4; i++) {
      double u = (a[i] && !b[i]) ? duty[i] : ((!a[i] && b[i]) ? -duty[i] : 0.0);
      if (a[i] && b[i]) u = 0;                                   /* phanh */
      double drive = (fabs(u) < 0.11) ? 0.0 : 105.0 * (u - copysign(0.11, u)) / 0.89;   /* vùng chết ~28/255 */
      rpm[i] += dt / 0.10 * (drive - rpm[i]);                    /* quán tính 0.1 s */
      phase[i] += fabs(rpm[i]) / 60.0 * 1980.0 * dt;             /* số cạnh encoder (CHANGE) */
      while (phase[i] >= 1.0) {
        phase[i] -= 1.0; encv[i] ^= 1; avr_raise_irq(enc[i], encv[i]);
        if (le_cmp) { enc_edges++; if (cli_on) enc_in_cli[i]++; }
      }
    }
    static double lastp = 0;
    double pstep = stop_test ? 0.05 : 0.25;
    if (t - lastp >= pstep) { lastp = t; printf("%.3f    [động cơ vật lý RPM: %.1f %.1f %.1f %.1f]\n", t, rpm[0], rpm[1], rpm[2], rpm[3]); }
  }
  if (le_cmp) printf("CMP z=%d rep=%d busy=%d fe=%d jit=%.3f\nCLI_MAX %.1f\nENC edges=%ld lost=%ld\n",
                     n_z, n_rep, n_busy, n_fe, jit, (double)cli_max / 16.0, enc_edges, enc_lost);
  return 0;
}
