/* Bản chẩn đoán 1.1 (lệnh T) trên ATmega328P mô phỏng (simavr) + LA BÀN GIẢ kiểu "hỏi – đáp":
 *   - đọc chân A5 (PC5) của Arduino như 1 bộ nhận UART 8N1 (lấy mẫu giữa bit, giống chip thật),
 *   - mỗi khi nhận đủ byte <cmd> (vd 7A = 'z') -> sau <trễ µs> phát 2 byte (cao, thấp) của 1 giá trị 16 bit lên A4.
 *   Đây chỉ là MÔ HÌNH để kiểm thử công cụ (theo tài liệu "La Bàn V2" của Thế Giới Chip) – không chứng minh
 *   la bàn LE COMPASS V2 thật hoạt động như vậy.
 *   compass_resp_hil elf <baud> <cmd hex> <trễ µs> <lệnh T đầy đủ, vd T,7A,115200,600,20,25> [lệnh thêm...]
 * In: "t -> lệnh", "t <- dòng", "RXC <ms> <hex>" (byte la bàn giả nhận được, kèm lỗi khung nếu có),
 *     "REPLY <ms> <hex hex>", "JIT <tỉ lệ lệch bit lớn nhất>", "MOTOR_PINS_OUTPUT", "MOTOR_HIGH", "END". */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <simavr/sim_avr.h>
#include <simavr/sim_elf.h>
#include <simavr/avr_uart.h>
#include <simavr/avr_ioport.h>

static avr_t *avr;
static char line[512]; static int ln = 0; static int got_z = 0; static double t_err = -1;
static double now(void) { return (double)avr->cycle / 16e6; }
static void uart_out(struct avr_irq_t *irq, uint32_t v, void *p) {
  (void)irq; (void)p;
  if (v == '\n') {
    line[ln] = 0; printf("%.4f <- %s\n", now(), line);
    if (strcmp(line, "Z") == 0) got_z = 1;
    if (strncmp(line, "A,ERR", 5) == 0) t_err = now();
    ln = 0;
  } else if (v != '\r' && ln < 511) line[ln++] = (char)v;
}

typedef struct { uint64_t cyc; uint8_t lvl; } edge_t;
static edge_t edges[20000]; static size_t n_edges = 0;
static int cur_lvl = 1;
static void push_level(uint64_t cyc, uint8_t lvl) {
  if (lvl == cur_lvl || n_edges >= 20000) return;
  edges[n_edges].cyc = cyc; edges[n_edges].lvl = lvl; n_edges++; cur_lvl = lvl;
}
static void send_byte(double *t, uint8_t v, double bit) {
  int bits[10]; bits[0] = 0;
  for (int k = 0; k < 8; k++) bits[1 + k] = (v >> k) & 1;
  bits[9] = 1;
  for (int k = 0; k < 10; k++) { push_level((uint64_t)(*t + 0.5), (uint8_t)bits[k]); *t += bit; }
}

int main(int argc, char **argv) {
  if (argc < 6) { printf("dùng: compass_resp_hil elf baud cmd_hex tre_us lenh_T [lệnh thêm...]\n"); return 1; }
  double baud = atof(argv[2]); int cmd = (int)strtol(argv[3], NULL, 16); double lat_us = atof(argv[4]);
  const char *tcmd = argv[5];
  double bit = 16e6 / baud;

  elf_firmware_t f; memset(&f, 0, sizeof f);
  if (elf_read_firmware(argv[1], &f)) { printf("không đọc được ELF\n"); return 1; }
  strcpy(f.mmcu, "atmega328p"); f.frequency = 16000000;
  avr = avr_make_mcu_by_name("atmega328p"); avr_init(avr); avr_load_firmware(avr, &f);
  uint32_t fl = 0; avr_ioctl(avr, AVR_IOCTL_UART_GET_FLAGS('0'), &fl);
  fl &= ~AVR_UART_FLAG_STDIO; avr_ioctl(avr, AVR_IOCTL_UART_SET_FLAGS('0'), &fl);
  avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_OUTPUT), uart_out, NULL);
  avr_irq_t *uin = avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_INPUT);
  avr_irq_t *a4 = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('C'), 4);
  avr_raise_irq(a4, 1);

  struct { double t; const char *s; } cmds[24];
  int nc = 0;
  cmds[nc].t = 0.05; cmds[nc++].s = "?";
  for (int a = 6; a < argc && nc < 16; a++) { cmds[nc].t = 0.05 + 0.005 * (a - 5); cmds[nc++].s = argv[a]; }
  cmds[nc].t = 0.30; cmds[nc++].s = tcmd;
  cmds[nc].s = NULL;
  int ci = 0, cj = 0; double next_char = 0; size_t ei = 0; int drive = 1;
  int motor_high = 0, ddr_ok = 0, a5_idle_ok = 0;
  double t_last = 1e9;
  /* bộ nhận UART trên A5 (A5 chưa là ngõ ra -> cầu chia áp kéo RX la bàn xuống 0, giống mạch thật) */
  int a5_prev = 1; int rx_on = 0; uint64_t rx_t0 = 0; int rx_k = 0; int rx_v = 0;
  uint64_t a5_last_edge = 0; double jit_max = 0;
  int replies = 0; uint16_t value = 1234;
  double T_END = 0.30 + 0.01 + 9.0;
  while (now() < T_END) {
    avr_run(avr);
    if (avr->state == cpu_Done || avr->state == cpu_Crashed) { printf("CPU dừng/crash ở %.3f\n", now()); return 2; }
    while (ei < n_edges && edges[ei].cyc <= avr->cycle) { drive = edges[ei].lvl; avr_raise_irq(a4, drive); ei++; }
    if (((avr->data[0x26] >> 4) & 1) != drive) avr_raise_irq(a4, drive);   /* simavr: pull-up ghi đè mức đang lái */
    uint8_t *d = avr->data;
    double t = now();
    if (t > 0.01) {
      if ((d[0x2A] & 0xF0) == 0xF0 && (d[0x24] & 0x3F) == 0x3F && (d[0x27] & 0x03) == 0x03) ddr_ok = 1;
      if ((d[0x2B] & 0xF0) || (d[0x25] & 0x3F) || (d[0x28] & 0x03)) motor_high++;
      if ((d[0x27] & 0x20) && (d[0x28] & 0x20)) a5_idle_ok = 1;          /* A5 là ngõ ra, mức nghỉ 1 */
    }
    /* A5 = PORTC5 khi là ngõ ra */
    int a5 = (d[0x27] & 0x20) ? ((d[0x28] >> 5) & 1) : 0;
    uint64_t c = avr->cycle;
    if (a5 != a5_prev) {
      if (rx_on) {                                    /* lệch thời điểm cạnh so với lưới bit */
        double k = (double)(c - rx_t0) / bit;
        double e = fabs(k - floor(k + 0.5));
        if (e > jit_max) jit_max = e;
      }
      if (!rx_on && a5 == 0) { rx_on = 1; rx_t0 = c; rx_k = 0; rx_v = 0; }
      a5_prev = a5; a5_last_edge = c;
    }
    if (rx_on) {
      double pos = (double)(c - rx_t0) / bit;         /* lấy mẫu giữa bit 1..8, stop ở 9,5 */
      if (rx_k < 8 && pos >= 1.5 + rx_k) { rx_v |= a5 << rx_k; rx_k++; }
      else if (rx_k == 8 && pos >= 9.5) {
        printf("RXC %.4f %02X%s\n", t * 1e3, rx_v, a5 ? "" : " FRAMING");
        rx_on = 0;
        if (a5 && rx_v == cmd) {                      /* la bàn giả trả 2 byte sau lat_us */
          double tt = (double)c + lat_us * 16.0;
          uint8_t hi = value >> 8, lo = value & 0xFF;
          printf("REPLY %.4f %02X %02X\n", tt / 16e3, hi, lo);
          send_byte(&tt, hi, bit); send_byte(&tt, lo, bit);
          push_level((uint64_t)(tt + 0.5), 1);
          replies++; value = (uint16_t)(value + 37);
        }
      }
    }
    (void)a5_last_edge;
    if (cmds[ci].s && t >= cmds[ci].t && t >= next_char) {
      const char *s = cmds[ci].s; int L = strlen(s);
      if (cj < L) avr_raise_irq(uin, (uint8_t)s[cj++]);
      else { avr_raise_irq(uin, '\n'); printf("%.4f -> %s\n", t, s); cj = 0; ci++; if (!cmds[ci].s) t_last = t; }
      next_char = t + 100e-6;
    }
    if (got_z && !cmds[ci].s) break;
    if (t_err > t_last) break;
  }
  printf("JIT %.3f\nA5_IDLE_OK %d\nMOTOR_PINS_OUTPUT %d\nMOTOR_HIGH %d\nEND %.3f\n",
         jit_max, a5_idle_ok, ddr_ok, motor_high, now());
  return 0;
}
