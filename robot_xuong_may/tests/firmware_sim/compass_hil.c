/* Chạy BẢN CHẨN ĐOÁN la bàn (firmware/le_compass_sniffer) trên ATmega328P mô phỏng (simavr).
 * Tín hiệu UART giả (KHÔNG phải giao thức LE COMPASS – chỉ là dữ liệu thử) được đưa vào chân A4 (PC4)
 * với thời điểm chính xác tới chu kỳ máy; Pi giả gửi "?", "L", "M,<ms>", "L" qua UART0.
 *   compass_hil le_compass_sniffer.elf <baud|0> <khung vd 8N1> <số byte/bản tin> <chu kỳ ms> <thời gian ghi ms>
 *               [byte|-] [lệnh thêm...]
 *   baud = 0 -> A4 không có tín hiệu. [byte] (hex): mọi byte bằng giá trị này (vd 55 = khó nhất), "-" = dữ liệu thử.
 *   [lệnh thêm]: gửi trước lệnh L (vd lệnh chạy động cơ của firmware robot -> bản chẩn đoán phải từ chối).
 * In: "t -> lệnh", "t <- dòng", "TX <ms> <hex...>" (dữ liệu thật đã phát), "MOTOR_HIGH n", "PCINT_OK", "END". */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <simavr/sim_avr.h>
#include <simavr/sim_elf.h>
#include <simavr/avr_uart.h>
#include <simavr/avr_ioport.h>

static avr_t *avr;
static char line[512]; static int ln = 0; static int got_z = 0, n_l = 0;
static double now(void) { return (double)avr->cycle / 16e6; }
static void uart_out(struct avr_irq_t *irq, uint32_t v, void *p) {
  (void)irq; (void)p;
  if (v == '\n') {
    line[ln] = 0; printf("%.4f <- %s\n", now(), line);
    if (strcmp(line, "Z") == 0) got_z = 1;
    if (strncmp(line, "L,", 2) == 0) n_l++;
    ln = 0;
  } else if (v != '\r' && ln < 511) line[ln++] = (char)v;
}

/* ---- bộ phát UART trên A4: danh sách cạnh (chu kỳ, mức) ---- */
typedef struct { uint64_t cyc; uint8_t lvl; } edge_t;
static edge_t *edges; static size_t n_edges = 0, cap_edges = 0;
static void push_level(uint64_t cyc, uint8_t lvl) {
  static int cur = 1;
  if (lvl == cur) return;
  if (n_edges == cap_edges) { cap_edges = cap_edges ? cap_edges * 2 : 4096; edges = realloc(edges, cap_edges * sizeof *edges); }
  edges[n_edges].cyc = cyc; edges[n_edges].lvl = lvl; n_edges++; cur = lvl;
}

int main(int argc, char **argv) {
  if (argc < 7) { printf("dùng: compass_hil elf baud khung nbyte chu_ky_ms ghi_ms\n"); return 1; }
  double baud = atof(argv[2]); const char *fmt = argv[3];
  int nbyte = atoi(argv[4]); double period_ms = atof(argv[5]); int cap_ms = atoi(argv[6]);
  int nd = fmt[0] - '0'; char par = fmt[1]; int nstop = fmt[2] - '0';
  int fill = (argc > 7 && strcmp(argv[7], "-") != 0) ? (int)strtol(argv[7], NULL, 16) : -1;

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

  /* lịch phát: bản tin bắt đầu từ 0,2 s, kéo dài tới hết mô phỏng */
  double T_SIG0 = 0.2, T_END = 2.2 + cap_ms / 1000.0 + 4.0;
  if (baud > 0) {
    double bit = 16e6 / baud;
    for (int m = 0; T_SIG0 + m * period_ms / 1000.0 < T_END; m++) {
      double t = (T_SIG0 + m * period_ms / 1000.0) * 16e6;
      uint8_t msg[256];
      if (nbyte > 256) nbyte = 256;
      for (int i = 0; i < nbyte; i++)                      /* dữ liệu thử: tiêu đề cố định + bộ đếm + byte đổi */
        msg[i] = i == 0 ? 0xA5 : i == 1 ? 0x5A : i == 2 ? (uint8_t)m : i == 3 ? (uint8_t)(m * 37 + 11) : (uint8_t)(i * 17);
      if (fill >= 0) for (int i = 0; i < nbyte; i++) msg[i] = (uint8_t)fill;
      if (nd == 7) for (int i = 0; i < nbyte; i++) msg[i] &= 0x7F;
      if (T_SIG0 + m * period_ms / 1000.0 < 1.7 + cap_ms / 1000.0 + 0.2) {
        printf("TX %.3f", t / 16e3);
        for (int i = 0; i < nbyte; i++) printf(" %02X", msg[i]);
        printf("\n");
      }
      for (int i = 0; i < nbyte; i++) {
        int bits[13], nb = 0, ones = 0;
        bits[nb++] = 0;
        for (int k = 0; k < nd; k++) { int b = (msg[i] >> k) & 1; ones += b; bits[nb++] = b; }
        if (par == 'E') bits[nb++] = ones & 1;
        if (par == 'O') bits[nb++] = !(ones & 1);
        for (int k = 0; k < nstop; k++) bits[nb++] = 1;
        for (int k = 0; k < nb; k++) { push_level((uint64_t)(t + 0.5), (uint8_t)bits[k]); t += bit; }
      }
      push_level((uint64_t)(t + 0.5), 1);
    }
  }

  /* lệnh từ Pi giả */
  char mcmd[32]; snprintf(mcmd, sizeof mcmd, "M,%d", cap_ms);
  struct { double t; const char *s; } cmds[24];
  int nc = 0;
  cmds[nc].t = 0.05; cmds[nc++].s = "?";
  for (int a = 8; a < argc && nc < 16; a++) { cmds[nc].t = 0.05 + 0.005 * (a - 7); cmds[nc++].s = argv[a]; }
  cmds[nc].t = 0.10; cmds[nc++].s = "L";
  cmds[nc].t = 1.70; cmds[nc++].s = mcmd;
  cmds[nc].s = NULL;
  int ci = 0, cj = 0; double next_char = 0; size_t ei = 0; int drive = 1;
  int motor_high = 0, t_after = 0; double t_z = -1;
  int ddr_ok = 0;
  while (now() < T_END) {
    avr_run(avr);
    if (avr->state == cpu_Done || avr->state == cpu_Crashed) { printf("CPU dừng/crash ở %.3f\n", now()); return 2; }
    while (ei < n_edges && edges[ei].cyc <= avr->cycle) { drive = edges[ei].lvl; avr_raise_irq(a4, drive); ei++; }
    if (((avr->data[0x26] >> 4) & 1) != drive) avr_raise_irq(a4, drive);   /* simavr: pull-up ghi đè mức đang lái */
    double t = now();
    uint8_t *d = avr->data;
    /* chân L298N: PD4..PD7, PB0..PB5, PC0..PC1 phải là OUTPUT mức LOW sau khi khởi động */
    if (t > 0.01) {
      if ((d[0x2A] & 0xF0) == 0xF0 && (d[0x24] & 0x3F) == 0x3F && (d[0x27] & 0x03) == 0x03) ddr_ok = 1;
      if ((d[0x2B] & 0xF0) || (d[0x25] & 0x3F) || (d[0x28] & 0x03)) motor_high++;
    }
    if (cmds[ci].s && t >= cmds[ci].t && t >= next_char) {
      const char *s = cmds[ci].s; int L = strlen(s);
      if (cj < L) avr_raise_irq(uin, (uint8_t)s[cj++]);
      else { avr_raise_irq(uin, '\n'); printf("%.4f -> %s\n", t, s); cj = 0; ci++; }
      next_char = t + 100e-6;
    }
    if (got_z && t_z < 0) t_z = t;
    if (t_z > 0 && !t_after && t > t_z + 0.05) {         /* sau khi ghi: millis() phải chạy lại -> lệnh L trả lời */
      cmds[ci].t = t; cmds[ci].s = "L"; cmds[ci + 1].s = NULL; t_after = 1;
    }
    if (t_after && n_l >= 2) break;
  }
  printf("MOTOR_PINS_OUTPUT %d\nMOTOR_HIGH %d\nEND %.3f\n", ddr_ok, motor_high, now());
  return 0;
}
