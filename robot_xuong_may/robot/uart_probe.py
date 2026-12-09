# -*- coding: utf-8 -*-
"""
PHÂN TÍCH TÍN HIỆU UART CHƯA BIẾT GIAO THỨC từ thời điểm các cạnh xung
(dữ liệu do bản chẩn đoán firmware/le_compass_sniffer ghi trên chân A4 của Arduino).

Chỉ dựa vào SỐ ĐO:
  * độ rộng bit -> tốc độ baud đo được (so với các tốc độ chuẩn, kèm sai lệch %)
  * thử giải mã theo từng kiểu khung (8N1, 8E1, 8O1, 8N2, 7E1, 7O1) -> tỉ lệ khung hợp lệ
  * nhóm byte thành các bản tin theo khoảng nghỉ -> chu kỳ, độ dài, các byte lặp lại, bảng hex
KHÔNG giải mã góc, KHÔNG gán ý nghĩa cho các byte: phần đó cần tài liệu nhà sản xuất.
"""
from __future__ import annotations

import bisect
import statistics as st
from collections import Counter
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

TICK_US = 0.5                                            # Timer1 chia 8 ở 16 MHz
STD_BAUDS = (1200, 2400, 4800, 9600, 14400, 19200, 28800, 38400, 57600, 76800, 115200, 230400)
FORMATS = ((8, "N", 1), (8, "E", 1), (8, "O", 1), (8, "N", 2), (7, "E", 1), (7, "O", 1))
MIN_BIT_US = 7.5                                         # nhỏ hơn (> 115200 baud): vượt khả năng đo của bản chẩn đoán


@dataclass
class Capture:
    level0: int                                          # mức A4 lúc bắt đầu ghi
    deltas_us: List[float]                               # khoảng thời gian giữa các cạnh (cạnh đầu tính từ lúc bắt đầu)
    elapsed_us: float                                    # tổng thời gian ghi
    full: bool = False                                   # đầy bộ nhớ trước khi hết giờ
    dropped: int = 0                                     # số cạnh Arduino bỏ (2 cạnh quá sát nhau -> 1 lần ngắt)

    @property
    def edges(self) -> List[float]:
        t, out = 0.0, []
        for d in self.deltas_us:
            t += d
            out.append(t)
        return out

    def level_after(self, i: int) -> int:
        """Mức tín hiệu ngay sau cạnh thứ i (các cạnh luân phiên)."""
        return self.level0 ^ ((i + 1) & 1)


def parse_dump(lines: Iterable[str]) -> Capture:
    """Đọc các dòng S,... / D,... / Z do bản chẩn đoán gửi về."""
    level0, elapsed, full, dropped, n = 1, 0.0, False, 0, None
    raw: List[int] = []
    for ln in lines:
        ln = ln.strip()
        if ln.startswith("S,"):
            f = ln.split(",")
            n, level0, elapsed, full = int(f[1]), int(f[2]), int(f[3]) * TICK_US, f[4] == "1"
            dropped = int(f[5]) if len(f) > 5 and f[5] else 0
        elif ln.startswith("D,"):
            raw += [int(x) for x in ln.split(",")[1:] if x]
        elif ln == "Z":
            break
    if n is None:
        raise ValueError("không có dòng S – dữ liệu ghi không đầy đủ")
    if len(raw) != n:
        raise ValueError(f"thiếu dữ liệu: nhận {len(raw)}/{n} phần tử")
    deltas, i = [], 0
    while i < len(raw):
        v = raw[i]
        if v & 0x8000:
            if i + 1 >= len(raw):
                break
            deltas.append((((v & 0x7FFF) << 15) | raw[i + 1]) * TICK_US)
            i += 2
        else:
            deltas.append(v * TICK_US)
            i += 1
    return Capture(level0, deltas, elapsed, full, dropped)


def dump_lines(cap: Capture, max_slots: int = 450) -> List[str]:
    """Ngược lại parse_dump: Capture -> các dòng S/D/Z như bản chẩn đoán gửi (dùng cho kiểm thử / Arduino giả).
    Hết max_slots phần tử (bộ nhớ của bản chẩn đoán) -> cắt và đánh dấu đầy, giống mạch thật."""
    raw: List[int] = []
    t_used = 0.0
    full = cap.full
    for d in cap.deltas_us:
        v = int(round(d / TICK_US))
        enc = [v] if v < 0x8000 else [0x8000 | ((v >> 15) & 0x7FFF), v & 0x7FFF]
        if len(raw) + len(enc) > max_slots:
            full = True
            break
        raw += enc
        t_used += d
    elapsed = t_used if full else cap.elapsed_us
    out = [f"S,{len(raw)},{cap.level0},{int(round(elapsed / TICK_US))},{int(full)},{cap.dropped}"]
    out += ["D," + ",".join(str(x) for x in raw[i:i + 16]) for i in range(0, len(raw), 16)]
    return out + ["Z"]


def run_lengths(cap: Capture) -> List[Tuple[int, float]]:
    """Các đoạn mức không đổi NẰM TRỌN giữa 2 cạnh: (mức, độ dài µs). Bỏ đoạn đầu / cuối bị cắt."""
    return [(cap.level_after(i - 1), d) for i, d in enumerate(cap.deltas_us) if i >= 1]


# ---------------------------------------------------------------------
# Độ rộng bit / tốc độ baud
# ---------------------------------------------------------------------
@dataclass
class BaudResult:
    ok: bool
    bit_us: float = 0.0
    baud: float = 0.0
    nearest: int = 0
    dev_pct: float = 0.0
    fit: float = 0.0                                     # tỉ lệ đoạn khớp bội số nguyên của 1 bit
    note: str = ""


def _fit(durs: Sequence[float], t: float, tol: float = 0.22) -> float:
    use = [d for d in durs if d < 11.5 * t]
    if len(use) < max(10, 0.5 * len(durs)):
        return 0.0
    good = sum(1 for d in use if abs(d / t - round(d / t)) <= tol and round(d / t) >= 1)
    return good / len(use)


def idle_level(cap: Capture) -> int:
    """Mức nghỉ = mức của đoạn dài nhất (kể cả đoạn trước cạnh đầu tiên). UART chuẩn: 1."""
    cand = ([(cap.level0, cap.deltas_us[0])] if cap.deltas_us else []) + run_lengths(cap)
    return max(cand, key=lambda r: r[1])[0] if cand else cap.level0


def estimate_baud(cap: Capture, idle: Optional[int] = None) -> BaudResult:
    """Chỉ dùng các đoạn mức KHÁC mức nghỉ (bit start + các bit 0 liền nhau): chúng luôn nằm trọn trong
    1 byte nên là bội số nguyên của 1 bit; đoạn mức nghỉ có thể chứa khoảng nghỉ giữa các byte."""
    idle = idle_level(cap) if idle is None else idle
    durs = [d for lv, d in run_lengths(cap) if lv != idle]
    if len(durs) < 20:
        return BaudResult(False, note=f"quá ít cạnh xung ({len(cap.deltas_us)}) để đo")
    short = sorted(durs)[: max(5, len(durs) // 20)]
    if st.median(short) < MIN_BIT_US:
        return BaudResult(False, note=f"xung ngắn nhất ~{st.median(short):.1f} µs: tốc độ quá cao (> 115200) "
                                      "để đo bằng Arduino UNO – cần máy hiện sóng / logic analyzer")
    # Bit chuẩn LỚN NHẤT giải thích được ≥ 95 % các đoạn (tránh nhầm sang bội 2, 4... của tốc độ thật)
    best = None
    for b in STD_BAUDS:
        t = 1e6 / b
        if t < MIN_BIT_US:
            continue
        f = _fit(durs, t)
        if f >= 0.95 and (best is None or t > best[1]):
            best = (b, t, f)
    if best is None:                                     # không khớp tốc độ chuẩn -> ước lượng từ nhóm xung ngắn
        t0 = st.median(short)
        t = _refine(durs, t0)
        f = _fit(durs, t)
        nb = min(STD_BAUDS, key=lambda b: abs(1e6 / b - t))
        return BaudResult(f >= 0.9, t, 1e6 / t, nb, 100 * (1e6 / t - nb) / nb, f,
                          "KHÔNG khớp tốc độ chuẩn nào – đo lại / kiểm tra dây (GND chung, điện trở 1 kΩ); nếu vẫn"
                          " vậy: có thể > 115200 baud, vượt khả năng đo của Arduino UNO -> cần máy hiện sóng"
                          if f < 0.9 else
                          "tốc độ không chuẩn")
    b, t_std, f = best
    t = _refine(durs, t_std)
    return BaudResult(True, t, 1e6 / t, b, 100 * (1e6 / t - b) / b, _fit(durs, t))


def _refine(durs: Sequence[float], t: float) -> float:
    """Bình phương tối thiểu: d ≈ k·T với k = round(d/T) (chỉ các đoạn ≤ 10 bit)."""
    num = den = 0.0
    for d in durs:
        k = round(d / t)
        if 1 <= k <= 10 and abs(d / t - k) <= 0.3:
            num += d * k
            den += k * k
    return num / den if den else t


# ---------------------------------------------------------------------
# Giải mã thử theo từng kiểu khung
# ---------------------------------------------------------------------
@dataclass
class Decoded:
    fmt: Tuple[int, str, int]
    frames: int = 0
    framing_err: int = 0
    parity_err: int = 0
    data: List[Tuple[float, int]] = field(default_factory=list)   # (thời điểm bit start µs, giá trị)

    @property
    def name(self) -> str:
        return f"{self.fmt[0]}{self.fmt[1]}{self.fmt[2]}"

    @property
    def bits(self) -> int:
        return 1 + self.fmt[0] + (0 if self.fmt[1] == "N" else 1) + self.fmt[2]

    @property
    def valid_ratio(self) -> float:
        return (self.frames - self.framing_err - self.parity_err) / self.frames if self.frames else 0.0


def decode(cap: Capture, bit_us: float, fmt: Tuple[int, str, int], idle: int = 1) -> Decoded:
    nd, par, nstop = fmt
    edges = cap.edges
    nbits = 1 + nd + (0 if par == "N" else 1) + nstop
    # Bắt đầu ghi có thể rơi vào GIỮA 1 byte. Điểm đồng bộ chắc chắn: cạnh start đứng sau 1 đoạn nghỉ dài ≥ 1 khung
    # (trong chuỗi byte liền nhau, mức nghỉ kéo dài tối đa nbits - 1 bit). Không có (luồng liên tục) -> thử các cạnh
    # trong 2 khung đầu và giữ cách giải mã ít lỗi nhất.
    prev, starts = 0.0, []
    for j, t in enumerate(edges):
        before = cap.level0 if j == 0 else cap.level_after(j - 1)
        if cap.level_after(j) == (idle ^ 1) and before == idle and t - prev >= (nbits - 0.5) * bit_us:
            starts = [j]
            break
        prev = t
    if not starts:
        lim = (edges[0] if edges else 0.0) + 2 * nbits * bit_us
        starts = [j for j, t in enumerate(edges) if t <= lim and cap.level_after(j) == (idle ^ 1)][:24] or [0]
    best = None
    for j in starts:
        r = _decode_from(cap, edges, j, bit_us, fmt, idle)
        if best is None or (r.frames - 2 * (r.framing_err + r.parity_err)) > \
                (best.frames - 2 * (best.framing_err + best.parity_err)):
            best = r
    return best


def _decode_from(cap: Capture, edges: List[float], i: int, bit_us: float, fmt: Tuple[int, str, int],
                 idle: int) -> Decoded:
    nd, par, nstop = fmt
    res = Decoded(fmt)
    nbits = 1 + nd + (0 if par == "N" else 1) + nstop
    # đầy bộ nhớ: sau cạnh cuối không biết tín hiệu ra sao -> khung vượt quá cạnh cuối bị bỏ (không tính lỗi)
    end_t = edges[-1] if (cap.full and edges) else cap.elapsed_us

    def level(t: float) -> int:
        k = bisect.bisect_right(edges, t)            # số cạnh đã qua tại thời điểm t
        return cap.level0 ^ (k & 1)

    n = len(edges)
    while i < n:
        if cap.level_after(i) != (idle ^ 1):            # chỉ xét cạnh đi vào mức start (1 -> 0 khi idle = 1)
            i += 1
            continue
        ts = edges[i]
        if ts + nbits * bit_us > end_t:
            break
        if level(ts + 0.5 * bit_us) != (idle ^ 1):      # xung nhiễu ngắn, không phải bit start
            i += 1
            continue
        v, ones = 0, 0
        for k in range(nd):
            b = level(ts + (1.5 + k) * bit_us) ^ (idle ^ 1)
            v |= b << k
            ones += b
        pos = 1 + nd
        res.frames += 1
        parity_ok = True
        if par != "N":
            pb = level(ts + (pos + 0.5) * bit_us) ^ (idle ^ 1)
            parity_ok = ((ones + pb) % 2 == 0) == (par == "E")
            pos += 1
        if any(level(ts + (pos + s + 0.5) * bit_us) != idle for s in range(nstop)):
            res.framing_err += 1                         # mỗi khung lỗi chỉ đếm 1 lần
            i += 1                                       # khung sai -> dò lại từ cạnh kế tiếp
            continue
        if not parity_ok:
            res.parity_err += 1
        else:
            res.data.append((ts, v))
        nxt = ts + (nbits - 0.5) * bit_us                # bit start kế tiếp không thể sớm hơn
        i = bisect.bisect_left(edges, nxt, i + 1)
    return res


def group_messages(dec: Decoded, bit_us: float, gap_frames: float = 1.5) -> List[List[Tuple[float, int]]]:
    """Tách bản tin: nghỉ lâu hơn gap_frames × độ dài 1 khung byte -> bản tin mới."""
    frame_us = dec.bits * bit_us
    msgs: List[List[Tuple[float, int]]] = []
    last = None
    for t, v in dec.data:
        if last is None or t - last > frame_us * (1.0 + gap_frames):
            msgs.append([])
        msgs[-1].append((t, v))
        last = t
    return msgs


# ---------------------------------------------------------------------
# Báo cáo
# ---------------------------------------------------------------------
def _hex(vals: Sequence[int]) -> str:
    return " ".join(f"{v:02X}" for v in vals)


def a4_verdict(baud: float, bytes_per_s: float, bits_per_byte: int) -> List[str]:
    """Đánh giá dùng chân A4 của Arduino UNO làm ngõ nhận (theo thí nghiệm mô phỏng ATmega328P + firmware robot)."""
    use = 100.0 * bytes_per_s * bits_per_byte / baud if baud else 0.0
    out = [f"Lưu lượng: {bytes_per_s:.0f} byte/s = {use:.0f} % đường truyền",
           "SoftwareSerial (thư viện chuẩn): KHÔNG DÙNG ĐƯỢC – trùng vector ngắt PCINT1 với encoder A2/A3, "
           "và chặn ngắt ~9 bit/byte (mất xung encoder hoặc hỏng byte)."]
    if baud <= 19200 * 1.05:
        out.append("Chân A4 + bộ thu KHÔNG CHẶN (chỉ ghi thời điểm cạnh xung): ĐÁP ỨNG theo mô phỏng "
                   "(0 byte lỗi, vòng 20 ms và tốc độ bánh không đổi) – vẫn phải thử trên mạch thật.")
    elif baud <= 38400 * 1.05:
        out.append("Chân A4 + bộ thu không chặn: BIÊN – mô phỏng còn 8–11 % byte lỗi ở 38400. "
                   "Nên dùng phương án phần cứng (xem báo cáo).")
    else:
        out.append("Chân A4 (mọi cách đọc bằng phần mềm): KHÔNG ĐÁP ỨNG ở tốc độ này -> cần phương án phần cứng "
                   "(module chuyển I2C-UART SC16IS750, Arduino Mega 2560, hoặc vi điều khiển phụ đọc la bàn).")
    return out


def analyze(cap: Capture, max_msgs: int = 12) -> Tuple[Dict, List[str]]:
    """-> (số liệu, các dòng báo cáo tiếng Việt)."""
    lines: List[str] = []
    info: Dict = {"edges": len(cap.deltas_us), "seconds": cap.elapsed_us / 1e6}
    lines.append(f"Thời gian ghi: {cap.elapsed_us / 1e3:.0f} ms | số cạnh xung: {len(cap.deltas_us)}"
                 + (" | ĐẦY bộ nhớ (chỉ ghi được đoạn đầu)" if cap.full else ""))
    info["dropped"] = cap.dropped
    if cap.dropped:
        lines.append(f"Arduino BỎ {cap.dropped} cặp cạnh (2 cạnh sát nhau hơn ~7 µs gộp làm 1 lần ngắt: xung quá ngắn "
                     "hoặc nhiễu).")
    if cap.dropped > max(5, 0.05 * (len(cap.deltas_us) + cap.dropped)):
        info["signal"] = True
        lines += ["TÍN HIỆU QUÁ NHANH / NHIỄU: Arduino không ghi kịp nhiều cạnh xung -> bản ghi KHÔNG dùng được.",
                  "  -> Kiểm tra GND chung + điện trở 1 kΩ; nếu vẫn vậy, tốc độ có thể > 115200 baud: cần máy hiện sóng /",
                  "     logic analyzer, hoặc tài liệu nhà sản xuất."]
        return info, lines
    if not cap.deltas_us:
        info["signal"] = False
        lines += [f"KHÔNG CÓ TÍN HIỆU trên A4 (luôn ở mức {cap.level0}).",
                  "  -> Kiểm tra: la bàn đã cấp nguồn (+5V, GND chung với Arduino)? TX la bàn đã nối A4?",
                  "  -> Nếu nguồn + dây đúng mà vẫn im: có thể la bàn chỉ gửi khi nhận lệnh -> CẦN TÀI LIỆU "
                  "nhà sản xuất (không tự gửi lệnh đoán mò)."]
        return info, lines
    info["signal"] = True
    runs = run_lengths(cap)
    hi = sum(d for lv, d in runs if lv == 1)
    lo = sum(d for lv, d in runs if lv == 0)
    # Mức nghỉ: đoạn dài nhất thường là khoảng nghỉ giữa các bản tin; với luồng byte liên tục thì không chắc
    # -> thử cả 2 mức, giữ mức cho nhiều khung hợp lệ nhất (UART TTL chuẩn: nghỉ = 1).
    first = idle_level(cap)
    trials = []
    for idle in (first, first ^ 1):
        br = estimate_baud(cap, idle)
        decs = [decode(cap, br.bit_us, f, idle) for f in FORMATS] if br.ok else []
        score = max((d.frames - d.framing_err - d.parity_err - 2 * (d.framing_err + d.parity_err)
                     for d in decs), default=-1)
        trials.append((score, idle, br, decs))
    score, idle, br, decs = max(trials, key=lambda x: x[0]) if trials[1][0] > trials[0][0] else trials[0]
    info["idle"] = idle
    lines.append(f"Mức nghỉ (idle): {idle} {'(bình thường với UART)' if idle == 1 else '(NGƯỢC: UART đảo mức?)'}"
                 f" | tỉ lệ thời gian mức 1/0: {hi / max(1, hi + lo) * 100:.0f}/{lo / max(1, hi + lo) * 100:.0f} %")
    if idle == 0:
        lines.append("  !! Tín hiệu đảo mức (nghỉ = 0) giống chuẩn RS-232 (±12 V): RÚT dây TX khỏi A4 và đo điện áp "
                     "trước khi nối tiếp – mức RS-232 làm hỏng Arduino.")
    info["baud"] = br
    if not br.ok:
        lines.append(f"KHÔNG xác định được tốc độ: {br.note}")
        return info, lines
    lines.append(f"Độ rộng 1 bit đo được: {br.bit_us:.2f} µs -> {br.baud:.0f} baud | gần chuẩn {br.nearest} "
                 f"(lệch {br.dev_pct:+.1f} %) | {br.fit * 100:.0f} % đoạn khớp bội số bit"
                 + (f" | {br.note}" if br.note else ""))
    info["formats"] = {d.name: d for d in decs}
    lines.append("Thử giải mã theo kiểu khung (khung hợp lệ / tổng):")
    for d in decs:
        lines.append(f"  {d.name}: {d.frames - d.framing_err - d.parity_err}/{d.frames}"
                     f"  (sai bit stop {d.framing_err}, sai chẵn lẻ {d.parity_err})")
    good = [d for d in decs if d.frames >= 10 and d.valid_ratio >= 0.98]
    info["consistent"] = [d.name for d in good]
    if not good:
        lines.append("KHÔNG kiểu khung nào khớp ≥ 98 % -> chưa xác định được khung; gửi file báo cáo cho người viết code.")
        return info, lines
    lines.append("Kiểu khung khớp ≥ 98 %: " + ", ".join(d.name for d in good)
                 + (" -> đo đạc KHÔNG phân biệt được các kiểu này (cùng số bit) – cần tài liệu để chốt."
                    if len(good) > 1 else ""))
    ref = max(good, key=lambda d: (d.bits, d.valid_ratio))
    msgs = group_messages(ref, br.bit_us)
    if cap.full and len(msgs) > 1:
        msgs = msgs[:-1]                                  # bản tin cuối có thể bị cắt
    info["messages"] = msgs
    nbytes = sum(len(m) for m in msgs)
    span = (msgs[-1][-1][0] - msgs[0][0][0]) / 1e6 if msgs and msgs[-1][-1][0] > msgs[0][0][0] else 0
    bps = nbytes / span if span > 0 else 0.0
    lens = Counter(len(m) for m in msgs)
    starts = [m[0][0] for m in msgs]
    per = st.median([b - a for a, b in zip(starts, starts[1:])]) / 1e3 if len(starts) > 2 else None
    info["period_ms"] = per
    lines.append(f"Bản tin (tách theo khoảng nghỉ, giải mã {ref.name}): {len(msgs)} bản tin | độ dài: "
                 + ", ".join(f"{k} byte × {v}" for k, v in sorted(lens.items()))
                 + (f" | chu kỳ ~{per:.1f} ms (~{1000 / per:.1f} lần/giây)" if per else ""))
    common = Counter(len(m) for m in msgs).most_common(1)[0][0]
    same = [m for m in msgs if len(m) == common]
    if len(same) >= 3:
        fixed = []
        for p in range(common):
            vals = Counter(m[p][1] for m in same)
            v, c = vals.most_common(1)[0]
            if c >= 0.95 * len(same):
                fixed.append(f"vị trí {p} = 0x{v:02X}")
        lines.append(f"Byte GIỐNG NHAU ở mọi bản tin dài {common} byte: " + (", ".join(fixed) if fixed else "không có")
                     + "  (chỉ là quan sát – ý nghĩa phải theo tài liệu)")
    printable = sum(1 for m in msgs for _, v in m if 32 <= v < 127 or v in (9, 10, 13))
    if nbytes and printable / nbytes > 0.9:
        lines.append("Dữ liệu gần như toàn ký tự đọc được (dạng văn bản):")
        for m in msgs[:max_msgs]:
            lines.append("  " + repr(bytes(v for _, v in m).decode("ascii", errors="replace")))
    lines.append("Bảng hex các bản tin đầu (thời điểm ms: dữ liệu):")
    for m in msgs[:max_msgs]:
        lines.append(f"  {m[0][0] / 1e3:9.2f}: {_hex([v for _, v in m])}")
    info["bytes_per_s"] = bps
    lines.append("ĐÁNH GIÁ DÙNG CHÂN A4 ARDUINO:")
    lines += ["  " + s for s in a4_verdict(br.nearest if abs(br.dev_pct) < 3 else br.baud, bps, ref.bits)]
    return info, lines


# ---------------------------------------------------------------------
# Hỏi – đáp (bản chẩn đoán 1.1, lệnh T): Arduino phát lệnh ra A5, ghi trả lời trên A4
# ---------------------------------------------------------------------
def parse_sends(lines: Iterable[str]) -> List[float]:
    """Dòng W,<số lần>,<lịch lần đầu>,<khoảng cách>,<trễ...> (đơn vị 0,5 µs) -> thời điểm bắt đầu phát (µs)."""
    for ln in lines:
        ln = ln.strip()
        if ln.startswith("W,"):
            f = [int(x) for x in ln.split(",")[1:] if x]
            n, first, gap, devs = f[0], f[1], f[2], f[3:]
            return [(first + k * gap + (devs[k] if k < len(devs) else 0)) * TICK_US for k in range(n)]
    return []


@dataclass
class Reply:
    send_us: float                                       # lúc Arduino bắt đầu phát lệnh
    latency_us: Optional[float]                          # từ hết bit stop của lệnh tới bit start byte trả lời đầu
    data: List[int]


def match_replies(data: Sequence[Tuple[float, int]], sends_us: Sequence[float], tx_bytes: int,
                  tx_baud: float, end_us: float) -> List[Reply]:
    """Gán các byte giải mã được cho từng lần phát lệnh (byte nằm giữa lệnh này và lệnh kế tiếp)."""
    out: List[Reply] = []
    tx_us = tx_bytes * 10 * 1e6 / tx_baud
    for k, s in enumerate(sends_us):
        nxt = sends_us[k + 1] if k + 1 < len(sends_us) else end_us
        got = [(t, v) for t, v in data if s < t < nxt]
        lat = (got[0][0] - (s + tx_us)) if got else None
        out.append(Reply(s, lat, [v for _, v in got]))
    return out


def reply_report(replies: Sequence[Reply], tx: bytes, tx_baud: float) -> Tuple[Dict, List[str]]:
    """Báo cáo hỏi – đáp. Chỉ SỐ ĐO; cách hiểu 2 byte (góc ×10) ghi rõ là THEO TÀI LIỆU THẾ GIỚI CHIP."""
    info: Dict = {"sent": len(replies)}
    name = " ".join(f"0x{b:02X}" + (f" ('{chr(b)}')" if 32 <= b < 127 else "") for b in tx)
    lines = [f"PHÁT {name} {len(replies)} lần ra A5 ({tx_baud:.0f} baud 8N1) -> trả lời ghi được trên A4:",
             "  lần   trễ (µs)   byte nhận"]
    for k, r in enumerate(replies[:30], 1):
        lat = f"{r.latency_us:8.1f}" if r.latency_us is not None else "       -"
        lines.append(f"  {k:3d}   {lat}   {_hex(r.data) if r.data else '(không trả lời)'}")
    answered = [r for r in replies if r.data]
    lens = Counter(len(r.data) for r in answered)
    info["answered"] = len(answered)
    info["lengths"] = dict(lens)
    lines.append(f"Có trả lời: {len(answered)}/{len(replies)} lần | độ dài: "
                 + (", ".join(f"{k} byte × {v}" for k, v in sorted(lens.items())) or "-"))
    if not answered:
        lines += ["KHÔNG trả lời lệnh này. Kiểm tra: A5 -> 4,7k -> RX la bàn, cầu chia áp xuống GND, GND chung.",
                  "  Đúng dây mà vẫn im -> la bàn KHÔNG dùng lệnh này: cần tài liệu LE Electronics (không thử lệnh khác)."]
        return info, lines
    lat = [r.latency_us for r in answered if r.latency_us is not None]
    if lat:
        info["latency_us"] = (min(lat), st.median(lat), max(lat))
        lines.append(f"Thời gian la bàn trả lời (từ hết lệnh tới byte đầu): nhỏ nhất {min(lat):.0f} µs, "
                     f"trung vị {st.median(lat):.0f} µs, lớn nhất {max(lat):.0f} µs")
    two = [r for r in answered if len(r.data) == 2]
    info["two_byte"] = len(two)
    if len(two) == len(replies):
        vals = [int.from_bytes(bytes(r.data), "big", signed=True) for r in two]
        info["values"] = vals
        lines.append(f"Mọi lần đều trả đúng 2 byte -> KHỚP mô tả \"gửi về 2 byte dữ liệu\" của tài liệu Thế Giới Chip.")
        lines.append("THEO TÀI LIỆU THẾ GIỚI CHIP (chưa phải tài liệu LE): giá trị = byte cao × 256 + byte thấp "
                     "(số có dấu 16 bit), đơn vị 0,1°:")
        lines.append("  " + ", ".join(f"{v} -> {v / 10:.1f}°" for v in vals[:10]))
        lines.append(f"  nhỏ nhất {min(vals) / 10:.1f}°, lớn nhất {max(vals) / 10:.1f}°, dao động "
                     f"{(max(vals) - min(vals)) / 10:.1f}° (la bàn nằm yên thì phải rất nhỏ)")
        lines.append("  -> Xác nhận bằng cách XOAY la bàn ~90° rồi đo lại: giá trị phải đổi khoảng 900.")
    else:
        lines.append("Số byte trả lời KHÔNG đều 2 byte/lần -> chưa khớp tài liệu Thế Giới Chip; gửi file cho người viết code.")
    return info, lines


# ---------------------------------------------------------------------
# Tạo tín hiệu giả (dùng cho kiểm thử)
# ---------------------------------------------------------------------
def synth_capture(messages: Sequence[Sequence[int]], baud: float, period_ms: float,
                  fmt: Tuple[int, str, int] = (8, "N", 1), jitter_us: float = 0.0, seed: int = 1,
                  lead_ms: float = 3.0) -> Capture:
    """Tạo Capture giống bản chẩn đoán ghi được từ các bản tin UART (để kiểm thử bộ phân tích)."""
    import random
    rnd = random.Random(seed)
    nd, par, nstop = fmt
    bit = 1e6 / baud
    levels: List[Tuple[float, int]] = []               # (thời điểm, mức mới)
    t_msg = lead_ms * 1e3
    for msg in messages:
        t = t_msg
        for v in msg:
            bits = [0] + [(v >> k) & 1 for k in range(nd)]
            if par != "N":
                ones = sum(bits[1:])
                bits.append((ones + (0 if par == "E" else 1)) % 2)
            bits += [1] * nstop
            for b in bits:
                levels.append((t, b))
                t += bit
        t_msg += period_ms * 1e3
    end = t_msg + 2e3
    edges, cur = [], 1
    for t, b in levels:
        if b != cur:
            edges.append(t + (rnd.uniform(-jitter_us, jitter_us) if jitter_us else 0.0))
            cur = b
    deltas, prev = [], 0.0
    for t in edges:
        q = round(t / TICK_US) * TICK_US                 # lượng tử 0,5 µs như Timer1
        deltas.append(q - prev)
        prev = q
    return Capture(1, deltas, end)
