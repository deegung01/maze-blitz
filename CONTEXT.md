# CONTEXT — make.fun speed-bounty entry (maze)

Áp dụng cho mọi session/subagent sửa entry này. Ba rule dưới đây đến từ benchmark Xeon 6985P-C (cùng CPU grader) ngày 14/12.

## 1. Import budget: entrypoint chỉ được import thứ thật sự dùng ở fast path

- `main.py` **không** được có top-level `from array import array`, `_TYPECODE`, `_ITEMSIZE`, `_TABLE` hay bất kỳ import nặng nào chỉ phục vụ fallback. Đo trên Xeon: `import os; from array import array; import fast` tốn **+1,30 ms CPU mỗi test** so với `import os; import fast` — trả giá trước khi giải bất kỳ mê cung nào, trên cả 12 hidden test.
- Fallback chỉ được lazy-import bên trong hàm fallback (`_base_grid` tự `from array import array` khi được gọi). Fast path không được chạm tới fallback.
- Rule kiểm chứng: end-to-end `main.py` (subprocess CPU, trừ null entry) phải xấp xỉ `fast.solve` CPU; nếu chênh >0,2 ms, tìm import/initialization thừa ở top-level.

## 2. Đo đúng: end-to-end, trừ null entry, cùng CPU grader

- Không bao giờ báo "p1 X ms" chỉ từ `fast.solve()`. Phải đo subprocess `python main.py` bằng `resource.getrusage(RUSAGE_CHILDREN)`/CPU time, chạy thêm một `null_entry.py` (`import os`) để trừ overhead, trimmed mean nhiều lần.
- So sánh trên cùng CPU grader (Xeon 6985P-C) hoặc ghi rõ CPU local (N6000) chỉ dùng để so **tỷ lệ interleaved**. `time.process_time` trên N6000 bị lượng tử hoá ~1,95 ms nên số tuyệt đối local không dùng để kết luận rank.
- Mọi tuyên bố "vượt rank X" phải kèm CPU net trên Xeon; nếu chưa có, ghi "chưa xác minh server".

## 3. Parity cumulative: hai nửa vòng + fixed-point, không `if not sb`

- Nếu dùng **zero-XOR bi_cum8** (bỏ `avail ^= front` và `_replay`), bắt buộc:
  1. Đẩy **sb 8 bước**, lưu `s2,s4,s6`; check `sb & eb` với **eb CŨ**; nếu dính trả `d+2`/`d+4`/`d+6`/`d+8` bằng binary trên s2/s4/s6.
  2. Không dính thì check **fixed-point `sb == ps`** → `-1` (tuyệt đối không dùng `if not sb`: pocket không-avail dao động mãi, không bao giờ rỗng).
  3. `d += 8`, rồi mới đẩy **eb 8 bước** (lưu e2/e4/e6) và check `sb & eb` với **sb MỚI**.
- Bản pure-cumulative làm gộp 2 nửa vòng sẽ lệch depth (p1 110→108) và trả sai pocket (-1→97); bản giữ `avail ^= front` đúng nhưng chậm hơn ~35% trên Xeon (20 phép XOR full-BigInt mỗi vòng 16 lớp). Mọi thay đổi phải qua 6.000 fuzz + 200 batch pocket + 17/17 gate trước khi thay commit nộp.
- `monotone()` hiện tốn `grid.count(35)` + `bytearray(len(grid))` + `divmod` trên **mọi** mê cung (~0,2–0,9 ms Xeon); benchmark bật/tắt, ưu tiên greedy 0-alloc nếu không thắng rõ.

## 4. Mốc an toàn

- `19f6195` là mốc backup đã pass 6.000 fuzz + 200 pocket + 17/17. Chỉ đổi commit one-shot 07:05 sau khi bản mới pass toàn bộ các test đó và CPU net Xeon thắng rõ.
- Entry quota reset 00:00 UTC (07:00 VN); đừng đốt lượt trước khi có bản thắng.
