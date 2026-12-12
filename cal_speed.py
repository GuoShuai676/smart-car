import socket, sys, time

from pathlib import Path
import re

IP = "10.126.5.29"

# 与本地固件源码共用同一标定值，使用时应确保车上版本一致。
header = Path(__file__).resolve().parent / "demo/user/inc/main.h"
CUR_COUNTS_PER_M = float(re.search(
    r"^#define\s+ENCODER_COUNTS_PER_M\s+\(([0-9.]+)f\)",
    header.read_text(), re.MULTILINE
).group(1))


def main():
    true_m = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
    max_sec = float(sys.argv[2]) if len(sys.argv) > 2 else 12.0

    if true_m <= 0:
        raise ValueError("标定距离必须大于零")
    s = socket.create_connection((IP, 8081), timeout=3.0)
    s.settimeout(0.5)
    buf = ""
    prev_ms = None
    prev_vl = 0.0
    prev_vr = 0.0
    dist_l = 0.0
    dist_r = 0.0
    moved = False
    still_since = None
    t0 = time.time()
    n = 0

    print(f"READY: push car forward {true_m:.2f} m now (timeout {max_sec:.0f}s)...", flush=True)
    try:
        while time.time() - t0 < max_sec:
            try:
                chunk = s.recv(4096).decode("utf-8", errors="ignore")
                if not chunk:
                    break
                buf += chunk
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    p = line.strip().split(",")
                    if len(p) >= 13:
                        try:
                            ms = int(p[0])
                            vl = float(p[11])
                            vr = float(p[12])
                        except ValueError:
                            continue
                        n += 1
                        if prev_ms is not None and 0 < (ms - prev_ms) < 500:
                            dt = (ms - prev_ms) * 0.001
                            dist_l += 0.5 * (prev_vl + vl) * dt
                            dist_r += 0.5 * (prev_vr + vr) * dt
                        prev_ms = ms
                        prev_vl = vl
                        prev_vr = vr

                        spd = 0.5 * (abs(vl) + abs(vr))
                        if spd > 0.08:
                            moved = True
                            still_since = None
                        elif moved:
                            if still_since is None:
                                still_since = time.time()
                            elif time.time() - still_since >= 1.2:
                                raise StopIteration
            except socket.timeout:
                pass
    except StopIteration:
        pass
    finally:
        s.close()

    if not moved or n < 2:
        raise RuntimeError("没有有效推车数据，无法标定")
    avg_dist = 0.5 * (dist_l + dist_r)
    est_l = CUR_COUNTS_PER_M * (dist_l / true_m)
    est_r = CUR_COUNTS_PER_M * (dist_r / true_m)
    est_avg = 0.5 * (est_l + est_r)
    print(f"DONE samples={n} | reported dist: L={dist_l:.4f} m, R={dist_r:.4f} m, avg={avg_dist:.4f} m")
    print(f"True dist={true_m:.2f} m -> Calibrated ENCODER_COUNTS_PER_M: L={est_l:.1f}, R={est_r:.1f}, AVG={est_avg:.1f} (per_cm={est_avg/100.0:.3f})")


if __name__ == "__main__":
    main()
