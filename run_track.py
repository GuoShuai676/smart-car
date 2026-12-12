import socket, struct, sys, time, threading, os, statistics

IP = "10.126.5.29"
HDR = struct.pack("<7i", 0, 188 * 120, 188, 120, 24, 0x7F800000, 0x7F800000)
OUT_DIR = "/home/ian/.gemini/antigravity/brain/d2a29b99-f69e-4310-bcd4-16582a56b447/scratch"


def save_png(raw, path):
    from PIL import Image
    im = Image.frombytes("L", (188, 120), raw).resize((188 * 3, 120 * 3), Image.NEAREST)
    im.save(path)


def run_trial(mode="open", val=1600.0, min_sec=2.5, max_sec=12.0, extra_cmds=None, vis_mode="BIN", tag="run1", stop_on_straight=True):
    os.makedirs(OUT_DIR, exist_ok=True)
    extra_cmds = extra_cmds or []
    cmd_s = socket.create_connection((IP, 8080), timeout=3.0)
    cmd_s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    tel_s = socket.create_connection((IP, 8081), timeout=3.0)
    tel_s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    stop_flag = False
    frames = []
    frame_lock = threading.Lock()

    ring_active = [False]
    t_ref = [time.time()]

    def rx_8080():
        cmd_s.settimeout(0.25)
        buf = b""
        last_keep = -1.0
        while not stop_flag:
            try:
                d = cmd_s.recv(16384)
                if not d:
                    break
                buf += d
                while True:
                    idx = buf.find(HDR)
                    if idx < 0:
                        if len(buf) > 65536:
                            buf = buf[-32:]
                        break
                    if len(buf) < idx + 28 + 22560:
                        if idx > 0:
                            buf = buf[idx:]
                        break
                    raw = buf[idx + 28 : idx + 28 + 22560]
                    buf = buf[idx + 28 + 22560 :]
                    now = time.time() - t_ref[0]
                    min_gap = 0.0 if ring_active[0] else 0.20
                    if now - last_keep >= min_gap or len(frames) == 0:
                        with frame_lock:
                            frames.append((now, raw, ring_active[0]))
                        last_keep = now
            except socket.timeout:
                pass
            except Exception:
                break

    th = threading.Thread(target=rx_8080, daemon=True)
    th.start()

    def send(c, delay=0.05):
        cmd_s.sendall((c + "\n").encode())
        time.sleep(delay)

    samples = []
    stop_reason = "duration"
    try:
        send("STOP")
        send(vis_mode)
        for c in extra_cmds:
            send(c)
        time.sleep(0.2)

        # drain stale telemetry
        tel_s.setblocking(False)
        try:
            while tel_s.recv(16384):
                pass
        except BlockingIOError:
            pass
        tel_s.setblocking(True)
        tel_s.settimeout(0.25)

        send("RUN 1")
        if mode == "open":
            send(f"P25={val:.1f}")
        else:
            send(f"P20={val:.2f}")

        t_drive = time.time()
        t_ref[0] = t_drive
        buf = ""
        lost_cnt = 0
        straight_cnt = 0
        srv_lock_cnt = 0
        stop_reason = "max_sec"
        heartbeat = 0.0
        last_sample = time.monotonic()
        while time.time() - t_drive < max_sec:
            if time.monotonic() - last_sample > 0.35:
                stop_reason = "telemetry_timeout"
                break
            try:
                chunk = tel_s.recv(4096).decode("utf-8", errors="ignore")
                if not chunk:
                    stop_reason = "telemetry_closed"
                    break
                buf += chunk
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    p = line.strip().split(",")
                    if len(p) >= 13:
                        try:
                            rec = {
                                "t": time.time() - t_drive,
                                "ms": int(p[0]),
                                "ang": float(p[1]),
                                "srv": float(p[2]),
                                "ring": int(round(float(p[3]))),
                                "rdist": float(p[4]),
                                "yaw": float(p[5]),
                                "lL": int(round(float(p[6]))),
                                "rL": int(round(float(p[7]))),
                                "str": int(round(float(p[8]))),
                                "ln": int(round(float(p[9]))),
                                "rn": int(round(float(p[10]))),
                                "vl": float(p[11]),
                                "vr": float(p[12]),
                            }
                            last_sample = time.monotonic()
                            if last_sample >= heartbeat:
                                send("P26=1", 0)
                                heartbeat = last_sample + 0.10
                            samples.append(rec)
                            ring_active[0] = (rec["ring"] > 0)
                            if rec["ln"] == 0 and rec["rn"] == 0:
                                lost_cnt += 1
                            else:
                                lost_cnt = 0
                            if lost_cnt >= 8 and rec["t"] > 0.3:
                                stop_reason = "off_track_both_lost"
                                break

                            if rec["t"] > 0.6 and abs(rec["ang"]) > 10.0 and abs(rec["srv"] - 99.0) < 0.05:
                                srv_lock_cnt += 1
                                if srv_lock_cnt >= 10:
                                    stop_reason = "safety_servo_locked"
                                    break
                            else:
                                srv_lock_cnt = 0

                            if stop_on_straight and rec["t"] >= min_sec:
                                is_str = (
                                    rec["str"] == 11
                                    and abs(rec["ang"]) <= 12.0
                                    and rec["ln"] >= 20
                                    and rec["rn"] >= 20
                                )
                                if is_str:
                                    straight_cnt += 1
                                else:
                                    straight_cnt = 0
                                if straight_cnt >= 3:
                                    stop_reason = f"straight_stop@{rec['t']:.2f}s"
                                    break
                        except ValueError:
                            pass
                if stop_reason != "max_sec":
                    break
            except socket.timeout:
                pass
    finally:
        try:
            send("STOP")
            time.sleep(0.1)
            send("STOP")
        except Exception:
            pass
        stop_flag = True
        time.sleep(0.15)
        try:
            cmd_s.close()
        except Exception:
            pass
        try:
            tel_s.close()
        except Exception:
            pass

    print(f"=== TRIAL {tag} ({mode}={val}, extra={extra_cmds}) stop_reason={stop_reason} samples={len(samples)} frames={len(frames)} ===")
    if samples:
        moving = [s for s in samples if s["t"] > 0.4]
        use = moving if moving else samples
        vls = [s["vl"] for s in use]
        vrs = [s["vr"] for s in use]
        angs = [s["ang"] for s in use]
        srvs = [s["srv"] for s in use]
        print(
            f"  Speed L: mean={statistics.mean(vls):.2f} max={max(vls):.2f} m/s | "
            f"R: mean={statistics.mean(vrs):.2f} max={max(vrs):.2f} m/s | L-R={statistics.mean(vls)-statistics.mean(vrs):+.2f}"
        )
        print(
            f"  AngleErr: mean={statistics.mean(angs):+.2f} deg, min={min(angs):+.1f}, max={max(angs):+.1f} | "
            f"Servo: min={min(srvs):.1f} max={max(srvs):.1f}"
        )
        # print timeline (0.15s during ring, 0.40s otherwise)
        last_t = -1.0
        for s in samples:
            gap = 0.15 if s["ring"] > 0 else 0.40
            if s["t"] - last_t >= gap:
                print(
                    f"  t={s['t']:4.2f}s | vL={s['vl']:4.2f} vR={s['vr']:4.2f} | "
                    f"ang={s['ang']:+6.2f} srv={s['srv']:5.1f} | ring={s['ring']} rd={s['rdist']:5.1f} str={s['str']:02d} L/R={s['ln']:2d}/{s['rn']:2d}"
                )
                last_t = s["t"]

    # save full telemetry CSV for exact ring/servo analysis
    if samples:
        import csv as _csv
        csv_path = os.path.join(OUT_DIR, f"{tag}_telemetry.csv")
        with open(csv_path, "w", newline="") as cf:
            w = _csv.DictWriter(cf, fieldnames=["t", "ms", "vl", "vr", "ang", "srv", "ring", "rdist", "yaw", "str", "ln", "rn", "lL", "rL"], extrasaction="ignore")
            w.writeheader()
            w.writerows(samples)
        print("  Saved telemetry:", csv_path)

    # save ALL continuous ring frames (with 2 pre/post context frames) + annotated contact sheet
    if frames:
        from PIL import Image, ImageDraw
        ring_indices = [i for i, (_, _, is_r) in enumerate(frames) if is_r]
        saved = []
        if ring_indices:
            i0 = max(0, ring_indices[0] - 2)
            i1 = min(len(frames) - 1, ring_indices[-1] + 2)
            sel = list(range(i0, i1 + 1))
            if len(sel) > 36:
                step = max(1, len(sel) // 36)
                sel = sel[::step][:36]
            cols = 4
            rows = (len(sel) + cols - 1) // cols
            cw, ch = 188, 120
            hdr = 24
            sheet = Image.new("RGB", (cols * (cw + 4), rows * (ch + hdr + 4)), (24, 24, 24))
            draw = ImageDraw.Draw(sheet)
            for k, idx in enumerate(sel):
                ft, raw, _ = frames[idx]
                p = os.path.join(OUT_DIR, f"{tag}_ring{k:02d}.png")
                save_png(raw, p)
                saved.append(f"r{k:02d}@{ft:.2f}s")
                # find nearest telemetry sample
                s_near = min(samples, key=lambda s: abs(s["t"] - ft)) if samples else None
                im = Image.frombytes("L", (cw, ch), raw).convert("RGB")
                r, c = divmod(k, cols)
                x, y = c * (cw + 4), r * (ch + hdr + 4)
                sheet.paste(im, (x, y + hdr))
                if s_near:
                    lbl1 = f"#{k:02d} t={ft:.2f} R={s_near['ring']} rd={s_near['rdist']:.0f} L={s_near['lL']}/{s_near['rL']}"
                    lbl2 = f"a={s_near['ang']:+.1f} s={s_near['srv']:.1f} {s_near['ln']}/{s_near['rn']} st={s_near['str']:02d}"
                else:
                    lbl1, lbl2 = f"#{k:02d} t={ft:.2f}", ""
                draw.text((x + 2, y + 1), lbl1, fill=(255, 255, 0))
                draw.text((x + 2, y + 12), lbl2, fill=(140, 255, 180))
            sheet_path = os.path.join(OUT_DIR, f"{tag}_ring_sheet.png")
            sheet.save(sheet_path)
            print(f"  Saved ring sheet ({len(sel)} frames): {sheet_path}")
        else:
            idxs = sorted(set([0, len(frames) // 3, (2 * len(frames)) // 3, len(frames) - 1]))
            for k, idx in enumerate(idxs):
                ft, raw, _ = frames[idx]
                p = os.path.join(OUT_DIR, f"{tag}_f{k}.png")
                save_png(raw, p)
                saved.append(f"{tag}_f{k}.png@{ft:.2f}s")
        print("  Saved frames:", ", ".join(saved[:12]) + (" ..." if len(saved) > 12 else ""))


if __name__ == "__main__":
    mode = sys.argv[1]
    val = float(sys.argv[2])
    min_sec = float(sys.argv[3])
    max_sec = float(sys.argv[4])
    tag = sys.argv[5]
    vis = sys.argv[6] if len(sys.argv) > 6 else "BIN"
    extras = sys.argv[7:]
    run_trial(mode, val, min_sec, max_sec, extras, vis, tag, stop_on_straight=True)
