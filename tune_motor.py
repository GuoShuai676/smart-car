import socket, sys, time, threading, statistics

IP = "10.126.5.29"

class CarClient:
    def __init__(self):
        self.cmd_s = socket.socket()
        self.cmd_s.settimeout(3.0)
        self.cmd_s.connect((IP, 8080))
        self.tel_s = socket.socket()
        self.tel_s.settimeout(2.0)
        self.tel_s.connect((IP, 8081))
        self.stop_flag = False
        self.th = threading.Thread(target=self._drain_8080, daemon=True)
        self.th.start()
        self.send("STOP")

    def _drain_8080(self):
        self.cmd_s.settimeout(0.3)
        while not self.stop_flag:
            try:
                d = self.cmd_s.recv(16384)
                if not d:
                    break
            except socket.timeout:
                pass
            except Exception:
                break

    def send(self, cmd):
        self.cmd_s.sendall((cmd + "\n").encode())
        time.sleep(0.12)

    def drain_tel(self):
        self.tel_s.setblocking(False)
        try:
            while self.tel_s.recv(16384):
                pass
        except BlockingIOError:
            pass
        self.tel_s.setblocking(True)
        self.tel_s.settimeout(0.4)

    def record(self, sec):
        self.drain_tel()
        t0 = time.time()
        buf = ""
        samples = []
        heartbeat = 0.0
        last_sample = time.monotonic()
        while time.time() - t0 < sec:
            if time.monotonic() - last_sample > 0.35:
                raise TimeoutError("遥测中断，停止标定")
            try:
                chunk = self.tel_s.recv(4096).decode("utf-8", errors="ignore")
                if not chunk:
                    raise ConnectionError("遥测连接已关闭")
                buf += chunk
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    parts = line.strip().split(",")
                    if len(parts) >= 13:
                        try:
                            samples.append((time.time() - t0, int(parts[0]), float(parts[11]), float(parts[12])))
                            last_sample = time.monotonic()
                            if last_sample >= heartbeat:
                                self.cmd_s.sendall(b"P26=1\n")
                                heartbeat = last_sample + 0.10
                        except ValueError:
                            pass
            except socket.timeout:
                pass
        return samples

    def stop_and_close(self):
        try:
            self.send("STOP")
            time.sleep(0.15)
            self.send("STOP")
        except Exception:
            pass
        self.stop_flag = True
        try:
            self.cmd_s.close()
        except Exception:
            pass
        try:
            self.tel_s.close()
        except Exception:
            pass

def run_open():
    c = CarClient()
    try:
        for duty in [1200, 1800, 2500, 3200]:
            c.send("P27=1")  # 架空标定，固件临时关闭差速
            c.send(f"P25={duty}")
            smp = c.record(1.6)
            c.send("STOP")
            steady = [x for x in smp if x[0] > 0.7]
            if steady:
                vl = [x[2] for x in steady]
                vr = [x[3] for x in steady]
                ml, mr = statistics.mean(vl), statistics.mean(vr)
                sl = statistics.stdev(vl) if len(vl) > 1 else 0.0
                sr = statistics.stdev(vr) if len(vr) > 1 else 0.0
                print(f"DUTY={duty:4d} | n={len(smp):3d} | L={ml:+.3f} (std {sl:.3f}) | R={mr:+.3f} (std {sr:.3f}) | L-R={ml-mr:+.3f}")
            else:
                print(f"DUTY={duty:4d} | NO_SAMPLES ({len(smp)})")
            time.sleep(0.5)
    finally:
        c.stop_and_close()
        print("OPEN_DONE")

def run_step(kp, ki, kf, targets):
    c = CarClient()
    try:
        c.send(f"P21={kp}")
        c.send(f"P22={ki}")
        c.send(f"P23={kf}")
        for tgt in targets:
            c.drain_tel()
            c.send("P27=1")
            c.send(f"P20={tgt}")
            smp = c.record(2.0)
            c.send("STOP")
            if not smp:
                print(f"TGT={tgt:.2f} | NO_SAMPLES")
                continue
            vl_all = [x[2] for x in smp]
            vr_all = [x[3] for x in smp]
            peak_l = max(vl_all)
            peak_r = max(vr_all)
            t90_l = next((x[0] for x in smp if x[2] >= 0.9 * tgt), -1.0)
            t90_r = next((x[0] for x in smp if x[3] >= 0.9 * tgt), -1.0)
            steady = [x for x in smp if x[0] > 0.8]
            vl = [x[2] for x in steady]
            vr = [x[3] for x in steady]
            ml, mr = statistics.mean(vl), statistics.mean(vr)
            sl = statistics.stdev(vl) if len(vl) > 1 else 0.0
            sr = statistics.stdev(vr) if len(vr) > 1 else 0.0
            ov_l = max(0.0, (peak_l - tgt) / tgt * 100.0) if tgt > 0 else 0.0
            ov_r = max(0.0, (peak_r - tgt) / tgt * 100.0) if tgt > 0 else 0.0
            print(f"KP={kp:.0f} KI={ki:.0f} KF={kf:.0f} | TGT={tgt:.2f} | n={len(smp):3d} | "
                  f"L={ml:.3f}(±{sl:.3f}, t90={t90_l:.2f}s, ov={ov_l:.1f}%) | "
                  f"R={mr:.3f}(±{sr:.3f}, t90={t90_r:.2f}s, ov={ov_r:.1f}%) | L-R={ml-mr:+.3f}")
            time.sleep(0.8)
    finally:
        c.stop_and_close()
        print("STEP_DONE")

if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "open"
    if mode == "open":
        run_open()
    elif mode == "step":
        kp = float(sys.argv[2])
        ki = float(sys.argv[3])
        kf = float(sys.argv[4])
        tgts = [float(x) for x in sys.argv[5:]]
        run_step(kp, ki, kf, tgts)
