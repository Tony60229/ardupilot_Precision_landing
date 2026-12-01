#!/usr/bin/env python3
"""飛控 MAVLink 連線延遲 / 品質測試（不需要相機）

TIMESYNC 來回：Pi 送 TIMESYNC(tc1=0) → 飛控回覆 → Pi 收到，來回時間的一半約等於單向延遲
（含飛控主迴圈排程，USB 與 UART 在同樣條件下比較）。同時要求和 ap_precland 相同的資料串流，
統計收到的頻率、序號遺失（UART 掉字）與壞封包。

用法：
  python3 link_test.py                       # 依序測 USB（if00）與 UART（/dev/ttyAMA0），有哪個測哪個
  python3 link_test.py --conn uart -n 1000
  python3 link_test.py --conn /dev/serial/by-id/usb-ArduPilot_...-if00
  python3 link_test.py --scan                # 連不上時：只聽不送，逐一試鮑率，看收到什麼（沒資料 / 亂碼 / 正常封包）
"""
import argparse
import glob
import json
import os
import statistics
import time

from pymavlink import mavutil

UART_DEV = "/dev/ttyAMA0"
M = mavutil.mavlink
RATES = {M.MAVLINK_MSG_ID_ATTITUDE: 50, M.MAVLINK_MSG_ID_LOCAL_POSITION_NED: 30,
         M.MAVLINK_MSG_ID_GLOBAL_POSITION_INT: 10, M.MAVLINK_MSG_ID_NAV_CONTROLLER_OUTPUT: 20,
         M.MAVLINK_MSG_ID_POSITION_TARGET_LOCAL_NED: 20, M.MAVLINK_MSG_ID_RC_CHANNELS: 10,
         M.MAVLINK_MSG_ID_EXTENDED_SYS_STATE: 5, M.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW: 10}     # 與 ap_precland 相同


def usb_dev():
    ids = [p for p in sorted(glob.glob("/dev/serial/by-id/usb-ArduPilot_*-if00")) if "-BL_" not in p]
    return ids[0] if ids else None


def pct(v, q):
    v = sorted(v)
    return v[min(len(v) - 1, int(round(q / 100 * (len(v) - 1))))]


def run(name, dev, baud, n, period, stream_s):
    m = mavutil.mavlink_connection(dev, baud=baud, source_system=254, source_component=191)
    hb = m.wait_heartbeat(timeout=5)
    if hb is None:
        m.close()
        return {"link": name, "dev": dev, "error": "5 s 內沒有 heartbeat（檢查 TX↔RX、GND、飛控 SERIALn_BAUD / PROTOCOL）"}
    sysid = m.target_system
    for mid, hz in RATES.items():
        m.mav.command_long_send(sysid, 1, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, 1e6 / hz, 0, 0, 0, 0, 0)
    time.sleep(1.0)

    # 1) 資料串流品質
    counts, gaps, bad, last_seq, nbytes = {}, 0, 0, None, 0
    t_end = time.monotonic() + stream_s
    while time.monotonic() < t_end:
        msg = m.recv_match(blocking=True, timeout=0.2)
        if msg is None:
            continue
        if msg.get_type() == "BAD_DATA":
            bad += 1
            continue
        if msg.get_srcSystem() != sysid or msg.get_srcComponent() != 1:
            continue
        seq = msg.get_seq()
        if last_seq is not None:
            gaps += (seq - last_seq - 1) % 256
        last_seq = seq
        nbytes += len(msg.get_msgbuf())
        counts[msg.get_type()] = counts.get(msg.get_type(), 0) + 1
    total = sum(counts.values())

    # 2) TIMESYNC 來回（串流同時進行，與降落時的負載相同）
    rtt, lost = [], 0
    for _ in range(n):
        ts = time.monotonic_ns()
        m.mav.timesync_send(0, ts)
        got = None
        t_wait = time.monotonic() + 0.2
        while time.monotonic() < t_wait:
            r = m.recv_match(type="TIMESYNC", blocking=True, timeout=0.05)
            if r is not None and r.tc1 != 0 and r.ts1 == ts:
                got = time.monotonic_ns()
                break
        if got is None:
            lost += 1
        else:
            rtt.append((got - ts) / 1e6)
        time.sleep(period)
    m.close()
    out = {"link": name, "dev": dev, "baud": baud,
           "stream": {"seconds": stream_s, "msgs_per_s": round(total / stream_s, 1), "bytes_per_s": round(nbytes / stream_s),
                      "link_load_pct": round(nbytes * 10 / stream_s / baud * 100, 1) if name == "uart" else None,
                      "seq_lost": gaps, "seq_lost_pct": round(100 * gaps / max(1, total + gaps), 3), "bad_data": bad,
                      "ATTITUDE_hz": round(counts.get("ATTITUDE", 0) / stream_s, 1)},
           "timesync": {"n": n, "lost": lost}}
    if rtt:
        out["timesync"].update({"rtt_median_ms": round(statistics.median(rtt), 3), "rtt_p95_ms": round(pct(rtt, 95), 3),
                                "rtt_p99_ms": round(pct(rtt, 99), 3), "rtt_max_ms": round(max(rtt), 3),
                                "rtt_min_ms": round(min(rtt), 3), "one_way_est_ms": round(statistics.median(rtt) / 2, 3)})
    return out


def scan(dev, seconds=3.0):
    """只接收、不送任何資料：判斷 沒有訊號（接線 / 飛控該埠沒開 MAVLink）、亂碼（鮑率不符 / 雜訊）、正常"""
    import serial
    res = []
    for baud in (921600, 115200, 57600, 460800, 230400, 500000, 1500000):
        ser = serial.Serial(dev, baud, timeout=0.1)
        ser.reset_input_buffer()
        mav = mavutil.mavlink.MAVLink(None)
        mav.robust_parsing = True
        nbytes, nbytes_good, good, bad, crc, srcs, types = 0, 0, 0, 0, 0, {}, {}
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            data = ser.read(4096)
            nbytes += len(data)
            try:
                msgs = mav.parse_buffer(data) or []
            except Exception:  # noqa: BLE001
                crc += 1
                msgs = []
            for msg in msgs:
                if msg.get_type() == "BAD_DATA":
                    bad += len(msg.get_msgbuf() or b"")
                    continue
                good += 1
                nbytes_good += len(msg.get_msgbuf())
                k = f"{msg.get_srcSystem()}/{msg.get_srcComponent()}"
                srcs[k] = srcs.get(k, 0) + 1
                types[msg.get_type()] = types.get(msg.get_type(), 0) + 1
        ser.close()
        r = {"baud": baud, "bytes_per_s": round(nbytes / seconds), "good_msgs": good, "good_bytes_pct": round(100 * nbytes_good / max(1, nbytes), 1), "bad": bad + crc,
             "sources(sys/comp)": srcs, "top_types": dict(sorted(types.items(), key=lambda x: -x[1])[:6])}
        res.append(r)
        print(json.dumps(r, ensure_ascii=False), flush=True)
        if good >= 20 and r["good_bytes_pct"] >= 90:
            break
    best = max(res, key=lambda r: r["good_msgs"])
    if all(r["bytes_per_s"] == 0 for r in res):
        hint = "完全沒有收到資料：檢查 TX↔RX 是否交叉、GND、飛控 SERIALn_PROTOCOL 是否為 2、飛控有沒有電、Pi config.txt dtparam=uart0=on"
    elif best["good_msgs"] == 0:
        hint = "有訊號但解不出 MAVLink：鮑率都不對、該埠不是 MAVLink（SERIALn_PROTOCOL）、或線路雜訊（共地 / 線太長 / 靠近電源線）"
    elif best["good_bytes_pct"] < 95:
        hint = f"{best['baud']} 可解但只有 {best['good_bytes_pct']}% 位元組是完整封包：線路雜訊或接地迴路，見 README 5.3"
    else:
        hint = f"{best['baud']} 正常收到 MAVLink" + ("" if best["baud"] == 921600 else "：飛控 SERIALn_BAUD 不是 921，程式要加 --baud 或改飛控參數")
    print("判斷：", hint)
    return {"scan": res, "hint": hint}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--conn", help="usb / uart / 序列埠路徑；預設兩個都測")
    p.add_argument("--baud", type=int, default=921600)
    p.add_argument("-n", type=int, default=500, help="TIMESYNC 次數")
    p.add_argument("--period", type=float, default=0.02, help="TIMESYNC 間隔 s")
    p.add_argument("--stream-s", type=float, default=10.0, help="串流統計秒數")
    p.add_argument("--scan", action="store_true", help="只聽不送，逐一試鮑率（預設 /dev/ttyAMA0）")
    a = p.parse_args()
    if a.scan:
        dev = a.conn if a.conn and a.conn.startswith("/dev/") else UART_DEV
        r = scan(dev)
        os.makedirs("logs", exist_ok=True)
        path = time.strftime("logs/link_scan_%Y%m%d_%H%M%S.json")
        with open(path, "w", encoding="utf-8") as fp:
            json.dump(r, fp, ensure_ascii=False, indent=1)
        print("結果：", path)
        return
    if a.conn in (None, "usb", "uart"):
        links = []
        if a.conn in (None, "usb") and usb_dev():
            links.append(("usb", usb_dev()))
        if a.conn in (None, "uart") and os.path.exists(UART_DEV):
            links.append(("uart", UART_DEV))
    else:
        links = [("uart" if "ttyAMA" in a.conn else "serial", a.conn)]
    if not links:
        raise SystemExit("找不到飛控 USB 或 /dev/ttyAMA0（Pi 5 config.txt 要有 dtparam=uart0=on）")
    res = []
    for name, dev in links:
        print(f"== {name}: {dev}", flush=True)
        r = run(name, dev, a.baud, a.n, a.period, a.stream_s)
        print(json.dumps(r, ensure_ascii=False, indent=1), flush=True)
        res.append(r)
    os.makedirs("logs", exist_ok=True)
    path = time.strftime("logs/link_test_%Y%m%d_%H%M%S.json")
    with open(path, "w", encoding="utf-8") as fp:
        json.dump(res, fp, ensure_ascii=False, indent=1)
    print("結果：", path)


if __name__ == "__main__":
    main()
