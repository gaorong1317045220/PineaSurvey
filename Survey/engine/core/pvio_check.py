"""Read-only audit of LocalSessionRecorder PVIO + its three companion CSVs.

No MaixPy, no UART, no network. Run on PC with OpenCV and NumPy installed.
This deliberately does not create a P30D dataset or estimate exposure time.
"""
import argparse
import csv
import hashlib
import json
import math
import struct
from collections import Counter
from contextlib import ExitStack
from pathlib import Path

import cv2
import numpy as np

HEADER = struct.Struct("<4sB3xqI")
CAM = struct.Struct("<HHIII")
IMU = struct.Struct("<qI6f")
L1 = struct.Struct("<qiiBBH")


def cadence(times, threshold):
    if len(times) < 2:
        return {"n": len(times), "hz": None}
    dt = np.diff(np.asarray(times, dtype=np.int64)) / 1e6
    span = int(times[-1]) - int(times[0])
    return dict(n=len(times), span_s=round(span / 1e9, 6),
                hz=round((len(times)-1)*1e9/span, 4) if span > 0 else None,
                p50_ms=round(float(np.median(dt)), 4),
                p99_ms=round(float(np.percentile(dt, 99)), 4),
                max_ms=round(float(max(dt)), 4), threshold_ms=threshold,
                long_gaps=int((dt > threshold).sum()), equal=int((dt == 0).sum()),
                backwards=int((dt < 0).sum()))


def check(ok, detail):
    if not ok:
        raise ValueError(detail)


def audit(folder):
    stream = folder / "session.pvio"
    frames, accelgyro, ranges = [], [], []
    cam_seq, laser_seq, ticks = [], [], []
    images, flags, meta = Counter(), Counter(), None
    chroma, repeats, prev, bad_range = 0, 0, None, 0
    digest = hashlib.sha256()
    with ExitStack() as stack:
        def table(name):
            fp = stack.enter_context((folder / (name+"0.csv")).open(encoding="utf-8-sig", newline=""))
            reader = csv.reader(fp)
            check(next(reader, [None])[0] == "#timestamp_ns", "wrong CSV header: "+name)
            return reader

        cam, imu, laser = (table(k) for k in ("cam", "imu", "laser"))
        fp = stack.enter_context(stream.open("rb"))
        while head := fp.read(HEADER.size):
            at = fp.tell()-len(head)
            check(len(head) == HEADER.size, f"short packet header at {at}")
            magic, kind, ts, size = HEADER.unpack(head)
            check(magic == b"PVIO" and 0 < size <= 32*1024**2, f"bad packet at {at}")
            body = fp.read(size)
            check(len(body) == size, f"short packet at {at}")
            digest.update(head)
            digest.update(body)
            if kind == 3:
                check(meta is None and at == 0, "unexpected extra metadata")
                meta = json.loads(body)
                check(isinstance(meta, dict), "bad metadata")
            elif kind in (5, 2):
                w, h, seq, exp, gain = CAM.unpack_from(body)
                check(0 < w <= 8192 and 0 < h <= 8192, "invalid image dimensions")
                row = next(cam, [])
                check(list(map(int, row[:6])) == [ts, seq, w, h, exp, gain], f"cam CSV mismatch at {at}")
                encoded = memoryview(body)[CAM.size:]
                buf = np.frombuffer(encoded, np.uint8)
                if kind == 5:
                    check(encoded[:2] == b"\xff\xd8" and encoded[-2:] == b"\xff\xd9", f"incomplete JPEG at {at}")
                    img = cv2.imdecode(buf, cv2.IMREAD_UNCHANGED)
                else:
                    img = buf.reshape(h, w)
                check(img is not None and img.shape[:2] == (h,w), f"image mismatch at {at}")
                images[f"{w}x{h}x{1 if img.ndim==2 else img.shape[2]}"] += 1
                if img.ndim == 3 and cv2.norm(img[::8,::8,0], img[::8,::8,2], cv2.NORM_INF) > 3:
                    chroma += 1
                hashed = hashlib.sha256(encoded).digest()
                repeats += int(hashed == prev)
                prev = hashed
                frames.append(ts)
                cam_seq.append(seq)
            elif kind == 1:
                check(size % IMU.size == 0, "partial IMU record")
                for t, tick, ax, ay, az, gx, gy, gz in IMU.iter_unpack(body):
                    row = next(imu, [])
                    values = (gx, gy, gz, ax, ay, az)
                    check(len(row) == 8 and list(map(int,row[:2])) == [t, tick] and
                          all(math.isfinite(a) and abs(a-float(b)) <= 5.01e-7
                              for a,b in zip(values, row[2:])), f"IMU CSV mismatch at {at}")
                    accelgyro.append(t)
                    ticks.append(tick)
            elif kind == 4:
                t, mm, seq, src, flag, quality = L1.unpack(body)
                check(ts == t and list(map(int, next(laser, []))) ==
                      [t,seq,mm,src,flag,quality], f"laser CSV mismatch at {at}")
                check(flag in (0,1,2), f"unknown L1 flag at {at}")
                flags[str(flag)] += 1
                if flag != 2:  # flag 2 is a button event reusing a recent measurement
                    ranges.append(t)
                    laser_seq.append(seq)
                    bad_range += int(not 30 <= mm <= 40000)
            else:
                raise ValueError(f"unsupported PVIO packet {kind} at {at}")
        check(all(next(it, None) is None for it in (cam,imu,laser)), "extra CSV rows")
    check(meta and frames, "no metadata or no frames")
    return dict(take=folder.name, sha256=digest.hexdigest(), pvio_csv_matched=True,
                meta={k:meta.get(k) for k in ("laser_uart","laser_baud","cam_div","imu_odr_hz","laser_rate_hz")},
                camera=cadence(frames,50), image_shapes=dict(images), frames_with_sampled_chroma=chroma,
                consecutive_identical_payloads=repeats, camera_nonunit_seq=int((np.diff(cam_seq)!=1).sum()),
                imu=cadence(accelgyro,10), imu_repeated_hw_tick=int((np.diff(ticks)==0).sum()),
                laser=cadence(ranges,200), laser_flags=dict(flags), laser_outside_30_40000mm=bad_range,
                laser_nonunit_seq=int((np.diff(laser_seq)!=1).sum()),
                synchronized=False, calibration_validated=False, ready_for_p5=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("takes", type=Path, nargs="+")
    parser.add_argument("--report", type=Path, help="write a NEW JSON report only")
    args = parser.parse_args()
    rows = []
    for folder in args.takes:
        try:
            row = audit(folder)
            print(folder.name, "camera/IMU/L1 Hz", *(row[k]["hz"] for k in ("camera","imu","laser")),
                  "frames/gaps/repeats", row["camera"]["n"], row["camera"].get("long_gaps"),
                  row["consecutive_identical_payloads"])
        except (ValueError, OSError, IndexError, TypeError, struct.error, cv2.error) as e:
            row = dict(take=folder.name, error=str(e), ready_for_p5=False)
            print(folder.name, "ERROR", e)
        rows.append(row)
    if args.report:
        with args.report.open("x", encoding="utf-8") as f:
            json.dump(rows, f, ensure_ascii=False, indent=2, allow_nan=False)
    return int(any("error" in r for r in rows))


if __name__ == "__main__":
    raise SystemExit(main())
