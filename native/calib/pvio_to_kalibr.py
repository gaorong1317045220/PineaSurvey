#!/usr/bin/env python3
"""
Zero-dependency converter: PineCam .pvio -> ROS1 .bag (v2.0) and/or EuRoC (mav0/).
- Supports both PKT_IMG (raw mono8) and PKT_IMG_JPEG (hardware JPEG -> mono8)
- Produces a standards-compliant ROS1 v2.0 bag readable directly by Kalibr and OpenVINS:
    /cam0/image_raw  (sensor_msgs/Image, mono8)
    /imu0            (sensor_msgs/Imu, rad/s & m/s^2)
- Optional --cam-rate (e.g. 4.0 Hz for single-camera Kalibr calibration)
- Optional --euroc <dir> to also dump PNG frames + cam0/imu0/laser0 CSVs
"""

import argparse
import io
import json
import os
import struct
import sys
import time
from typing import Dict, List, Tuple

import cv2
import numpy as np

PKT_HEADER = struct.Struct("<4sB3xqI")
IMG_HEADER = struct.Struct("<HHIII")
IMU_SAMPLE = struct.Struct("<qIffffff")
LASER_SAMPLE = struct.Struct("<qiiBBH")

PKT_IMU = 1
PKT_IMG = 2
PKT_META = 3
PKT_LASER = 4
PKT_IMG_JPEG = 5

# ROS1 message definitions & exact standard MD5 checksums
IMG_MD5 = "060021388200f6f0f447d0fcd9c64743"
IMG_MSGDEF = (
    "Header header\n"
    "uint32 height\n"
    "uint32 width\n"
    "string encoding\n"
    "uint8 is_bigendian\n"
    "uint32 step\n"
    "uint8[] data\n"
    "================================================================================\n"
    "MSG: std_msgs/Header\n"
    "uint32 seq\n"
    "time stamp\n"
    "string frame_id\n"
)

IMU_MD5 = "6a62c6daae103f4ff57a132d6f95cec2"
IMU_MSGDEF = (
    "Header header\n"
    "geometry_msgs/Quaternion orientation\n"
    "float64[9] orientation_covariance\n"
    "geometry_msgs/Vector3 angular_velocity\n"
    "float64[9] angular_velocity_covariance\n"
    "geometry_msgs/Vector3 linear_acceleration\n"
    "float64[9] linear_acceleration_covariance\n"
    "================================================================================\n"
    "MSG: std_msgs/Header\n"
    "uint32 seq\n"
    "time stamp\n"
    "string frame_id\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Quaternion\n"
    "float64 x\n"
    "float64 y\n"
    "float64 z\n"
    "float64 w\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Vector3\n"
    "float64 x\n"
    "float64 y\n"
    "float64 z\n"
)


def _ros_time_pair(ts_ns: int) -> Tuple[int, int]:
    sec = ts_ns // 1_000_000_000
    nsec = ts_ns % 1_000_000_000
    return int(sec), int(nsec)


def _pack_ros_string(s: str) -> bytes:
    b = s.encode("utf-8")
    return struct.pack("<I", len(b)) + b


def serialize_sensor_image(seq: int, ts_ns: int, frame_id: str, width: int, height: int, mono8_bytes: bytes) -> bytes:
    sec, nsec = _ros_time_pair(ts_ns)
    return (
        struct.pack("<III", seq, sec, nsec)
        + _pack_ros_string(frame_id)
        + struct.pack("<II", height, width)
        + _pack_ros_string("mono8")
        + struct.pack("<BI", 0, width)
        + struct.pack("<I", len(mono8_bytes))
        + mono8_bytes
    )


def serialize_sensor_imu(
    seq: int, ts_ns: int, frame_id: str, gx: float, gy: float, gz: float, ax: float, ay: float, az: float
) -> bytes:
    sec, nsec = _ros_time_pair(ts_ns)
    # orientation (0,0,0,1), orientation_cov[0] = -1 (unknown), gyro, gyro_cov=0, acc, acc_cov=0
    return (
        struct.pack("<III", seq, sec, nsec)
        + _pack_ros_string(frame_id)
        + struct.pack("<4d", 0.0, 0.0, 0.0, 1.0)
        + struct.pack("<9d", -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        + struct.pack("<3d", gx, gy, gz)
        + struct.pack("<9d", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        + struct.pack("<3d", ax, ay, az)
        + struct.pack("<9d", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    )


class Ros1BagWriter:
    """Minimal, standards-compliant ROS1 Bag v2.0 writer (uncompressed chunks)."""

    OP_MSG_DATA = 0x02
    OP_BAG_HEADER = 0x03
    OP_INDEX_DATA = 0x04
    OP_CHUNK = 0x05
    OP_CHUNK_INFO = 0x06
    OP_CONNECTION = 0x07

    def __init__(self, path: str, chunk_target_bytes: int = 8 * 1024 * 1024):
        self.path = path
        self.chunk_target_bytes = chunk_target_bytes
        self.fp = open(path, "wb")
        self.fp.write(b"#ROSBAG V2.0\n")
        self.bag_header_pos = self.fp.tell()
        # Reserve 4096-byte bag header record (standard ROS1 padding convention)
        self._write_bag_header_placeholder()

        self.connections: Dict[str, Tuple[int, str, str, str]] = {}  # topic -> (conn_id, msg_type, md5, msgdef)
        self.chunk_buf = io.BytesIO()
        self.chunk_index: Dict[int, List[Tuple[int, int, int]]] = {}  # conn_id -> [(sec, nsec, offset_in_chunk)]
        self.chunk_start_ns = None
        self.chunk_end_ns = None
        self.chunk_infos: List[Tuple[int, int, int, Dict[int, int]]] = []  # (chunk_pos, start_ns, end_ns, {conn: count})

    @staticmethod
    def _encode_header(fields: List[Tuple[str, bytes]]) -> bytes:
        parts = []
        for k, v in fields:
            kv = k.encode("ascii") + b"=" + v
            parts.append(struct.pack("<I", len(kv)) + kv)
        return b"".join(parts)

    @classmethod
    def _pack_record(cls, fields: List[Tuple[str, bytes]], data: bytes) -> bytes:
        hdr = cls._encode_header(fields)
        return struct.pack("<I", len(hdr)) + hdr + struct.pack("<I", len(data)) + data

    def _write_bag_header_placeholder(self):
        hdr = self._encode_header([
            ("op", struct.pack("<B", self.OP_BAG_HEADER)),
            ("index_pos", struct.pack("<Q", 0)),
            ("conn_count", struct.pack("<I", 0)),
            ("chunk_count", struct.pack("<I", 0)),
        ])
        pad_len = max(0, 4096 - len(hdr) - 8)
        self.fp.write(struct.pack("<I", len(hdr)) + hdr + struct.pack("<I", pad_len) + (b" " * pad_len))

    def _pack_connection_record(self, conn_id: int, topic: str, msg_type: str, md5: str, msgdef: str) -> bytes:
        conn_hdr = [
            ("op", struct.pack("<B", self.OP_CONNECTION)),
            ("conn", struct.pack("<I", conn_id)),
            ("topic", topic.encode("ascii")),
        ]
        conn_data = self._encode_header([
            ("topic", topic.encode("ascii")),
            ("type", msg_type.encode("ascii")),
            ("md5sum", md5.encode("ascii")),
            ("message_definition", msgdef.encode("utf-8")),
        ])
        return self._pack_record(conn_hdr, conn_data)

    def add_connection(self, topic: str, msg_type: str, md5: str, msgdef: str) -> int:
        if topic in self.connections:
            return self.connections[topic][0]
        conn_id = len(self.connections)
        self.connections[topic] = (conn_id, msg_type, md5, msgdef)
        # Connection record must appear inside the chunk before its messages
        self.chunk_buf.write(self._pack_connection_record(conn_id, topic, msg_type, md5, msgdef))
        return conn_id

    def write(self, conn_id: int, ts_ns: int, msg_bytes: bytes):
        sec, nsec = _ros_time_pair(ts_ns)
        offset_in_chunk = self.chunk_buf.tell()
        rec = self._pack_record(
            [
                ("op", struct.pack("<B", self.OP_MSG_DATA)),
                ("conn", struct.pack("<I", conn_id)),
                ("time", struct.pack("<II", sec, nsec)),
            ],
            msg_bytes,
        )
        self.chunk_buf.write(rec)
        self.chunk_index.setdefault(conn_id, []).append((sec, nsec, offset_in_chunk))
        if self.chunk_start_ns is None or ts_ns < self.chunk_start_ns:
            self.chunk_start_ns = ts_ns
        if self.chunk_end_ns is None or ts_ns > self.chunk_end_ns:
            self.chunk_end_ns = ts_ns

        if self.chunk_buf.tell() >= self.chunk_target_bytes:
            self._flush_chunk()

    def _flush_chunk(self):
        data = self.chunk_buf.getvalue()
        if not data or self.chunk_start_ns is None or self.chunk_end_ns is None:
            return
        chunk_pos = self.fp.tell()
        chunk_rec = self._pack_record(
            [
                ("op", struct.pack("<B", self.OP_CHUNK)),
                ("compression", b"none"),
                ("size", struct.pack("<I", len(data))),
            ],
            data,
        )
        self.fp.write(chunk_rec)

        counts: Dict[int, int] = {}
        for conn_id, entries in self.chunk_index.items():
            counts[conn_id] = len(entries)
            idx_data = b"".join(struct.pack("<III", s, ns, off) for (s, ns, off) in entries)
            idx_rec = self._pack_record(
                [
                    ("op", struct.pack("<B", self.OP_INDEX_DATA)),
                    ("ver", struct.pack("<I", 1)),
                    ("conn", struct.pack("<I", conn_id)),
                    ("count", struct.pack("<I", len(entries))),
                ],
                idx_data,
            )
            self.fp.write(idx_rec)

        self.chunk_infos.append((chunk_pos, self.chunk_start_ns, self.chunk_end_ns, counts))
        self.chunk_buf = io.BytesIO()
        self.chunk_index = {}
        self.chunk_start_ns = None
        self.chunk_end_ns = None

    def close(self):
        self._flush_chunk()
        index_pos = self.fp.tell()

        # Write all connection records at index section
        for topic, (conn_id, msg_type, md5, msgdef) in self.connections.items():
            self.fp.write(self._pack_connection_record(conn_id, topic, msg_type, md5, msgdef))

        # Write all chunk info records
        for chunk_pos, start_ns, end_ns, counts in self.chunk_infos:
            s0, ns0 = _ros_time_pair(start_ns)
            s1, ns1 = _ros_time_pair(end_ns)
            ci_data = b"".join(struct.pack("<II", cid, cnt) for cid, cnt in counts.items())
            ci_rec = self._pack_record(
                [
                    ("op", struct.pack("<B", self.OP_CHUNK_INFO)),
                    ("ver", struct.pack("<I", 1)),
                    ("chunk_pos", struct.pack("<Q", chunk_pos)),
                    ("start_time", struct.pack("<II", s0, ns0)),
                    ("end_time", struct.pack("<II", s1, ns1)),
                    ("count", struct.pack("<I", len(counts))),
                ],
                ci_data,
            )
            self.fp.write(ci_rec)

        # Patch bag header with final index_pos, conn_count, chunk_count
        self.fp.seek(self.bag_header_pos)
        hdr = self._encode_header([
            ("op", struct.pack("<B", self.OP_BAG_HEADER)),
            ("index_pos", struct.pack("<Q", index_pos)),
            ("conn_count", struct.pack("<I", len(self.connections))),
            ("chunk_count", struct.pack("<I", len(self.chunk_infos))),
        ])
        pad_len = max(0, 4096 - len(hdr) - 8)
        self.fp.write(struct.pack("<I", len(hdr)) + hdr + struct.pack("<I", pad_len) + (b" " * pad_len))
        self.fp.close()


def read_exact(fp, n: int) -> bytes:
    b = fp.read(n)
    return b if len(b) == n else b""


def convert_pvio(
    pvio_path: str,
    bag_path: str = "",
    euroc_dir: str = "",
    cam_rate_hz: float = 0.0,
    epoch_base_sec: int = 1700000000,
):
    bag = Ros1BagWriter(bag_path) if bag_path else None
    cam_conn = bag.add_connection("/cam0/image_raw", "sensor_msgs/Image", IMG_MD5, IMG_MSGDEF) if bag else -1
    imu_conn = bag.add_connection("/imu0", "sensor_msgs/Imu", IMU_MD5, IMU_MSGDEF) if bag else -1

    cam_dir = ""
    cam_csv = imu_csv = laser_csv = None
    if euroc_dir:
        cam_dir = os.path.join(euroc_dir, "mav0", "cam0", "data")
        imu_dir = os.path.join(euroc_dir, "mav0", "imu0")
        las_dir = os.path.join(euroc_dir, "mav0", "laser0")
        os.makedirs(cam_dir, exist_ok=True)
        os.makedirs(imu_dir, exist_ok=True)
        os.makedirs(las_dir, exist_ok=True)
        cam_csv = open(os.path.join(euroc_dir, "mav0", "cam0", "data.csv"), "w", encoding="utf-8")
        cam_csv.write("#timestamp [ns],filename\n")
        imu_csv = open(os.path.join(imu_dir, "data.csv"), "w", encoding="utf-8")
        imu_csv.write("#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n")
        laser_csv = open(os.path.join(las_dir, "data.csv"), "w", encoding="utf-8")
        laser_csv.write("#timestamp [ns],distance_mm,quality,source\n")

    min_cam_dt_ns = int(1e9 / cam_rate_hz) if cam_rate_hz > 0 else 0
    first_ts_ns = None
    base_ns = int(epoch_base_sec) * 1_000_000_000

    def shift_ts(raw_ns: int) -> int:
        nonlocal first_ts_ns
        if first_ts_ns is None:
            first_ts_ns = raw_ns
        # Keep monotonic delta intact while giving ROS1 a realistic non-zero epoch timestamp
        return base_ns + (raw_ns - first_ts_ns)

    last_kept_cam_ns = -1
    img_in = img_out = imu_out = laser_out = 0
    imu_seq = 0

    try:
        with open(pvio_path, "rb") as fp:
            while True:
                hdr = read_exact(fp, PKT_HEADER.size)
                if not hdr:
                    break
                magic, pkt_type, ts_ns, payload_len = PKT_HEADER.unpack(hdr)
                if magic != b"PVIO":
                    raise ValueError(f"Bad packet magic: {magic!r}")
                payload = read_exact(fp, payload_len)
                if len(payload) != payload_len:
                    break

                if pkt_type == PKT_META:
                    meta = json.loads(payload.decode("utf-8"))
                    print(f"[convert] META: {meta}")
                elif pkt_type == PKT_IMU:
                    n = len(payload) // IMU_SAMPLE.size
                    for i in range(n):
                        s_ts, hw_ts, ax, ay, az, gx, gy, gz = IMU_SAMPLE.unpack_from(payload, i * IMU_SAMPLE.size)
                        t = shift_ts(s_ts)
                        if bag is not None:
                            msg = serialize_sensor_imu(imu_seq, t, "imu0", gx, gy, gz, ax, ay, az)
                            bag.write(imu_conn, t, msg)
                        if imu_csv is not None:
                            imu_csv.write(f"{t},{gx:.6f},{gy:.6f},{gz:.6f},{ax:.6f},{ay:.6f},{az:.6f}\n")
                        imu_seq += 1
                        imu_out += 1
                elif pkt_type in (PKT_IMG, PKT_IMG_JPEG):
                    img_in += 1
                    t = shift_ts(ts_ns)
                    if min_cam_dt_ns > 0 and last_kept_cam_ns >= 0 and (t - last_kept_cam_ns) < min_cam_dt_ns:
                        continue
                    last_kept_cam_ns = t
                    w, h, seq, exp_us, gain = IMG_HEADER.unpack_from(payload, 0)
                    if pkt_type == PKT_IMG:
                        mono_bytes = payload[IMG_HEADER.size:]
                        if len(mono_bytes) != w * h:
                            continue
                        frame = np.frombuffer(mono_bytes, dtype=np.uint8).reshape((h, w))
                    else:
                        jbuf = np.frombuffer(payload, dtype=np.uint8, offset=IMG_HEADER.size)
                        frame = cv2.imdecode(jbuf, cv2.IMREAD_GRAYSCALE)
                        if frame is None:
                            continue
                        h, w = frame.shape
                        mono_bytes = frame.tobytes()

                    if bag is not None:
                        msg = serialize_sensor_image(img_out, t, "cam0", w, h, mono_bytes)
                        bag.write(cam_conn, t, msg)
                    if cam_csv is not None:
                        fname = f"{t}.png"
                        cv2.imwrite(os.path.join(cam_dir, fname), frame)
                        cam_csv.write(f"{t},{fname}\n")
                    img_out += 1
                elif pkt_type == PKT_LASER:
                    if len(payload) >= LASER_SAMPLE.size:
                        l_ts, dist_mm, l_seq, l_src, l_flags, l_sq = LASER_SAMPLE.unpack_from(payload, 0)
                        t = shift_ts(l_ts)
                        if laser_csv is not None:
                            laser_csv.write(f"{t},{dist_mm},{l_sq},{l_src}\n")
                        laser_out += 1
    finally:
        if bag is not None:
            bag.close()
        if cam_csv is not None:
            cam_csv.close()
        if imu_csv is not None:
            imu_csv.close()
        if laser_csv is not None:
            laser_csv.close()

    print(
        f"[convert] Done: imgs={img_out}/{img_in} imu={imu_out} laser={laser_out}"
        + (f" -> bag={bag_path} ({os.path.getsize(bag_path)/1e6:.2f} MB)" if bag_path else "")
        + (f" -> euroc={euroc_dir}" if euroc_dir else "")
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="Convert PineCam .pvio to ROS1 .bag (Kalibr/OpenVINS) and/or EuRoC")
    ap.add_argument("pvio", help="Input .pvio file")
    ap.add_argument("--bag", default="", help="Output ROS1 .bag path (e.g. cam_imu_calib.bag)")
    ap.add_argument("--euroc", default="", help="Optional output EuRoC directory (creates mav0/cam0, imu0, laser0)")
    ap.add_argument("--cam-rate", type=float, default=0.0, help="Optional camera decimation rate Hz (e.g. 4 for Kalibr cam-only calib)")
    args = ap.parse_args()

    if not args.bag and not args.euroc:
        base = os.path.splitext(args.pvio)[0]
        args.bag = base + ".bag"

    convert_pvio(args.pvio, bag_path=args.bag, euroc_dir=args.euroc, cam_rate_hz=args.cam_rate)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
