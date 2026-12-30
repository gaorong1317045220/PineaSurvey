#!/usr/bin/env python3
"""
Fast 16-core Windows -> PineCam (AX630C aarch64 Ubuntu 22.04) cross-compiler for
standalone zero-ROS OpenVINS (pinecam_vio_node) using portable Zig C++ (LLVM).
No WSL2, no Docker, no board RAM OOM!
"""

import concurrent.futures
import glob
import os
import re
import shutil
import subprocess
import sys
import tarfile
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
SCRATCH_ROOT = os.path.abspath(os.environ.get("PINEA_TOOLCHAIN", os.path.join(ROOT_DIR, "toolchain")))
SYSROOT_TAR = os.path.join(SCRATCH_ROOT, "pinecam_sysroot", "sysroot.tar.gz")
SYSROOT_DIR = os.path.join(SCRATCH_ROOT, "pinecam_sysroot", "root")
OBJ_DIR = os.path.join(SCRATCH_ROOT, "pinecam_ov_obj")
OUT_DIR = os.path.join(SCRIPT_DIR, "bin_arm64")


def find_zig() -> str:
    if shutil.which("zig"): return shutil.which("zig")
    for sub in ("zig_py", "zig"):
        hits = glob.glob(os.path.join(SCRATCH_ROOT, sub, "**", "zig.exe"), recursive=True)
        if hits:
            return hits[0]
    raise RuntimeError("zig.exe not found under scratch/zig_py or scratch/zig")


def extract_sysroot():
    # Use an existing, trusted sysroot. Never unpack or delete a user's directories.
    if not os.path.isdir(os.path.join(SYSROOT_DIR, "usr", "include", "eigen3")):
        raise RuntimeError("Prepare pinecam_sysroot/root inside PINEA_TOOLCHAIN first.")


def collect_sources():
    ov_src = os.path.join(ROOT_DIR, "openvins", "open_vins_src")
    srcs = []

    # ov_core
    for p in glob.glob(os.path.join(ov_src, "ov_core", "src", "**", "*.cpp"), recursive=True):
        bn = os.path.basename(p)
        if bn in ("test_profile.cpp", "test_webcam.cpp", "test_tracking.cpp", "TrackDescriptor.cpp"):
            continue
        srcs.append(p)
    srcs.append(os.path.join(SCRIPT_DIR, "opencv_shims", "track_descriptor_stub.cpp"))

    # ov_init
    for p in glob.glob(os.path.join(ov_src, "ov_init", "src", "**", "*.cpp"), recursive=True):
        bn = os.path.basename(p)
        if bn in ("test_dynamic_init.cpp", "test_dynamic_mle.cpp", "test_simulation.cpp", "Simulator.cpp"):
            continue
        srcs.append(p)

    # ov_msckf
    msckf_rel = [
        "src/dummy.cpp",
        "src/sim/Simulator.cpp",
        "src/state/State.cpp",
        "src/state/StateHelper.cpp",
        "src/state/Propagator.cpp",
        "src/core/VioManager.cpp",
        "src/core/VioManagerHelper.cpp",
        "src/update/UpdaterHelper.cpp",
        "src/update/UpdaterMSCKF.cpp",
        "src/update/UpdaterSLAM.cpp",
        "src/update/UpdaterZeroVelocity.cpp",
        "src/update/UpdaterLaser.cpp",
    ]
    for r in msckf_rel:
        srcs.append(os.path.join(ov_src, "ov_msckf", *r.split("/")))

    # Our standalone runner
    srcs.append(os.path.join(SCRIPT_DIR, "pinecam_vio_node.cpp"))
    return srcs


def main():
    t0 = time.time()
    zig = find_zig()
    extract_sysroot()
    os.makedirs(OBJ_DIR, exist_ok=True)
    os.makedirs(OUT_DIR, exist_ok=True)

    ov_src = os.path.join(ROOT_DIR, "openvins", "open_vins_src")
    inc_dirs = [
        os.path.join(SCRIPT_DIR, "opencv_shims"),
        os.path.join(ov_src, "ov_core", "src"),
        os.path.join(ov_src, "ov_init", "src"),
        os.path.join(ov_src, "ov_msckf", "src"),
        os.path.join(SYSROOT_DIR, "usr", "include", "c++", "11"),
        os.path.join(SYSROOT_DIR, "usr", "include", "aarch64-linux-gnu", "c++", "11"),
        os.path.join(SYSROOT_DIR, "usr", "include", "eigen3"),
        os.path.join(SYSROOT_DIR, "usr", "include", "opencv4"),
        os.path.join(SYSROOT_DIR, "usr", "include"),
    ]
    common_flags = [
        zig, "c++",
        "-target", "aarch64-linux-gnu.2.35",
        "-mcpu=cortex_a53",
        "-O3", "-DNDEBUG",
        "-std=c++14",
        "-nostdinc++",
        "-D_GLIBCXX_USE_CXX11_ABI=1",
        "-DROS_AVAILABLE=0",
        "-DENABLE_ARUCO_TAGS=0",
        "-include", os.path.join(SCRIPT_DIR, "opencv_shims", "opencv2", "features2d.hpp"),
        "-include", os.path.join(SCRIPT_DIR, "opencv_shims", "opencv2", "calib3d.hpp"),
        "-Wno-deprecated-declarations",
        "-Wno-unused-variable",
        "-Wno-sign-compare",
    ]
    for d in inc_dirs:
        common_flags.extend(["-I", d])

    srcs = collect_sources()
    print(f"[build] Cross-compiling {len(srcs)} C++ files for AX630C (aarch64-linux-gnu.2.35, cortex_a53)...")

    def compile_one(src_path: str) -> str:
        rel = re.sub(r"[^a-zA-Z0-9_.-]+", "_", os.path.relpath(src_path, ROOT_DIR))
        obj = os.path.join(OBJ_DIR, rel + ".o")
        if os.path.exists(obj) and os.path.getmtime(obj) >= os.path.getmtime(src_path):
            return obj
        cmd = common_flags + ["-c", src_path, "-o", obj]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            raise RuntimeError(f"Failed compiling {src_path}:\n{r.stderr}")
        return obj

    objs = []
    done = 0
    workers = max(2, min(10, os.cpu_count() or 4))
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as ex:
        futs = {ex.submit(compile_one, s): s for s in srcs}
        for fut in concurrent.futures.as_completed(futs):
            objs.append(fut.result())
            done += 1
            if done % 10 == 0 or done == len(srcs):
                print(f"  compiled {done}/{len(srcs)} ({time.time()-t0:.1f}s)", flush=True)

    # Link executable directly against PineCam's exact .so libs
    out_bin = os.path.join(OUT_DIR, "pinecam_vio_node")
    lib_dir_usr = os.path.join(SYSROOT_DIR, "usr", "lib")
    lib_dir_arch = os.path.join(SYSROOT_DIR, "usr", "lib", "aarch64-linux-gnu")

    # Link strictly against MaixCAM2's preinstalled OpenCV 4.11 modules
    cv_libs = [
        "opencv_core", "opencv_imgproc", "opencv_imgcodecs", "opencv_video",
    ]
    link_cmd = [
        zig, "c++",
        "-target", "aarch64-linux-gnu.2.35",
        "-mcpu=cortex_a53",
        "-O3", "-s",
        "-nostdlib++",
        "-L", lib_dir_usr,
        "-L", lib_dir_arch,
        "-Wl,--allow-shlib-undefined",
        "-Wl,--as-needed",
    ] + objs + [
        "-l" + x for x in cv_libs
    ] + [
        "-lceres", "-lglog",
        "-lboost_filesystem", "-lboost_system", "-lboost_thread", "-lboost_date_time",
        os.path.join(lib_dir_arch, "libstdc++.so.6"),
        os.path.join(lib_dir_arch, "libgcc_s.so.1"),
        "-lpthread", "-lm", "-ldl",
        "-o", out_bin,
    ]
    print(f"[link] Linking {out_bin} ...")
    r = subprocess.run(link_cmd, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"Link failed:\n{r.stderr}")
    sz_mb = os.path.getsize(out_bin) / (1024 * 1024)
    print(f"[DONE] Built ARM64 binary: {out_bin} ({sz_mb:.2f} MB) in {time.time()-t0:.1f}s")


if __name__ == "__main__":
    main()
