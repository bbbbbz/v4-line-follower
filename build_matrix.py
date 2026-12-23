# -*- coding: utf-8 -*-
"""编译 8 种配置: L/R(非镜像/镜像) x 1..4(九宫格走法)。

只临时改 Hardware/RoutePlan.h 的 RP_MIRROR_DEFAULT / RP_G9_VARIANT,
编译产物复制到 firmware/<代号>.hex, 结束后无条件恢复原文件。
"""
import hashlib
import os
import re
import shutil
import subprocess
import sys

ROOT = os.path.dirname(os.path.abspath(__file__))
HDR = os.path.join(ROOT, "Hardware", "RoutePlan.h")
PROJ = os.path.join(ROOT, "Project.uvprojx")
HEX = os.path.join(ROOT, "Objects", "Project.hex")
LOG = os.path.join(ROOT, "Docs", "build_history", "build_matrix.log")
LOG_NAME = "build_matrix.log"
LOG_TMP = os.path.join(ROOT, LOG_NAME)
FW = os.path.join(ROOT, "firmware")
UV4 = os.environ.get("UV4", r"D:\MDK-ARM\UV4\UV4.exe")

ORIG = open(HDR, "rb").read()
if b"RP_G9_VARIANT" not in ORIG or b"RP_MIRROR_DEFAULT" not in ORIG:
    raise SystemExit("RoutePlan.h 缺少 RP_G9_VARIANT / RP_MIRROR_DEFAULT 宏")


def patch(data, variant, mirror):
    data = re.sub(rb"(#define[ \t]+RP_G9_VARIANT[ \t]+)\d+U",
                  lambda m: m.group(1) + str(variant).encode() + b"U", data)
    data = re.sub(rb"(#define[ \t]+RP_MIRROR_DEFAULT[ \t]+)\d+U",
                  lambda m: m.group(1) + str(mirror).encode() + b"U", data)
    return data


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    os.makedirs(FW, exist_ok=True)
    results = []
    try:
        for mirror, prefix in ((0, "L"), (1, "R")):
            for variant in (1, 2, 3, 4):
                open(HDR, "wb").write(patch(ORIG, variant, mirror))
                if os.path.exists(HEX):
                    os.remove(HEX)
                rc = subprocess.call([UV4, "-r", "-j0", PROJ, "-o", LOG_NAME],
                                     cwd=ROOT)
                if not os.path.exists(HEX):
                    raise RuntimeError("编译失败 %s%d rc=%d" % (prefix, variant, rc))
                log = open(LOG_TMP, "r", encoding="utf-8", errors="ignore").read()
                shutil.copyfile(LOG_TMP, LOG)
                if "0 Error(s)" not in log:
                    raise RuntimeError("编译报错 %s%d" % (prefix, variant))
                dst = os.path.join(FW, "%s%d.hex" % (prefix, variant))
                shutil.copy(HEX, dst)
                digest = sha256(dst)
                size = os.path.getsize(dst)
                results.append((prefix + str(variant), size, digest))
                print("OK  %s%d.hex  mirror=%d variant=%d  %d bytes  %s"
                      % (prefix, variant, mirror, variant, size, digest[:16]))
    finally:
        open(HDR, "wb").write(ORIG)
        print("RoutePlan.h restored")

    print("DONE %d firmwares" % len(results))
    return 0 if len(results) == 8 else 1


if __name__ == "__main__":
    sys.exit(main())
