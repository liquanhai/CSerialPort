#!/usr/bin/env bash
# =============================================================================
# 使用虚拟串口对（pty）运行实机回环测试
#
# 依赖: python3（用于创建 pty 桥接）、已构建的 test_loopback
# 用法: scripts/run_pty_loopback.sh [build-dir]
#
# 说明: CI 的 Linux job 使用本脚本；本地 Linux/macOS 也可直接运行。
#       pty 不实现 TIOCMGET，因此 modemStatus 相关检查会被标记为 SKIP，
#       其余读写、异步回调、统计等能力都会被真实执行。
# =============================================================================
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
BUILD_DIR="${1:-${PROJECT_DIR}/build}"

if [[ ! -x "${BUILD_DIR}/bin/tests/test_loopback" ]]; then
    echo "错误: 未找到 ${BUILD_DIR}/bin/tests/test_loopback" >&2
    echo "请先构建: cmake -S . -B build -DCSERIALPORT_BUILD_TESTS=ON && cmake --build build" >&2
    exit 1
fi

TMP_DIR="$(mktemp -d)"
BRIDGE_PID=""
cleanup() {
    if [[ -n "${BRIDGE_PID}" ]] && kill -0 "${BRIDGE_PID}" 2>/dev/null; then
        kill "${BRIDGE_PID}" 2>/dev/null || true
        wait "${BRIDGE_PID}" 2>/dev/null || true
    fi
    rm -rf "${TMP_DIR}"
}
trap cleanup EXIT

cat > "${TMP_DIR}/bridge.py" <<'PY'
"""把两个 pty 的主端对接，形成一条虚拟串口“零调制解调器”线缆。"""
import os
import pty
import select
import sys
import tty

master1, slave1 = pty.openpty()
master2, slave2 = pty.openpty()
for fd in (slave1, slave2):
    tty.setraw(fd)

with open(sys.argv[1], "w", encoding="utf-8") as handle:
    handle.write(os.ttyname(slave1) + "\n" + os.ttyname(slave2) + "\n")

while True:
    readable, _, _ = select.select([master1, master2], [], [])
    for fd in readable:
        try:
            data = os.read(fd, 4096)
        except OSError:
            continue
        if not data:
            continue
        try:
            os.write(master2 if fd == master1 else master1, data)
        except OSError:
            pass
PY

python3 "${TMP_DIR}/bridge.py" "${TMP_DIR}/names.txt" &
BRIDGE_PID=$!

for _ in $(seq 1 50); do
    if [[ -s "${TMP_DIR}/names.txt" ]]; then
        break
    fi
    sleep 0.1
done

PORT_A="$(sed -n 1p "${TMP_DIR}/names.txt")"
PORT_B="$(sed -n 2p "${TMP_DIR}/names.txt")"

if [[ -z "${PORT_A}" || -z "${PORT_B}" ]]; then
    echo "错误: 无法创建虚拟串口对" >&2
    exit 1
fi

echo "虚拟串口对: ${PORT_A} <-> ${PORT_B}"
"${BUILD_DIR}/bin/tests/test_loopback" "${PORT_A}" "${PORT_B}"