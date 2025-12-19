#!/usr/bin/env bash
set -euo pipefail

PID_A=/tmp/bridge_s0_to_s4.pid
PID_B=/tmp/bridge_s4_to_s0.pid

echo "[1/5] Stop services (temporary)..."
sudo systemctl stop marm_controller.service || true
sudo systemctl stop serial-getty@ttyS0.service || true
sudo systemctl stop serial-getty@ttyS4.service || true

echo "[2/5] Kill stale bridge..."
[ -f "$PID_A" ] && sudo kill "$(cat "$PID_A")" 2>/dev/null || true
[ -f "$PID_B" ] && sudo kill "$(cat "$PID_B")" 2>/dev/null || true
sudo pkill -f "cat /dev/ttyS0" 2>/dev/null || true
sudo pkill -f "cat /dev/ttyS4" 2>/dev/null || true
sudo rm -f "$PID_A" "$PID_B"

echo "[3/5] Configure UARTs..."
# fontos: a két tty ugyanarra a sebességre legyen állítva
sudo stty -F /dev/ttyS0 115200 raw -echo -ixon -ixoff -crtscts
sudo stty -F /dev/ttyS4 115200 raw -echo -ixon -ixoff -crtscts

echo "[4/5] Start bridge processes..."
# S0 -> S4
sudo nohup sh -lc "exec cat /dev/ttyS0 > /dev/ttyS4" \
  >/tmp/bridge_s0_to_s4.log 2>&1 </dev/null & echo $! | sudo tee "$PID_A" >/dev/null
# S4 -> S0
sudo nohup sh -lc "exec cat /dev/ttyS4 > /dev/ttyS0" \
  >/tmp/bridge_s4_to_s0.log 2>&1 </dev/null & echo $! | sudo tee "$PID_B" >/dev/null

echo "[5/5] Done."
echo "Bridge running: ttyS0 <-> ttyS4 @115200"