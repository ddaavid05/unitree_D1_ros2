#!/usr/bin/env bash
set -euo pipefail

PID_A=/tmp/bridge_s0_to_s4.pid
PID_B=/tmp/bridge_s4_to_s0.pid

echo "[1/3] Stop bridge..."
[ -f "$PID_A" ] && sudo kill "$(cat "$PID_A")" 2>/dev/null || true
[ -f "$PID_B" ] && sudo kill "$(cat "$PID_B")" 2>/dev/null || true

sudo pkill -f "cat /dev/ttyS0" 2>/dev/null || true
sudo pkill -f "cat /dev/ttyS4" 2>/dev/null || true

sudo rm -f "$PID_A" "$PID_B"

pkill -f "cat /dev/ttyS0" 2>/dev/null || true
pkill -f "cat /dev/ttyS4" 2>/dev/null || true

echo "[2/3] Restore services..."
sudo systemctl start serial-getty@ttyS0.service || true
sudo systemctl restart marm_controller.service || true


echo "[3/3] Status:"
systemctl is-active serial-getty@ttyS0.service || true
systemctl is-active marm_controller.service || true