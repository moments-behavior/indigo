#!/bin/bash
# macOS counterpart of start_offline_robots.sh: three simulated UR10e controllers (URSim e-Series) under Colima,
# one loopback address per robot, as src/robot_base.cpp expects on macOS:
#   bumblebee 127.0.0.1   optimus 127.0.0.2   grimlock 127.0.0.3
#   ./start_offline_robots_macos.sh          start (or restart) all three, powered on with brakes released
#   ./start_offline_robots_macos.sh stop     stop them and their helpers (Colima keeps running: `colima stop`)
# Needs: brew install colima docker; Rosetta; the aliases (once per boot):
#   sudo ifconfig lo0 alias 127.0.0.2 && sudo ifconfig lo0 alias 127.0.0.3
# Colima forwards container ports to 127.0.0.1 only, so robot i's ports are published on 127.0.0.1 shifted by 10*i
# and forwarded from its own address on this Mac (tools/ursim_macos/tcp_forward.py). Per robot, also on its address:
# the RTDE port 30004 through rtde_filter_proxy.py (drops the text message the simulator sends after the handshake,
# which ur_rtde mistakes for the version reply), and a stand-in Robotiq gripper on 63352 (the simulator has none).
# The helpers come from digitwin-moments' tools/ursim.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
T="$HERE/tools/ursim_macos"
STATE="$HOME/.indigo_ursim"
mkdir -p "$STATE" "$HOME/indigo_data/programs"

# The robots' installation, with the Robotiq gripper's 245 mm tool offset
# (README). Without it URSim makes its own with no offset, and every target is
# then the flange's position, 245 mm too low for the fingers.
INSTALL="$HOME/indigo_data/programs/default.installation"
if [ ! -f "$INSTALL" ]; then
  cp "$HERE/programs/default.installation" "$INSTALL"
elif ! gzip -dc "$INSTALL" | grep -q 'name="TCP" offset="0.0, 0.0, 0.245'; then
  echo "warning: $INSTALL has no 245 mm gripper TCP; copy $HERE/programs/default.installation over it" >&2
fi
NAMES=(bumblebee optimus grimlock)
TAG="${TAG:-latest}"

stop_all() {
  for name in "${NAMES[@]}"; do
    docker rm -f "ursim_$name" >/dev/null 2>&1 || true
    for f in "$STATE/$name".*.pid; do
      if [ -f "$f" ]; then kill "$(cat "$f")" 2>/dev/null || true; rm -f "$f"; fi
    done
  done
}

helper() {   # helper <name> <what> <script> <args...>: a background helper with its pid and log in $STATE
  local name=$1 what=$2 script=$3; shift 3
  nohup python3 "$T/$script" "$@" >"$STATE/$name.$what.log" 2>&1 &
  echo $! >"$STATE/$name.$what.pid"
}

if [ "${1:-}" = stop ]; then stop_all; echo "stopped"; exit 0; fi

for i in 1 2; do
  if ! ifconfig lo0 | grep -q "inet 127.0.0.$((i + 1)) "; then
    echo "127.0.0.$((i + 1)) is missing: sudo ifconfig lo0 alias 127.0.0.2 && sudo ifconfig lo0 alias 127.0.0.3" >&2
    exit 1
  fi
done
if ! colima status >/dev/null 2>&1; then
  # Rosetta is required: under Colima's default QEMU emulation the controller exits at start.
  colima start --vm-type vz --vz-rosetta --cpu 10 --memory 24 --disk 40
fi
stop_all

for i in 0 1 2; do
  name=${NAMES[$i]}; ip="127.0.0.$((i + 1))"; s=$((10 * i))
  docker run -d --name "ursim_$name" --platform linux/amd64 -e ROBOT_MODEL=UR10 \
    -v "$HOME/indigo_data/programs:/ursim/programs" \
    -p "127.0.0.1:$((6080 + s)):6080" -p "127.0.0.1:$((29999 + s)):29999" \
    -p "127.0.0.1:$((30001 + s))-$((30003 + s)):30001-30003" -p "127.0.0.1:$((31004 + s)):30004" \
    "universalrobots/ursim_e-series:$TAG" >/dev/null
  if [ "$i" -gt 0 ]; then
    fw=()
    for p in 6080 29999 30001 30002 30003; do fw+=("$ip:$p=127.0.0.1:$((p + s))"); done
    helper "$name" forward tcp_forward.py "${fw[@]}"
  fi
  helper "$name" filter rtde_filter_proxy.py "$ip" 30004 127.0.0.1 $((31004 + s))
  helper "$name" gripper robotiq_sim.py "$ip" 63352
done

# power on and release the brakes, all three at once
power=()
for i in 0 1 2; do
  ( python3 "$T/dash.py" "127.0.0.$((i + 1)):29999" PolyScopeVersion "wait:POWER_OFF" "power on" "wait:IDLE" \
      "brake release" "wait:RUNNING" >"$STATE/${NAMES[$i]}.power.log" 2>&1
    echo "${NAMES[$i]} (127.0.0.$((i + 1))): $(tail -1 "$STATE/${NAMES[$i]}.power.log")" ) &
  power+=($!)
done
wait "${power[@]}" # not a bare wait: that would wait for the helpers, which never exit
for i in 0 1 2; do echo "pendant ${NAMES[$i]}: http://127.0.0.$((i + 1)):6080/vnc.html"; done
