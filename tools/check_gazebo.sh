#!/usr/bin/env bash
# Writes a scenario as a Gazebo world, starts the server without a window and waits for one picture of a camera.
# Fails when a plugin, a file or a model is missing or no picture comes.   bash tools/check_gazebo.sh fleet
set -eo pipefail
export GZ_PARTITION="oceantwin_check_$$"
folder=$(mktemp -d)
world=$(python3 -m oceantwin_core.cli gazebo "${1:-fleet}" -o "$folder" | tail -1)
gz sim -s -r --headless-rendering -v 3 "$world" > "$folder/log.txt" 2>&1 &
server=$!
trap 'kill -9 $server 2>/dev/null || true' EXIT
camera=""
for _ in $(seq 60); do
    kill -0 $server 2>/dev/null || break
    camera=$(timeout 10 gz topic -l 2>/dev/null | grep -m1 -E "(chase|camera|image)$" || true)
    [ -n "$camera" ] && break
    sleep 1
done
picture=""
if [ -n "$camera" ]; then
    picture=$(timeout 120 gz topic -e -n 1 -t "$camera" 2>/dev/null | grep -a -m2 -E "^(width|height):" | tr '\n' ' ' || true)
fi
sed 's/\x1b\[[0-9;]*m//g' "$folder/log.txt" > "$folder/plain.txt"
if [ -z "$picture" ] || grep -E "\[Err\]|Failed to load|not find" "$folder/plain.txt"; then
    tail -40 "$folder/plain.txt" >&2
    echo "Gazebo did not work with $world" >&2
    exit 1
fi
echo "Gazebo loaded $world and sent a picture on $camera: $picture"
rm -r "$folder"
