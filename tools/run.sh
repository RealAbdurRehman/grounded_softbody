#!/bin/bash
cd "$(dirname "$0")/.."

godot="${GODOT:-/Applications/Godot.app/Contents/MacOS/Godot}"
seconds="${1:-60}"
shift

exec timeout -k 5 "$seconds" nice "$godot" --path . "$@"