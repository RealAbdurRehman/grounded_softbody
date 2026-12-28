#!/bin/bash
set -e

cd "$(dirname "$0")"

case "$1" in
macos)
	options="platform=macos arch=arm64 compiledb=yes"
	;;
web)
	source "${EMSDK:-$HOME/Developing/emsdk}/emsdk_env.sh"
	options="platform=web threads=no"
	;;
*)
	echo "usage: build.sh macos|web" >&2
	exit 1
	;;
esac

scons $options target=template_debug
scons $options target=template_release
