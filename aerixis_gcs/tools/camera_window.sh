#!/bin/bash
# Moved to backend/camera_window.sh (2026-12-24), so that the installed packages have it too. This keeps the old command working.
exec bash "$(dirname -- "$(readlink -f -- "$0")")/../backend/camera_window.sh" "$@"
