#!/usr/bin/env bash
# Pre-commit guard: refuse commits that would add Wi-Fi credentials.
# Install: ln -sf ../../scripts/check_no_secrets.sh .git/hooks/pre-commit
set -euo pipefail
status=0
if git diff --cached --name-only | grep -qx 'config/sdkconfig.secrets'; then
    echo "check_no_secrets: config/sdkconfig.secrets must never be committed" >&2
    status=1
fi
if git diff --cached -U0 | grep -E '^\+CONFIG_WIFI_(PASSWORD|SSID)="[^"]+' >/dev/null; then
    echo "check_no_secrets: staged change sets a non-empty CONFIG_WIFI_SSID/PASSWORD; keep them in config/sdkconfig.secrets" >&2
    status=1
fi
exit $status
