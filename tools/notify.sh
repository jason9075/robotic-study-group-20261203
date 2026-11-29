#!/usr/bin/env bash
# Post a progress line to the Discord webhook in .env (DISCORD_WEBHOOK_URL).
# Usage: tools/notify.sh "message"   — never fails the caller.
set -u
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[[ -f "$root/.env" ]] && set -a && source "$root/.env" && set +a
[[ -z "${DISCORD_WEBHOOK_URL:-}" ]] && { echo "notify: no DISCORD_WEBHOOK_URL" >&2; exit 0; }
msg="${1:-}"
payload=$(python3 -c 'import json,sys; print(json.dumps({"content": sys.argv[1][:1900]}))' "$msg")
curl -sS -m 10 -H 'Content-Type: application/json' -d "$payload" "$DISCORD_WEBHOOK_URL" >/dev/null || true
