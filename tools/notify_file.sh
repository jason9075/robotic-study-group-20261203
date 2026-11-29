#!/usr/bin/env bash
# Upload a file (e.g. a demo video) with an optional message to the Discord webhook in .env.
# Videos larger than ~9 MB are re-encoded (H.264, scaled down) to fit Discord's webhook upload limit.
# Usage: tools/notify_file.sh <file> ["message"]   — never fails the caller.
set -u
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[[ -f "$root/.env" ]] && set -a && source "$root/.env" && set +a
[[ -z "${DISCORD_WEBHOOK_URL:-}" ]] && { echo "notify_file: no DISCORD_WEBHOOK_URL" >&2; exit 0; }
file="${1:?file}"; msg="${2:-}"
limit=$((9 * 1024 * 1024))
send="$file"
if [[ $(stat -c %s "$file") -gt $limit && "$file" =~ \.(mp4|mkv|webm|mov)$ ]]; then
  dur=$(ffprobe -v error -show_entries format=duration -of csv=p=0 "$file" | cut -d. -f1); dur=${dur:-30}; ((dur < 1)) && dur=1
  kbps=$(( 8 * 8 * 1024 / dur ))   # ~8 MB total budget
  send="$(mktemp --suffix=.mp4)"
  ffmpeg -loglevel error -y -i "$file" -vf "scale='min(1280,iw)':-2" -c:v libx264 -preset veryfast \
    -b:v "${kbps}k" -maxrate "${kbps}k" -bufsize "$((2*kbps))k" -an "$send"
fi
payload=$(python3 -c 'import json,sys; print(json.dumps({"content": sys.argv[1][:1900]}))' "$msg")
curl -sS -m 120 --form-string "payload_json=$payload" -F "file=@$send" "$DISCORD_WEBHOOK_URL" >/dev/null || echo "notify_file: upload failed" >&2
[[ "$send" != "$file" ]] && rm -f "$send"
exit 0
