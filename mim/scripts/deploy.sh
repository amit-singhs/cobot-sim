#!/usr/bin/env bash
# ─────────────────────────────────────────────────────────────────────────────
# Deploy the cobot-sim mim to a running mimOE instance through the MCM API.
#
# Usage (from the repository root):
#   npm run mim:build                      # build + package -> mim/deploy/*.tar
#   npm run mim:deploy                     # upload image + start the mim
#   npm run mim:deploy -- --redeploy       # remove the old mim/image first
#
# Environment (optional):
#   MIMOE_URL        mimOE base URL                    (default http://localhost:8083)
#   MCM_API_KEY      MCM API key from mimOE Studio      (also read from ~/.mimoe/mimoe-api-key.env)
#   ROBOT_NAME       display name of this robot         (default from config/start.json)
#   ROBOT_COLOR      accent colour preset or hex        (default from config/start.json)
#   ROBOT_BODY_COLOR body colour preset or hex          (default from config/start.json)
# ─────────────────────────────────────────────────────────────────────────────
set -euo pipefail

MIM_DIR="$(cd "$(dirname "$0")/.." && pwd)"
MIM_NAME="cobot-sim"
MIM_IMAGE="${MIM_NAME}-v1"

for f in "$HOME/.mimoe/mimoe-api-key.env" "$MIM_DIR/../.mimoe/mimoe-api-key.env"; do
  if [ -f "$f" ]; then set -a; . "$f"; set +a; fi
done

MIMOE_URL="${MIMOE_URL:-http://localhost:8083}"
MCM_KEY="${MCM_API_KEY:-}"
AUTH=()
if [ -n "$MCM_KEY" ]; then AUTH=(-H "Authorization: Bearer $MCM_KEY"); fi

REDEPLOY=false
for arg in "$@"; do
  case "$arg" in
    --redeploy) REDEPLOY=true ;;
    *) echo "Unknown argument: $arg"; exit 1 ;;
  esac
done

echo "=== deploying $MIM_NAME to $MIMOE_URL ==="

if ! curl -sf "$MIMOE_URL/mcm/v1/mims" ${AUTH[@]+"${AUTH[@]}"} > /dev/null; then
  echo "ERROR: mimOE MCM API not reachable at $MIMOE_URL/mcm/v1 (is mimOE running? is MCM_API_KEY set?)"
  exit 1
fi

TAR=$(ls "$MIM_DIR"/deploy/*.tar 2>/dev/null | head -1 || true)
if [ -z "$TAR" ]; then
  echo "ERROR: no image found in mim/deploy/. Run: npm run mim:build"
  exit 1
fi
echo "image: $(basename "$TAR")"

if [ "$REDEPLOY" = true ]; then
  echo "[0/3] removing previous mim and image"
  curl -s -X DELETE "$MIMOE_URL/mcm/v1/mims/$MIM_NAME" ${AUTH[@]+"${AUTH[@]}"} > /dev/null || true
  curl -s -X DELETE "$MIMOE_URL/mcm/v1/mims/api-$MIM_NAME" ${AUTH[@]+"${AUTH[@]}"} > /dev/null || true
  sleep 1
  curl -s -X DELETE "$MIMOE_URL/mcm/v1/images/$MIM_IMAGE" ${AUTH[@]+"${AUTH[@]}"} > /dev/null || true
fi

echo "[1/3] uploading image"
curl -sf -X POST "$MIMOE_URL/mcm/v1/images" ${AUTH[@]+"${AUTH[@]}"} -F "image=@$TAR"
echo

echo "[2/3] starting mim"
BODY=$(node -e '
  const cfg = require(process.argv[1]);
  const env = Object.assign({}, cfg.env);
  if (process.env.ROBOT_NAME) env.ROBOT_NAME = process.env.ROBOT_NAME;
  if (process.env.ROBOT_COLOR) env.ROBOT_COLOR = process.env.ROBOT_COLOR;
  if (process.env.ROBOT_BODY_COLOR) env.ROBOT_BODY_COLOR = process.env.ROBOT_BODY_COLOR;
  process.stdout.write(JSON.stringify({ name: cfg.name, image: cfg.image, env }));
' "$MIM_DIR/config/start.json")
curl -sf -X POST "$MIMOE_URL/mcm/v1/mims" ${AUTH[@]+"${AUTH[@]}"} -H 'Content-Type: application/json' -d "$BODY"
echo

echo "[3/3] waiting for the mim to answer"
for i in $(seq 1 30); do
  if curl -sf "$MIMOE_URL/api/$MIM_NAME/v1/healthcheck" > /dev/null 2>&1; then
    echo
    echo "cobot-sim is running on mimOE."
    echo "  MCP endpoint : $MIMOE_URL/api/$MIM_NAME/v1/mcp"
    echo "  State        : $MIMOE_URL/api/$MIM_NAME/v1/state"
    echo "  3D viewer    : npm run viewer:mimoe   (then open http://localhost:8090)"
    exit 0
  fi
  sleep 1
done
echo "WARNING: mim did not answer on $MIMOE_URL/api/$MIM_NAME/v1/healthcheck within 30 s. Check the mimOE logs."
exit 1
