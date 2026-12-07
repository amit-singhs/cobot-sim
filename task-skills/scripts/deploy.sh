#!/usr/bin/env bash
# ─────────────────────────────────────────────────────────────────────────────
# Deploy the task-skills mim to a running mimOE instance through the MCM API.
#
# Usage (from the repository root):
#   npm run mim:build                      # build + package -> mim/deploy/*.tar
#   npm run mim:deploy                     # upload image + start the mim
#   npm run mim:deploy -- --redeploy       # remove the old mim/image first
#
# Environment (optional):
#   MIMOE_URL        mimOE base URL                    (default http://localhost:8083)
#   MCM_API_KEY      MCM API key from mimOE Studio      (also read from ~/.mimoe/mimoe-api-key.env)
#   ROBOT_MCP_URL    the robot's MCP endpoint           (default from config/start.json)
#   ROBOT_ADAPTER    cobot-sim | ur                     (default from config/start.json)
#   WORKCELL         cobot-sim | ur-table               (default from config/start.json)
#   TOOLSET          minimal | standard | full          (default from config/start.json)
# ─────────────────────────────────────────────────────────────────────────────
set -euo pipefail

MIM_DIR="$(cd "$(dirname "$0")/.." && pwd)"
MIM_NAME="task-skills"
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
  echo "ERROR: no image found in deploy/. Run: npm run mim:build"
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
  for (const k of ['ROBOT_MCP_URL', 'ROBOT_ADAPTER', 'WORKCELL', 'WORKCELL_JSON', 'TOOLSET', 'ROBOT_MCP_TOKEN']) {
    if (process.env[k]) env[k] = process.env[k];
  }
  process.stdout.write(JSON.stringify({ name: cfg.name, image: cfg.image, env }));
' "$MIM_DIR/config/start.json")
curl -sf -X POST "$MIMOE_URL/mcm/v1/mims" ${AUTH[@]+"${AUTH[@]}"} -H 'Content-Type: application/json' -d "$BODY"
echo

echo "[3/3] waiting for the mim to answer"
for i in $(seq 1 30); do
  if curl -sf "$MIMOE_URL/api/$MIM_NAME/v1/healthcheck" > /dev/null 2>&1; then
    echo
    echo "task-skills is running on mimOE."
    echo "  MCP endpoint : $MIMOE_URL/api/$MIM_NAME/v1/mcp"
    echo "  Status       : $MIMOE_URL/api/$MIM_NAME/v1/status"
    exit 0
  fi
  sleep 1
done
echo "WARNING: mim did not answer on $MIMOE_URL/api/$MIM_NAME/v1/healthcheck within 30 s. Check the mimOE logs."
exit 1
