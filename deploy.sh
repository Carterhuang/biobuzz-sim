#!/usr/bin/env bash
# Deploy the BIOBUZZ web sim to Fly.io behind HTTP Basic auth.
# Prereqs (once):  curl -L https://fly.io/install.sh | sh    then    ~/.fly/bin/flyctl auth login
# Usage:           ./deploy.sh [app-name]
set -euo pipefail
cd "$(dirname "$0")"
FLY=${FLY:-$(command -v flyctl || echo "$HOME/.fly/bin/flyctl")}
"$FLY" auth whoami >/dev/null || { echo "Log in first: $FLY auth login"; exit 1; }
[ -f .deploy-credentials ] || { echo "missing .deploy-credentials"; exit 1; }
set -a; . ./.deploy-credentials; set +a
APP=${1:-$(cat .fly-app 2>/dev/null || echo "biobuzz-sim-$(head -c3 /dev/urandom | od -An -tx1 | tr -d ' \n')")}
echo "$APP" > .fly-app
"$FLY" apps list --json | grep -q "\"Name\": *\"$APP\"" || "$FLY" apps create "$APP"
# secrets are stored encrypted by Fly and never written into the image or fly.toml
"$FLY" secrets set --app "$APP" --stage SIM_USER="$SIM_USER" SIM_PASSWORD="$SIM_PASSWORD" SESSION_SECRET="$SESSION_SECRET"
"$FLY" deploy --app "$APP" --ha=false
echo
echo "Deployed: https://$APP.fly.dev   (user: $SIM_USER, password in .deploy-credentials)"
