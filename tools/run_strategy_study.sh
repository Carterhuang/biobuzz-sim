#!/usr/bin/env bash
# Part 2 of the strategy study: scripted baseline search, then PPO training + evaluation, per robot.
# Runs for ~5-6 h on 24 cores. Log: sim/analysis/study.log.  Usage: setsid nohup tools/run_strategy_study.sh &
cd "$(dirname "$0")/.."
LOG=sim/analysis/study.log
exec >> "$LOG" 2>&1
for r in rev andymark gobilda; do
  echo "=== baseline $r $(date '+%F %H:%M')"
  .venv/bin/python tools/rl_strategy.py baseline $r --seeds 16 2>&1 | grep -v -i warn
done
for r in rev andymark gobilda; do
  echo "=== train $r $(date '+%F %H:%M')"
  .venv/bin/python tools/rl_strategy.py train $r --steps 30000 --envs 20 2>&1 | grep -v -i warn
  echo "=== eval $r $(date '+%F %H:%M')"
  .venv/bin/python tools/rl_strategy.py eval $r --seeds 16 2>&1 | grep -v -i warn
done
echo "=== done $(date '+%F %H:%M')"
