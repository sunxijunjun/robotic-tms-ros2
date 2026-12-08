#!/bin/bash
# Extract failures from TMS session output: ERROR/FATAL lines, dead processes,
# crashes, Python tracebacks (whole stack), robot safety events, and WARN lines
# that report a failure (UR driver, controllers, MoveIt, BT nodes).
# Repeats of the same message (numbers ignored) are printed at counts 1, 10,
# 100, ... and totalled in a summary at the end.
#
# Live (used by run_all_launch.sh):  ros2 launch ... | failure_filter.sh > failures.log
# Post-hoc on an old session log:    failure_filter.sh ~/tms_session_logs/session_X.log
exec awk '
function norm(s) { sub(/^[0-9-]+ [0-9:]+ /, "", s); gsub(/[0-9]+/, "N", s); return s }
function out(s)  { print s; fflush() }
{
  # Continuation of a Python traceback from the same process.
  if (tb_left > 0 && index($0, tb_prefix " ") > 0) { out($0); tb_left--; next }
  tb_left = 0
  if (match($0, /\[[A-Za-z0-9_.-]+\] Traceback/)) {
    tb_prefix = substr($0, RSTART, RLENGTH - 10); tb_left = 60; out(""); out($0); next
  }

  l = tolower($0)
  # Known-benign noise (see lab logs, Sep 2026).
  if (l ~ /collapsed to a no-op trajectory|planning volume was not specified|resolution not specified for octomap|no 3d sensor plugin|recognize_objects not available/) next

  keep = ($0 ~ /\[(ERROR|FATAL)\]/) \
      || (l ~ /process has died|terminate called|segmentation fault|core dumped|aborted \(core/) \
      || (l ~ /protective.?stop|emergency.?stop|safeguard.?stop|e-stop|violation|(^|[^a-z])fault/) \
      || ($0 ~ /\[WARN\]/ && l ~ /fail|error|timed? ?out|reject|abort|cancel|lost|disconnect|reconnect|overrun|collision|guard|exceed|invalid|not running/)
  if (!keep) next

  total++
  k = norm($0)
  n = ++count[k]
  if (n == 1) { order[++distinct] = k; out($0) }
  else if (n == 10 || n == 100 || n == 1000 || n == 10000 || n == 100000)
    out($0 "   [repeated " n "x so far]")
}
END {
  out("")
  out("=== " total + 0 " failure lines, " distinct + 0 " distinct (tracebacks listed in full above)")
  for (i = 1; i <= distinct; i++) if (count[order[i]] > 1) out(sprintf("%8dx %s", count[order[i]], order[i]))
}' "$@"
