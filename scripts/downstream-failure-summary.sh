#!/usr/bin/env bash
# Markdown summary of a failed downstream canary test log for the canary's issue comment (#611):
# the failing test names, each panic or compile error with the lines that follow it, and the
# log's tail, in a collapsed <details> block.
#
# Usage: downstream-failure-summary.sh LOG > summary.md
#
# The log is untrusted text. It is only ever read as data (awk, tail) and never evaluated by a
# shell; it lands inside a code fence longer than any backtick run it contains, so it cannot
# close the fence or render as markdown. Output is capped well under GitHub's 65536-character
# comment limit.
set -euo pipefail

log="${1:?usage: downstream-failure-summary.sh LOG}"
tail_lines=40
max_excerpt_lines=60
max_bytes=24000

if [[ ! -s "$log" ]]; then
  echo "No test output was captured: the job failed before the test step finished (see the run)."
  exit 0
fi

# Strip ANSI colour codes and carriage returns.
clean="$(mktemp)"
trap 'rm -f "$clean"' EXIT
sed -e 's/\x1b\[[0-9;]*[A-Za-z]//g' -e 's/\r$//' "$log" > "$clean"

# libtest prints `test <name> ... FAILED` for each failing test.
failed="$(awk '/^test .* \.\.\. FAILED$/ { sub(/^test /, ""); sub(/ \.\.\. FAILED$/, ""); print }' "$clean" | sort -u | head -n 20)"

# Each panic (`thread '...' panicked at FILE:LINE:COL:` plus its message and assertion
# operands) and each compile error, up to the next blank or `note:` line, at most 12 lines each.
excerpt="$(awk -v max="$max_excerpt_lines" '
  /panicked at / || /^error(\[E[0-9]+\])?: / { if (take > 0) print ""; take = 12 }
  take > 0 && ($0 == "" || /^note: /) { take = 0; print ""; next }
  take > 0 { if (n++ >= max) exit; print; if (--take == 0) print "" }
' "$clean")"

body="$(mktemp)"
trap 'rm -f "$clean" "$body"' EXIT
# `head -c` closing the pipe early must not fail the script under pipefail.
set +o pipefail
{
  if [[ -n "$excerpt" ]]; then
    printf '%s\n' "$excerpt"
  else
    echo "(no panic or compile error line found; see the tail)"
  fi
  echo "----- last $tail_lines lines -----"
  tail -n "$tail_lines" "$clean"
} | head -c "$max_bytes" > "$body"
set -o pipefail
truncated=""
if [[ "$(wc -c < "$body")" -ge "$max_bytes" ]]; then
  truncated=" (truncated)"
  # The cut may land mid-line; the closing fence needs a line of its own.
  echo >> "$body"
fi

# A fence one backtick longer than the longest backtick run in the excerpt (at least three).
longest="$(grep -o '`\+' "$body" | awk '{ if (length($0) > m) m = length($0) } END { print m + 0 }' || true)"
fence_len=$(( ${longest:-0} >= 3 ? longest + 1 : 3 ))
fence="$(printf '%*s' "$fence_len" '' | tr ' ' '`')"

if [[ -n "$failed" ]]; then
  echo "**Failing tests:**"
  echo
  while IFS= read -r name; do
    # Test paths are identifiers (`a::b::c`); drop anything else so a name cannot carry markdown.
    # shellcheck disable=SC2016 # literal backticks: markdown code span
    printf -- '- `%s`\n' "${name//[^A-Za-z0-9_:. -]/}"
  done <<< "$failed"
else
  echo "**Failing tests:** none reported by libtest (the build or test loading may have failed)."
fi
echo
echo "<details><summary>Panic, error and log tail$truncated</summary>"
echo
echo "$fence"
cat "$body"
echo "$fence"
echo
echo "</details>"
