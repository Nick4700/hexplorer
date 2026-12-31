#!/bin/sh
# Counts lines of code per language in the git-tracked files (plus untracked files that are not ignored)
# and prints the Python share. Python must stay at 15% or less.
# Usage: tools/count_lines.sh [folder]      (default: the repository root)
cd "${1:-$(git -C "$(dirname "$0")" rev-parse --show-toplevel)}" || exit 1
files=$(git ls-files --cached --others --exclude-standard)
count() { # $1 = label, rest = grep pattern for the file names
    label=$1; shift
    n=$(echo "$files" | grep -E "$1" | while read -r f; do [ -f "$f" ] && cat "$f"; done | wc -l)
    printf '%-14s %8d\n' "$label" "$n"
    eval "$label"_n=$n 2>/dev/null
    echo "$n" > "/tmp/.count_$label.$$"
}
printf '%-14s %8s\n' language lines
count Python '\.py$'
count Cpp '\.(cpp|hpp|cc|c|h)$'
count JavaScript '\.(js|mjs|html|css)$'
count Arduino '\.ino$'
count Yaml '\.ya?ml$'
py=$(cat /tmp/.count_Python.$$)
code=$(( py + $(cat /tmp/.count_Cpp.$$) + $(cat /tmp/.count_JavaScript.$$) + $(cat /tmp/.count_Arduino.$$) ))
rm -f /tmp/.count_*.$$
echo "---"
echo "code lines (Python + C/C++ + JS/HTML/CSS + Arduino): $code"
awk -v p="$py" -v c="$code" 'BEGIN { pct = c ? 100 * p / c : 0; printf "Python share: %.1f%%  (limit 15%%)  %s\n", pct, (pct <= 15 ? "OK" : "OVER") }'
