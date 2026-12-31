#!/bin/sh
# Builds every number, table and figure again from the stored tables, then the paper and the slides: sh rebuild.sh
# Needs Python with numpy and matplotlib, the Inter font, and LaTeX with latexmk and lualatex. The simulators do not run again.
#   sh rebuild.sh trial <folder>   the same with the 12 trial sets, to test it. Everything is then built in that folder
set -e
cd "$(dirname "$0")"
run=${1:-main}
made=${2:+$(realpath -m "$2")/made}
made=${made:-$PWD/paper/made}
python=${PYTHON:-python3}
export PYTHONDONTWRITEBYTECODE=1

$python paper/write_numbers.py facts
if $python runs/results.py "$run" > /dev/null; then
    # the attempts to break the result. A rerun whose tables are not complete yet is named and left out
    $python runs/robust.py "$run" > /dev/null &
    robust=$!
    $python runs/check_results.py "$run"
    wait $robust
    $python runs/check_robust.py "$run"
    grep "are there, left out" "runs/${run}_robust.txt" | sort | uniq -c || true
    $python figures/tables.py "$run" "$made/tables"
    $python figures/draw.py "$run" "$made/figures" &
    drawn=$!
    $python figures/slides.py "$run" "$made/figures"
    wait $drawn
    $python paper/write_numbers.py "$run" "$made"
else
    $python figures/draw.py start "$made/figures"
    $python figures/slides.py start "$made/figures"
fi
out=$(dirname "$made")/build
[ -n "$2" ] || out=build
(cd paper && latexmk -pdf -interaction=nonstopmode -halt-on-error -quiet -outdir="$out" -usepretex="\\def\\made{$made}" main.tex > /dev/null 2>&1) || true
(cd slides && latexmk -lualatex -interaction=nonstopmode -halt-on-error -quiet -outdir="$out" -usepretex="\\def\\made{$made}" slides.tex > /dev/null 2>&1) || true
for f in paper/main slides/slides; do
    dir=$out
    [ "$out" = build ] && dir=$(dirname $f)/build
    ls "$dir/$(basename $f).pdf"
    grep -h "^!\|no number for\|undefined\|Overfull" "$dir/$(basename $f).log" || echo "no missing numbers or references"
done
# the finished files, linked at the top of the README
[ -n "$2" ] || { cp paper/build/main.pdf paper.pdf; cp slides/build/slides.pdf slides.pdf; }
