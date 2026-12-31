#!/bin/sh
# Builds every number, table and figure of the paper again from the stored tables, then the paper: sh rebuild.sh
# Needs Python with numpy and matplotlib, the Inter font and LaTeX. The simulators do not run again.
#   sh rebuild.sh trial <folder>   the same with the 12 trial sets, to test it. The paper is then built in that folder
set -e
cd "$(dirname "$0")"
run=${1:-main}
made=${2:+$(realpath -m "$2")/made}
made=${made:-$PWD/paper/made}
python=${PYTHON:-python3}
export PYTHONDONTWRITEBYTECODE=1

$python paper/write_numbers.py facts
if $python runs/results.py "$run" > /dev/null; then
    $python runs/check_results.py "$run"
    # the reruns that try to break the result, once their tables are there
    if ls runs/raw/parts/flow_rivers.* > /dev/null 2>&1 && [ "$run" = main ] || [ "$run" = trial ]; then
        $python runs/robust.py "$run" > /dev/null
    fi
    $python figures/tables.py "$run" "$made/tables"
    $python figures/draw.py "$run" "$made/figures"
    $python paper/write_numbers.py "$run" "$made"
else
    $python figures/draw.py start "$made/figures"
fi
cd paper
latexmk -pdf -interaction=nonstopmode -halt-on-error -quiet -outdir="$(dirname "$made")/build" -usepretex="\\def\\made{$made}" main.tex > /dev/null
grep -h "no number for\|undefined\|Overfull" "$(dirname "$made")/build/main.log" || echo "no missing numbers or references"
