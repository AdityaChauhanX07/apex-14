#!/bin/sh
# Rebuild every pilot result from public data. About 20 minutes on 4 cores, of which 5 are downloads.
# needs: cargo, python3 with numpy pandas requests
set -e
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)
bin=$here/code/target/release
data=$here/data
out=$here/results
reference=12884901888 # apex-14's lap simulator as it ships: no engine power limit, all wheels driven

(cd "$repo" && cargo build --release -q -p apex-14)
(cd "$here/code" && cargo build --release -q)
mkdir -p "$data/tracks" "$data/aligned" "$out" && cd "$data"

python3 "$here/scripts/fetch_rivers.py"
python3 "$here/scripts/fetch_openf1.py"
for c in Catalunya Monza Silverstone Spa Spielberg; do
    [ -f tracks/$c.csv ] || curl -sSf -o tracks/$c.csv "https://raw.githubusercontent.com/TUMFTM/racetrack-database/master/tracks/$c.csv"
    "$repo/target/release/apex-14" import-track -i tracks/$c.csv -o tracks/$c.json -n $c > /dev/null
    python3 "$here/scripts/export_laps.py" $c
done
for f in laps/*.csv; do
    b=$(basename "$f" .csv)
    "$repo/target/release/apex-14" telemetry-align --telemetry "$f" --track "tracks/${b%%_*}.json" --out "aligned/$b.al.csv" > "aligned/$b.log"
done
python3 "$here/scripts/pick_laps.py"

# are the fast simulators the same as the originals?
"$bin/fcheck" tracks best | sed -E 's/^(DIFF [A-Za-z]+)_[0-9]+_[0-9]+/\1/' | tee "$out/check_racing.txt"
"$bin/rcheck" rivers | tee "$out/check_rivers.txt"

# judged straight away against judged after re-tuning
"$bin/rjudge" rivers "$out/judge_rivers.csv" 24 4242
NS=6 "$bin/ljudge" real aligned "$out/judge_racing.csv" 36 5 k3 $reference 2026 2

# one place against several, each lap or river-year tuned on its own
"$bin/rlattice" rivers "$out/loop_rivers_a.csv" 12 4 11
"$bin/rlattice" rivers "$out/loop_rivers_b.csv" 24 4 12
NS=7 "$bin/lattice" real sets/varied "$out/loop_racing_varied.csv" 16 5 k5 $reference 21 2
for c in Catalunya Monza Silverstone Spielberg; do
    NS=7 "$bin/lattice" real sets/$c "$out/loop_racing_$c.csv" 16 5 k5 $reference 21 8
done

# the same comparison with one group of settings shared by the whole data set
"$bin/shared" river rivers "$out/shared_rivers.csv" 24 4242
"$bin/shared" race sets "$out/shared_racing.csv" 24 777

# control: simulated laps on 8 circuits, where the planted bugs are the only thing wrong
mkdir -p control
for c in Austin Budapest Monza SaoPaulo Shanghai Silverstone Spa Suzuka; do
    [ -f tracks/$c.csv ] || curl -sSf -o tracks/$c.csv "https://raw.githubusercontent.com/TUMFTM/racetrack-database/master/tracks/$c.csv"
    "$repo/target/release/apex-14" import-track -i tracks/$c.csv -o control/$c.json -n $c > /dev/null
done
"$bin/lattice" truth control "$out/control_1_bug.csv" 32 1 k5 0 1 1
"$bin/lattice" truth control "$out/control_5_bugs.csv" 14 5 k5 0 11 1

python3 "$here/scripts/tidy_results.py" "$out"
python3 "$here/summary.py" | tee "$out/summary.txt"
