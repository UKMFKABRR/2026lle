#!/usr/bin/env bash
# Source only from a Humble shell with this project installed. Arguments are local to the function.
trial() {
    local folder="$1" person="$2" controller="$3" lag="$4" camera="$5" headless="$6"
    if [[ -e "$folder/controllers.yaml" ]]; then
        echo "This output folder already contains a trial. Choose a fresh folder." >&2
        return 1
    fi
    mkdir -p "$folder"
    echo "Gazebo    $folder    mode=$controller    lag=$lag ms    mannequin=$person"
    timeout --kill-after=10s --signal=INT 205s ros2 launch lle2026_dfsm direct.launch.py \
        headless:="$headless" patient:="$person" mode:="$controller" camera:="$camera" lag_ms:="$lag" \
        ranges:="$ranges" out_dir:="$folder" > "$folder/launch.log" 2>&1 || {
        tail -24 "$folder/launch.log" | cut -c1-230
        return 1
    }
    if [[ ! -s "$folder/samples.csv" || ! -f "$folder/complete" ]]; then
        echo "Incomplete. Inspect $folder/launch.log" >&2
        return 1
    fi
    echo "Saved 20,000 scored frames per joint plus two ramps."
}
block() {
    local dir="$1" profile="$2" person="$3" capture="$4"
    local mode lag cam
    for lag in 15 25; do
        for mode in dual fixed; do
            cam=false
            if [[ "$lag" == 15 && "$mode" == dual ]]; then cam="$capture"; fi
            trial "$dir/${profile}_${mode}_${lag}" "$person" "$mode" "$lag" "$cam" true
        done
    done
}
