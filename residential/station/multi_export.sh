set -eo pipefail
cd "$(dirname "$0")"
"$py" multi_audit.py "$1" "$2"
blender="${BLENDER:-$HOME/sunray-lab/maps-gGXWModN/blender-3.6.23-linux-x64/blender}"
for script in twin.py twin_context.py;do
 "$blender" -b -t 3 --python-exit-code 1 -P "$script" -- "$2" > "$2/$script.log" 2>&1
done
"$py" station_context.py "$2"
