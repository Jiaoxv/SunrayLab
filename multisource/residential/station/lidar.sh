#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
dest=${1:-lidar-map}
bash station.sh combine "$dest" results/fleet-4jpKQxWt results/fleet-sFg2YX0A results/fleet-sfceJj8l --lidar
python3 audit_joint.py "$dest"
