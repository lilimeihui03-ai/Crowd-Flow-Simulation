#!/bin/bash
# Run the same 2 s check and 60 s continuation used in the demonstration.
set -euo pipefail
cd "$(dirname "$0")"
if [ "${WM_PROJECT_VERSION:-}" != "13" ]; then
    echo "First run: source /opt/openfoam13/etc/bashrc"
    exit 1
fi
for tool in crowdCentralFoam foamDictionary; do
    command -v "$tool" >/dev/null || { echo "Missing command: $tool"; exit 1; }
done
if [ -d case/0 ] || [ -d case/constant/polyMesh ] || [ -f case/log.crowdCentralFoam ]; then
    echo "Existing case data found. Use a fresh copy; this script does not reset results."
    exit 1
fi
bash case/Allmesh
bash case/Allinitialise
cd case
foamDictionary system/controlDict -entry endTime -set 2
bash Allsolve
python3 check_initial_population.py
foamDictionary system/controlDict -entry startFrom -set latestTime
foamDictionary system/controlDict -entry endTime -set 60
if crowdCentralFoam > log.continue 2>&1; then
    tail -n 25 log.continue
    echo "Finished. Open case/room20x10.foam in ParaView."
else
    tail -n 60 log.continue
    exit 1
fi
