#!/bin/sh
# Copy this folder's code to the car and restart the app there. It does not press Run.
# Usage: ./deploy.sh [user@host]
set -eu
cd "$(dirname "$0")"
target="${1:-arduino@10.194.91.71}"
url="http://${target#*@}:8080/status"
app="ArduinoApps/car"

# Never restart under a car that is doing something.
if status=$(curl -s -m 5 "$url"); then
    running=$(printf '%s' "$status" | python3 -I -c 'import json,sys; print(json.load(sys.stdin).get("running") or "")')
    if [ -n "$running" ]; then
        echo "Not deploying: the car is running \"$running\". Press Stop on the page first." >&2
        exit 1
    fi
fi

# A syntax error should fail here, not on the car.
python3 -c 'import sys; [compile(open(f).read(), f, "exec") for f in sys.argv[1:]]' python/*.py

stamp=$(date +%Y%m%d-%H%M%S)
ssh -o BatchMode=yes "$target" "mkdir -p car-backups/$stamp && cp -r $app/app.yaml $app/python $app/sketch car-backups/$stamp/"
echo "Backed up the car's code to ~/car-backups/$stamp"

ssh -o BatchMode=yes "$target" "arduino-app-cli app stop user:car"
# Code only: recorded runs and the page's saved settings on the car stay as they are.
scp -q -o BatchMode=yes app.yaml "$target:$app/"
scp -q -o BatchMode=yes python/*.py "$target:$app/python/"
scp -q -o BatchMode=yes sketch/pins.h sketch/sketch.ino sketch/sketch.yaml "$target:$app/sketch/"
ssh -o BatchMode=yes "$target" "arduino-app-cli app start user:car"

curl -s -o /dev/null --retry 30 --retry-delay 2 --retry-all-errors -m 5 "$url" || {
    echo "The app started but its page is not answering. Logs: ssh $target arduino-app-cli app logs user:car" >&2
    exit 1
}
# Corners and obstacle passing need the gyro, and it does not always come back after a restart.
curl -s -o /dev/null --retry 8 --retry-delay 2 --retry-all-errors -f -m 5 "$url" || true
imu=none
for attempt in 1 2 3 4 5 6 7 8; do
    imu=$(curl -s -m 5 "$url" | python3 -I -c 'import json,sys; print("ok" if json.load(sys.stdin).get("imu",{}).get("ok") else "none")') || imu=none
    [ "$imu" = ok ] && break
    python3 -c 'import time; time.sleep(2)'
done
echo "The car is running the new code. Press Run on the page when you are beside it."
if [ "$imu" != ok ]; then
    echo "WARNING: the gyro is not reporting. Power the car off and on before driving." >&2
    exit 2
fi
