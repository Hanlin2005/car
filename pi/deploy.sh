#!/bin/sh
# Copy one of the two apps to the Pi. Usage: pi/deploy.sh car|steering [user@host]
# It only copies files. It never starts the app, so no motor and no servo can move.
set -eu
cd "$(dirname "$0")"
which="${1:?usage: deploy.sh car|steering [user@host]}"
target="${2:-car@10.194.133.68}"
key="$HOME/.ssh/id_car"
case "$which" in car|steering) ;; *) echo "pick car or steering" >&2; exit 1;; esac
if [ -f "$key" ]; then opts="-i $key -o IdentitiesOnly=yes"; else opts=""; fi
python3 -c 'import sys,glob; [compile(open(f).read(), f, "exec") for f in glob.glob(sys.argv[1]+"/**/*.py", recursive=True)]' "$which"
ssh $opts "$target" "mkdir -p ~/$which"
rsync -a --delete -e "ssh $opts" --exclude '__pycache__' --exclude 'drive-settings.json' --exclude 'hue-calibration.json' --exclude 'runs' --exclude 'row-distance-points.json' "$which"/ "$target:$which/"
scp -q $opts setup.sh "$target:setup.sh"
echo "Copied to $target:~/$which (and ~/setup.sh)"
if [ "$which" = car ]; then
  echo "Start it on the Pi:  cd ~/car/python && ~/carenv/bin/python main.py   (page on port 8080)"
else
  echo "Start it on the Pi:  cd ~/steering && ~/carenv/bin/python main.py   (page on port 8080)"
fi
