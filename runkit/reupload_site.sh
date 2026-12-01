#!/bin/bash
# reupload_site.sh -- put every run that has a site_upload.json back on the
# site (the site's disk on Render is wiped by each deploy/restart).
#   RUNS_TOKEN=... bash reupload_site.sh
cd "$(dirname "$0")"
for d in runs/*/; do
    d=${d%/}
    [ -f "$d/site_upload.json" ] || continue
    eval "$(python3 -I -c "
import json,shlex;j=json.load(open('$d/site_upload.json'))
print('C=%s F=%d T=%d LB=%s' % (j['case'], j['clip'][0], j['clip'][1], shlex.quote(j['label'])))")"
    python3 -I run.py upload "$d" --case "$C" --clip "$F" "$T" --clip-label "$LB" 2>&1 | tr '\r' '\n' | grep -E "uploaded|STOP"
done
