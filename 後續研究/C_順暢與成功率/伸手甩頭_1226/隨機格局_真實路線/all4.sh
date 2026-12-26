#!/usr/bin/env bash
# 全部 49 種隨機格局、真實路線：修好的版本（K4）；先跑難的
F=/tmp/claude-1000/s/234175212920/scratchpad/div/first; U=/tmp/claude-1000/s/234175212920/scratchpad/upd
while pgrep -f "[d]iv/first/rest.sh|[d]iv/first/run_c.sh" > /dev/null; do sleep 0.5; done; rm -f $F/stop_c
IDS=$(python3 -c "
import json
s=[]
for l in open('$F/C25h.jsonl'):
    r=json.loads(l)
    if r.get('k')==0: s.append(r['i'])
h=[121,131,151,171,117,118,116,128,149,112]
print(*(h+[i for i in sorted(set(s)) if i not in h]))")
bash $F/run_c.sh K4 C25 $U/ctrl_v4.py 3 $IDS
