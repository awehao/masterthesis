#!/usr/bin/env bash
# 12/27 晚 接手 night9（night9 跑完 5 趟定位確認就停）：裝「站位上原地轉向」修正＋停車組設定 ⇒ 快速模擬重測 ⇒ 26 種情況 × 4 組 Isaac 一趟一趟跑 ⇒ 提交、推送。
# 開：setsid nohup systemd-run --user --scope --unit=ammr-night9b --collect bash ~/.cache/masterthesis_push/night9b.sh > ~/.cache/masterthesis_push/night9b.out 2>&1 < /dev/null &
# 停：touch ~/.cache/masterthesis_push/night9b.stop（不進下一步）；Isaac 中途停 touch 後續研究/E_整機協調比較/isaac/stop（跑完手上那趟）；立刻停 systemctl --user stop ammr-night9b.scope
# 續跑：再開一次即可（跑過的趟自動略過；修正已裝過就不重裝；快速模擬有結果就不重跑）。跑完主清單後若有 isaac/清單_補.txt 會接著跑
cd /home/howardchen/masterthesis || exit 1
D=$HOME/.cache/masterthesis_push; L=$D/push.log; R=$PWD/後續研究/E_整機協調比較; W=$R/待裝_1227
say() { echo "$(date '+%m-%d %T') $*" >> "$L"; }
P="env -u VIRTUAL_ENV PATH=$HOME/.local/bin:/usr/local/bin:/usr/bin:/bin"
CG=/sys/fs/cgroup/user.slice/user-1000.slice/user@1000.service/app.slice
busy() { systemctl --user is-active -q "$1" && [ "$(cat "$CG/$1/cgroup.procs" 2>/dev/null | wc -l)" -gt 0 ]; }   # 不能用 -s：cgroup 的檔案大小永遠是 0（12/27 20:49 因此跟 night9 疊在一起跑）
stopped() { [ -f "$D/night9b.stop" ] && { say "night9b 停"; exit 0; }; }
while busy ammr-night9.scope || pgrep -f '[i]saac_m8_house|[s]tub_isaac_d2.py|[r]un_gz_par.sh' > /dev/null; do sleep 5; done
stopped
inst() { cmp -s "$W/$(basename "$1")" "$1" && return; [ "$(sha256sum < "$1")" = "$(git show "HEAD:$1" | sha256sum)" ] || { say "$1 和提交的版本不同，不覆蓋，停"; exit 1; }; cp "$W/$(basename "$1")" "$1.new" && mv "$1.new" "$1"; }
inst evaluation/door_pick_ctrl.py; inst mission/config/smooth.env; inst evaluation/b_weight/mission_one.sh
git add "$R" && git commit -q -m "再抓把手的深度（DR_REGRASP_DEEP）配合新的把手深度" -- "$R" evaluation/door_pick_ctrl.py mission/config/smooth.env evaluation/b_weight/mission_one.sh
if [ "$(wc -l < "$R/定位確認/isaac.jsonl" 2>/dev/null || echo 0)" -lt 5 ]; then   # 12/27 21:05 關機前只跑完一部分 ⇒ 補完剩下的（跑過的自動略過）
  say "定位確認補跑剩下的趟"
  $P bash evaluation/b_weight/isaac_par.sh "$R/定位確認" "$R/定位確認/清單.txt" 1 AMCL_ROBUST=1 >> "$R/定位確認/par.out" 2>&1
  stopped
fi
say "修正已裝，快速模擬重測開始"
Q="$R/快速模擬_修正後"; mkdir -p "$Q"
if [ ! -s "$Q/runs.jsonl" ]; then
  printf '%s\n' "e3_NS_A4 4 NS D2_WALKER_T0=31.80" "e3_NS_B8 8 NS LAY=B D2_WALKER_T0=23.95" "e3_NS_A14 14 NS D2_WALKER_T0=24.70" "e3_NP_A4 4 NP D2_WALKER_T0=31.80" "e3_NS_B3 3 NS LAY=B D2_WALKER_T0=34.00" "e3_NM_A4 4 NM D2_WALKER_T0=31.80" > "$Q/清單.txt"
  $P bash evaluation/b_weight/stub_par.sh "$Q" "$Q/清單.txt" 2 > "$Q/par.out" 2>&1
fi
stopped
OKG=$(/usr/bin/python3 - "$R" <<'PY'
import json,os,sys
R=sys.argv[1]; ok={}
for p in (R+'/快速模擬/runs.jsonl',R+'/快速模擬_修正後/runs.jsonl'):
    for l in (open(p) if os.path.exists(p) else []):
        r=json.loads(l); t=r.get('tag','').split('_')
        if t[0] in ('e1','e3'): ok[t[1]]=ok.get(t[1],0)+bool(r.get('ok'))
f=R+'/強制.txt'; force=open(f).read().split() if os.path.exists(f) else []
print(' '.join(g for g in ('NM','NS','NH','NP') if ok.get(g,0)>0 or g in force))
PY
)
say "修正後快速模擬有成功的組：$OKG"
n=$(grep -c '"verdict": "OK"' "$R/定位確認/isaac.jsonl" 2>/dev/null)
COM=(); [ "${n:-0}" = 5 ] && COM=(AMCL_ROBUST=1); [ -s "$R/isaac/共用設定.txt" ] && { COM=(); grep -q '^AMCL_ROBUST=1' "$R/isaac/共用設定.txt" && COM=(AMCL_ROBUST=1); }
echo "${COM[*]:-（定位開關沒開）}" > "$R/isaac/共用設定.txt"
awk -v g=" $OKG " 'index(g," "$2" ")' "$R/isaac/清單.txt" > "$R/isaac/清單_實跑.txt"
say "整機協調比較 Isaac 開始：$(wc -l < "$R/isaac/清單_實跑.txt") 趟，共用 ${COM[*]:-無}（定位確認 ${n:-0}/5）"
$P bash evaluation/b_weight/isaac_par.sh "$R/isaac" "$R/isaac/清單_實跑.txt" 1 "${COM[@]}" > "$R/isaac/par.out" 2>&1
[ -f "$R/isaac/清單_補.txt" ] && [ ! -f "$R/isaac/stop" ] && $P bash evaluation/b_weight/isaac_par.sh "$R/isaac" "$R/isaac/清單_補.txt" 1 "${COM[@]}" >> "$R/isaac/par.out" 2>&1
say "整機協調比較 Isaac 結束：$(wc -l < "$R/isaac/isaac.jsonl") 筆"
git add "$R" && git commit -q -m "整機協調比較：新版、停車操作、Holistic、各自控制（Isaac 26 種情況）" -- "$R"
bash tools/push_after.sh 999999999 "$L"
say "night9b 全部結束"
