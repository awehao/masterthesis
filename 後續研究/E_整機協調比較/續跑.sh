#!/usr/bin/env bash
# 關機或中斷後續跑整機協調比較（跑過的趟自動略過）。用法：bash 後續研究/E_整機協調比較/續跑.sh
# 順序：裝修正 → 定位確認補滿 5 趟 → 快速模擬重測 6 趟 → Isaac 26 種 × 4 組 → 提交、推送。進度：tail ~/.cache/masterthesis_push/push.log
cd /home/howardchen/masterthesis || exit 1
D=$HOME/.cache/masterthesis_push; R=後續研究/E_整機協調比較
CG=/sys/fs/cgroup/user.slice/user-1000.slice/user@1000.service/app.slice/ammr-night9b.scope/cgroup.procs
if systemctl --user is-active -q ammr-night9b.scope; then             # 程式都結束了、標記仍可能是 active ⇒ 要看裡面還有沒有程式
  [ "$(cat "$CG" 2>/dev/null | wc -l)" -gt 0 ] && { echo "已經在跑"; exit 0; }
  systemctl --user stop ammr-night9b.scope
fi
rm -f "$D/night9b.stop" "$D/night9.stop" "$R"/*/stop
[ -f "$D/night9b.sh" ] || cp "$R/night9b.sh" "$D/night9b.sh"
systemctl --user reset-failed ammr-night9b.scope 2>/dev/null
setsid nohup systemd-run --user --scope --unit=ammr-night9b --collect bash "$D/night9b.sh" > "$D/night9b.out" 2>&1 < /dev/null &
sleep 3; systemctl --user is-active ammr-night9b.scope
