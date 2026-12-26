#!/usr/bin/env python3
"""模擬排程看板的資料（12/26 Howard「我要在哪裡看到完整的模擬排程」）。
讀 evaluation/schedule_items.json（排程項目，手動維護）＋兩個格局的 isaac.jsonl＋佇列紀錄 ⇒ 輸出一份快照 JSON（看板用）和 後續研究/模擬排程.md（本機看）。
用法：schedule_board.py [--queue <佇列紀錄檔>] [--group C19] [--note "現在在跑什麼"]"""
import argparse
import datetime as dt
import glob
import json
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(HERE)
C = WS + '/後續研究/C_順暢與成功率/'
FA = [('A', C + 'isaac_1225/isaac.jsonl', 16), ('B', C + 'isaac_1226_格局B/isaac.jsonl', 10)]
FN = C + 'isaac_1226_定案/isaac.jsonl'                                    # 12/26 晚：加速後的定案批次（26 種情況 × 原本、新版修正後；兩邊同一種跑法），有結果就蓋掉之前的那格
WHY = {'approach_not_reached': '伸手沒到位', 'not_ready': '控制器沒就緒', 'handle_grasp_evidence_timeout': '抓把手沒抓到', 'grasp_evidence_timeout': '夾取沒抓到',
       'lost_during_bin_move': '判斷圓柱掉了', 'gripper_force_over': '夾爪受力過大', 'unknown': '原因待查'}


def cell(r, reason):
    if r is None:
        return '—', ''
    if r.get('verdict') == 'OK':
        return '✓ %.0f 秒' % r['mission_s'] if r.get('mission_s') else '✓', 'ok'
    v = str(r.get('verdict')).replace('FAIL ', '')
    return '✗ ' + reason.get(str(r.get('run')), WHY.get(v, v)), 'bad'


def mail(S, D, out):
    """寄給 Howard 的信（網址＋排程表＋26 種情況），標記盡量精簡。"""
    e = lambda x: str(x).replace('&', '&amp;').replace('<', '&lt;'); s0 = S['sum'][0]
    tb = '<table border="1" cellpadding="6" style="border-collapse:collapse;border-color:#ddd;font-size:14px">'; row = lambda c: '<tr>' + ''.join('<td>%s</td>' % x for x in c) + '</tr>'
    red = lambda x, k: '<font color="#b42318">%s</font>' % e(x) if k == 'bad' else e(x)
    h = ['<p>模擬排程的網頁在這裡，每跑完一趟就會更新，之後看這個網址就好：<br><a href="%s">%s</a></p>' % (D['url'], D['url']),
         '<p><b>現在正在跑：</b>%s（%s 的狀態）<br><b>目標：</b>%s</p>' % (e(S['now']), S['at_label'], e(D['goal'])),
         '<h3>依序要跑的</h3>', tb, row(['順序', '項目', '完成', '狀態與預計結束'])]
    for x in S['items']:
        h.append(row([x['no'], '<b>%s</b><br>%s' % (e(x['name']), e(x['why'] + ('。' + x['note'] if x['note'] else ''))), '%d/%d' % (x['done'], x['total']) if x['total'] else '—', x['status'] + ('<br>約 ' + x['eta'] if x['eta'] != '—' else '')]))
    h += ['</table>', '<h3>26 種情況的結果</h3>', '<p>都是 Isaac 裡完整跑一趟、有行人。A、B 是兩種房間格局，數字是第幾種隨機情況。✓ 後面是整趟秒數，✗ 後面是失敗原因。<br>成功：原本 %d/26，新版修正前 %d/26，新版修正後%s。</p>' % (s0['orig_ok'], s0['before_ok'], ' %d/%d' % (s0['ok'], s0['done']) if s0['done'] else '還沒開始跑'),
          tb, row(['情況', '原本', '新版修正前', '新版修正後'])]
    h += [row([c['case'], red(c['orig'], c['orig_s']), red(c['before'], c['before_s']), red(c['after'], c['after_s'])]) for c in S['cases']]
    open(out, 'w').write('\n'.join(h + ['</table>']))


def main():
    a = argparse.ArgumentParser(); a.add_argument('--queue', default='/tmp/claude-1000/s/088362368120/scratchpad/qrun.log'); a.add_argument('--group', default='C19'); a.add_argument('--note', default=''); a.add_argument('--mail', default=''); a.add_argument('--out', default=HERE + '/dashboard/schedule_snapshot.json')
    o = a.parse_args(); D = json.load(open(HERE + '/schedule_items.json')); now = dt.datetime.now(); rs = D['reason']
    R = {}
    for L, f, n in FA:
        for x in open(f):
            r = json.loads(x); R[(L, r['group'], r['seed'])] = r
    new = {}
    for x in (open(FN) if os.path.exists(FN) else []):
        r = json.loads(x); k_ = (r['lay'], r['group'], r['seed']); R[k_] = r; new[k_] = r
    cases, fail, done, ok, tm = [], set(), 0, 0, []
    for L, f, n in FA:
        for s in range(1, n + 1):
            r0, r1, r2 = (R.get((L, g, s)) for g in ('O', 'C16', o.group)); c0, c1, c2 = cell(r0, rs), cell(r1, rs), cell(r2, rs)
            if r1 is not None and r1.get('verdict') != 'OK':
                fail.add((L, s))
            if r2 is not None:
                done += 1; ok += r2.get('verdict') == 'OK'
                if r2.get('mission_s') and r2.get('verdict') == 'OK':
                    tm.append(r2['mission_s'])
            cases.append(dict(id='%s%02d' % (L, s), lay=L, case='%s-%d' % (L, s), orig=c0[0], orig_s=c0[1], before=c1[0], before_s=c1[1], after=c2[0] if r2 else '還沒跑', after_s=c2[1]))
    ran = {(L, s) for (L, g, s) in R if g == o.group}; first = {('B', 2)}
    dn = dict(first=len(ran & first), failed=len(ran & (fail - first)), rest=len(ran - fail), new=len(new), new_o=sum(1 for k_ in new if k_[1] == 'O'), new_c=sum(1 for k_ in new if k_[1] == o.group))
    # 佇列：開始、結束時刻
    q = {}
    if os.path.exists(o.queue):
        for x in open(o.queue):
            m = re.match(r'(\d\d:\d\d:\d\d) (開始|結束) (\S+\.sh)', x)
            if m:
                q.setdefault(m.group(3), {})[m.group(2)] = m.group(1)
    items, t, run, md = [], now, None, []
    for i, it in enumerate(D['items'], 1):
        d = len(glob.glob(os.path.join(WS, it['count']))) if it.get('count') else it.get('done', 0) if 'auto' not in it else dn[it['auto']]; qq = q.get(it.get('queue', ''), {}); n = it['total']
        over = '結束' in qq
        if over and 'auto' not in it:
            d = n
        st = it['result'] if it.get('result') else '完成' if n and d >= n and 'auto' in it else '判讀中' if over else '進行中' if (qq.get('開始') or it.get('running')) else (it.get('gate') or '排隊中')
        eta = ''
        if st in ('進行中', '排隊中'):
            left = (n - d) * it['min_each']
            if st == '進行中' and qq.get('開始') and 'auto' not in it:
                left = max(left - (now - dt.datetime.combine(now.date(), dt.time.fromisoformat(qq['開始']))).total_seconds() / 60, 2)
            t = t + dt.timedelta(minutes=left); eta = t.strftime('%H:%M') if t.date() == now.date() else t.strftime('%m/%d %H:%M')
        if st == '進行中':
            run = it['name']
        items.append(dict(id=it['id'], no=i, name=it['name'], why=it['why'], done=d, total=n, pct=round(100 * d / n, 1) if n else 0, status=st, eta=eta or '—', note=it.get('note', '')))
    rec = []
    for (L, g, s), r in sorted(R.items(), key=lambda x: -x[1]['run']):
        if g in ('O', 'C16', o.group) and len(rec) < 8:
            c = cell(r, rs); p = HERE + '/runs/m8house_d2_unified_%d/initpose.log' % r['run']
            rec.append(dict(id=str(r['run']), time=dt.datetime.fromtimestamp(os.path.getmtime(p)).strftime('%m/%d %H:%M') if os.path.exists(p) else '—', what='格局 %s 第 %d 種，%s' % (L, s, {'O': '原本', 'C16': '新版（修正前）'}.get(g, '新版（修正後）')), result=c[0], res_s=c[1]))
    med = sorted(tm)[len(tm) // 2] if tm else None
    S = dict(at=now.isoformat(timespec='seconds'), at_label=now.strftime('%m/%d %H:%M'), now=o.note or run or '現在沒有在跑', goal=D['goal'],
             sum=[dict(id='main', done=done, total=26, ok=ok, orig_ok=sum(1 for c in cases if c['orig_s'] == 'ok'), before_ok=sum(1 for c in cases if c['before_s'] == 'ok'), t_after=med or 0)], items=items, cases=cases, recent=rec)
    os.makedirs(os.path.dirname(o.out), exist_ok=True); json.dump(S, open(o.out, 'w'), ensure_ascii=False, indent=1)
    s0 = S['sum'][0]
    if o.mail:
        mail(S, D, o.mail)
    md = ['# 模擬排程', '', '看板（會一直更新）：%s' % D['url'], '', '更新：%s。正在跑：%s。' % (S['at_label'], S['now']), '', '**目標**：' + D['goal'], '',
          '修正後的新版已跑 %d/26 種情況，成功 %d（原本 %d/26，修正前 %d/26）。' % (done, ok, s0['orig_ok'], s0['before_ok']), '',
          '| 順序 | 項目 | 為什麼跑 | 完成 | 預計結束 | 狀態 |', '|---|---|---|---|---|---|'] + ['| %d | %s | %s | %s | %s | %s |' % (x['no'], x['name'], x['why'] + ('。' + x['note'] if x['note'] else ''), '%d/%d（%.0f%%）' % (x['done'], x['total'], x['pct']) if x['total'] else '—', x['eta'], x['status']) for x in items] + [
          '', '## 26 種情況的結果（Isaac，有行人）', '', '| 情況 | 原本 | 新版（修正前） | 新版（修正後） |', '|---|---|---|---|'] + ['| %s | %s | %s | %s |' % (c['case'], c['orig'], c['before'], c['after']) for c in cases] + ['', '（由 `evaluation/schedule_board.py` 產生；項目清單在 `evaluation/schedule_items.json`）', '']
    open(WS + '/後續研究/模擬排程.md', 'w').write('\n'.join(md)); print('正在跑：%s；修正後 %d/26、成功 %d' % (S['now'], done, ok)); print('\n'.join('%d %s %s/%s %s %s' % (x['no'], x['name'], x['done'], x['total'], x['status'], x['eta']) for x in items))


if __name__ == '__main__':
    main()
