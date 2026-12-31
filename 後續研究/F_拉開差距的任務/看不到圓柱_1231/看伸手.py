"""從「開始伸手」到「夾起」花多久、比計畫的時間多多少；找車停在半路的趟。
用法：env -u VIRTUAL_ENV PATH=/usr/bin:/bin /usr/bin/python3 看伸手.py <isaac.jsonl> …"""
import json, os, re, sys
M = '/home/howardchen/masterthesis/evaluation/runs/m8house_d2_unified_%s/world.log'
def ph(run):
    o = {}
    if not os.path.exists(M % run): return o
    for l in open(M % run, errors='ignore'):
        if '"what": "pick_' not in l: continue
        t = float(re.search(r'"t": ([\d.]+)', l)[1]); w = re.search(r'"what": "(\w+)"', l)[1]
        if w == 'pick_lifted' and 'l' in o: break
        if w == 'pick_start' and 's' in o and 'l' in o: break
        if w == 'pick_start': o['s'] = t; o['T'] = float(re.search(r'"T": ([\d.]+)', l)[1]); o['yg'] = float(re.search(r'"base_goal": \[[^,]*, [^,]*, ([-\d.]+)', l)[1])
        if w == 'pick_yaw_lock': o['yaw'] = float(re.search(r'"yaw": ([-\d.]+)', l)[1])
        if w == 'pick_base_arrived': o.setdefault('a', t)
        if w == 'pick_lifted': o['l'] = t; break
    return o
if __name__ == '__main__':
    for f in sys.argv[1:]:
        D = [json.loads(l) for l in open(f)]; R = []
        for d in D:
            o = ph(d['run'])
            if 'l' in o: R.append((o['l'] - o['s'] - o['T'], o['l'] - o['s'], d['seed'], d['group'], d['run'], 57.3 * (o['yg'] - o.get('yaw', o['yg']))))
        R.sort(); n = len(R)
        if not n: print(f, '沒有'); continue
        print('%s：%d 趟，比計畫多花 中位 %.1f 秒；多 8 秒以上 %d 趟' % (f.split('任務/')[-1], n, R[n // 2][0], sum(r[0] > 8 for r in R)))
        for r in R:
            if r[0] > 8: print('   %s %s 第 %s 趟 伸手 %.1f 秒（多 %.1f）要轉 %.0f 度' % (r[3], r[2], r[4], r[1], r[0], r[5]))
