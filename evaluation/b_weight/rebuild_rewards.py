#!/usr/bin/env python3
"""後續研究 B（12/17）：用 config.json 目前的獎勵參考值（jb_ref、ja_ref、T_REF…）重算緩衝區所有轉移的獎勵（.venv-dl0 跑）。
為什麼：rl_3 校準趟＝永遠最快 ⇒ 平順參考是永遠最快的抖動，訓練獎勵的平順比重只有評估 J（以 F 為準）的一半左右 ⇒ RL 偏快。
改成 F 水準的參考後，舊轉移的獎勵要一起重算（狀態、動作不變；只改 r）。
用法：python rebuild_rewards.py <rl 資料夾>（呼叫前先確定沒有 sac_train 在跑；rl_loop 暫停）"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sac_train as T                                                 # noqa: E402


def main():
    d = sys.argv[1]
    cf = dict(T.DEF, **json.load(open(os.path.join(d, 'config.json'))))
    import torch
    C = torch.load(os.path.join(d, 'ckpt.pt'), weights_only=False)
    eps = C['st']['episodes']
    z = np.load(os.path.join(d, 'buffer.npz'))
    B = {k: z[k] for k in z.files}
    r_new = B['r'].copy()
    n_done, n_skip = 0, 0
    for i, info in enumerate(eps):
        m = B['ep'] == i
        if not m.any():
            n_skip += 1
            continue
        tag = info['tag']
        L = T.load_log(d, tag)
        sp = os.path.join(d, 'scores', tag + '.json')
        sc = json.load(open(sp)) if os.path.exists(sp) else dict(ok=False)
        r, parts, term = T.reward(L, sc, cf)
        if len(r) != int(m.sum()):
            print('長度不符，略過', tag, len(r), int(m.sum()))
            continue
        r_new[m] = r * cf['reward_scale']
        n_done += 1
    print('episodes', len(eps), 'rebuilt', n_done, 'no_transitions', n_skip, 'mean r old %.4f new %.4f' % (B['r'].mean(), r_new.mean()))
    B['r'] = r_new
    tmp = os.path.join(d, 'buffer.npz.tmp.npz')
    np.savez(tmp, **B)
    os.replace(tmp, os.path.join(d, 'buffer.npz'))


if __name__ == '__main__':
    main()
