#!/usr/bin/env python3
"""把訓練好的策略存成 numpy 檔。用法：匯出.py <pt> <mode> <輸出.npz> [版本，預設 1]"""
import sys, torch, numpy as np
s = torch.load(sys.argv[1], map_location='cpu'); k = ['0', '3', '6', '8']; o = {'W%d' % i: s[a + '.weight'].numpy() for i, a in enumerate(k)}; o.update({'b%d' % i: s[a + '.bias'].numpy() for i, a in enumerate(k)})
o.update({'g%d' % i: s[a + '.weight'].numpy() for i, a in enumerate(['1', '4'])}); o.update({'h%d' % i: s[a + '.bias'].numpy() for i, a in enumerate(['1', '4'])})
from 環境 import U_LO, U_HI
np.savez(sys.argv[3], mode=sys.argv[2], ver=int(sys.argv[4]) if len(sys.argv) > 4 else 1, dA=np.array([.2, .2, .5]), lo=np.array(U_LO), hi=np.array(U_HI), **o)
