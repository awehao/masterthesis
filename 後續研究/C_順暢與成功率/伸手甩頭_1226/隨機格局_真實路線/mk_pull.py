# 路線拉近站位時，方向用「推離家具之前」的路線算（椅子把路線推開的轉折會讓方向轉 60 度、目標點折回站位 ⇒ 車倒退）
import sys
f=sys.argv[1]; s=open('/home/howardchen/masterthesis/evaluation/door_pick_ctrl.py',encoding='utf-8').read()
def rep(a,b,n=1):
    global s
    assert s.count(a)==n,(s.count(a),a[:110]); s=s.replace(a,b)
a="REF_VTOP = float(os.environ.get('PICK_REF_VTOP', '0.30'))"; assert s.count(a)==1; i=s.index(a); j=s.index('\n',i)+1
s=s[:j]+"PULL_RAW = os.environ.get('PICK_PULL_RAW', '1') == '1'                 # 12/27 拉近站位（flow_pull）的路徑方向用「推離家具之前」的視窗算；只在 REF_LAG 開著時有作用。離站位 0.30 m 外的點會被推離家具（最多 4 cm），交界的轉折讓那一點的方向轉 60 度、被拉回站位 0.29 m ⇒ 攔截追到它、車在合爪時倒退（隨機格局 121）\n"+s[j:]
rep("def flow_pull(X, b0, din=None, dout=None, lmax=None, wmul=1.0, s_prev=None):","def flow_pull(X, b0, din=None, dout=None, lmax=None, wmul=1.0, s_prev=None, Xt=None):")
rep("p ← p＋w(d)·clip(l, ±lmax)·n，w＝1（d≤din）→0（d≥dout）smoothstep。偏航不動。回 (新視窗, 最大拉移量, 第一點的拉移向量)。\"\"\"",
    "p ← p＋w(d)·clip(l, ±lmax)·n，w＝1（d≤din）→0（d≥dout）smoothstep。偏航不動。回 (新視窗, 最大拉移量, 第一點的拉移向量)。\n    Xt＝算切向用的視窗（推離家具之前的路線；None＝用 X 自己）。\"\"\"")
rep("    b0_ = np.asarray(b0, float)[:2]\n    out, mx_, s0_ = [], 0.0, np.zeros(2)\n","    b0_ = np.asarray(b0, float)[:2]; Q_ = P_ if Xt is None or len(Xt) != n_ else np.array([[float(Xk[0, 2]), float(Xk[1, 2])] for Xk in Xt])\n    out, mx_, s0_ = [], 0.0, np.zeros(2)\n")
rep("        tk_ = (P_[min(k + 1, n_ - 1)] - P_[max(k - 1, 0)])\n","        tk_ = (Q_[min(k + 1, n_ - 1)] - Q_[max(k - 1, 0)])\n")
rep("""        if FURN_CBF_PAD is not None and type(self) is TablePickCtrl:
            bg_ = getattr(self, '_bg', None)
""","""        Xg_ = list(X) if (PULL_RAW and REF_LAG > 0.0 and X is not None) else None   # 推離家具之前的路線（只給拉近站位算方向用）
        if FURN_CBF_PAD is not None and type(self) is TablePickCtrl:
            bg_ = getattr(self, '_bg', None)
""")
rep("s_prev=getattr(self, '_pull_s0', None))","s_prev=getattr(self, '_pull_s0', None), Xt=Xg_)")
compile(s,f,'exec'); open(f,'w',encoding='utf-8').write(s); print('ok',f)
