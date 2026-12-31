import sys
f=sys.argv[1]; s=open(f).read()
a="BIN_V, BIN_WZ = float("; assert s.count(a)==1
s=s.replace(a,"""BIN_ARC = [float(x_) for x_ in os.environ.get('BIN_ARC', '').split(',') if x_]   # 12/31 往車尾放圓柱途中手走高一點：六軸各加 sin(πu)×這麼多（rad；頭尾不變、起步速度不變；空＝關）。原路線圓柱底從 0.535 m 一路降到 0.455 m，旁邊有 0.5 m 高的箱子就掃到（Isaac 1395、1506、1775、1798）。只用在茶几圓柱
"""+a)
a="""        return (1.0 - u) * self.q_b0 + u * self.bin_target
"""; assert s.count(a)==1
s=s.replace(a,"""        q_ = (1.0 - u) * self.q_b0 + u * self.bin_target
        if len(BIN_ARC) == 6 and self.phase == 'BIN_MOVE' and type(self) is TablePickCtrl:
            q_ = q_ + math.sin(math.pi * u) * np.asarray(BIN_ARC)
        return q_
""")
open(f,'w').write(s)
