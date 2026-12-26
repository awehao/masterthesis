import sys
A="(['shell_bar'] if c['shell_bar'] < W_.THR['shell_bar'] and self.stage != 'approach' else [])"
B="(['shell_bar'] if c['shell_bar'] < W_.THR['shell_bar'] and self.stage != 'approach' and not (LASER_ODO and getattr(self, 'door_bind2_sent', False) and not getattr(self, 'door_releasing2', False)) else [])   # 12/27：里程有誤差時，手抓著門把轉門中不核殼–桿距離（手和橫桿剛性相連、距離不變；估計位置跟門角差 2–3 mm 就會誤判；控制器的 _sweep 同樣不核）"
C="        if self.n % NPH == 0:                                        # 執行器端實測淨空監看"
def patch(s):
    assert s.count(A)==1 and s.count(C)==1; s=s.replace(A,B); i=s.index('\nclass '); return s[:i]+"\nLASER_ODO = os.environ.get('D2_LASER_ODO', '0') == '1'\n"+s[i:]
if __name__=='__main__':
    p,o=sys.argv[1:3]; s=patch(open(p,encoding='utf-8').read()); compile(s,p,'exec'); open(o,'w',encoding='utf-8').write(s)
