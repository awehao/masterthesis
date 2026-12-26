import sys,os; sys.path[:0]=['/home/howardchen/masterthesis/evaluation','/home/howardchen/masterthesis/src/ammr_wholebody_mpc']; os.chdir('/home/howardchen/masterthesis/evaluation')
import pickle, door_cstop as M
fh=open('/tmp/claude-1000/s/234175212920/scratchpad/cs/t1.pkl','rb'); r=pickle.load(fh); cs=M.CStop(r[1]); XO=cs.XO
print(repr(cs.cfg.arm_model.phys_dt),repr(XO.PHYS),M.DEF.D_STEPS,XO.D_STEPS,XO.NPH,XO.DT,type(cs.S),cs.S.__name__,cs.cfg.arm_model)
