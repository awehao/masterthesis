import sys
f=sys.argv[1]; s=open(f).read()
a="FLOW_V_RUN = float(os.environ.get('PICK_FLOW_V_RUN', '0'))"; assert s.count(a)==1
s=s.replace(a,"SEL_VLOW = float(os.environ.get('PICK_SEL_VLOW', '0'))                # 12/31 Isaac 1800（802）：圓柱離桌邊 18 cm、旁邊又有箱子 ⇒ 用 PICK_FLOW_V_CYL（0.10 m/s）連選 9 次都沒有可經過的站位就放棄；車慢一點、要經過的線短一點就選得到。選不到時改用這個速度再選一次（夾的時候車速上限照比例放慢）。0＝關\n"+a)
a="                        if box['sel'] is None and CHAIN and PICK_FLOW and FLOW_FREE_DIR:"; assert s.count(a)==1
s=s.replace(a,"""                        if box['sel'] is None and SEL_VLOW > 0 and PICK_FLOW and PICK_MOTM_V is None and not V_AUTO:
                            box['sel'] = CR.select_motm(c[:2], b, SEL_VLOW, goal_next=np.asarray(DR_PRIOR[:2], float) if CHAIN else None)
                            if box['sel'] is not None:
                                box['sel']['vlow'] = True
"""+a)
a="v_cap=FLOW_V_RUN or (float(self.pick_sel.get('v_g', FLOW_V_CYL)) if V_AUTO else FLOW_V_CYL), r_turn=1.3, r_in=0.4, q_grasp="; assert s.count(a)==1
s=s.replace(a,"v_cap=(FLOW_V_RUN or FLOW_V_CYL) * SEL_VLOW / FLOW_V_CYL if self.pick_sel.get('vlow') else FLOW_V_RUN or (float(self.pick_sel.get('v_g', FLOW_V_CYL)) if V_AUTO else FLOW_V_CYL), r_turn=1.3, r_in=0.4, q_grasp=")
a="            at_ = b_ if k_['back'] else PICK_PRIOR\n"; assert s.count(a)==1
s=s.replace(a,"""            if self.pick_th is not None or t - getattr(self, '_t_sel', -9.0) < 3.0:   # 看到了、正在選站位（或剛選不到、等新的觀測再選）⇒ 不換目標；3 秒內沒有新的觀測才算沒看到
                k_['t'] = t
                return b_ if k_['back'] else g_
"""+a)
open(f,'w').write(s)
