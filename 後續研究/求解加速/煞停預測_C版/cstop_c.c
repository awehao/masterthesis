/* 閉鏈一致停法的向前模擬（door_cstop.CStop.sim）的 C 版：逐式照 Python 版，同樣的順序、門檻與停止條件；只有浮點捨入可能不同。
   Python 版保留（執行真的停止時用 step_cmd，也用來核對這一份）。編譯：gcc -O2 -fPIC -shared -o cstop_c.so cstop_c.c -lm（不開 -ffast-math）。12/27 */
#include <math.h>
#include <string.h>

#define NP 9
typedef struct {
  /* 運動鏈：底盤 3 段、手臂 6 段（O：4x4 列優先；k：轉軸單位向量；ax：軸；pri：是否平移） */
  double O[9][16], k[9][3], ax[9][3], tail[16];
  double ck[6][3], Mk[6], Msuf[6], gvec[3];         /* 重力：每個手臂關節之後的 Σm·c、Σm、後綴 Σm */
  double T_WE[16], phi_bind;                         /* T_WH_bind·T_HE、綁定門角 */
  double off0[6], G0[6], kp, tau[6], al[6], bias[6];
  double lim_lo[6], lim_hi[6], q_lo[6], q_hi[6], WM[4][3], A_BASE[3], HOLD_V[3];
  double PHYS, DT, T_STOP, K_HOLD, HOLD_DEAD, ARM_CMD_SETTLE, va, A_ARM, W_LIM, SIG_FLOOR, ff_tau, ff_V0;
  double still_arm, still_base, still_yaw, still_door, h;
  long pri[9], NPH, D_STEPS, need, acc_blend, base_ramp, ff_on, nref;
} Par;

static void m4(const double *A, const double *B, double *C) {   /* 齊次矩陣相乘（最後一列固定 0 0 0 1） */
  double R[16];
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 4; j++) R[4*i+j] = A[4*i]*B[j] + A[4*i+1]*B[4+j] + A[4*i+2]*B[8+j] + (j == 3 ? A[4*i+3] : 0.0);
  }
  R[12] = R[13] = R[14] = 0.0; R[15] = 1.0; memcpy(C, R, sizeof R);
}
static void jstep(const Par *p, int n, const double *T, double qn, double *Tj, double *To) {   /* Tj＝T·O；To＝Tj·關節 */
  double B[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1}; m4(T, p->O[n], Tj);
  if (p->pri[n]) { for (int i = 0; i < 3; i++) B[4*i+3] = p->ax[n][i] * qn; }
  else {
    double s = sin(qn), c = 1.0 - cos(qn), x = p->k[n][0], y = p->k[n][1], z = p->k[n][2];
    double K[9] = {0,-z,y, z,0,-x, -y,x,0}, KK[9];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) KK[3*i+j] = K[3*i]*K[j] + K[3*i+1]*K[3+j] + K[3*i+2]*K[6+j];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) B[4*i+j] += s*K[3*i+j] + c*KK[3*i+j];
  }
  m4(Tj, B, To);
}
static void base_T(const Par *p, const double *b, double *T) {
  double Tj[16], X[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
  for (int n = 0; n < 3; n++) jstep(p, n, X, b[n], Tj, X);
  memcpy(T, X, sizeof X);
}
static void fk_arm(const Par *p, const double *T0, const double *qa, double *Tt, double J[6][6]) {
  double T[16], Tj[16], A[6][3], P[6][3]; memcpy(T, T0, sizeof T);
  for (int n = 0; n < 6; n++) {
    jstep(p, 3+n, T, qa[n], Tj, T);
    for (int i = 0; i < 3; i++) { A[n][i] = Tj[4*i]*p->ax[3+n][0] + Tj[4*i+1]*p->ax[3+n][1] + Tj[4*i+2]*p->ax[3+n][2]; P[n][i] = Tj[4*i+3]; }
  }
  m4(T, p->tail, Tt);
  if (!J) return;
  for (int n = 0; n < 6; n++) {
    double *a = A[n], r[3] = {Tt[3]-P[n][0], Tt[7]-P[n][1], Tt[11]-P[n][2]};
    J[0][n] = a[1]*r[2] - a[2]*r[1]; J[1][n] = a[2]*r[0] - a[0]*r[2]; J[2][n] = a[0]*r[1] - a[1]*r[0]; J[3][n] = a[0]; J[4][n] = a[1]; J[5][n] = a[2];
  }
}
static int solve6(double A[6][6], double *b) {                  /* 部分選主元高斯消去 */
  for (int c = 0; c < 6; c++) {
    int m = c; for (int r = c+1; r < 6; r++) if (fabs(A[r][c]) > fabs(A[m][c])) m = r;
    if (A[m][c] == 0.0) return 0;
    if (m != c) { for (int k = 0; k < 6; k++) { double t = A[c][k]; A[c][k] = A[m][k]; A[m][k] = t; } double t = b[c]; b[c] = b[m]; b[m] = t; }
    for (int r = c+1; r < 6; r++) { double f = A[r][c]/A[c][c]; for (int k = c; k < 6; k++) A[r][k] -= f*A[c][k]; b[r] -= f*b[c]; }
  }
  for (int c = 5; c >= 0; c--) { for (int k = c+1; k < 6; k++) b[c] -= A[c][k]*b[k]; b[c] /= A[c][c]; }
  return 1;
}
static double sv_min6(double J[6][6]) {                         /* 單邊 Jacobi：最小奇異值 */
  double U[6][6]; memcpy(U, J, sizeof U);
  for (int it = 0; it < 60; it++) {
    double off = 0.0;
    for (int p = 0; p < 5; p++) for (int q = p+1; q < 6; q++) {
      double a = 0, b = 0, c = 0;
      for (int i = 0; i < 6; i++) { a += U[i][p]*U[i][p]; b += U[i][q]*U[i][q]; c += U[i][p]*U[i][q]; }
      if (c == 0.0) continue;
      double r = fabs(c)/sqrt(a*b); if (r > off) off = r; if (r < 1e-15) continue;
      double z = (b-a)/(2.0*c), t = (z >= 0 ? 1.0 : -1.0)/(fabs(z)+sqrt(1.0+z*z)), cs = 1.0/sqrt(1.0+t*t), sn = cs*t;
      for (int i = 0; i < 6; i++) { double x = U[i][p], y = U[i][q]; U[i][p] = cs*x - sn*y; U[i][q] = sn*x + cs*y; }
    }
    if (off < 1e-14) break;
  }
  double m = INFINITY;
  for (int j = 0; j < 6; j++) { double n = 0; for (int i = 0; i < 6; i++) n += U[i][j]*U[i][j]; n = sqrt(n); if (n < m) m = n; }
  return m;
}
static void target(const Par *p, double phi, double *Tg) {      /* Rz(−(φ−φ_bind))·T_WH·T_HE */
  double a = -(phi - p->phi_bind), c = cos(a), s = sin(a), R[16] = {c,-s,0,0, s,c,0,0, 0,0,1,0, 0,0,0,1}; m4(R, p->T_WE, Tg);
}
static double ik(const Par *p, const double *b, double phi, const double *seed, double *q, double *smin) {   /* 回殘差 */
  double T0[16], Tg[16], Tc[16], J[6][6], res = INFINITY; int have = 0;
  base_T(p, b, T0); target(p, phi, Tg); memcpy(q, seed, 6*sizeof(double));
  for (int it = 0; it < 30; it++) {
    fk_arm(p, T0, q, Tc, J); have = 1;
    double D[9], e[6];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) D[3*i+j] = Tg[4*i]*Tc[4*j] + Tg[4*i+1]*Tc[4*j+1] + Tg[4*i+2]*Tc[4*j+2];
    for (int i = 0; i < 3; i++) e[i] = Tg[4*i+3] - Tc[4*i+3];
    e[3] = 0.5*(D[7]-D[5]); e[4] = 0.5*(D[2]-D[6]); e[5] = 0.5*(D[3]-D[1]);
    res = 0; for (int i = 0; i < 6; i++) res += e[i]*e[i]; res = sqrt(res);
    if (res < 1e-10) break;
    double A[6][6], g[6];
    for (int i = 0; i < 6; i++) { g[i] = 0; for (int r = 0; r < 6; r++) g[i] += J[r][i]*e[r]; for (int j = 0; j < 6; j++) { A[i][j] = (i == j) ? 1e-12 : 0.0; for (int r = 0; r < 6; r++) A[i][j] += J[r][i]*J[r][j]; } }
    if (!solve6(A, g)) { res = INFINITY; break; }
    for (int i = 0; i < 6; i++) q[i] += g[i];
    have = 0;
    if (!isfinite(res)) break;
  }
  if (smin) { if (!have) fk_arm(p, T0, q, Tc, J); *smin = sv_min6(J); }
  return res;
}
static void gravity(const Par *p, const double *b, const double *qa, double *G) {
  double T[16], Tj[16], A[6][3], P[6][3], S[6][3], ss[3] = {0,0,0}; base_T(p, b, T);
  for (int n = 0; n < 6; n++) {
    jstep(p, 3+n, T, qa[n], Tj, T);
    for (int i = 0; i < 3; i++) {
      A[n][i] = Tj[4*i]*p->ax[3+n][0] + Tj[4*i+1]*p->ax[3+n][1] + Tj[4*i+2]*p->ax[3+n][2]; P[n][i] = Tj[4*i+3];
      S[n][i] = T[4*i]*p->ck[n][0] + T[4*i+1]*p->ck[n][1] + T[4*i+2]*p->ck[n][2] + p->Mk[n]*T[4*i+3];
    }
  }
  for (int n = 5; n >= 0; n--) {
    double v[3], c[3]; for (int i = 0; i < 3; i++) { ss[i] += S[n][i]; v[i] = ss[i] - p->Msuf[n]*P[n][i]; }
    c[0] = v[1]*p->gvec[2] - v[2]*p->gvec[1]; c[1] = v[2]*p->gvec[0] - v[0]*p->gvec[2]; c[2] = v[0]*p->gvec[1] - v[1]*p->gvec[0];
    G[n] = A[n][0]*c[0] + A[n][1]*c[1] + A[n][2]*c[2];
  }
}
static double sig_end(const Par *p) { return (double)(p->nref - 1) * p->h; }
static void ref(const Par *p, const double *Xd, double sig, double *x) {
  double e = sig_end(p), v = sig > 0.0 ? sig : 0.0; if (v > e) v = e; v /= p->h;
  long i = (long)v; if (i > p->nref - 2) i = p->nref - 2; double a = v - (double)i;
  for (int k = 0; k < 10; k++) x[k] = (1-a)*Xd[10*i+k] + a*Xd[10*(i+1)+k];
}
static void dref(const Par *p, const double *Xd, double sig, double *d) {
  if (sig <= 0.0 || sig >= sig_end(p)) { memset(d, 0, 10*sizeof(double)); return; }
  long i = (long)(sig / p->h); if (i > p->nref - 2) i = p->nref - 2;
  for (int k = 0; k < 10; k++) d[k] = (Xd[10*(i+1)+k] - Xd[10*i+k]) / p->h;
}
static void plant(const Par *p, double *q, double *s, const double *u) {   /* 一個物理步 */
  double c = cos(q[2]), sn = sin(q[2]);
  q[0] += p->PHYS*(c*u[0] - sn*u[1]); q[1] += p->PHYS*(sn*u[0] + c*u[1]); q[2] += p->PHYS*u[2];
  for (int i = 0; i < 6; i++) { double x = q[3+i]; q[3+i] = x + p->al[i]*(s[i]-x) + p->bias[i]; s[i] += u[3+i]*p->PHYS; }
}
static double pymod(double a, double m) { double r = fmod(a, m); if (r != 0.0 && ((r < 0) != (m < 0))) r += m; return r; }
static int nz3(const double *u) { return u[0] != 0.0 || u[1] != 0.0 || u[2] != 0.0; }
static double clip(double v, double lo, double hi) { double r = v > lo ? v : lo; return r < hi ? r : hi; }

/* 一拍的備援命令。回 0＝可行；其他＝原因代碼（1 ik_fail 2 arm_rate 3 arm_acc 4 wheel_v 5 setpoint_limit 6 ik_joint_limit 7 manipulability 8 arm_rate_acc_empty） */
static int step_cmd(const Par *p, const double *Xd, const double *q, const double *s, double pipe[][9], const double *u_prev, double g, const double *seed, double se_end, int *has_hold, double *hold,
                    double *u, double *sigma, double *g2o, double *q1, double *se1o, int *zeroed, double *vout, double *uao) {
  double g2 = g - p->DT/p->T_STOP; if (!(g2 > 0.0)) g2 = 0.0;
  double E = sig_end(p), se = se_end, se1 = se + p->DT*g2; if (se1 > E) se1 = E;
  double x[10], dx[10], xe[10]; ref(p, Xd, se, x); dref(p, Xd, 0.5*(se+se1), dx);
  double c = cos(x[2]), sn = sin(x[2]), ub[3] = {g2*(c*dx[0]+sn*dx[1]), g2*(-sn*dx[0]+c*dx[1]), g2*dx[2]}, dab[3];
  for (int i = 0; i < 3; i++) dab[i] = p->A_BASE[i]*p->DT;
  double qp[9], sp[6]; memcpy(qp, q, sizeof qp); memcpy(sp, s, sizeof sp);
  for (int j = 0; j < p->D_STEPS; j++) plant(p, qp, sp, pipe[j]);
  if (!*has_hold && g2 <= 0.0 && !nz3(ub)) {
    int any = nz3(u_prev); for (int j = 0; j < p->D_STEPS; j++) any |= nz3(pipe[j]);
    if (!any) { *has_hold = 1; memcpy(hold, q, 3*sizeof(double)); }
  }
  if (*has_hold) {
    double e[3] = {hold[0]-qp[0], hold[1]-qp[1], hold[2]-qp[2]}; e[2] = pymod(e[2]+M_PI, 2*M_PI) - M_PI;
    double ch = cos(qp[2]), sh = sin(qp[2]); ub[0] = p->K_HOLD*(ch*e[0]+sh*e[1]); ub[1] = p->K_HOLD*(-sh*e[0]+ch*e[1]); ub[2] = p->K_HOLD*e[2];
    for (int i = 0; i < 3; i++) { ub[i] = clip(ub[i], -p->HOLD_V[i], p->HOLD_V[i]); if (fabs(ub[i]) < p->HOLD_DEAD) ub[i] = 0.0; }
  }
  for (int i = 0; i < 3; i++) ub[i] = clip(ub[i], u_prev[i]-dab[i], u_prev[i]+dab[i]);
  double b[3] = {qp[0], qp[1], qp[2]}; const double *uf = pipe[p->D_STEPS-1];
  for (int j = 0; j < p->NPH; j++) {
    double a = (double)(j+1 < p->NPH ? j+1 : p->NPH)/(double)p->NPH, v[3]; for (int i = 0; i < 3; i++) v[i] = uf[i] + a*(ub[i]-uf[i]);
    double cb = cos(b[2]), sb = sin(b[2]); b[0] += p->PHYS*(cb*v[0]-sb*v[1]); b[1] += p->PHYS*(sb*v[0]+cb*v[1]); b[2] += p->PHYS*v[2];
  }
  ref(p, Xd, se1, xe); double q0[6], sm1, r1 = ik(p, b, xe[9], seed, q1, &sm1), r0 = ik(p, qp, x[9], q1, q0, 0), dm = 0; int fin = 1;
  for (int i = 0; i < 6; i++) { double d = fabs(q1[i]-seed[i]); if (d > dm) dm = d; if (!isfinite(q1[i])) fin = 0; }
  if ((r1 > r0 ? r1 : r0) > 1e-6 || dm > 0.5 || !fin) return 1;
  double G[6], S1[6], ua[6], mx = 0; gravity(p, b, q1, G);
  for (int i = 0; i < 6; i++) {
    double v = (q1[i]-q0[i])/p->DT, f = p->ff_on ? (p->ff_tau/p->kp)*clip(v/p->ff_V0, -1.0, 1.0) : 0.0, off = p->off0[i] + (G[i]-p->G0[i])/p->kp;
    S1[i] = q1[i] + p->tau[i]*(q1[i]-q0[i])/p->DT - off + f + uao[i];          /* uao 進來時＝δ（pr_delta） */
    ua[i] = (S1[i]-sp[i])/p->DT;
  }
  if (p->acc_blend) {
    double lim = p->A_ARM*p->DT, emax = -INFINITY, dmax = 0, lo[6], hi[6], uc[6];
    for (int i = 0; i < 6; i++) { lo[i] = fmax(-p->va, u_prev[3+i]-lim); hi[i] = fmin(p->va, u_prev[3+i]+lim); if (lo[i]-hi[i] > emax) emax = lo[i]-hi[i]; }
    for (int i = 0; i < 6; i++) if (lo[i] > hi[i]+1e-12) { *vout = emax; return 8; }
    for (int i = 0; i < 6; i++) { uc[i] = clip(ua[i], lo[i], hi[i]); if (fabs(uc[i]-ua[i]) > dmax) dmax = fabs(uc[i]-ua[i]); }
    if (dmax > 1e-12) for (int i = 0; i < 6; i++) { ua[i] = uc[i]; S1[i] = sp[i] + p->DT*ua[i]; }
  }
  for (int i = 0; i < 6; i++) if (fabs(ua[i]) > mx) mx = fabs(ua[i]);
  memcpy(uao, ua, sizeof ua);
  if (mx > p->va + 1e-9) { *vout = mx; return 2; }
  double da = 0; for (int i = 0; i < 6; i++) if (fabs(ua[i]-u_prev[3+i]) > da) da = fabs(ua[i]-u_prev[3+i]);
  if (da/p->DT > p->A_ARM + 1e-9) { *vout = da/p->DT; return 3; }
  for (int w = 0; w < 4; w++) if (fabs(p->WM[w][0]*ub[0] + p->WM[w][1]*ub[1] + p->WM[w][2]*ub[2]) > p->W_LIM + 1e-9) return 4;
  for (int i = 0; i < 6; i++) if (S1[i] < p->lim_lo[i] || S1[i] > p->lim_hi[i]) return 5;
  for (int i = 0; i < 6; i++) if (q1[i] < p->q_lo[i] || q1[i] > p->q_hi[i]) return 6;
  if (sm1 < p->SIG_FLOOR) { *vout = sm1; return 7; }
  if (g2 <= 0.0 && !nz3(ub) && mx <= p->ARM_CMD_SETTLE) { memset(u, 0, 9*sizeof(double)); *zeroed = 1; }
  else { memcpy(u, ub, sizeof ub); memcpy(u+3, ua, sizeof ua); *zeroed = 0; }
  *sigma = se1 - (double)p->D_STEPS*p->PHYS*g2; *g2o = g2; *se1o = se1;
  return 0;
}

/* 向前模擬。X：(max_ticks+1)×10；rec：max_ticks·NPH×9（設定點 6、底盤命令 3）；props：max_ticks×3；tr：max_ticks×6；cl：2；info：[原因代碼, 拍數, X 列數, tr 列數]；fail：[v, ua(6), u_prev(6)]。回 1＝停穩 */
int cstop_sim(const Par *p, const double *Xd, const double *q_, const double *s_, const double *pipe_, const double *u_prev_, double sigma, double g, const double *seed_, long hold, double se_end,
              const double *base_hold, const double *delta, const double *u_first, double se_first, long max_ticks, double *X, double *rec, double *props, double *tr, double *cl, long *info, double *fail) {
  double q[9], s[6], pipe[64][9], u_prev[9], seed[6], bh[3] = {0,0,0}, xr[10]; int has = 0, zeroed = 0; long bh_steps = 0, quiet = 0, nx = 0, ntr = 0;
  if (p->D_STEPS > 63 || p->D_STEPS < 1) { info[0] = 99; info[1] = info[2] = info[3] = 0; return 0; }
  memcpy(q, q_, sizeof q); memcpy(s, s_, sizeof s); memcpy(pipe, pipe_, p->D_STEPS*9*sizeof(double)); memcpy(u_prev, u_prev_, sizeof u_prev); memcpy(seed, seed_, sizeof seed);
  if (base_hold) { has = 1; memcpy(bh, base_hold, sizeof bh); }
  cl[0] = cl[1] = 0.0; ref(p, Xd, sigma, xr); memcpy(X, q, sizeof q); X[9] = xr[9]; nx = 1;
  for (long n = 0; n < max_ticks; n++) {
    double u[9] = {0};
    if (n < hold) { memcpy(u, u_first, sizeof u); sigma += p->DT*g; double e = sig_end(p); if (sigma > e) sigma = e; se_end = se_first; }
    else if (!zeroed) {
      double q1[6], ua[6], v = 0; memcpy(ua, delta, sizeof ua);
      int rc = step_cmd(p, Xd, q, s, pipe, u_prev, g, seed, se_end, &has, bh, u, &sigma, &g, q1, &se_end, &zeroed, &v, ua);
      if (rc) { info[0] = rc; info[1] = n; info[2] = nx; info[3] = ntr; fail[0] = v; memcpy(fail+1, ua, sizeof ua); memcpy(fail+7, u_prev+3, 6*sizeof(double)); return 0; }
      memcpy(seed, q1, sizeof seed);
    }
    double uf[3] = {pipe[p->D_STEPS-1][0], pipe[p->D_STEPS-1][1], pipe[p->D_STEPS-1][2]}, qa[9]; memcpy(qa, q, sizeof qa); memcpy(props+3*n, u, 3*sizeof(double));
    for (int j = 0; j < p->NPH; j++) {
      double a = p->base_ramp ? (double)(j+1 < p->NPH ? j+1 : p->NPH)/(double)p->NPH : 1.0, out[9]; memcpy(out, pipe[0], sizeof out);
      memmove(pipe[0], pipe[1], (p->D_STEPS-1)*9*sizeof(double)); double *t = pipe[p->D_STEPS-1];
      for (int i = 0; i < 3; i++) t[i] = uf[i] + a*(u[i]-uf[i]); memcpy(t+3, u+3, 6*sizeof(double));
      if (p->D_STEPS == 1) memcpy(out, t, sizeof out);
      plant(p, q, s, out); double *r = rec + 9*(n*p->NPH + j); memcpy(r, s, sizeof s); memcpy(r+6, out, 3*sizeof(double));
    }
    memcpy(u_prev, u, sizeof u_prev); ref(p, Xd, sigma, xr); double *Xn = X + 10*nx; memcpy(Xn, q, sizeof q); Xn[9] = xr[9]; nx++;
    if (n >= hold) {
      double T0[16], Tc[16], Td[16]; base_T(p, q, T0); fk_arm(p, T0, q+3, Tc, 0); target(p, Xn[9], Td);
      double d = sqrt((Tc[3]-Td[3])*(Tc[3]-Td[3]) + (Tc[7]-Td[7])*(Tc[7]-Td[7]) + (Tc[11]-Td[11])*(Tc[11]-Td[11])), R[9], w[3];
      for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) R[3*i+j] = Td[i]*Tc[j] + Td[4+i]*Tc[4+j] + Td[8+i]*Tc[8+j];
      w[0] = 0.5*(R[7]-R[5]); w[1] = 0.5*(R[2]-R[6]); w[2] = 0.5*(R[3]-R[1]);
      double rd = atan2(sqrt(w[0]*w[0]+w[1]*w[1]+w[2]*w[2]), 0.5*(R[0]+R[4]+R[8]-1.0))*180.0/M_PI, mu = 0; if (d > cl[0]) cl[0] = d; if (rd > cl[1]) cl[1] = rd;
      for (int i = 3; i < 9; i++) if (fabs(u[i]) > mu) mu = fabs(u[i]);
      double *t = tr + 6*ntr; t[0] = (double)n; t[1] = g; t[2] = d*1e3; t[3] = mu; t[4] = hypot(u[0], u[1]); t[5] = sigma; ntr++;
    }
    if (has) bh_steps += p->NPH;
    int zero = 1; for (int i = 0; i < 9; i++) if (u[i] != 0.0) zero = 0;
    for (int j = 0; j < p->D_STEPS && zero; j++) for (int i = 0; i < 9; i++) if (pipe[j][i] != 0.0) zero = 0;
    int pipe_ok = zero || (has && bh_steps - p->NPH >= p->D_STEPS); double am = 0; for (int i = 3; i < 9; i++) if (fabs(q[i]-qa[i]) > am) am = fabs(q[i]-qa[i]);
    int still = pipe_ok && am/p->DT < p->still_arm && hypot(q[0]-qa[0], q[1]-qa[1])/p->DT < p->still_base && fabs(q[2]-qa[2])/p->DT < p->still_yaw && fabs(X[10*(nx-1)+9]-X[10*(nx-2)+9])/p->DT < p->still_door;
    quiet = still ? quiet+1 : 0;
    if (quiet >= p->need) { info[0] = 0; info[1] = n+1; info[2] = nx; info[3] = ntr; return 1; }
  }
  info[0] = 9; info[1] = max_ticks; info[2] = nx; info[3] = ntr; return 0;
}
