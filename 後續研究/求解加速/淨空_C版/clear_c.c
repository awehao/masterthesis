/* 淨空核對的 C 版（12/27，超過 50 ms 歸零）。逐式照 door_clear_door_fast.clear_door_fast、rear_bin.bin_dist、door_exit_ctrl.finger_bar 寫：
   同一份點雲、方盒、把手、門檻與豁免規則；差別只有計算順序（先用包圍球下界排序、不可能更小的不細算）⇒ 最小值相同，只差浮點捨入。
   自碰撞：每個連桿的點雲事先分成小群（中心＋半徑），兩群下界不小於目前最小值就跳過（取代 KD 樹，結果同樣是最近點距離）。 */
#include <math.h>
#include <string.h>
#define ML 16           /* 連桿數上限 */
#define MP 960          /* 每連桿點數上限 */
#define MG 48           /* 每連桿群數上限 */
#define MS 128          /* 方盒數上限 */
#define MJ 32           /* 關節數上限 */
typedef struct {
    long nl, nj, narm, npair, ibase, ishell, ifb[2];
    /* 關節：依父到子順序；parent＝父關節在本表的編號（−1＝世界） */
    long jpar[MJ], jdof[MJ], jtype[MJ];           /* jtype 0 固定、1 平移、2 旋轉 */
    double jO[MJ][16], jk[MJ][3], jax[MJ][3];     /* jk 單位軸、jax 原軸（平移用） */
    long ljoint[ML];                               /* 連桿 → 關節編號（−1＝世界） */
    long n[ML], ng[ML], g0[ML][MG + 1], tool[ML], finger[ML]; /* finger：+1、−1、0 */
    double P[ML][3][MP], C[ML][3], R[ML], gc[ML][MG][3], gr[ML][MG];
    long arm[ML], pair[ML * ML][2];
    double post_u[4], post_h[3], post_off, bar_hl, bar_r, RB, top_z; long npost;
} Geo;

static void mul(const double *A, const double *B, double *o)
{
    for (int i = 0; i < 3; i++) for (int j = 0; j < 4; j++)
        o[4 * i + j] = A[4 * i] * B[j] + A[4 * i + 1] * B[4 + j] + A[4 * i + 2] * B[8 + j] + (j == 3 ? A[4 * i + 3] : 0.0);
    o[12] = o[13] = o[14] = 0.0; o[15] = 1.0;
}
static void fk(const Geo *g, const double *q, double T[ML][16])
{
    double W[MJ][16];
    for (long j = 0; j < g->nj; j++) {
        double B[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}, M[16], qj = g->jdof[j] >= 0 ? q[g->jdof[j]] : 0.0;
        if (g->jtype[j] == 1) { B[3] = g->jax[j][0] * qj; B[7] = g->jax[j][1] * qj; B[11] = g->jax[j][2] * qj; }
        else if (g->jtype[j] == 2) {
            const double *k = g->jk[j]; double s = sin(qj), c = 1.0 - cos(qj), K[9] = {0, -k[2], k[1], k[2], 0, -k[0], -k[1], k[0], 0};
            for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) {
                double k2 = K[3 * a] * K[b] + K[3 * a + 1] * K[3 + b] + K[3 * a + 2] * K[6 + b];
                B[4 * a + b] = (a == b) + s * K[3 * a + b] + c * k2;
            }
        }
        if (g->jtype[j]) mul(g->jO[j], B, M); else memcpy(M, g->jO[j], sizeof M);
        if (g->jpar[j] >= 0) mul(W[g->jpar[j]], M, W[j]); else memcpy(W[j], M, sizeof M);
    }
    for (long l = 0; l < g->nl; l++) {
        if (g->ljoint[l] >= 0) memcpy(T[l], W[g->ljoint[l]], 16 * sizeof(double));
        else { memset(T[l], 0, 16 * sizeof(double)); T[l][0] = T[l][5] = T[l][10] = T[l][15] = 1.0; }
    }
}
static inline double box1(const double *p, const double *c, const double *R, const double *h)
{   /* 同 box_dist：(p−c)@R，盒外距離＋盒內負值 */
    double a = p[0] - c[0], b = p[1] - c[1], e = p[2] - c[2], m = -1e300, s = 0.0;
    for (int k = 0; k < 3; k++) { double d = fabs(a * R[k] + b * R[3 + k] + e * R[6 + k]) - h[k]; if (d > m) m = d; if (d > 0) s += d * d; }
    return sqrt(s) + (m < 0 ? m : 0.0);
}
static double boxN(const Geo *g, long l, const double *T, const double *c, const double *R, const double *h)
{   /* 連桿 l 全部點到方盒的最小值：盒子轉到連桿座標再算（剛體變換不改距離） */
    double M[9], t[3], d0[3] = {T[3] - c[0], T[7] - c[1], T[11] - c[2]};
    for (int k = 0; k < 3; k++) {
        for (int j = 0; j < 3; j++) M[3 * k + j] = R[k] * T[j] + R[3 + k] * T[4 + j] + R[6 + k] * T[8 + j];
        t[k] = d0[0] * R[k] + d0[1] * R[3 + k] + d0[2] * R[6 + k];
    }
    const double *X = g->P[l][0], *Y = g->P[l][1], *Z = g->P[l][2]; long n = g->n[l]; double mo = 1e300, mi = 0.0;
    double m0 = M[0], m1 = M[1], m2 = M[2], m3 = M[3], m4 = M[4], m5 = M[5], m6 = M[6], m7 = M[7], m8 = M[8], t0 = t[0], t1 = t[1], t2 = t[2], h0 = h[0], h1 = h[1], h2 = h[2];
    for (long i = 0; i < n; i++) {
        double a = fabs(m0 * X[i] + m1 * Y[i] + m2 * Z[i] + t0) - h0, b = fabs(m3 * X[i] + m4 * Y[i] + m5 * Z[i] + t1) - h1, e = fabs(m6 * X[i] + m7 * Y[i] + m8 * Z[i] + t2) - h2;
        double w = a > b ? a : b; w = w > e ? w : e; mi = w < mi ? w : mi;
        a = a > 0 ? a : 0; b = b > 0 ? b : 0; e = e > 0 ? e : 0; double s = a * a + b * b + e * e; mo = s < mo ? s : mo;
    }
    return mi < 0 ? mi : sqrt(mo);
}
static inline double bar1(const double *p, const double *c, const double *u, double hl, double r)
{
    double a = p[0] - c[0], b = p[1] - c[1], e = p[2] - c[2], s = a * u[0] + b * u[1] + e * u[2]; s = s < -hl ? -hl : s > hl ? hl : s;
    a -= s * u[0]; b -= s * u[1]; e -= s * u[2]; return sqrt(a * a + b * b + e * e) - r;
}
static double barN(const Geo *g, long l, const double *T, const double *c, const double *u, double hl, double r)
{   /* 橫桿轉到連桿座標 */
    double d[3] = {c[0] - T[3], c[1] - T[7], c[2] - T[11]}, cl[3], ul[3], m = 1e300;
    for (int k = 0; k < 3; k++) { cl[k] = d[0] * T[k] + d[1] * T[4 + k] + d[2] * T[8 + k]; ul[k] = u[0] * T[k] + u[1] * T[4 + k] + u[2] * T[8 + k]; }
    const double *X = g->P[l][0], *Y = g->P[l][1], *Z = g->P[l][2]; double c0 = cl[0], c1 = cl[1], c2 = cl[2], u0 = ul[0], u1 = ul[1], u2 = ul[2];
    for (long i = 0; i < g->n[l]; i++) {
        double a = X[i] - c0, b = Y[i] - c1, e = Z[i] - c2, s = a * u0 + b * u1 + e * u2; s = s < -hl ? -hl : s; s = s > hl ? hl : s;
        a -= s * u0; b -= s * u1; e -= s * u2; double w = a * a + b * b + e * e; m = w < m ? w : m;
    }
    return sqrt(m) - r;
}
static void cen(const Geo *g, long l, const double *T, double *o)
{
    const double *c = g->C[l]; for (int k = 0; k < 3; k++) o[k] = T[4 * k] * c[0] + T[4 * k + 1] * c[1] + T[4 * k + 2] * c[2] + T[4 * k + 3];
}
static double pairN(const Geo *g, long x, long y, const double *Tx, const double *Ty, double best)
{   /* 兩連桿點雲的最近距離（不小於 best 時回 best）：y 的群轉到 x 的座標 */
    double M[9], t[3], d[3] = {Ty[3] - Tx[3], Ty[7] - Tx[7], Ty[11] - Tx[11]}; double b2 = best * best;
    for (int k = 0; k < 3; k++) {
        for (int j = 0; j < 3; j++) M[3 * k + j] = Tx[k] * Ty[j] + Tx[4 + k] * Ty[4 + j] + Tx[8 + k] * Ty[8 + j];
        t[k] = d[0] * Tx[k] + d[1] * Tx[4 + k] + d[2] * Tx[8 + k];
    }
    double lb[MG][MG]; long ny = g->ng[y], nx = g->ng[x]; double yc[MG][3];
    for (long j = 0; j < ny; j++) { const double *c = g->gc[y][j]; for (int k = 0; k < 3; k++) yc[j][k] = M[3 * k] * c[0] + M[3 * k + 1] * c[1] + M[3 * k + 2] * c[2] + t[k]; }
    for (long j = 0; j < ny; j++) for (long i = 0; i < nx; i++) {
        const double *c = g->gc[x][i]; double a = yc[j][0] - c[0], b = yc[j][1] - c[1], e = yc[j][2] - c[2]; lb[j][i] = sqrt(a * a + b * b + e * e) - g->gr[y][j] - g->gr[x][i];
    }
    for (;;) {
        double m = 1e300; long J = -1, I = -1;
        for (long j = 0; j < ny; j++) for (long i = 0; i < nx; i++) if (lb[j][i] < m) { m = lb[j][i]; J = j; I = i; }
        if (J < 0 || m >= best) break;
        lb[J][I] = 1e301;
        const double *X = g->P[x][0], *Y = g->P[x][1], *Z = g->P[x][2]; long a0 = g->g0[x][I], a1 = g->g0[x][I + 1];
        for (long q = g->g0[y][J]; q < g->g0[y][J + 1]; q++) {
            double px = g->P[y][0][q], py = g->P[y][1][q], pz = g->P[y][2][q];
            double X0 = M[0] * px + M[1] * py + M[2] * pz + t[0], Y0 = M[3] * px + M[4] * py + M[5] * pz + t[1], Z0 = M[6] * px + M[7] * py + M[8] * pz + t[2], w = b2;
            for (long i = a0; i < a1; i++) { double a = X[i] - X0, b = Y[i] - Y0, e = Z[i] - Z0, s = a * a + b * b + e * e; w = s < w ? s : w; }
            b2 = w;
        }
        best = sqrt(b2) < best ? sqrt(b2) : best;
    }
    return best;
}
/* 把手：T_WH(phi)＝Rz[−(phi−phi0)]·T_WH0；立柱與橫桿同 PG.handle_shapes */
static void hpose(const double *T0, double a, double *T)
{
    double c = cos(-a), s = sin(-a), Z[16] = {c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}; mul(Z, T0, T);
}
/* sh[S][15]＝中心 3、R 9、半長 3（靜態方盒，不含門扇）；lv＝底盤高度帶；rk＝名稱字典序（同值時同 Python 的 tuple min）；leaf 同格式（phi＝0 的資產座標）
   out：env, base, self, shell；who：env 的（連桿、形狀；形狀 0＝門扇、1..S＝靜態、−1−k＝立柱 k、−100＝橫桿）、base 的形狀 */
int clear_one(const Geo *g, const double *x, const double *T0, double phi0, const double *fq, const double *sh, const unsigned char *lv, const long *rk, long S, const double *leaf, long leaf_rk, int do_self, double *out, long *who)
{
    static __thread double T[ML][16]; double Cw[ML][3], H[16], lf[15], pc[4][3], RP[9], u[3], hc[3]; double phi = x[9];
    const double *Sc[MS + 5]; double pst[4][15]; long id[MS + 5], ns = 0; if (S > MS) return 1;
    fk(g, x, T);
    for (long l = 0; l < g->nl; l++) if (g->finger[l]) { double f = g->finger[l] > 0 ? fq[0] : fq[1]; if (f != 0.0) for (int k = 0; k < 3; k++) T[l][4 * k + 3] += (double)g->finger[l] * f * T[l][4 * k + 1]; }
    /* 門扇：以絕對門角轉 */
    double c = cos(-phi), s = sin(-phi), Rp[9] = {c, -s, 0, s, c, 0, 0, 0, 1};
    for (int k = 0; k < 3; k++) lf[k] = Rp[3 * k] * leaf[0] + Rp[3 * k + 1] * leaf[1] + Rp[3 * k + 2] * leaf[2];
    memcpy(lf + 3, Rp, sizeof Rp); memcpy(lf + 12, leaf + 12, 3 * sizeof(double));
    hpose(T0, phi - phi0, H); for (int a = 0; a < 3; a++) { for (int b = 0; b < 3; b++) RP[3 * a + b] = H[4 * a + b]; hc[a] = H[4 * a + 3]; u[a] = H[4 * a]; }
    Sc[ns] = lf; id[ns++] = 0;
    /* 附近的靜態方盒（底盤中心 1.6 m 內） */
    double bb = 1e300; long bw = -1, brk = 0; double ps[3] = {x[0], x[1], 0.0};
    if (lf[2] - lf[14] < g->top_z) { ps[2] = lf[2]; bb = box1(ps, lf, lf + 3, lf + 12) - g->RB; bw = 0; brk = leaf_rk; }
    for (long i = 0; i < S; i++) {
        const double *q = sh + 15 * i; ps[2] = q[2]; double d = box1(ps, q, q + 3, q + 12); if (!(d < 1.6)) continue;
        Sc[ns] = q; id[ns++] = i + 1;
        if (lv[i]) { double v = d - g->RB; if (bw < 0 || v < bb || (v == bb && rk[i] < brk)) { bb = v; bw = i + 1; brk = rk[i]; } }
    }
    if (bw < 0) return 2;                         /* 原式此時丟例外：交回 Python */
    for (long k = 0; k < g->npost; k++) {
        for (int a = 0; a < 3; a++) pc[k][a] = hc[a] + (RP[3 * a] * g->post_u[k] + RP[3 * a + 1] * g->post_off + RP[3 * a + 2] * 0.0);
        memcpy(pst[k], pc[k], 3 * sizeof(double)); memcpy(pst[k] + 3, RP, 9 * sizeof(double)); memcpy(pst[k] + 12, g->post_h, 3 * sizeof(double)); Sc[ns] = pst[k]; id[ns++] = -1 - k;
    }
    /* 環境：下界由小到大，下界不小於目前最小值就停 */
    double lb[ML * (MS + 6)]; long nc = 0, cl[ML * (MS + 6)], cs[ML * (MS + 6)];
    for (long a = 0; a < g->narm; a++) {
        long l = g->arm[a]; cen(g, l, T[l], Cw[l]);
        for (long j = 0; j < ns; j++) { lb[nc] = box1(Cw[l], Sc[j], Sc[j] + 3, Sc[j] + 12) - g->R[l]; cl[nc] = l; cs[nc++] = j; }
        if (!g->tool[l]) { lb[nc] = bar1(Cw[l], hc, u, g->bar_hl, g->bar_r) - g->R[l]; cl[nc] = l; cs[nc++] = -1; }
    }
    double env = 1e300; long wl = -1, ws = 0;
    for (;;) {
        double m = 1e300; long J = -1; for (long i = 0; i < nc; i++) if (lb[i] < m) { m = lb[i]; J = i; }
        if (J < 0 || m >= env) break;
        lb[J] = 1e301; long l = cl[J]; double d = cs[J] < 0 ? barN(g, l, T[l], hc, u, g->bar_hl, g->bar_r) : boxN(g, l, T[l], Sc[cs[J]], Sc[cs[J]] + 3, Sc[cs[J]] + 12);
        if (d < env) { env = d; wl = l; ws = cs[J] < 0 ? -100 : id[cs[J]]; }
    }
    double sc = 1e300;
    if (do_self) {
        double pl[ML * ML]; for (long l = 0; l < g->nl; l++) cen(g, l, T[l], Cw[l]);
        for (long i = 0; i < g->npair; i++) { long a = g->pair[i][0], b = g->pair[i][1]; double p0 = Cw[a][0] - Cw[b][0], p1 = Cw[a][1] - Cw[b][1], p2 = Cw[a][2] - Cw[b][2]; pl[i] = sqrt(p0 * p0 + p1 * p1 + p2 * p2) - g->R[a] - g->R[b]; }
        for (;;) {
            double m = 1e300; long J = -1; for (long i = 0; i < g->npair; i++) if (pl[i] < m) { m = pl[i]; J = i; }
            if (J < 0 || m >= sc) break;
            pl[J] = 1e301; sc = pairN(g, g->pair[J][0], g->pair[J][1], T[g->pair[J][0]], T[g->pair[J][1]], sc > 1e150 ? 1e150 : sc);
        }
    }
    out[0] = env; out[1] = bb; out[2] = sc; out[3] = barN(g, g->ishell, T[g->ishell], hc, u, g->bar_hl, g->bar_r); who[0] = wl; who[1] = ws; who[2] = bw;
    return 0;
}
/* 收納盒：同 rear_bin.bin_dist（手指不張開的連桿位姿） */
int bin_one(const Geo *g, const double *x, const double *b, double cap, double *out, long *who)
{
    static __thread double T[ML][16]; double lb[ML], c[3], best = 1e300, m0 = 1e300; long w0 = -1, wb = -1; fk(g, x, T);
    for (long a = 0; a < g->narm; a++) { long l = g->arm[a]; cen(g, l, T[l], c); lb[a] = box1(c, b, b + 3, b + 12) - g->R[l]; if (lb[a] < m0) { m0 = lb[a]; w0 = l; } }
    for (;;) {
        double m = 1e300; long J = -1; for (long a = 0; a < g->narm; a++) if (lb[a] < m) { m = lb[a]; J = a; }
        if (J < 0 || m >= (best < cap ? best : cap)) break;
        lb[J] = 1e301; double d = boxN(g, g->arm[J], T[g->arm[J]], b, b + 3, b + 12); if (d < best) { best = d; wb = g->arm[J]; }
    }
    out[0] = wb >= 0 ? best : m0; who[0] = wb >= 0 ? wb : w0; return 0;
}
double finger_bar(const Geo *g, const double *x, const double *T0, double phi0, const double *fq)
{   /* 兩指到橫桿（同 door_exit_ctrl.finger_bar） */
    static __thread double T[ML][16]; double H[16], hc[3], u[3], m = 1e300; fk(g, x, T); hpose(T0, x[9] - phi0, H);
    for (int a = 0; a < 3; a++) { hc[a] = H[4 * a + 3]; u[a] = H[4 * a]; }
    for (int i = 0; i < 2; i++) { long l = g->ifb[i]; for (int k = 0; k < 3; k++) T[l][4 * k + 3] += (double)g->finger[l] * fq[i] * T[l][4 * k + 1]; double d = barN(g, l, T[l], hc, u, g->bar_hl, g->bar_r); if (d < m) m = d; }
    return m;
}
long geo_size(void) { return (long)sizeof(Geo); }
