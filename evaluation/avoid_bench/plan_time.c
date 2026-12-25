// 有時間的局部規劃（原型）：狀態＝(時間層, 列, 行)；行人照等速往前推，時間越後面越不確定。視窗外接「靜態地圖到終點的剩餘代價」。
#include <math.h>
#include <stdlib.h>
#include <string.h>
typedef struct { float f; int i; } Node;
static void push(Node *h, int *n, Node x) { int i = (*n)++; while (i > 0) { int p = (i - 1) / 2; if (h[p].f <= x.f) break; h[i] = h[p]; i = p; } h[i] = x; }
static Node pop(Node *h, int *n) { Node r = h[0], x = h[--(*n)]; int i = 0; for (;;) { int c = 2 * i + 1; if (c >= *n) break; if (c + 1 < *n && h[c+1].f < h[c].f) c++; if (h[c].f >= x.f) break; h[i] = h[c]; i = c; } h[i] = x; return r; }
static const int DR[9] = {0,0,1,-1,1,1,-1,-1,0}, DC[9] = {1,-1,0,0,1,-1,1,-1,0};

// 從終點往外算：每格到終點的代價（單位：格；走一格 1×(1＋mult·cost/252)）
int togo(const unsigned char *cost, int H, int W, int gr, int gc, double mult, float *g) {
  size_t N = (size_t)H * W; for (size_t i = 0; i < N; i++) g[i] = INFINITY;
  if (cost[(size_t)gr * W + gc] >= 253) return -2;
  unsigned char *cl = calloc(N, 1); Node *h = malloc((8 * N + 8) * sizeof(Node)); int hn = 0; g[(size_t)gr * W + gc] = 0; push(h, &hn, (Node){0, gr * W + gc});
  while (hn) {
    int u = pop(h, &hn).i; if (cl[u]) continue; cl[u] = 1; int r = u / W, c = u % W; float wu = 1.0f + (float)mult * cost[u] / 252.0f;
    for (int k = 0; k < 8; k++) { int nr = r + DR[k], nc = c + DC[k]; if (nr < 0 || nr >= H || nc < 0 || nc >= W) continue; size_t v = (size_t)nr * W + nc; if (cl[v] || cost[v] >= 253) continue;
      float ng = g[u] + (k < 4 ? 1.0f : 1.41421356f) * wu; if (ng < g[v]) { g[v] = ng; push(h, &hn, (Node){ng, (int)v}); } }
  }
  free(cl); free(h); return 0;
}

// ped：np×5（x y vx vy r）。回傳點數；out＝(x,y,t)。par：v 車速、R 車半徑、dh 硬邊界、ds 軟邊界、ws 軟代價權重、th 硬邊界只管到幾秒、ww 停著等的代價倍率
int plan_t(const unsigned char *cost, int H, int W, double res, double ox, double oy, const float *tg, double sx, double sy, int gr, int gc, const double *ped, int np, const double *par, double mult, int HW, int NT, double *out, int cap) {
  double v = par[0], R = par[1], dh = par[2], ds = par[3], ws = par[4], th = par[5], ww = par[6], h2 = 2 * res, dl = h2 / v / 2;   // 一步 0.10 m；一層＝半步的時間
  int sr = (int)floor((sy - oy) / res), sc = (int)floor((sx - ox) / res), S = 2 * HW + 1, L = S * S; size_t N = (size_t)L * (NT + 4);
  float *g = malloc(N * sizeof(float)); int *par_ = malloc(N * sizeof(int)); unsigned char *cl = calloc(N, 1); Node *q = malloc((9 * (size_t)60000 + 9 * N / 4 + 16) * sizeof(Node)); int qn = 0; size_t qcap = 9 * (size_t)60000 + 9 * N / 4;
  for (size_t i = 0; i < N; i++) g[i] = INFINITY;
  int s0 = HW * S + HW; g[s0] = 0; par_[s0] = -1; push(q, &qn, (Node){0, s0}); int end = -1;
  float cell = (float)(res / v);                                     // 靜態代價一格換成秒
  while (qn) {
    int u = pop(q, &qn).i; if (cl[u]) continue; cl[u] = 1; int t = u / L, i = (u % L) / S, j = u % S; int r = sr + 2 * (i - HW), c = sc + 2 * (j - HW);
    if (t >= NT || (abs(r - gr) <= 2 && abs(c - gc) <= 2)) { end = u; break; }
    for (int k = 0; k < 9; k++) {
      int ni = i + DR[k], nj = j + DC[k], nt = t + (k < 4 || k == 8 ? 2 : 3); if (ni < 0 || ni >= S || nj < 0 || nj >= S) { continue; }
      int nr = r + 2 * DR[k], nc = c + 2 * DC[k]; if (nr < 0 || nr >= H || nc < 0 || nc >= W) continue;
      size_t a = (size_t)nr * W + nc, m = (size_t)(r + DR[k]) * W + c + DC[k]; if (k != 8 && (cost[a] >= 253 || cost[m] >= 253)) continue; if (!isfinite(tg[a])) continue;
      size_t w = (size_t)nt * L + ni * S + nj; if (cl[w]) continue;
      double x = ox + (nc + 0.5) * res, y = oy + (nr + 0.5) * res, tt = nt * dl, x0 = ox + (c + 0.5) * res, y0 = oy + (r + 0.5) * res, t0 = t * dl, pen = 0; int bad = 0;
      for (int p = 0; p < np && !bad; p++) { const double *P = ped + 5 * p; double d = hypot(x - P[0] - P[2] * tt, y - P[1] - P[3] * tt) - P[4] - R, d0 = hypot(x0 - P[0] - P[2] * t0, y0 - P[1] - P[3] * t0) - P[4] - R;
        if (d < dh && tt < th && d < d0) bad = 1; if (d < ds) pen += ws * (ds - (d > 0 ? d : 0)) / ds; }
      if (bad) continue;
      double st = (k < 4 ? 2.0 : 2.828427) * cell * (1.0 + mult * 0.5 * (cost[a] + cost[m]) / 252.0); if (k == 8) st = 2.0 * cell * ww;
      float ng = g[u] + (float)(st + pen * (nt - t) * dl); if (ng < g[w] && (size_t)qn < qcap) { g[w] = ng; par_[w] = u; push(q, &qn, (Node){ng + tg[a] * cell, (int)w}); }
    }
  }
  int n = 0; if (end >= 0) { for (int u = end; u >= 0 && n < cap; u = par_[u]) { int t = u / L, i = (u % L) / S, j = u % S; out[3*n] = ox + (sc + 2 * (j - HW) + 0.5) * res; out[3*n+1] = oy + (sr + 2 * (i - HW) + 0.5) * res; out[3*n+2] = t * dl; n++; }
    for (int i = 0; i < n / 2; i++) for (int k = 0; k < 3; k++) { double z = out[3*i+k]; out[3*i+k] = out[3*(n-1-i)+k]; out[3*(n-1-i)+k] = z; } }
  free(g); free(par_); free(cl); free(q); return n;
}

// 從某格沿剩餘代價往下走到終點（接在局部規劃後面）
int descend(const float *tg, int H, int W, int r, int c, int *out, int cap) {
  int n = 0; while (n < cap) { out[n++] = r * W + c; float b = tg[(size_t)r * W + c]; if (b <= 0) break; int br = -1, bc = -1; for (int k = 0; k < 8; k++) { int nr = r + DR[k], nc = c + DC[k]; if (nr < 0 || nr >= H || nc < 0 || nc >= W) continue; float z = tg[(size_t)nr * W + nc]; if (z < b) { b = z; br = nr; bc = nc; } } if (br < 0) break; r = br; c = bc; }
  return n;
}
