// 避障對照台的快速部分：光達射線、障礙圖層更新、A*（同 Smac 2D 的代價公式）、路徑平滑。格點 row 0 在下（y 最小）。
#include <math.h>
#include <stdlib.h>
#include <string.h>
#define IDX(r,c) ((size_t)(r)*W+(c))

void raycast(const float *dist, int H, int W, double res, double ox, double oy, double x, double y, double yaw,
             int n, double amin, double ainc, double rmax, const double *circ, int nc, const double *box, int nb, double *out) {
  for (int i = 0; i < n; i++) {
    double a = yaw + amin + i * ainc, cx = cos(a), sx = sin(a), t = 0.0, best = INFINITY;
    while (t < rmax) {
      int c = (int)floor((x + t * cx - ox) / res), r = (int)floor((y + t * sx - oy) / res);
      if (r < 0 || r >= H || c < 0 || c >= W) break;
      double d = dist[IDX(r, c)];
      if (d < 0.5 * res) { best = t; break; }
      double s = d - 0.75 * res; t += s > 0.3 * res ? s : 0.3 * res;
    }
    for (int k = 0; k < nc; k++) {
      double dx = circ[3*k] - x, dy = circ[3*k+1] - y, R = circ[3*k+2], b = dx * cx + dy * sx, q = dx * dx + dy * dy - b * b;
      if (b <= 0 || q > R * R) continue;
      double h = b - sqrt(R * R - q); if (h > 0 && h < best) best = h;
    }
    for (int k = 0; k < nb; k++) {   // x y hx hy yaw
      const double *B = box + 5 * k; double cb = cos(-B[4]), sb = sin(-B[4]), px = x - B[0], py = y - B[1];
      double lx = cb * px - sb * py, ly = sb * px + cb * py, dx = cb * cx - sb * sx, dy = sb * cx + cb * sx, t0 = -INFINITY, t1 = INFINITY;
      if (fabs(dx) < 1e-12) { if (fabs(lx) > B[2]) continue; } else { double u = (-B[2]-lx)/dx, v = (B[2]-lx)/dx; if (u > v) { double z=u;u=v;v=z; } if (u>t0) t0=u; if (v<t1) t1=v; }
      if (fabs(dy) < 1e-12) { if (fabs(ly) > B[3]) continue; } else { double u = (-B[3]-ly)/dy, v = (B[3]-ly)/dy; if (u > v) { double z=u;u=v;v=z; } if (u>t0) t0=u; if (v<t1) t1=v; }
      if (t0 <= t1 && t0 > 0 && t0 < best) best = t0;
    }
    out[i] = best < rmax ? best : INFINITY;
  }
}

void mark(unsigned char *M, int H, int W, double res, double ox, double oy, double x, double y, double yaw,
          int n, double amin, double ainc, const double *rg, double clr_max, double mark_max) {
  for (int i = 0; i < n; i++) {                                     // 先清
    if (!isfinite(rg[i])) continue;                                 // 無回波（含車體柱子的盲區）不清：同 Nav2 ObstacleLayer（inf_is_valid 預設 false）
    double a = yaw + amin + i * ainc, cx = cos(a), sx = sin(a), e = rg[i] < clr_max ? rg[i] - 0.5 * res : clr_max;
    for (double t = 0; t < e; t += 0.5 * res) {
      int c = (int)floor((x + t * cx - ox) / res), r = (int)floor((y + t * sx - oy) / res);
      if (r >= 0 && r < H && c >= 0 && c < W) M[IDX(r, c)] = 0;
    }
  }
  for (int i = 0; i < n; i++) if (isfinite(rg[i]) && rg[i] <= mark_max) {
    double a = yaw + amin + i * ainc;
    int c = (int)floor((x + rg[i] * cos(a) - ox) / res), r = (int)floor((y + rg[i] * sin(a) - oy) / res);
    if (r >= 0 && r < H && c >= 0 && c < W) M[IDX(r, c)] = 1;
  }
}

typedef struct { float f; int i; } Node;
static void push(Node *h, int *n, Node x) { int i = (*n)++; while (i > 0) { int p = (i - 1) / 2; if (h[p].f <= x.f) break; h[i] = h[p]; i = p; } h[i] = x; }
static Node pop(Node *h, int *n) { Node r = h[0], x = h[--(*n)]; int i = 0; for (;;) { int c = 2 * i + 1; if (c >= *n) break; if (c + 1 < *n && h[c+1].f < h[c].f) c++; if (h[c].f >= x.f) break; h[i] = h[c]; i = c; } h[i] = x; return r; }

int astar(const unsigned char *cost, int H, int W, int sr, int sc, int gr, int gc, double mult, int *out, int cap) {
  size_t N = (size_t)H * W; if (cost[IDX(sr,sc)] >= 253) return -1; if (cost[IDX(gr,gc)] >= 253) return -2;
  float *g = malloc(N * sizeof(float)); int *par = malloc(N * sizeof(int)); unsigned char *cl = calloc(N, 1); Node *h = malloc((8 * N + 8) * sizeof(Node)); int hn = 0, ret = 0;
  for (size_t i = 0; i < N; i++) g[i] = INFINITY;
  int s = IDX(sr, sc), goal = IDX(gr, gc); g[s] = 0; par[s] = -1; push(h, &hn, (Node){0, s});
  static const int dr[8] = {0,0,1,-1,1,1,-1,-1}, dc[8] = {1,-1,0,0,1,-1,1,-1};
  while (hn) {
    int u = pop(h, &hn).i; if (cl[u]) continue; cl[u] = 1; if (u == goal) { ret = 1; break; }
    int r = u / W, c = u % W;
    for (int k = 0; k < 8; k++) {
      int nr = r + dr[k], nc = c + dc[k]; if (nr < 0 || nr >= H || nc < 0 || nc >= W) continue;
      int v = IDX(nr, nc); if (cl[v] || cost[v] >= 253) continue;
      float w = (k < 4 ? 1.0f : 1.41421356f) * (1.0f + (float)mult * cost[v] / 252.0f), ng = g[u] + w;
      if (ng < g[v]) { g[v] = ng; par[v] = u; push(h, &hn, (Node){ng + (float)hypot(nr - gr, nc - gc), v}); }
    }
  }
  int m = 0;
  if (ret) { for (int u = goal; u >= 0 && m < cap; u = par[u]) out[m++] = u; for (int i = 0; i < m / 2; i++) { int z = out[i]; out[i] = out[m-1-i]; out[m-1-i] = z; } }
  free(g); free(par); free(cl); free(h); return m;
}

int smooth(double *P, int n, const unsigned char *cost, int H, int W, double res, double ox, double oy, double ws, double wd, int its) {
  double *X = malloc(2 * n * sizeof(double)), *L = malloc(2 * n * sizeof(double)); memcpy(X, P, 2 * n * sizeof(double)); int k;
  for (k = 0; k < its; k++) {
    double ch = 0; memcpy(L, P, 2 * n * sizeof(double));
    for (int i = 1; i < n - 1; i++) for (int j = 0; j < 2; j++) { double y = P[2*i+j], z = y + wd * (X[2*i+j] - y) + ws * (P[2*i+2+j] + P[2*i-2+j] - 2 * y); ch += fabs(z - y); P[2*i+j] = z; }
    int bad = 0;
    for (int i = 1; i < n - 1 && !bad; i++) { int c = (int)floor((P[2*i] - ox) / res), r = (int)floor((P[2*i+1] - oy) / res); if (r < 0 || r >= H || c < 0 || c >= W || cost[IDX(r,c)] >= 253) bad = 1; }
    if (bad) { memcpy(P, L, 2 * n * sizeof(double)); break; }
    if (ch < 1e-6) break;
  }
  free(X); free(L); return k;
}
