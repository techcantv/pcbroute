// pcbroute-hard: the slow, thorough router (tools/pcbroute_hard.py writes its input, runs it and reads its output).
// Every net is first routed alone, all at once; nets that collide are then rerouted at rising prices for contested space,
// connections still missing are repaired by chains (others move out of the way), then clean-up passes take vias and turns out.
// Geometry is exact: two tracks on the grid are never closer than between a point of one and a point, or the middle of a
// diagonal step, of the other, so points and middles are kept apart by the clearance itself (U, UM); pads are no grid shapes,
// steps that pass too close to one between two free points are listed (edges). Units: um, DSN axes.
//   pcbroute-hard IN.txt OUT.txt rounds seconds threads reach near via passes cleanvia
// rounds < 0: only count the connections no route can make on this grid. reach (mm), near: a cell where nets collide costs
// `near` more after the round, a cell d away near * (1 - d / reach). via, cleanvia (mm): what a via costs in the routing and
// in the clean-up. Environment: NNPOUR (price per mm of a track through another net's pour; 0: pours are walls), NNDIR (preferred
// direction, + along x on the first layer), NNRESCUE (seconds for the repair chains), NNMEND (join pours the tracks cut up).
// Build: make hard (g++ -O2 -ffp-contract=off -std=c++20 -pthread; contraction off: every CPU gives the same routes)
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <queue>
#include <thread>
#include <unordered_map>
#include <vector>
using namespace std;
typedef vector<int32_t> VI;
struct Shape { double r; int poly; vector<double> s; double x0, y0, x1, y1; };
struct Item { int kind, net, layer, group; Shape sh; };        // kind 0 pad, 3 plane
static double segd(double x, double y, const double* s) {
    double dx = s[2] - s[0], dy = s[3] - s[1], l = dx * dx + dy * dy;
    double t = l > 0 ? max(0.0, min(1.0, ((x - s[0]) * dx + (y - s[1]) * dy) / l)) : 0;
    return hypot(x - s[0] - t * dx, y - s[1] - t * dy);
}
static double dist(const Shape& a, double x, double y) {       // to the shape's copper, 0 inside
    double d = 1e18; bool in = false;
    for (size_t k = 0; k + 3 < a.s.size(); k += 4) {
        const double* s = &a.s[k];
        d = min(d, segd(x, y, s));
        if (a.poly && ((s[1] > y) != (s[3] > y)) && x < s[0] + (y - s[1]) * (s[2] - s[0]) / (s[3] - s[1])) in = !in;
    }
    return in ? 0 : max(0.0, d - a.r);
}
static double segseg(const double* a, const double* b) {
    auto side = [](const double* s, double x, double y) { return (s[2] - s[0]) * (y - s[1]) - (s[3] - s[1]) * (x - s[0]); };
    const double p = side(a, b[0], b[1]), q = side(a, b[2], b[3]), u = side(b, a[0], a[1]), v = side(b, a[2], a[3]);
    if (((p > 0) != (q > 0)) && ((u > 0) != (v > 0))) return 0;
    return min({segd(a[0], a[1], b), segd(a[2], a[3], b), segd(b[0], b[1], a), segd(b[2], b[3], a)});
}
static double sdist(const Shape& a, const double* g) {         // a step to the shape's copper; both its ends are outside
    double d = 1e18; for (size_t k = 0; k + 3 < a.s.size(); k += 4) d = min(d, segseg(&a.s[k], g)); return max(0.0, d - a.r); }
static FILE* fi;
static double num() { double v; if (fscanf(fi, "%lf", &v) != 1) { fprintf(stderr, "bad input\n"); exit(1); } return v; }
static Shape rdshape() {
    Shape a; a.r = num(); a.poly = int(num()); int n = int(num()); a.s.resize(4 * n);
    a.x0 = a.y0 = 1e18; a.x1 = a.y1 = -1e18;
    for (int k = 0; k < 4 * n; ++k) {
        a.s[k] = num();
        if (k % 2) a.y0 = min(a.y0, a.s[k]), a.y1 = max(a.y1, a.s[k]); else a.x0 = min(a.x0, a.s[k]), a.x1 = max(a.x1, a.s[k]);
    }
    a.x0 -= a.r; a.y0 -= a.r; a.x1 += a.r; a.y1 += a.r;
    return a;
}
int L, NX, NY; size_t N; double hh, X0, Y0;
double px(int i) { return X0 + i * hh; }
double py(int j) { return Y0 + j * hh; }
struct Net { int cls, pins; vector<vector<int>> comp; vector<int> thru; vector<vector<int>> paths; vector<vector<uint8_t>> neck;
             vector<pair<int,int>> st; bool open = false; vector<int> had; vector<uint8_t> pour; };      // had: vias down already; pour: per piece, is it one
static int NT = 1;
template <class F> static void par(size_t n, F&& fn) {          // fn(index, thread)
    if (NT < 2 || n < 2) { for (size_t k = 0; k < n; ++k) fn(k, 0); return; }
    atomic<size_t> nx{0}; vector<thread> th;
    for (int t = 0; t < int(min(n, size_t(NT))); ++t) th.emplace_back([&, t] { for (size_t k; (k = nx++) < n;) fn(k, t); });
    for (auto& t : th) t.join();
}
struct Node { float D; int32_t P; uint32_t seen; float F; };       // F: the price of standing here, kept for the whole search
// A* queue: buckets of 0.02 cost units, newest first inside one (no sorting, goes deep on ties); a heap past the last bucket
struct Buckets {
    typedef pair<float,int32_t> Q; static constexpr int M = 1 << 18;
    vector<vector<Q>> b; vector<int> used; priority_queue<Q, vector<Q>, greater<Q>> far; int cur = 0; size_t n = 0;
    void clear() { for (int k : used) b[k].clear(); used.clear(); far = {}; cur = M; n = 0; if (b.empty()) b.resize(M); }
    void push(float f, int32_t u) { ++n; const float x = f * 50; if (x >= M) { far.push({f, u}); return; }
        const int k = int(x); if (b[k].empty()) used.push_back(k); b[k].push_back({f, u}); if (k < cur) cur = k; }
    bool empty() const { return !n; }
    Q pop() { --n; while (cur < M && b[cur].empty()) ++cur; if (cur == M) { Q q = far.top(); far.pop(); return q; } Q q = b[cur].back(); b[cur].pop_back(); return q; }
};
struct Ctx { Buckets pq; vector<Node> nd; vector<uint32_t> goal, tm, ov; uint32_t og = 0, gs = 0, gg = 0, tg = 0; long pops = 0; };   // one search thread's memory
int main(int argc, char** argv) {
    auto t0 = chrono::steady_clock::now();
    auto now = [&] { return chrono::duration<double>(chrono::steady_clock::now() - t0).count(); };
    fi = fopen(argv[1], "r");
    if (argc < 11 || !fi) { fprintf(stderr, "usage: pcbroute-hard IN.txt OUT.txt rounds seconds threads reach near via passes cleanvia\n"); return 1; }
    const int rounds = atoi(argv[3]); const double limit = atof(argv[4]); NT = max(1, atoi(argv[5])); const size_t batch = 1;
    const double reach = atof(argv[6]); const float near = float(atof(argv[7])), charge0 = 0.5f; const int passes = atoi(argv[9]);
    L = int(num()); hh = num(); X0 = num(); Y0 = num(); NX = int(num()); NY = int(num()); N = size_t(NX) * NY;
    const double edge = num();
    int nc = int(num()); vector<double> cw(nc), cc(nc), vD(nc), vH(nc); vector<int> lm(nc);      // per class: width, clearance, via, its drill, layers (bits)
    for (int k = 0; k < nc; ++k) cw[k] = num(), cc[k] = num(), vD[k] = num(), vH[k] = num(), lm[k] = int(num());
    int nn = int(num()); vector<Net> nets(nn);
    for (auto& n : nets) n.cls = int(num()), n.pins = int(num());
    int ni = int(num()); vector<Item> items(ni);
    for (auto& t : items) { t.kind = int(num()); t.net = int(num()); t.layer = int(num()); t.group = int(num()); t.sh = rdshape(); }
    int nk = int(num()); vector<Item> keeps(nk);
    for (auto& t : keeps) { t.layer = int(num()); t.kind = int(num()); t.group = int(num()); t.sh = rdshape(); }  // kind wires, group vias
    Shape outl = rdshape();
    double minw = 0, h2h = 0, hclr = 0; vector<double> own(ni, 0.0); struct Hole { double x, y, d; }; vector<Hole> holes; char mark_ = 0;
    if (fscanf(fi, " %c", &mark_) == 1 && mark_ == 'R') { minw = num(); h2h = num(); hclr = num(); for (auto& o : own) o = num();
        holes.resize(int(num())); for (auto& h : holes) h.x = num(), h.y = num(), h.d = num(); }
    // A: areas where the project's custom rules allow less (tools/hard_rules.py). There a track always takes the narrow kind, whose
    // width and clearance are the area's; outside them no track is narrow. KiCad asks the smaller clearance of a pair if one is inside.
    struct Area { int outer; Shape sh; }; vector<Area> areas; double ca = 0, wa_ = 0;
    if (fscanf(fi, " %c", &mark_) == 1 && mark_ == 'A') { areas.resize(int(num())); for (auto& z : areas) { z.outer = int(num()); ca = max(ca, num()); wa_ = max(wa_, num()); z.sh = rdshape(); } mark_ = 'R'; } else mark_ = holes.empty() && !minw ? mark_ : 'R';
    const bool ruled = mark_ == 'R'; vector<double> cvia(nc, 0.0); if (ruled) for (int k = 0; k < nc; ++k) cvia[k] = hclr - (vD[k] - vH[k]) / 2;   // a via's least clearance
    auto hole2 = [&](int a, int b) { return ruled ? (vH[a] + vH[b]) / 2 + h2h : 0.0; };                              // two vias' least distance
    // widths: class k at full width, class nc + k necked (at least 100 um, at least half the width)
    int KK = 2 * nc; vector<double> w(KK), c(KK);
    for (int k = 0; k < nc; ++k) w[k] = cw[k], w[nc + k] = min(cw[k], max({100.0, cw[k] / 2, minw})), c[k] = c[nc + k] = cc[k];
    if (!areas.empty()) for (int k = 0; k < nc; ++k) w[nc + k] = min(cw[k], max(wa_, minw)), c[nc + k] = min(cc[k], ca);
    auto clr = [&](int a, int b) { return !areas.empty() && (a >= nc || b >= nc) ? min(c[a], c[b]) : max(c[a], c[b]); };      // between kinds a and b
    vector<uint8_t> inA(areas.empty() ? 0 : N * L, 0);
    for (auto& z : areas) for (int l = 0; l < L; ++l) if (!z.outer || l == 0 || l == L - 1) for (size_t q = 0; q < N; ++q) { const double x = X0 + hh * double(q % NX), y = Y0 + hh * double(q / NX); if (x >= z.sh.x0 && x <= z.sh.x1 && y >= z.sh.y0 && y <= z.sh.y1 && dist(z.sh, x, y) == 0) inA[l * N + q] = 1; }
    auto dear = [&](size_t u) { return !inA.empty() && inA[u] ? 1.f : 3.f; };                          // what a narrow mm costs
    vector<vector<VI>> T(KK, vector<VI>(L, VI(N, -1))); vector<VI> V(nc, VI(N, -1));
    auto stamp = [&](VI& M, const Shape& a, int net, double R) {
        int i0 = max(0, int(floor((a.x0 - R - X0) / hh))), i1 = min(NX - 1, int(ceil((a.x1 + R - X0) / hh)));
        int j0 = max(0, int(floor((a.y0 - R - Y0) / hh))), j1 = min(NY - 1, int(ceil((a.y1 + R - Y0) / hh)));
        for (int j = j0; j <= j1; ++j) for (int i = i0; i <= i1; ++i) {
            int32_t& o = M[size_t(j) * NX + i];
            if (o == -2 || (net >= 0 && o == net)) continue;
            if (dist(a, px(i), py(j)) < R - .02) o = (net >= 0 && o == -1) ? net : -2;
        }
    };
    // steps between two points that are far enough from a shape while the step is not: 4 a point (to +x, +y, +x+y, -x+y)
    const int EI[4] = {1, 0, 1, -1}, EJ[4] = {0, 1, 1, 1}; vector<vector<uint8_t>> EB(size_t(KK) * L, vector<uint8_t>(N, 0)); vector<unordered_map<uint64_t, int32_t>> EO(size_t(KK) * L);
    auto edges = [&](size_t map, const Shape& a, int net, double R) { const double R2 = sqrt(R * R + hh * hh / 2);
        int i0 = max(0, int(floor((a.x0 - R2 - X0) / hh)) - 1), i1 = min(NX - 1, int(ceil((a.x1 + R2 - X0) / hh)) + 1);
        int j0 = max(0, int(floor((a.y0 - R2 - Y0) / hh)) - 1), j1 = min(NY - 1, int(ceil((a.y1 + R2 - Y0) / hh)) + 1);
        const int W = i1 - i0 + 1; if (W < 1 || j1 < j0) return; vector<double> D(size_t(W) * (j1 - j0 + 1));
        for (int j = j0; j <= j1; ++j) for (int i = i0; i <= i1; ++i) D[size_t(j - j0) * W + i - i0] = dist(a, px(i), py(j));
        for (int j = j0; j <= j1; ++j) for (int i = i0; i <= i1; ++i) { const double d = D[size_t(j - j0) * W + i - i0]; if (d < R - .02) continue;
            for (int k = 0; k < 4; ++k) { const int x = i + EI[k], y = j + EJ[k]; if (x < i0 || x > i1 || y > j1) continue; const double e = D[size_t(y - j0) * W + x - i0]; if (e < R - .02 || min(d, e) > R2) continue;
                const double g[4] = {px(i), py(j), px(x), py(y)}; if (sdist(a, g) >= R - .02) continue;
                const size_t q = size_t(j) * NX + i; auto [it, fresh] = EO[map].try_emplace(uint64_t(q) * 4 + k, net >= 0 ? net : -2); if (!fresh && it->second != net) it->second = -2; EB[map][q] |= uint8_t(1 << k); } } };
    auto edge_ok = [&](size_t map, int q, int di, int dj, int a) {        // may net a make this step
        if (dj < 0 || (!dj && di < 0)) q += dj * NX + di, di = -di, dj = -dj; const int k = !dj ? 0 : !di ? 1 : di > 0 ? 2 : 3;
        return !(EB[map][q] >> k & 1) || EO[map].find(uint64_t(q) * 4 + k)->second == a; };
    par(NY, [&](size_t row, int) { for (size_t q = row * NX; q < (row + 1) * NX; ++q) {   // the board edge
        double x = px(q % NX), y = py(q / NX);
        Shape o = Shape(); (void)o;
        bool in = false; double d = 1e18;
        for (size_t k = 0; k + 3 < outl.s.size(); k += 4) {
            const double* s = &outl.s[k]; d = min(d, segd(x, y, s));
            if (((s[1] > y) != (s[3] > y)) && x < s[0] + (y - s[1]) * (s[2] - s[0]) / (s[3] - s[1])) in = !in;
        }
        for (int k = 0; k < KK; ++k) if (!in || d < w[k] / 2 + edge + 1) for (int l = 0; l < L; ++l) T[k][l][q] = -2;
        for (int k = 0; k < nc; ++k) if (!in || d < vD[k] / 2 + edge + 1) V[k][q] = -2;
    } });
    vector<vector<uint8_t>> T0(nc, vector<uint8_t>(areas.empty() ? 0 : N, 0)); if (!areas.empty()) for (int k = 0; k < nc; ++k) for (size_t q = 0; q < N; ++q) T0[k][q] = V[k][q] == -2;
    vector<VI> plane(L, VI(N, -1));                               // net of the plane at a cell (the smallest one wins)
    vector<int> po; for (int t = 0; t < ni; ++t) if (items[t].kind == 3) po.push_back(t);
    sort(po.begin(), po.end(), [&](int a, int b) { auto A = [&](int t) { auto& s = items[t].sh; return (s.x1 - s.x0) * (s.y1 - s.y0); }; return A(a) > A(b); });
    vector<vector<int>> pcell(ni);
    // NNPOUR: a pour is no wall, KiCad fills it round the tracks; a track through another net's costs this much more per mm
    const float pourp = getenv("NNPOUR") ? float(atof(getenv("NNPOUR"))) : 0.f; VI pourn(pourp > 0 ? N * L : 0, -1);
    for (int t : po) par(NY, [&](size_t row, int) { for (size_t q = row * NX; q < (row + 1) * NX; ++q) if (dist(items[t].sh, px(q % NX), py(q / NX)) == 0) plane[items[t].layer][q] = t; });
    for (int l = 0; l < L; ++l) for (size_t q = 0; q < N; ++q) if (plane[l][q] >= 0) {
        int n = items[plane[l][q]].net; pcell[plane[l][q]].push_back(int(l * N + q));
        if (pourp > 0) { pourn[l * N + q] = n; continue; }
        for (int k = 0; k < KK; ++k) { auto& o = T[k][l][q]; if (o == -1) o = n >= 0 ? n : -2; else if (o != n) o = -2; }
    }
    par(size_t(KK) * L + nc, [&](size_t map, int) { for (int ti = 0; ti < ni; ++ti) if (auto& t = items[ti]; t.kind != 3) {      // one thread per map, items in order
        double ci = max(cc[t.net >= 0 ? nets[t.net].cls : 0], own[ti]);         // copper without a net: the default class
        if (map < size_t(KK) * L) { int k = int(map / L); if (int(map % L) == t.layer) { const double R = w[k] / 2 + (k >= nc && !areas.empty() ? max(c[k], own[ti]) : max(c[k], ci)); stamp(T[k][t.layer], t.sh, t.net, R); edges(map, t.sh, t.net, R); } }
        else { int k = int(map - size_t(KK) * L); stamp(V[k], t.sh, t.net, vD[k] / 2 + max({cc[k], ci, cvia[k]})); }
    } });
    if (!areas.empty()) {                                        // vias in an area: its clearance to the pads of the area's layers
        for (int k = 0; k < nc; ++k) { VI M(N, -1); for (int ti = 0; ti < ni; ++ti) if (auto& t = items[ti]; t.kind != 3) { const bool o = t.layer == 0 || t.layer == L - 1;
                stamp(M, t.sh, t.net, vD[k] / 2 + max({o ? c[nc + k] : max(cc[k], cc[t.net >= 0 ? nets[t.net].cls : 0]), own[ti], cvia[k]})); }
            for (size_t q = 0; q < N; ++q) if ((inA[q] || inA[size_t(L - 1) * N + q])) { if (!T0[k][q]) V[k][q] = M[q]; } }
        for (int k = 0; k < nc; ++k) for (int l = 0; l < L; ++l) for (size_t q = 0; q < N; ++q) if (inA[l * N + q]) { T[k][l][q] = -3; } else T[nc + k][l][q] = -2; }
    for (auto& t : keeps) for (int l = 0; l < L; ++l) if (t.layer < 0 || t.layer == l) {
        // 2: a rule area, which copper may come up to; 1: anything else, a hole for one
        if (t.kind) for (int k = 0; k < KK; ++k) { const float d = w[k] / 2 + (t.kind == 2 ? 1 : c[k]); stamp(T[k][l], t.sh, -1, d); edges(size_t(k) * L + l, t.sh, -1, d); }
        if (t.group) for (int k = 0; k < nc; ++k) stamp(V[k], t.sh, -1, vD[k] / 2 + (t.group == 2 ? 0 : cc[k]) + 1);
    }
    for (auto& h : holes) for (int k = 0; k < nc; ++k) { const double R = (h.d + vH[k]) / 2 + h2h + 1; const int m = int(R / hh) + 1, hi = int(lround((h.x - X0) / hh)), hj = int(lround((h.y - Y0) / hh));   // no via there, whatever its net
        for (int j = max(0, hj - m); j <= min(NY - 1, hj + m); ++j) for (int i = max(0, hi - m); i <= min(NX - 1, hi + m); ++i) if (hypot(px(i) - h.x, py(j) - h.y) < R) V[k][size_t(j) * NX + i] = -2; }
    // a layer the class may not use: only its own pads and pours there
    for (int k = 0; k < nc; ++k) for (int l = 0; l < L; ++l) if (!(lm[k] >> l & 1)) for (int m : {k, nc + k}) for (size_t q = 0; q < N; ++q)
        if (auto& o = T[m][l][q]; o == -1 || o == -3) o = pourp > 0 && pourn[l * N + q] >= 0 ? pourn[l * N + q] : -2;
    // each net's pieces: pads (all layers of one pin together) and planes
    { vector<pair<pair<int,int>, int>> key; for (int t = 0; t < ni; ++t) if (items[t].net >= 0 && nets[items[t].net].pins) key.push_back({{items[t].net, items[t].group}, t});
      sort(key.begin(), key.end());
      for (size_t a = 0; a < key.size();) {
        size_t b = a; Net& n = nets[key[a].first.first]; vector<int> cells; int lays = 0;
        for (; b < key.size() && key[b].first == key[a].first; ++b) {
            auto& t = items[key[b].second]; ++lays;
            if (t.kind == 3) { cells.insert(cells.end(), pcell[key[b].second].begin(), pcell[key[b].second].end()); lays = 0; continue; }
            size_t before = cells.size();
            int i0 = max(0, int((t.sh.x0 - X0) / hh)), i1 = min(NX - 1, int((t.sh.x1 - X0) / hh) + 1), j0 = max(0, int((t.sh.y0 - Y0) / hh)), j1 = min(NY - 1, int((t.sh.y1 - Y0) / hh) + 1);
            double bd = 1e18; int bq = -1;
            for (int j = j0; j <= j1; ++j) for (int i = i0; i <= i1; ++i) {
                double d = dist(t.sh, px(i), py(j)); int q = int(t.layer * N + size_t(j) * NX + i);
                if (d == 0) cells.push_back(q); else if (d < bd) bd = d, bq = q;
            }
            if (cells.size() == before && bq >= 0) cells.push_back(bq);
        }
        if (lays > 1) for (int q : cells) if (size_t(q) < N) n.thru.push_back(q);
        if (cells.size()) n.comp.push_back(cells), n.pour.push_back(lays == 0);
        a = b;
      } }
    // a net with a pour starts from it (its biggest), so every pad looks for the plane first, not for the pad next to it
    for (auto& n : nets) { int k = -1; for (size_t i = 0; i < n.comp.size(); ++i) if (n.pour[i] && (k < 0 || n.comp[i].size() > n.comp[k].size())) k = int(i);
        if (k > 0) swap(n.comp[0], n.comp[k]), swap(n.pour[0], n.pour[k]); }
    // what the committed nets take from each width: how many nets block a cell for it
    vector<vector<vector<uint16_t>>> U(KK, vector<vector<uint16_t>>(L, vector<uint16_t>(N, 0))), UM = U; vector<vector<uint16_t>> UV(nc, vector<uint16_t>(N, 0));   // UM: the middle between i, j and i+1, j+1
    vector<float> hist(N * L, 0.f), histv(N, 0.f);
    vector<uint32_t> mark((2 * KK * L + nc) * 1ull * N, 0); uint32_t mk = 0;
    auto each = [&](int a, auto&& fn) {                           // every (map, cell) net a's copper takes
        Net& n = nets[a]; ++mk; int ka = n.cls;
        // the points (or middles) closer than R to a point (or a middle), rows dj = lo..hi, columns a..b of each, once for each
        // radius a net uses. h: 0 like to like, 1 a point's middles, -1 a middle's points (half a step off)
        struct Disc { int lo; vector<pair<int,int>> e; };
        auto shape_of = [&](double R, int h) { Disc d; const double r = (R - .02) / hh, o = h * .5; const int m = int(r) + 2; d.lo = 0; bool any = false;
            for (int dj = -m; dj <= m; ++dj) { const double t = r * r - (dj + o) * (dj + o); if (t <= 0) continue; const double z = sqrt(t); const int a = int(ceil(-z - o)), b = int(floor(z - o)); if (a > b) continue;
                if (!any) d.lo = dj, any = true; d.e.push_back({a, b}); } return d; };
        struct Set { Disc p, m, q; };                             // point to points, point to middles, middle to points
        auto set_of = [&](double R) { return Set{shape_of(R, 0), shape_of(R, 1), shape_of(R, -1)}; };
        vector<Set> dw[2], dv[2], vw, vv;                         // by neck: track to track, track to via; via to track, via to via
        for (int b = 0; b < 2; ++b) { double wa = w[b ? nc + ka : ka];
            for (int k = 0; k < KK; ++k) dw[b].push_back(set_of((wa + w[k]) / 2 + clr(b ? nc + ka : ka, k)));
            for (int k = 0; k < nc; ++k) dv[b].push_back(set_of((wa + vD[k]) / 2 + max(clr(b ? nc + ka : ka, k), cvia[k]))); }
        for (int k = 0; k < KK; ++k) vw.push_back(set_of((vD[ka] + w[k]) / 2 + max(clr(ka, k), cvia[ka])));
        for (int k = 0; k < nc; ++k) vv.push_back(set_of(max((vD[ka] + vD[k]) / 2 + max({c[ka], c[k], cvia[ka], cvia[k]}), hole2(ka, k))));
        // from: the cell before, whose same disc is down already (-1: none), so only what sticks out of it is visited
        auto disc = [&](size_t map, vector<uint16_t>& M, int q, const Disc& D, int from) {
            const int i = q % NX, j = q / NX, n_ = int(D.e.size()), pi = from < 0 ? 0 : from % NX, pj = from < 0 ? 0 : from / NX; uint32_t* mr = &mark[map * N]; uint16_t* Mr = M.data();
            for (int r = max(0, -j - D.lo); r < n_; ++r) { const int y = j + D.lo + r; if (y >= NY) break; const int x0 = max(0, i + D.e[r].first), x1 = min(NX - 1, i + D.e[r].second); const size_t row = size_t(y) * NX;
                auto span = [&](int s, int t) { for (int x = s; x <= t; ++x) { auto& z = mr[row + x]; if (z != mk) z = mk, fn(Mr[row + x]); } };
                const int pr = y - pj - D.lo;
                if (from >= 0 && pr >= 0 && pr < n_) { span(x0, min(x1, pi + D.e[pr].first - 1)); span(max(x0, pi + D.e[pr].second + 1), x1); } else span(x0, x1); }
        };
        const size_t MM = size_t(KK) * L + nc;                    // the middles' marks come after
        for (size_t p = 0; p < n.paths.size(); ++p) { int lastm = -1, lastb = 0; for (size_t s = 0; s < n.paths[p].size(); ++s) {
            const int u = n.paths[p][s], l = int(u / N), q = int(u % N), b = n.neck[p][s] ? 1 : 0;
            const bool same = s && n.paths[p][s - 1] / int(N) == l; const int from = same && (n.neck[p][s - 1] ? 1 : 0) == b ? int(n.paths[p][s - 1] % N) : -1;
            for (int k = 0; k < KK; ++k) disc(k * L + l, U[k][l], q, dw[b][k].p, from), disc(MM + k * L + l, UM[k][l], q, dw[b][k].m, from);
            for (int k = 0; k < nc; ++k) disc(KK * L + k, UV[k], q, dv[b][k].p, from);
            const int pq = same ? int(n.paths[p][s - 1] % N) : 0; const int di = same ? q % NX - pq % NX : 0, dj = same ? q / NX - pq / NX : 0;
            if (di && dj) { const int mi = min(q % NX, pq % NX) + NX * min(q / NX, pq / NX), mb = (b || n.neck[p][s - 1]) ? 1 : 0, mf = lastm >= 0 && lastb == mb ? lastm : -1;
                for (int k = 0; k < KK; ++k) disc(k * L + l, U[k][l], mi, dw[mb][k].q, mf);
                for (int k = 0; k < nc; ++k) disc(KK * L + k, UV[k], mi, dv[mb][k].q, mf);
                lastm = mi; lastb = mb; } else lastm = -1;
            if (s && !same && !binary_search(n.thru.begin(), n.thru.end(), q)) {
                for (int m = 0; m < L; ++m) for (int k = 0; k < KK; ++k) disc(k * L + m, U[k][m], q, vw[k].p, -1), disc(MM + k * L + m, UM[k][m], q, vw[k].m, -1);
                for (int k = 0; k < nc; ++k) disc(KK * L + k, UV[k], q, vv[k].p, -1);
            }
        } }
    };
    auto mid = [&](int q, int di, int dj) { return q + (di < 0 ? -1 : 0) + (dj < 0 ? -NX : 0); };      // the middle of the diagonal step from q
    auto add = [&](int a) { each(a, [](uint16_t& x) { ++x; }); };
    auto rip = [&](int a) { each(a, [](uint16_t& x) { --x; }); nets[a].paths.clear(); nets[a].neck.clear(); };
    // others' copper on the middle of a step (diagonal ones), and may net a pass the pads there; u, v: neighbours on one layer
    auto on_mid = [&](int u, int v, int k) { const int l = int(u / N), q = int(u % N), t = int(v % N), di = t % NX - q % NX, dj = t / NX - q / NX; return di && dj ? int(UM[k][l][mid(q, di, dj)]) : 0; };
    auto passes_ = [&](int u, int v, int k, int a) { const int l = int(u / N), q = int(u % N), t = int(v % N); return edge_ok(size_t(k) * L + l, q, t % NX - q % NX, t / NX - q / NX, a); };
    vector<Ctx> ctx(NT); vector<int32_t> thruof(N, -1);            // thruof: the net whose through-hole pad is at a cell
    // NNDIR: a preferred direction on each layer, alternating (+: along x on the first, -: along y); a straight step across it
    // costs that share more, a diagonal one half of it
    const float dirp = getenv("NNDIR") && L > 1 ? float(atof(getenv("NNDIR"))) : 0.f;
    auto dirf = [&](int l, int di, int dj) { if (dirp == 0.f) return 1.f; const float p = fabsf(dirp); if (di && dj) return 1.f + p / 2; const bool alongx = (l % 2 == 0) == (dirp > 0); return (dj == 0) == alongx ? 1.f : 1.f + p; };
    float VIA = float(atof(argv[8]));
    // a net with a pour of its own (GND over its plane) goes down to it by the nearest via, not along the surface: its vias stay cheap
    auto viac = [&](int a) { const Net& n = nets[a]; for (uint8_t p : n.pour) if (p) return min(VIA, 1.5f); return VIA; };                                      // mm
    // one net: join its pieces nearest first; hard: other nets' copper is a wall
    auto route = [&](int a, double pres, bool hard, Ctx& C) {
        Net& n = nets[a]; int ka = n.cls; n.open = false; const float vcost = viac(a);
        if (C.nd.empty()) C.nd.assign(N * L, Node{0, -1, 0, 0}), C.goal.assign(N * L, 0);
        Node* nd = C.nd.data(); uint32_t *goal = C.goal.data(); auto &gs = C.gs, &gg = C.gg; long pops = 0;
        vector<const int32_t*> TF(L), TN(L); vector<const uint16_t*> UF(L), UN(L); const float* hi = hist.data();
        for (int l = 0; l < L; ++l) TF[l] = T[ka][l].data(), TN[l] = T[nc + ka][l].data(), UF[l] = U[ka][l].data(), UN[l] = U[nc + ka][l].data();
        vector<vector<int>> left(n.comp.begin() + 1, n.comp.end()); vector<int> tree = n.comp[0];
        auto cen = [&](const vector<int>& v) { double x = 0, y = 0; for (int q : v) x += q % N % NX, y += q % N / NX; return make_pair(x / v.size(), y / v.size()); };
        vector<pair<double,double>> tc{cen(tree)}, lc; for (auto& v : left) lc.push_back(cen(v));
        // a big tree (a plane) is not searched from: the search starts at the small piece and the whole tree is its goal
        const size_t BIG = 20000; bool rev = false; int rx0_ = NX, rx1_ = 0, ry0_ = NY, ry1_ = 0; size_t marked = 0;
        auto grow = [&] {
            if (!rev && tree.size() > BIG) { rev = true; if (C.tm.empty()) C.tm.assign(N * L, 0); ++C.tg; }
            if (rev) for (; marked < tree.size(); ++marked) { int q = tree[marked]; C.tm[q] = C.tg; int i = int(q % N % NX), j = int(q % N / NX);
                rx0_ = min(rx0_, i); rx1_ = max(rx1_, i); ry0_ = min(ry0_, j); ry1_ = max(ry1_, j); } };
        grow();
        // the net's own vias: no second hole close by (og), the same hole again is free (og + 1)
        if (ruled) { if (C.ov.empty()) C.ov.assign(N, 0); C.og += 2; }
        const double own2 = hole2(ka, ka); const int hm = ruled ? int(own2 / hh) + 1 : 0; int tries = 0;
        auto drilled = [&](int q) { const int i = q % NX, j = q / NX; for (int y = max(0, j - hm); y <= min(NY - 1, j + hm); ++y) for (int x = max(0, i - hm); x <= min(NX - 1, i + hm); ++x)
            if (auto& z = C.ov[size_t(y) * NX + x]; z != C.og + 1 && hypot(x - i, y - j) * hh < own2 - .02) z = C.og; C.ov[q] = C.og + 1; };
        if (ruled) for (int q : n.had) drilled(q);
        while (!left.empty()) {
            size_t bi = 0; double bd = 1e18;
            for (size_t k = 0; k < left.size(); ++k) for (auto& t : tc) { double d = hypot(lc[k].first - t.first, lc[k].second - t.second); if (d < bd) bd = d, bi = k; }
            ++gg; int gx0 = NX, gx1 = 0, gy0 = NY, gy1 = 0;
            if (rev) gx0 = rx0_, gx1 = rx1_, gy0 = ry0_, gy1 = ry1_;
            else for (int q : left[bi]) { goal[q] = gg; int i = int(q % N % NX), j = int(q % N / NX); gx0 = min(gx0, i); gx1 = max(gx1, i); gy0 = min(gy0, j); gy1 = max(gy1, j); }
            auto hf = [&](int u) { int i = int(u % N % NX), j = int(u % N / NX); int dx = max({0, gx0 - i, i - gx1}), dy = max({0, gy0 - j, j - gy1}); return float((max(dx, dy) + 0.41421f * min(dx, dy)) * hh / 1000); };
            auto through = [&](int u) { return pourp > 0 && pourn[u] != -1 && pourn[u] != a ? pourp : 0.f; };
            auto enter = [&](int u, float& f, bool& nk) {         // price of standing on u per mm; false: a wall
                int l = int(u / N), q = int(u % N); int o = TF[l][q]; nk = false;
                if (o != -1 && o != a) { o = TN[l][q]; nk = true; if (o != -1 && o != a) return false; }
                int us = nk ? UN[l][q] : UF[l][q]; if (hard && us) return false;
                f = (nk ? dear(u) : 1.f) + through(u) + hi[u] + float(pres) * us; return true; };
            ++gs; int hit = -1; Buckets& pq = C.pq; pq.clear();
            for (int u : rev ? left[bi] : tree) { bool nk; float f; if (!enter(u, f, nk)) continue; nd[u] = {0, -1, gs, f}; pq.push(hf(u), u); }
            const int n32 = int(N); const float step = float(hh / 1000), press = float(pres);
            auto est = [&](int i, int j) { int dx = max({0, gx0 - i, i - gx1}), dy = max({0, gy0 - j, j - gy1}); return float((max(dx, dy) + 0.41421f * min(dx, dy)) * hh / 1000); };
            // enter() for a cell whose layer and place are known, looked up once a search: a wall gets a D nothing is below
            auto look = [&](Node& z, int u, int l, int q) { z.seen = gs; int o = TF[l][q]; bool nk = false;
                if (o != -1 && o != a) { o = TN[l][q]; nk = true; if (o != -1 && o != a) { z.D = -1e30f; return; } }
                int us = nk ? UN[l][q] : UF[l][q]; if (hard && us) { z.D = -1e30f; return; }
                z.D = 1e30f; z.F = (nk ? dear(u) : 1.f) + through(u) + hi[u] + press * us; };
            auto narrow = [&](int u, int l, int q) { const int o = TF[l][q]; (void)u; return o != -1 && o != a; };
            const int DI[8] = {-1, 0, 1, -1, 1, -1, 0, 1}, DJ[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
            while (!pq.empty()) {
                auto [fu, u] = pq.pop(); const float du = nd[u].D; const int l = int(uint32_t(u) / uint32_t(n32)), q = u - l * n32, j = int(uint32_t(q) / uint32_t(NX)), i = q - j * NX;
                if (fu > du + est(i, j) + 1e-4f) continue;
                ++pops; if (rev ? C.tm[u] == C.tg : goal[u] == gg) { hit = u; break; }
                const float f0 = nd[u].F; const bool nu = narrow(u, l, q);
                for (int k = 0; k < 8; ++k) { const int x = i + DI[k], y = j + DJ[k]; if (unsigned(x) >= unsigned(NX) || unsigned(y) >= unsigned(NY)) continue;
                    const int o = DJ[k] * NX + DI[k], v = u + o; Node& z = nd[v]; if (z.seen != gs) look(z, v, l, q + o);
                    if (z.D < 0) continue;
                    const bool dg = DI[k] && DJ[k]; float d = du + (f0 + z.F) / 2 * step * (dg ? 1.41421356f : 1.f) * dirf(l, DI[k], DJ[k]);
                    if (d >= z.D - 1e-3f) continue;
                    const int kk = nu || narrow(v, l, q + o) ? nc + ka : ka; if (!edge_ok(size_t(kk) * L + l, q, DI[k], DJ[k], a)) continue;
                    if (dg) if (const int um = UM[kk][l][mid(q, DI[k], DJ[k])]) { if (hard) continue; d += press * um * step * 1.41421356f; }
                    if (d < z.D - 1e-3f) { z.D = d; z.P = u; pq.push(d + est(x, y), v); } }
                bool th = thruof[q] == a; float vc = 0.02f;
                if (!th && ruled && C.ov[q] >= C.og) { if (C.ov[q] == C.og) continue; }
                else if (!th) { int o = V[ka][q]; if ((o != -1 && o != a) || (hard && UV[ka][q])) continue; vc = vcost + press * UV[ka][q] + histv[q]; }
                const float d = du + vc;
                for (int m = 0; m < L; ++m) if (m != l) { int v = m * n32 + q; Node& z = nd[v]; if (z.seen != gs) look(z, v, m, q);
                    if (d < z.D - 1e-3f) { z.D = d; z.P = u; pq.push(d + est(i, j), v); } }
            }
            if (hit >= 0) {
                vector<int> path; for (int u = hit; u >= 0; u = nd[u].P) path.push_back(u); reverse(path.begin(), path.end());
                if (ruled) { vector<int> nv; bool twice = false;     // two of the new holes too close: not there, search again
                    for (size_t s = 1; s < path.size() && !twice; ++s) if (path[s] / n32 != path[s - 1] / n32) { const int q = path[s] % n32; if (thruof[q] == a || C.ov[q] == C.og + 1) continue;
                        for (int p : nv) if (p != q && hypot(p % NX - q % NX, p / NX - q / NX) * hh < own2 - .02) { twice = true; C.ov[tries % 2 ? p : q] = C.og; break; }
                        nv.push_back(q); }
                    if (twice && ++tries < 40) continue;
                    if (twice && hard) { n.open = true; left.erase(left.begin() + bi); lc.erase(lc.begin() + bi); continue; }
                    for (int q : nv) drilled(q); }
                vector<uint8_t> nk(path.size()); for (size_t s = 0; s < path.size(); ++s) { float f; bool b; enter(path[s], f, b); nk[s] = b; }
                tree.insert(tree.end(), path.begin(), path.end()); tree.insert(tree.end(), left[bi].begin(), left[bi].end());
                tc.push_back(lc[bi]); n.paths.push_back(path); n.neck.push_back(nk); grow();
            } else n.open = true;
            left.erase(left.begin() + bi); lc.erase(lc.begin() + bi);
        }
        C.pops += pops;
    };
    vector<uint8_t> met_here(reach > 0 ? N * L : 0);              // 1: nets collide on this cell this round
    auto fall_off = [&] {                                         // distances in tenths of a step, 10 straight and 14 diagonal
        const int R = int(reach * 10000 / hh); vector<vector<int>> ring(R + 1); vector<int> far(N);
        for (int l = 0; l < L; ++l) { uint8_t* m = &met_here[l * N]; const int32_t* wall = T[0][l].data(); fill(far.begin(), far.end(), R + 1);
            for (size_t q = 0; q < N; ++q) if (m[q]) { far[q] = 0; ring[0].push_back(int(q)); m[q] = 0; }
            for (int d = 0; d <= R; ++d) {
                for (size_t x = 0; x < ring[d].size(); ++x) { int q = ring[d][x]; if (far[q] != d) continue; far[q] = -1;   // done
                    hist[l * N + q] += near * (1.f - float(d) / float(R + 1)); int i = q % NX, j = q / NX;
                    for (int dj = -1; dj <= 1; ++dj) for (int di = -1; di <= 1; ++di) if ((di || dj) && i + di >= 0 && i + di < NX && j + dj >= 0 && j + dj < NY) {
                        int v = q + dj * NX + di, e = d + (di && dj ? 14 : 10); if (e <= R && e < far[v] && wall[v] != -2) far[v] = e, ring[e].push_back(v); } }
                ring[d].clear(); } } };
    auto clash = [&](int a, bool charge) { Net& n = nets[a]; int bad = 0;
        for (size_t p = 0; p < n.paths.size(); ++p) for (size_t s = 0; s < n.paths[p].size(); ++s) {
            int u = n.paths[p][s], l = int(u / N), q = int(u % N), k = n.neck[p][s] ? nc + n.cls : n.cls;
            if (U[k][l][q] > 1) { ++bad; if (charge) { if (reach > 0) met_here[u] = 1; else hist[u] += charge0; } }
            if (s && n.paths[p][s - 1] / int(N) == l) if (const int v = n.paths[p][s - 1]; on_mid(v, u, (n.neck[p][s] || n.neck[p][s - 1]) ? nc + n.cls : n.cls) > 1) { ++bad; if (charge) for (int z : {u, v}) { if (reach > 0) met_here[z] = 1; else hist[z] += charge0 / 2; } }
            if (s && n.paths[p][s - 1] / int(N) != l && !binary_search(n.thru.begin(), n.thru.end(), q) && UV[n.cls][q] > 1) { ++bad; if (charge) histv[q] += charge0; }
        } return bad; };
    auto met = [&](int a) { Net& n = nets[a]; int h = 0;          // other nets' copper on a net not laid yet
        for (size_t p = 0; p < n.paths.size(); ++p) for (size_t s = 0; s < n.paths[p].size(); ++s) {
            int u = n.paths[p][s], l = int(u / N), q = int(u % N); h += U[n.neck[p][s] ? nc + n.cls : n.cls][l][q];
            if (s && n.paths[p][s - 1] / int(N) == l) h += on_mid(n.paths[p][s - 1], u, (n.neck[p][s] || n.neck[p][s - 1]) ? nc + n.cls : n.cls);
            if (s && n.paths[p][s - 1] / int(N) != l && thruof[q] != a) h += UV[n.cls][q]; }
        return h; };
    vector<int> act; for (int a = 0; a < nn; ++a) { sort(nets[a].thru.begin(), nets[a].thru.end()); for (int q : nets[a].thru) thruof[q] = a; if (nets[a].pins && nets[a].comp.size() > 1) act.push_back(a); }
    par(act.size(), [&](size_t k, int t) { route(act[k], 0, false, ctx[t]); });                       // round 0: every net alone
    int walled = 0; for (int a : act) walled += nets[a].open;
    vector<int> wall0(nn, 0); for (int a : act) wall0[a] = int(nets[a].comp.size()) - 1 - int(nets[a].paths.size());   // links no route can make
    if (rounds < 0) {                                            // probe only: connections no route can make on this grid
        int links = 0; for (int a : act) links += int(nets[a].comp.size()) - 1 - int(nets[a].paths.size());
        printf("{\"walled_in\":%d,\"walled_links\":%d,\"nets\":%zu,\"s\":%.1f}\n", walled, links, act.size(), now()); return 0; }
    for (int a : act) add(a);
    int first = 0, bad = 0, rd = 0; for (int a : act) first += clash(a, false) > 0;
    double pres = 0.5;
    for (rd = 1; rd <= rounds && now() < limit; ++rd) {
        vector<int> cl; int cells = 0; for (int a : act) if (const int b = clash(a, true)) cl.push_back(a), cells += b;
        bad = int(cl.size()); if (!bad) break;
        fprintf(stderr, "  iteration %d: %d nets conflicting (%d cells)\n", rd, bad, cells); fflush(stderr);
        if (reach > 0) fall_off();
        while (!cl.empty() && now() <= limit) {                    // searched together, laid in order: a net that meets one laid
            const size_t e = min(cl.size(), batch); vector<int> again, hit(e);   // just before it is searched again, seeing it
            for (size_t k = 0; k < e; ++k) rip(cl[k]);
            par(e, [&](size_t k, int t) { route(cl[k], pres, false, ctx[t]); });
            for (size_t k = 0; k < e; ++k) hit[k] = met(cl[k]);
            for (size_t k = 0; k < e; ++k) if (met(cl[k]) > hit[k]) nets[cl[k]].paths.clear(), nets[cl[k]].neck.clear(), again.push_back(cl[k]); else add(cl[k]);
            again.insert(again.end(), cl.begin() + e, cl.end()); cl = again; }
        pres = min(pres * 1.4, 200.0);
    }
    vector<int> out; for (;;) {                                   // what still collides goes, worst first, then a last legal try
        int wa = -1, wb = 0; for (int a : act) { int b = clash(a, false); if (b > wb) wb = b, wa = a; }
        if (wa < 0) break; rip(wa); out.push_back(wa);
    }
    reverse(out.begin(), out.end());
    for (int a : act) if (nets[a].paths.empty() && !count(out.begin(), out.end(), a)) out.push_back(a);   // waiting for a search when time ran out
    for (vector<int> todo = out; !todo.empty();) {                // tried together against the committed copper; whoever clashes with an earlier one tries again
        size_t e = min(todo.size(), batch); vector<int> again;
        par(e, [&](size_t k, int t) { route(todo[k], 0, true, ctx[t]); });
        for (size_t k = 0; k < e; ++k) { add(todo[k]); if (clash(todo[k], false)) rip(todo[k]), again.push_back(todo[k]); }
        again.insert(again.end(), todo.begin() + e, todo.end()); todo = again;
    }
    // NNRESCUE seconds: repair chains. A net with a connection missing is searched again with other nets' copper as a price, not
    // a wall; the nets it runs into are taken up and laid again against everything else; one that no longer fits takes the
    // next turn, and copper that was fought over costs more for the rest of the chain. The board is legal after every step;
    // a chain stays only from the moment fewer connections are missing, otherwise everything goes back.
    int chains = 0, steps_ = 0, won = 0; const double tres = now();
    if (const double budget = getenv("NNRESCUE") ? atof(getenv("NNRESCUE")) : 0; budget > 0) {
        const double stop = min(limit, tres + budget); const int LONG = getenv("NNCHAIN") ? atoi(getenv("NNCHAIN")) : 40;
        fill(hist.begin(), hist.end(), 0.f); fill(histv.begin(), histv.end(), 0.f);
        auto lack = [&](int a) { return int(nets[a].comp.size()) - 1 - int(nets[a].paths.size()) - wall0[a]; };
        struct Old { vector<vector<int>> paths; decltype(nets[0].neck) neck; bool open; int lack; };
        const double price[4] = {3, 10, 1.5, 30}; bool any = true;
        for (int pass = 0; any && now() < stop; ++pass) { any = false;
            vector<int> todo; for (int a : act) if (lack(a) > 0) todo.push_back(a);
            sort(todo.begin(), todo.end(), [&](int a, int b) { return make_pair(lack(a), a) < make_pair(lack(b), b); });
            if (pass % 2) reverse(todo.begin(), todo.end());
            for (int a0 : todo) { if (now() > stop) break; any = true; if (lack(a0) <= 0) continue; ++chains;
                unordered_map<int, Old> was; vector<pair<int, float>> paid, paidv; int bal = 0;        // bal: missing now less missing at the last keep
                auto keep = [&](int a) { if (!was.count(a)) was[a] = {nets[a].paths, nets[a].neck, nets[a].open, lack(a)}; };
                auto lay = [&](int a, double pres, bool hard) { route(a, pres, hard, ctx[0]); add(a); };
                vector<int> q{a0};
                for (int st = 0; !q.empty() && st < LONG && now() < stop; ++st) { ++steps_;
                    const int a = q.front(); q.erase(q.begin()); if (lack(a) <= 0) continue;
                    keep(a); bal -= lack(a); rip(a); lay(a, price[pass % 4], false);
                    if (clash(a, false)) { Net& n = nets[a];
                        for (size_t p = 0; p < n.paths.size(); ++p) for (size_t s = 0; s < n.paths[p].size(); ++s) { const int u = n.paths[p][s], l = int(u / N), c_ = int(u % N), k = n.neck[p][s] ? nc + n.cls : n.cls;
                            if (U[k][l][c_] > 1) hist[u] += 2.f, paid.push_back({u, 2.f});
                            if (s && n.paths[p][s - 1] / int(N) != l && UV[n.cls][c_] > 1) histv[c_] += .5f, paidv.push_back({c_, .5f}); } }
                    vector<int> hit; for (int b : act) if (b != a && !nets[b].paths.empty() && clash(b, false)) hit.push_back(b);
                    for (int b : hit) keep(b), bal -= lack(b), rip(b);
                    if (clash(a, false)) { rip(a); }                                       // meets copper no net owns up to: not this way
                    sort(hit.begin(), hit.end(), [&](int x, int y) { return make_pair(nets[x].comp.size(), x) < make_pair(nets[y].comp.size(), y); });
                    for (int b : hit) { lay(b, 0, true); if (clash(b, false)) rip(b); bal += lack(b); if (lack(b) > 0) q.push_back(b); }
                    bal += lack(a); if (lack(a) > 0 && nets[a].paths.empty()) q.push_back(a);
                    if (bal < 0) { won -= bal; bal = 0; was.clear(); } }
                for (auto& [a, o] : was) rip(a);
                for (auto& [a, o] : was) nets[a].paths = o.paths, nets[a].neck = o.neck, nets[a].open = o.open, add(a);
                for (auto [u, v] : paid) hist[u] -= v;
                for (auto [u, v] : paidv) histv[u] -= v; }
        }
    }
    const double tresd = now() - tres;
    // clean-up
    auto turn = [&](int d0, int d1) {                             // 45 degrees 1, 90 degrees 3, sharper 10
        auto dir = [&](int d) { int j = d > 1 ? 1 : d < -1 ? -1 : 0, i = d - j * NX; return make_pair(i, j); };
        auto [ai, aj] = dir(d0); auto [bi, bj] = dir(d1); if (d0 == d1) return 0; int dot = ai * bi + aj * bj; return dot > 0 ? 1 : dot == 0 ? 3 : 10; };
    vector<int> seen; struct Sum { double mm = 0, cost = 0; int vias = 0, turns = 0, joins = 0; };
    auto sum = [&](int a) { Net& n = nets[a]; Sum r; r.joins = int(n.paths.size());
        for (size_t p = 0; p < n.paths.size(); ++p) { auto& P = n.paths[p]; int last = 0;
            for (size_t k = 1; k < P.size(); ++k) { int d = P[k] - P[k - 1];
                if (P[k] / int(N) != P[k - 1] / int(N)) { last = 0; if (thruof[P[k] % N] != a) { ++r.vias; if (ruled) seen.push_back(int(P[k] % N)); } continue; }
                double m = hh / 1000 * (abs(d) == 1 || abs(d) == NX ? 1 : M_SQRT2); r.mm += m; r.cost += m * ((n.neck[p][k] || n.neck[p][k - 1]) ? dear(P[k]) : 1);
                if (last) r.turns += turn(last, d); last = d; } }
        if (ruled) { sort(seen.begin(), seen.end()); r.vias = int(unique(seen.begin(), seen.end()) - seen.begin()); seen.clear(); }
        r.cost += r.vias * double(viac(a)); return r; };
    auto total = [&] { Sum t; for (int a : act) { Sum x = sum(a); t.mm += x.mm; t.vias += x.vias; t.turns += x.turns; t.joins += x.joins; } return t; };
    const Sum before = total(); int better = 0, straight = 0, done = 0; const double tclean = now();
    if (passes > 0) {
        VIA = float(atof(argv[10]));
        fill(hist.begin(), hist.end(), 0.f); fill(histv.begin(), histv.end(), 0.f);
        for (; done < passes && now() < limit; ++done) { int got = 0;
            vector<pair<double, int>> order; for (int a : act) { Sum x = sum(a); order.push_back({nets[a].open ? 1e18 : -x.cost, a}); }   // longest first, unfinished nets last
            sort(order.begin(), order.end());
            for (auto [key, a] : order) { if (now() > limit) break;
                const Sum was = sum(a); auto paths = nets[a].paths; auto neck = nets[a].neck; const bool open = nets[a].open;
                rip(a); route(a, 0, true, ctx[0]); add(a); const Sum is = sum(a);
                if (!clash(a, false) && (is.joins > was.joins || (is.joins == was.joins && is.cost < was.cost - 0.02))) { ++got; continue; }
                rip(a); nets[a].paths = paths; nets[a].neck = neck; nets[a].open = open; add(a); }
            better += got; if (!got) break; }
        // straighten: between two corners of a stretch on one layer, one straight and one diagonal piece in either order
        for (int again = 1, it = 0; again && it < 4 && now() < limit; ++it) { again = 0;
            for (int a : act) { Net& n = nets[a]; if (n.paths.empty()) continue; auto paths = n.paths; auto neck = n.neck; rip(a);
                vector<int> fix; for (auto& P : paths) fix.push_back(P.front()), fix.push_back(P.back());      // where tracks meet stays
                sort(fix.begin(), fix.end()); int got = 0;
                auto free_ = [&](int u) { int l = int(u / N), q = int(u % N), o = T[n.cls][l][q]; return (o == -1 || o == a) && !U[n.cls][l][q]; };
                auto cost = [&](const vector<int>& v, size_t b, size_t e, int in, int out_) { int c = 0, last = in;      // turns from b to e with what comes before and after
                    for (size_t k = b + 1; k <= e; ++k) { int d = v[k] - v[k - 1]; if (last) c += turn(last, d); last = d; }
                    return last && out_ ? c + turn(last, out_) : c; };
                auto len = [&](const vector<int>& v, size_t b, size_t e) { int s = 0, g = 0; for (size_t k = b + 1; k <= e; ++k) { int d = abs(v[k] - v[k - 1]); (d == 1 || d == NX ? s : g)++; } return s + g * M_SQRT2; };
                for (size_t p = 0; p < paths.size(); ++p) { auto& P = paths[p]; auto& K = neck[p];
                    auto same = [&](size_t k) { return P[k] / int(N) == P[k + 1] / int(N); };                      // k and k+1 on one layer
                    for (size_t b = 0; b + 2 < P.size(); ++b) {
                        if (b && same(b - 1) && same(b) && P[b] - P[b - 1] == P[b + 1] - P[b]) continue;               // only from corners
                        size_t e = b; while (e + 1 < P.size() && same(e) && !K[e] && !K[e + 1] && e - b < 3000) { ++e; if (binary_search(fix.begin(), fix.end(), P[e])) break; }
                        for (; e > b + 1; --e) {
                            if (e + 1 < P.size() && same(e) && P[e + 1] - P[e] == P[e] - P[e - 1]) continue;            // only to corners
                            const int in = b && same(b - 1) ? P[b] - P[b - 1] : 0, ou = e + 1 < P.size() && same(e) ? P[e + 1] - P[e] : 0;
                            const int c0 = cost(P, b, e, in, ou); if (!c0) continue; const double l0 = len(P, b, e);
                            const int q0 = int(P[b] % N), q1 = int(P[e] % N), dx = q1 % NX - q0 % NX, dy = q1 / NX - q0 / NX, g = min(abs(dx), abs(dy)), sx = dx > 0 ? 1 : dx < 0 ? -1 : 0, sy = dy > 0 ? 1 : dy < 0 ? -1 : 0;
                            const int D = sy * NX + sx, S = abs(dx) > abs(dy) ? sx : sy * NX, ns = max(abs(dx), abs(dy)) - g; vector<int> best; int cb = c0;
                            if (ns + g * M_SQRT2 > l0 + 1e-6) continue;
                            for (int o = 0; o < 2; ++o) { vector<int> v{P[b]}; bool ok = true;
                                for (int k = 0; k < ns + g && ok; ++k) { v.push_back(v.back() + ((o ? k < g : k >= ns) ? D : S)); ok = free_(v.back()) && passes_(v[v.size() - 2], v.back(), n.cls, a) && !on_mid(v[v.size() - 2], v.back(), n.cls); }
                                if (!ok) continue; const int c = cost(v, 0, v.size() - 1, in, ou); if (c < cb || (c == cb && best.empty() && ns + g * M_SQRT2 < l0 - 1e-6)) cb = c, best = v; }
                            if (best.empty()) continue;
                            vector<uint8_t> z(best.size(), 0); P.erase(P.begin() + b, P.begin() + e + 1); P.insert(P.begin() + b, best.begin(), best.end());
                            K.erase(K.begin() + b, K.begin() + e + 1); K.insert(K.begin() + b, z.begin(), z.end()); ++got; break; }
                    } }
                n.paths = paths; n.neck = neck; add(a); straight += got; again += got; }
        }
    }
    // NNMEND: the tracks cut the pours into islands. Per pour net: what still hangs together (pads, tracks, islands as the
    // tracks leave them) and new tracks between the parts, other nets' copper as walls. Twice: a new track can cut another pour.
    int cuts = 0, mended = 0;
    if (pourp > 0 && getenv("NNMEND")) for (int it = 0; it < 2; ++it) { vector<uint8_t> has(nn, 0); for (int v : pourn) if (v >= 0) has[v] = 1;
        int got = 0; vector<int> lab(N * L);
        for (int a : act) { if (!has[a]) continue; Net& n = nets[a]; auto paths = n.paths; auto neck = n.neck; auto comp = n.comp; const bool op = n.open; rip(a);
            fill(lab.begin(), lab.end(), -1); vector<vector<int>> isl;
            auto fr = [&](int u) { if (pourn[u] != a) return false; const int l = int(u / N), q = int(u % N), o = T[n.cls][l][q]; return (o == -1 || o == a) && !U[n.cls][l][q]; };
            for (int u0 = 0; u0 < int(N * L); ++u0) if (lab[u0] < 0 && fr(u0)) { const int id = int(isl.size()); isl.push_back({u0}); lab[u0] = id; auto& I = isl.back();
                for (size_t h = 0; h < I.size(); ++h) { const int u = I[h], q = int(u % N), i = q % NX, j = q / NX;
                    for (int d = 0; d < 4; ++d) { const int x = i + (d == 0) - (d == 1), y = j + (d == 2) - (d == 3); if (x < 0 || y < 0 || x >= NX || y >= NY) continue; const int v = u + (y - j) * NX + x - i; if (lab[v] < 0 && fr(v)) lab[v] = id, I.push_back(v); } } }
            // parts: pads (pieces of the net that are no pour), old tracks, islands
            vector<vector<int>> part; size_t npad = 0;
            for (size_t k = 0; k < comp.size(); ++k) if (!n.pour[k]) part.push_back(comp[k]);
            npad = part.size(); for (auto& P : paths) part.push_back(P); const size_t nold = part.size(); for (auto& I : isl) part.push_back(I);
            vector<int> up(part.size()); for (size_t k = 0; k < up.size(); ++k) up[k] = int(k); auto root = [&](int x) { while (up[x] != x) x = up[x] = up[up[x]]; return x; };
            unordered_map<int, int> at; vector<int> vias;
            for (size_t k = 0; k < nold; ++k) { auto touch = [&](int u) { if (lab[u] >= 0) up[root(int(k))] = root(int(nold) + lab[u]); auto [z, neu] = at.insert({u, int(k)}); if (!neu) up[root(int(k))] = root(z->second); };
                for (size_t s_ = 0; s_ < part[k].size(); ++s_) { const int u = part[k][s_]; touch(u);
                    if (k >= npad && s_ && part[k][s_ - 1] / int(N) != u / int(N)) { const int q = int(u % N); vias.push_back(q); for (int m = 0; m < L; ++m) touch(int(m * N + q)); } } }
            unordered_map<int, vector<int>> grp; vector<int> good; for (size_t k = 0; k < npad; ++k) good.push_back(root(int(k))); sort(good.begin(), good.end()); good.erase(unique(good.begin(), good.end()), good.end());
            if (good.size() > 1) { cuts += int(good.size()) - 1; vector<vector<int>> C2; for (int g : good) { vector<int> v; for (size_t k = 0; k < part.size(); ++k) if (root(int(k)) == g) v.insert(v.end(), part[k].begin(), part[k].end()); C2.push_back(v); }
                sort(C2.begin(), C2.end(), [](auto& x, auto& y) { return x.size() > y.size(); }); n.comp = C2; n.had = vias; route(a, 0, true, ctx[0]); n.had.clear();
                add(a); if (clash(a, false)) rip(a); else each(a, [](uint16_t& x) { --x; }); got += int(n.paths.size()); }
            auto np = n.paths; auto nk = n.neck; n.paths = paths; n.neck = neck; n.paths.insert(n.paths.end(), np.begin(), np.end()); n.neck.insert(n.neck.end(), nk.begin(), nk.end()); n.comp = comp; n.open = op; add(a); }
        mended += got; if (!got) break; }
    const double tend = now(); const Sum after = total(); int clashes = 0; for (int a : act) clashes += clash(a, false);
    long pops = 0; for (auto& c : ctx) pops += c.pops;
    int left = 0; for (int a : act) left += nets[a].open;
    int cut = 0; for (int a : act) cut += int(nets[a].comp.size()) - 1 - int(nets[a].paths.size());
    FILE* fo = fopen(argv[2], "w");
    for (int a : act) { Net& n = nets[a]; vector<int> put; for (size_t p = 0; p < n.paths.size(); ++p) { auto& q = n.paths[p]; size_t s = 0;
        while (s < q.size()) { size_t e = s; while (e + 1 < q.size() && q[e + 1] / int(N) == q[s] / int(N) && (e == s || (n.neck[p][e] || n.neck[p][e + 1]) == (n.neck[p][s] || n.neck[p][s + 1]))) ++e;
            if (e > s) { vector<int> k{q[s]}; for (size_t t = s + 1; t < e; ++t) if (q[t] - q[t - 1] != q[t + 1] - q[t]) k.push_back(q[t]); k.push_back(q[e]);
                fprintf(fo, "W %d %d %.1f %zu", a, q[s] / int(N), w[(n.neck[p][s] || n.neck[p][s + 1]) ? nc + n.cls : n.cls], k.size());
                for (int u : k) fprintf(fo, " %.1f %.1f", px(int(u % N % NX)), py(int(u % N / NX))); fprintf(fo, "\n"); }
            if (e + 1 < q.size() && q[e + 1] / int(N) != q[e] / int(N)) { int z = int(q[e] % N); if (!binary_search(n.thru.begin(), n.thru.end(), z) && !(ruled && count(put.begin(), put.end(), z))) put.push_back(z), fprintf(fo, "V %d %.1f %.1f\n", a, px(z % NX), py(z / NX)); s = e + 1; }
            else if (e + 1 < q.size()) s = max(e, s + 1); else break; } } }
    fclose(fo);
    printf("{\"nets\":%zu,\"round0_colliding\":%d,\"walled_in\":%d,\"rounds\":%d,\"dropped\":%zu,\"nets_open\":%d,\"rescue\":{\"chains\":%d,\"steps\":%d,\"won\":%d,\"cuts\":%d,\"mended\":%d,\"s\":%.1f},\"unjoined\":%d,\"mpops\":%.1f,\"clean\":{\"passes\":%d,\"nets\":%d,\"straightened\":%d,\"s\":%.1f,\"mm\":[%.1f,%.1f],\"vias\":[%d,%d],\"turns\":[%d,%d],\"joins\":[%d,%d],\"clashes\":%d},\"s\":%.1f}\n",
        act.size(), first, walled, rd, out.size(), left, chains, steps_, won, cuts, mended, tresd, cut, pops / 1e6, done, better, straight, passes > 0 ? tend - tclean : 0., before.mm, after.mm, before.vias, after.vias, before.turns, after.turns, before.joins, after.joins, clashes, now());
}
