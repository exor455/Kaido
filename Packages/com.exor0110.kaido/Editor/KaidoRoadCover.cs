using System.Collections.Generic;
using UnityEngine;
using Builder = KaidoTool.Editor.KaidoMeshBuilder.Builder;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 沿道を車道の上に出さない（変な引き方をした道路の吸収）。
    /// 道路どうしが近い・重なる・ヘアピンで自分と重なるなどで、ある区間の歩道や柵が別の（または自分の）車道の上に来たとき、
    /// 車道の上の部分を取り除く（車道の縁でぴったり切る）。歩道・縁石・側溝は切り口に縦の面を立てる。高さの離れた車道（立体交差の上下）は相手にしない。
    /// 自分の車道の縁にぴったり付いている所は、縁から Margin 以上入り込んでいなければ車道の上とみなさない。
    /// </summary>
    public class KaidoRoadCover
    {
        const float Cell = 4f;
        const float Margin = 0.15f;     // 車道の縁からこれ以上内側に入った所だけを「車道の上」とする
        const float SplitEdge = 0.5f;   // 車道の縁をまたぐ三角形はこの辺の長さまで割ってから、縁でぴったり切る
        const float Sink = 0.1f;        // 切り口の縦の面を路面より下まで伸ばす長さ
        const float Probe = 1f;         // 三角形の中を調べる点の間隔

        readonly List<Vector3> pa = new List<Vector3>(), pb = new List<Vector3>(), pc = new List<Vector3>();
        readonly List<int> src = new List<int>();   // 三角形の出どころ（区間の番号。交差点の面などは int.MinValue）
        int exclude = int.MinValue;                 // Apply の間だけ: 相手にしない区間
        int own = int.MinValue;                     // Apply の間だけ: 地面に置く物を置いている区間（ほかの区間の車道とは同じ高さでも重ねない）
        const float Flicker = 0.01f;                // これより近い高さで重なる面はちらつく
        bool under;                                 // Apply の間だけ: 路面の下に埋まる所も車道の上とみなす（柵など。地面に置く物は false）
        readonly Dictionary<long, List<int>> grid = new Dictionary<long, List<int>>();

        static long Key(int x, int z) => ((long)x << 32) ^ (uint)z;

        // 部品の面（区間・交差点ごとに作って覚えておく面）。高さは自分の三角形と部品の三角形の全部から取る（どの順に見ても同じ）
        const float PartCell = 32f;
        readonly List<KaidoRoadCover> parts = new List<KaidoRoadCover>();
        readonly List<int> partSrc = new List<int>();
        readonly Dictionary<long, List<int>> partGrid = new Dictionary<long, List<int>>();
        int partTris;
        List<long> coarse;   // 部品として使うときの、三角形の掛かる PartCell の升（一度だけ求める）

        /// <summary>別に作った面 part を、区間 spline の車道として足す（中身は写さない。part はこの後変えない）。</summary>
        public void AddPart(KaidoRoadCover part, int spline = int.MinValue)
        {
            if (part == null || part.pa.Count == 0) return;
            int id = parts.Count; parts.Add(part); partSrc.Add(spline); partTris += part.pa.Count;
            if (part.coarse == null)
            {
                // 部品の格子（Cell）の升を含む PartCell の升だけ（RoadY は点の升で引くので、三角形の無い升は引かれない）
                var set = new HashSet<long>();
                foreach (var key in part.grid.Keys)
                {
                    int x = (int)(key >> 32), z = (int)(uint)(key & 0xffffffffL);
                    set.Add(Key(Mathf.FloorToInt(x * Cell / PartCell), Mathf.FloorToInt(z * Cell / PartCell)));
                }
                part.coarse = new List<long>(set);
            }
            foreach (long k in part.coarse)
            {
                if (!partGrid.TryGetValue(k, out var l)) partGrid[k] = l = new List<int>();
                l.Add(id);
            }
        }

        /// <summary>車道の組み立て台（路面の上を向いた三角形だけを使う）を足す。</summary>
        public void AddRoad(Builder road, int spline = int.MinValue)
        {
            if (road == null) return;
            foreach (var t in road.tri)
                for (int i = 0; i + 2 < t.Count; i += 3)
                {
                    Vector3 a = road.v[t[i]], b = road.v[t[i + 1]], c = road.v[t[i + 2]];
                    var nrm = Vector3.Cross(b - a, c - a);
                    if (nrm.sqrMagnitude < 1e-10f || nrm.normalized.y < 0.3f) continue;   // 側面・底面・潰れた三角形は除く
                    int id = pa.Count; pa.Add(a); pb.Add(b); pc.Add(c); src.Add(spline);
                    int x0 = Mathf.FloorToInt(Mathf.Min(a.x, b.x, c.x) / Cell), x1 = Mathf.FloorToInt(Mathf.Max(a.x, b.x, c.x) / Cell);
                    int z0 = Mathf.FloorToInt(Mathf.Min(a.z, b.z, c.z) / Cell), z1 = Mathf.FloorToInt(Mathf.Max(a.z, b.z, c.z) / Cell);
                    for (int x = x0; x <= x1; x++)
                        for (int z = z0; z <= z1; z++)
                        {
                            long k = Key(x, z);
                            if (!grid.TryGetValue(k, out var l)) grid[k] = l = new List<int>();
                            l.Add(id);
                        }
                }
        }

        /// <summary>確認用: true にすると何もしない（直す前と比べるため）。</summary>
        public static bool Off;

        /// <summary>生成済みの車道のメッシュ（道路網のローカル）を足す。</summary>
        public void AddRoad(Mesh m)
        {
            if (m == null) return;
            var b = new Builder(); b.v.AddRange(m.vertices); b.tri.Clear();
            for (int s = 0; s < m.subMeshCount; s++) b.tri.Add(new List<int>(m.GetTriangles(s)));
            AddRoad(b);
        }

        /// <summary>p（道路網のローカル）が車道の上（縁から Margin 以上内側、高さ ±1m）か。</summary>
        public bool OnRoad(Vector3 p) => !Empty && !float.IsNaN(Covered(p, -1f, 1f));

        /// <summary>p（道路網のローカル）の真上 Clearance/2 までに路面（交差点の面も）があるか（別の道の車道の下に埋まる所）。</summary>
        public bool Buries(Vector3 p) => !Empty && !float.IsNaN(RoadY(p, 0.015f, KaidoGradeSep.Clearance * 0.5f));

        /// <summary>p（道路網のローカル）の真上・真下 ±range にある路面（交差点の面も）の高さ（いちばん高いもの）。無ければ NaN。</summary>
        public float Height(Vector3 p, float range) => Empty ? float.NaN : RoadY(p, -range, range);

        /// <summary>p（道路網のローカル）から水平 r 以内に車道が無いか（高さ ±1m）。標識などを立てる所に使う。</summary>
        public bool Clear(Vector3 p, float r)
        {
            if (Empty) return true;
            if (!float.IsNaN(RoadY(p, -1f, 1f))) return false;
            for (int k = 0; k < 8; k++) { float a = k * Mathf.PI / 4f; if (!float.IsNaN(RoadY(p + new Vector3(Mathf.Cos(a), 0f, Mathf.Sin(a)) * r, -1f, 1f))) return false; }
            return true;
        }

        public bool Empty => Off || (pa.Count == 0 && partTris == 0);

        /// <summary>p（道路網のローカル）から水平に dir へ進んで、車道（高さ ±1m の路面。交差点の面も）に入るまでの距離。max までに無ければ max。</summary>
        public float Reach(Vector3 p, Vector3 dir, float max)
        {
            if (Empty || max <= 0f) return max;
            const float step = 0.1f;
            float prev = 0f;
            for (float s = 0f; ; s = Mathf.Min(max, s + step))
            {
                if (!float.IsNaN(RoadY(p + dir * s, -1f, 1f)))
                {
                    if (s <= 0f) return 0f;
                    float lo = prev, hi = s;   // 縁を二分探索で詰める
                    for (int k = 0; k < 8; k++) { float m = (lo + hi) * 0.5f; if (float.IsNaN(RoadY(p + dir * m, -1f, 1f))) lo = m; else hi = m; }
                    return lo;
                }
                if (s >= max) return max;
                prev = s;
            }
        }

        /// <summary>
        /// Reach と同じだが、p の下が交差点の舗装（交差点の面・分離帯の切れ目の舗装。区間の車道は含まない）だけなら、その舗装は越えて、
        /// その先で次に入る車道までの距離。max までに無ければ max。
        /// </summary>
        public float ReachPast(Vector3 p, Vector3 dir, float max)
        {
            if (Empty || max <= 0f) return max;
            const float step = 0.1f;
            float s = 0f;
            while (s < max && NodeOnly(p + dir * s)) s += step;
            if (s >= max) return max;
            return s + Reach(p + dir * s, dir, max - s);
        }

        int srcMode;   // RoadY が見る面: 0 全部、1 交差点の舗装だけ（区間 int.MinValue）、2 区間の車道だけ

        bool NodeOnly(Vector3 p)
        {
            try
            {
                srcMode = 2; if (!float.IsNaN(RoadY(p, -1f, 1f))) return false;
                srcMode = 1; return !float.IsNaN(RoadY(p, -1f, 1f));
            }
            finally { srcMode = 0; }
        }

        bool SrcOk(int s) => srcMode == 0 || (srcMode == 1) == (s == int.MinValue);

        /// <summary>p の真上・真下の路面の高さのうち、p.y + lo 〜 p.y + hi にあるもの（無ければ NaN）。</summary>
        float RoadY(Vector3 p, float lo, float hi)
        {
            float best = float.NaN;
            if (parts.Count > 0 && partGrid.TryGetValue(Key(Mathf.FloorToInt(p.x / PartCell), Mathf.FloorToInt(p.z / PartCell)), out var pl))
                foreach (int id in pl)
                {
                    if (exclude != int.MinValue && partSrc[id] == exclude) continue;
                    if (!SrcOk(partSrc[id])) continue;
                    float y = parts[id].RoadY(p, lo, hi);
                    if (!float.IsNaN(y) && (float.IsNaN(best) || y > best)) best = y;
                }
            if (!grid.TryGetValue(Key(Mathf.FloorToInt(p.x / Cell), Mathf.FloorToInt(p.z / Cell)), out var l)) return best;
            foreach (int id in l)
            {
                if (exclude != int.MinValue && src[id] == exclude) continue;
                if (!SrcOk(src[id])) continue;
                Vector3 a = pa[id], b = pb[id], c = pc[id];
                float d = (b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z);
                if (Mathf.Abs(d) < 1e-9f) continue;
                float u = ((b.z - c.z) * (p.x - c.x) + (c.x - b.x) * (p.z - c.z)) / d;
                float v = ((c.z - a.z) * (p.x - c.x) + (a.x - c.x) * (p.z - c.z)) / d;
                float w = 1f - u - v;
                if (u < -1e-5f || v < -1e-5f || w < -1e-5f) continue;
                float y = u * a.y + v * b.y + w * c.y;
                if (y < p.y + lo || y > p.y + hi) continue;
                if (float.IsNaN(best) || y > best) best = y;
            }
            return best;
        }

        /// <summary>
        /// p が車道の面の上に出ているなら、その路面の高さ（違えば NaN）。路面より 1.5cm 以上上なら出ている。
        /// 路面と同じ高さか下（縁石の根元・下げた縁石・側溝の底など）は自分の区間の車道なら見た目に出ないのでそのまま。
        /// ほかの区間・交差点の車道の面とは、同じ高さ（Flicker 以内）でも重ねない（近い道路の側溝の天端が相手の路面とちらつく）
        /// </summary>
        float Over(Vector3 p, float lo, float hi)
        {
            float y = RoadY(p, lo, hi);
            if (float.IsNaN(y) || under || p.y >= y + 0.015f) return y;   // under: 柵などは路面の下に埋まる所も車道の上
            if (own == int.MinValue) return float.NaN;
            int e = exclude; exclude = own;
            try { float yo = RoadY(p, lo, hi); return !float.IsNaN(yo) && p.y >= yo - Flicker ? yo : float.NaN; }
            finally { exclude = e; }
        }

        /// <summary>車道の上（縁から Margin 以上内側）なら、その路面の高さ。違えば NaN。</summary>
        float Covered(Vector3 p, float lo, float hi)
        {
            float y = Over(p, lo, hi);
            if (float.IsNaN(y)) return float.NaN;
            foreach (var o in new[] { new Vector3(Margin, 0, 0), new Vector3(-Margin, 0, 0), new Vector3(0, 0, Margin), new Vector3(0, 0, -Margin) })
                if (float.IsNaN(RoadY(p + o, lo, hi))) return float.NaN;
            return y;
        }

        /// <summary>
        /// 組み立て台 b の三角形のうち、各サブメッシュの from[s] 番目以降（いま足した線の分）を車道に合わせて直す。
        /// 車道の上の部分を取り除き、境目は車道の縁（から Margin 内側）でぴったり切る（辺の上の境目を二分探索で求め、三角形を切り分ける）。
        /// slab = 歩道・縁石など地面に置く物: 切り口に路面の下までの縦の面を立てる（縁石の側面のように見える）。柵などは切るだけ。
        /// </summary>
        public void Apply(Builder b, int[] from, bool slab, int ownSpline = int.MinValue)
        {
            if (b == null || Empty) return;
            // 柵などは自分の区間の車道を相手にしない（路肩の内側に寄せて置いた柵は自分の車道の縁に乗っていて正しい）。
            // 歩道などは自分の区間も相手にする（ヘアピンなどで自分の車道と重なる）
            exclude = slab ? int.MinValue : ownSpline;
            own = slab ? ownSpline : int.MinValue; under = !slab;
            try { ApplyInner(b, from, slab); } finally { exclude = int.MinValue; own = int.MinValue; under = false; }
        }

        void ApplyInner(Builder b, int[] from, bool slab)
        {
            if (b == null || Empty) return;
            // 高さの範囲: 地面に置く物は路面の ±1m。柵などは路面から 5m 上から、路面の下 Clearance/2 まで（車道の下に埋まる部分も取り除く。
            // 立体交差の上の車道の下に立つ柵・下の車道の上に立っている柵は相手にしない）
            float lo = slab ? -1f : -5f, hi = slab ? 1f : KaidoGradeSep.Clearance * 0.5f;
            var cov = new Dictionary<int, bool>();
            bool CovV(int i) { if (!cov.TryGetValue(i, out bool c)) cov[i] = c = !float.IsNaN(Covered(b.v[i], lo, hi)); return c; }
            // 境目の位置は余裕なしの車道の縁で求める（余裕の分だけ歩道が車道へはみ出して残らないように）
            bool CovP(Vector3 p) => !float.IsNaN(Over(p, lo, hi));
            for (int s = 0; s < b.tri.Count; s++)
            {
                var t = b.tri[s];
                int start = s < from.Length ? from[s] : 0;
                if (start >= t.Count) continue;
                var outTris = new List<int>();
                var walls = new List<(int p, int q, Vector3 inward)>();
                var queue = new Stack<(int a, int b, int c)>();
                for (int i = start; i + 2 < t.Count; i += 3) queue.Push((t[i], t[i + 1], t[i + 2]));
                bool changed = false;
                while (queue.Count > 0)
                {
                    var (i0, i1, i2) = queue.Pop();
                    bool c0 = CovV(i0), c1 = CovV(i1), c2 = CovV(i2);
                    bool same = c0 == c1 && c1 == c2;
                    float e = Mathf.Max((b.v[i0] - b.v[i1]).sqrMagnitude, (b.v[i1] - b.v[i2]).sqrMagnitude, (b.v[i2] - b.v[i0]).sqrMagnitude);
                    bool inner = same && InsideDiffers(b.v[i0], b.v[i1], b.v[i2], c0, lo, hi);   // 頂点はそろっているが中を車道が横切る
                    if (same && !inner)
                    {
                        if (c0) { changed = true; KaidoDiag.Hit(slab ? "cover.cutSlab" : "cover.cut", b.v[i0]); continue; }   // 丸ごと車道の上
                        outTris.Add(i0); outTris.Add(i1); outTris.Add(i2);
                        continue;
                    }
                    changed = true;
                    if (e > SplitEdge * SplitEdge)
                    {
                        // 境目を直線で近似できる大きさまで、いちばん長い辺の中点で 2 つに割る（巻き順はそのまま）。
                        // 4 等分は形を保ったまま縮むので、細長い三角形（長い区間の側溝の壁など）が幅数 mm の細長い三角形の列になる
                        float d01 = (b.v[i0] - b.v[i1]).sqrMagnitude, d12 = (b.v[i1] - b.v[i2]).sqrMagnitude;
                        var (ea, eb, ec) = d01 >= e ? (i0, i1, i2) : d12 >= e ? (i1, i2, i0) : (i2, i0, i1);
                        int mm = Mid(b, ea, eb);
                        queue.Push((ea, mm, ec)); queue.Push((mm, eb, ec));
                        continue;
                    }
                    if (same)
                    {
                        // 小さいのに中だけ車道（細い角など）: 頂点に従う
                        if (c0) { KaidoDiag.Hit(slab ? "cover.cutSlab" : "cover.cut", b.v[i0]); continue; }
                        outTris.Add(i0); outTris.Add(i1); outTris.Add(i2);
                        continue;
                    }
                    // 切り分け: 車道の上でない頂点だけの多角形（元の巻き順のまま）を残す
                    KaidoDiag.Hit(slab ? "cover.cutSlab" : "cover.cut", b.v[i0]);
                    int[] idx = { i0, i1, i2 }; bool[] cv = { c0, c1, c2 };
                    var poly = new List<int>(); int pIn = -1, pOut = -1;   // 境目の 2 点（多角形の中で、車道へ入る所・車道から出る所）
                    Vector3 inside = Vector3.zero; int nIn = 0;
                    for (int k = 0; k < 3; k++)
                    {
                        int a = idx[k], c = idx[(k + 1) % 3]; bool ca = cv[k], cc = cv[(k + 1) % 3];
                        if (!ca) poly.Add(a); else { inside += b.v[a]; nIn++; }
                        if (ca != cc)
                        {
                            int x = Edge(b, ca ? c : a, ca ? a : c, CovP);   // 外側の点から内側の点へ向けて境目を探す
                            poly.Add(x);
                            if (!ca) pIn = x; else pOut = x;
                        }
                    }
                    // 4 角の残り（頂点 2 つが車道の外）は、0-2 で切ると細長い三角形（境目の点が頂点のすぐそば）になり 1-3 ならならないとき 1-3 で切る
                    int f0 = 0;
                    if (poly.Count == 4 && (KaidoMeshBuilder.Sliver(b.v[poly[0]], b.v[poly[1]], b.v[poly[2]]) || KaidoMeshBuilder.Sliver(b.v[poly[0]], b.v[poly[2]], b.v[poly[3]]))
                        && !KaidoMeshBuilder.Sliver(b.v[poly[1]], b.v[poly[2]], b.v[poly[3]]) && !KaidoMeshBuilder.Sliver(b.v[poly[1]], b.v[poly[3]], b.v[poly[0]])) f0 = 1;
                    for (int k = 1; k + 1 < poly.Count; k++) { outTris.Add(poly[f0]); outTris.Add(poly[(f0 + k) % poly.Count]); outTris.Add(poly[(f0 + k + 1) % poly.Count]); }
                    if (slab && pIn >= 0 && pOut >= 0 && nIn > 0)
                    {
                        Vector3 nrm = Vector3.Cross(b.v[i1] - b.v[i0], b.v[i2] - b.v[i0]);
                        if (nrm.sqrMagnitude > 1e-12f && Mathf.Abs(nrm.normalized.y) > 0.5f)   // 上を向いた面（歩道の天端）の切り口だけに立てる
                        {
                            Vector3 mid = (b.v[pIn] + b.v[pOut]) * 0.5f, dir = inside / nIn - mid; dir.y = 0f;
                            if (dir.sqrMagnitude > 1e-10f) walls.Add((pIn, pOut, dir.normalized));
                        }
                    }
                }
                if (!changed) continue;
                t.RemoveRange(start, t.Count - start);
                t.AddRange(outTris);
                // 切り口の縦の面: 天端の境目から路面の下まで
                foreach (var (p, q, inward) in walls)
                {
                    Vector3 P = b.v[p], Q = b.v[q];
                    float yP = Covered(P + inward * (Margin + 0.05f), lo, hi), yQ = Covered(Q + inward * (Margin + 0.05f), lo, hi);
                    if (float.IsNaN(yP)) yP = P.y - 0.3f; if (float.IsNaN(yQ)) yQ = Q.y - 0.3f;
                    var Pd = new Vector3(P.x, Mathf.Min(P.y, yP) - Sink, P.z); var Qd = new Vector3(Q.x, Mathf.Min(Q.y, yQ) - Sink, Q.z);
                    int a0 = b.Add(P, inward, b.uv[p]), a1 = b.Add(Q, inward, b.uv[q]);
                    int a2 = b.Add(Qd, inward, b.uv[q] + new Vector2(0f, Q.y - Qd.y)), a3 = b.Add(Pd, inward, b.uv[p] + new Vector2(0f, P.y - Pd.y));
                    b.Quad(a0, a1, a2, a3, inward, s);
                }
            }
        }

        /// <summary>辺 out→in（out は車道の上でない、in は車道の上）の上で、車道の上になる境目を二分探索で求めて頂点を足す。</summary>
        static int Edge(Builder b, int o, int i, System.Func<Vector3, bool> cov)
        {
            float lo = 0f, hi = 1f;
            for (int k = 0; k < 14; k++) { float m = (lo + hi) * 0.5f; if (cov(Vector3.Lerp(b.v[o], b.v[i], m))) hi = m; else lo = m; }
            float f = lo;
            return b.Add(Vector3.Lerp(b.v[o], b.v[i], f), Vector3.Lerp(b.n[o], b.n[i], f).normalized, Vector2.Lerp(b.uv[o], b.uv[i], f));
        }

        /// <summary>三角形の中を Probe 間隔の点で調べ、頂点（c = 頂点が車道の上か）と違う所があるか。</summary>
        bool InsideDiffers(Vector3 a, Vector3 b, Vector3 c, bool cv, float lo, float hi)
        {
            float L = Mathf.Max((a - b).magnitude, (b - c).magnitude, (c - a).magnitude);
            int n = Mathf.Min(64, Mathf.CeilToInt(L / Probe));
            if (n < 2) return !float.IsNaN(Covered((a + b + c) / 3f, lo, hi)) != cv;
            for (int i = 0; i <= n; i++)
                for (int j = 0; i + j <= n; j++)
                {
                    if ((i == 0 && j == 0) || (i == n) || (j == n)) continue;   // 頂点は調べ済み
                    Vector3 p = a + (b - a) * (i / (float)n) + (c - a) * (j / (float)n);
                    if (!float.IsNaN(Covered(p, lo, hi)) != cv) return true;
                }
            return false;
        }

        static int Mid(Builder b, int i, int j) => b.Add((b.v[i] + b.v[j]) * 0.5f, (b.n[i] + b.n[j]).normalized, (b.uv[i] + b.uv[j]) * 0.5f);
    }
}
