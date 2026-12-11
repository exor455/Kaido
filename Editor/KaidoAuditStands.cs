using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 検査の続き: 生成物全部が満たすべき一般の条件を、1 つの規則ずつで調べる（機能の組み合わせで起きる壊れ方を拾う）。
    /// 1 置き場所: 立てる物の根元が横断歩道の歩く帯（StandInWalk）・宙（BaseFloat）・深く埋まる（BaseBuried）・車道の上（StandOnRoad）、同じ物が二重（PartOverlap）
    /// 2 めり込み: 別の物の部品が柱・板・灯器・木などの中に入る（Intrude）、灯器・板どうしの食い込み（PartOverlap）
    /// 3 面のつながり: 歩道（WalkGap）・路面（RoadGap）の継ぎ目の隙間と段、同じ高さで重なる面（ZFight）、縁石の切れ（CurbGap）、
    ///   沿道の帯の裏返り（StripFlip）、沿道の帯の内側のつぶれ（SideCollapse）、歩ける面の縁のとがり（WalkSpike）
    /// 4 メッシュ: NaN（MeshNaN）、面積ほぼ 0（MeshDegenerate）、細長い上面（MeshSliver）、UV の伸び（UVStretch）、16bit の索引あふれ（IndexOverflow）
    /// 5 当たり判定: 歩ける面に無い（ColliderMissing）・ずれ（ColliderOff）・宙に当たり判定だけ（ColliderGhost）
    /// 6 向き: 標識・灯器が車の方を向かない（FaceWrong）、路面文字が車線の外・逆向き（TextWrong）
    /// 7 橋: 橋脚が道路の上（PierOnRoad）・桁下 2m 未満（PierLow）、欄干が床版の縁に無い（RailOffDeck）
    /// 8 決定性: 2 回作り直すと形が変わる（NotRepeatable、Run の最初に調べる）
    /// 立てる物は、メッシュ（沿道・信号）では細長く縦に立つ部品（同じ軸に重なる部品は 1 本）、置いた物（標識・沿道のプレハブ）では 1 つの GameObject。
    /// </summary>
    public static partial class KaidoAudit
    {
        public static double LastExtraMs;      // この追加の検査にかかった時間（試験の報告用）
        public static bool CheckRepeat = true; // 作り直しの決定性を調べる（作り直しを 1 回する）
        public static System.Action<Kind, Vector3, string> Trace;   // 開発用: まとめる前の所見 1 つずつ

        const float Slender = 3f;           // 柱とみなす: 高さが太さの 3 倍以上
        const float FloatTol = 0.3f;        // 根元の下これ以内に面があれば浮いていない
        const float BuryTol = 0.3f;         // 根元が路面・地面よりこれ以上下なら埋まっている
        const float GapTol = 0.03f;         // 継ぎ目の隙間・段の許し
        const float UpY = 0.8f;             // 上向きの面: 法線の y がこれより上
        const float RoadTopY = 0.5f;        // 路面の上面（MarksOnRoad と同じ）: 坂の急カーブの内側の縁は 37° を超える（均しの上限 MaxSplineDev の外。急カーブの警告で知らせる）
        const float IntrudeTol = 0.02f;     // めり込みの許し（接して付く部品は数えない）
        // SignLevel: 板・灯器の下端の、その道路の路面の縁からの高さの範囲。
        // 路肩に立てる板と歩行者用灯器: 標識令の路側式の下端 1.8m（歩道の上 2.5m）、Kaido の歩行者用灯器 2.4m。歩道の段・路肩の勾配の分を見込んで 1.0〜3.5m
        // 車道の上の灯器: 建築限界 4.5m 以上、Kaido は 5.3m（同じ柱の灯器を上へずらす分を見込んで）7.0m まで
        const float SignLevelMin = 1.0f, SignLevelMax = 3.5f;
        const float HeadLevelMin = 4.5f, HeadLevelMax = 7.0f;

        /// <summary>メッシュのつながった部品（頂点を共有する三角形の集まり）。v はワールド座標。</summary>
        class Comp
        {
            public Vector3 min, max; public int sub; public List<int> idx = new List<int>(); public List<int> tris = new List<int>(); public Vector3[] v; public int[] allTri;
            public int obj = -1;          // 置いた物の番号（同じ物の部品どうしは数えない）
            public string src;            // "roadside" / "signal" / "object"
            Vector2[] hull;
            public Vector3 Ext => max - min;
            public Vector3 Center => (min + max) * 0.5f;
            public bool IsSlender { get { var e = Ext; float w = Mathf.Max(e.x, e.z); return e.y >= 0.5f && e.y >= Slender * w && w <= 0.8f; } }
            public Vector2[] Hull { get { if (hull == null) hull = ConvexXZ(this); return hull; } }
            /// <summary>同じ物か: 置いた物は同じ GameObject、メッシュは同じ出どころの同じサブメッシュ（同じ材質の部品は 1 つの物の一部とみなす）。</summary>
            public bool Same(Comp o) => src == o.src && (obj >= 0 || o.obj >= 0 ? obj == o.obj : sub == o.sub);
        }

        static List<Comp> Components(Mesh mesh, Matrix4x4 W, string src, int obj = -1, bool weld = false)
        {
            var res = new List<Comp>();
            if (mesh == null || mesh.vertexCount == 0) return res;
            var v = mesh.vertices;
            for (int i = 0; i < v.Length; i++) v[i] = W.MultiplyPoint3x4(v[i]);
            int n = v.Length;
            var par = new int[n]; var sub = new int[n];
            for (int i = 0; i < n; i++) { par[i] = i; sub[i] = -1; }
            int Find(int x) { while (par[x] != x) { par[x] = par[par[x]]; x = par[x]; } return x; }
            void Union(int a, int b) { a = Find(a); b = Find(b); if (a != b) par[a] = b; }
            // 同じ位置（1mm）の頂点もつなぐ: 角を立てた形（面ごとに頂点を分けた柱・箱）は頂点を共有しないので、そのままだと面 1 枚ずつが別の部品になる
            var at = new Dictionary<(int, int, int), int>();
            for (int i = 0; i < n && weld; i++)
            {
                var key = (Mathf.RoundToInt(v[i].x * 1000f), Mathf.RoundToInt(v[i].y * 1000f), Mathf.RoundToInt(v[i].z * 1000f));
                if (at.TryGetValue(key, out int j)) Union(i, j); else at[key] = i;
            }
            var all = new List<int>();
            for (int s = 0; s < mesh.subMeshCount; s++)
            {
                var t = mesh.GetTriangles(s);
                for (int i = 0; i < t.Length; i += 3) { Union(t[i], t[i + 1]); Union(t[i + 1], t[i + 2]); sub[t[i]] = sub[t[i + 1]] = sub[t[i + 2]] = s; }
                all.AddRange(t);
            }
            var allTri = all.ToArray();
            var map = new Dictionary<int, Comp>();
            for (int i = 0; i < n; i++)
            {
                if (sub[i] < 0) continue;
                int r = Find(i);
                if (!map.TryGetValue(r, out var c)) { c = new Comp { min = v[i], max = v[i], sub = sub[i], v = v, allTri = allTri, src = src, obj = obj }; map[r] = c; res.Add(c); }
                c.min = Vector3.Min(c.min, v[i]); c.max = Vector3.Max(c.max, v[i]); c.idx.Add(i);
            }
            for (int i = 0; i < allTri.Length; i += 3) map[Find(allTri[i])].tris.Add(i);
            return res;
        }

        /// <summary>部品の上から見た凸包（平らな板も厚みが出るよう各点を ±5mm 広げる）。</summary>
        static Vector2[] ConvexXZ(Comp c)
        {
            var pts = new List<Vector2>();
            var seen = new HashSet<long>();
            foreach (int i in c.idx)
            {
                var p = c.v[i];
                long key = ((long)Mathf.RoundToInt(p.x * 200f) << 32) ^ (uint)Mathf.RoundToInt(p.z * 200f);
                if (!seen.Add(key)) continue;
                pts.Add(new Vector2(p.x + 0.005f, p.z)); pts.Add(new Vector2(p.x - 0.005f, p.z));
                pts.Add(new Vector2(p.x, p.z + 0.005f)); pts.Add(new Vector2(p.x, p.z - 0.005f));
            }
            pts.Sort((a, b) => a.x != b.x ? a.x.CompareTo(b.x) : a.y.CompareTo(b.y));
            if (pts.Count < 3) return pts.ToArray();
            float Cr(Vector2 o, Vector2 a, Vector2 b) => (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
            var h = new Vector2[pts.Count * 2]; int k = 0;
            for (int i = 0; i < pts.Count; i++) { while (k >= 2 && Cr(h[k - 2], h[k - 1], pts[i]) <= 0) k--; h[k++] = pts[i]; }
            for (int i = pts.Count - 2, t = k + 1; i >= 0; i--) { while (k >= t && Cr(h[k - 2], h[k - 1], pts[i]) <= 0) k--; h[k++] = pts[i]; }
            var res = new Vector2[k - 1]; System.Array.Copy(h, res, k - 1);
            return res;
        }

        static float HullArea(Vector2[] h)
        {
            float a = 0f;
            for (int i = 0; i < h.Length; i++) { var p = h[i]; var q = h[(i + 1) % h.Length]; a += p.x * q.y - q.x * p.y; }
            return Mathf.Abs(a) * 0.5f;
        }

        /// <summary>2 つの凸包の食い込み（分離軸で測った重なりのいちばん小さいもの）。離れていれば 0 以下。</summary>
        static float Penetration(Vector2[] A, Vector2[] B)
        {
            if (A.Length < 3 || B.Length < 3) return 0f;
            float best = float.MaxValue;
            foreach (var P in new[] { A, B })
                for (int i = 0; i < P.Length; i++)
                {
                    Vector2 e = P[(i + 1) % P.Length] - P[i];
                    Vector2 ax = new Vector2(-e.y, e.x); float l = ax.magnitude; if (l < 1e-6f) continue; ax /= l;
                    float a0 = float.MaxValue, a1 = float.MinValue, b0 = float.MaxValue, b1 = float.MinValue;
                    foreach (var p in A) { float d = Vector2.Dot(p, ax); a0 = Mathf.Min(a0, d); a1 = Mathf.Max(a1, d); }
                    foreach (var p in B) { float d = Vector2.Dot(p, ax); b0 = Mathf.Min(b0, d); b1 = Mathf.Max(b1, d); }
                    float o = Mathf.Min(a1, b1) - Mathf.Max(a0, b0);
                    if (o < best) best = o;
                    if (best <= 0f) return best;
                }
            return best;
        }

        /// <summary>線分 p→q が、凸包 H を tol だけ内側へ縮めた柱状の箱（高さ y0+tol..y1-tol）の中を通るか。</summary>
        static bool SegmentInPrism(Vector3 p, Vector3 q, Vector2[] H, float y0, float y1, float tol)
        {
            if (H.Length < 3 || y1 - y0 <= 2f * tol) return false;
            float t0 = 0f, t1 = 1f;
            float area = 0f; for (int i = 0; i < H.Length; i++) { var a = H[i]; var b = H[(i + 1) % H.Length]; area += a.x * b.y - b.x * a.y; }
            float s = area > 0f ? 1f : -1f;
            Vector2 P = new Vector2(p.x, p.z), D = new Vector2(q.x - p.x, q.z - p.z);
            for (int i = 0; i < H.Length; i++)
            {
                Vector2 a = H[i], e = H[(i + 1) % H.Length] - a;
                float l = e.magnitude; if (l < 1e-6f) continue;
                Vector2 nIn = new Vector2(-e.y, e.x) * (s / l);    // 内向き
                float f0 = Vector2.Dot(P - a, nIn) - tol, fd = Vector2.Dot(D, nIn);
                if (Mathf.Abs(fd) < 1e-9f) { if (f0 < 0f) return false; continue; }
                float t = -f0 / fd;
                if (fd > 0f) t0 = Mathf.Max(t0, t); else t1 = Mathf.Min(t1, t);
                if (t0 > t1) return false;
            }
            // 箱の中にいる間（t0..t1）の高さが、縮めた高さの範囲にかかるか
            float ya = Mathf.Lerp(p.y, q.y, t0), yb = Mathf.Lerp(p.y, q.y, t1);
            return Mathf.Max(ya, yb) >= y0 + tol && Mathf.Min(ya, yb) <= y1 - tol;
        }

        /// <summary>立てる物 1 本（柱の部品の集まり、または置いた物 1 つ）。basePos は根元（ワールド）。</summary>
        class Stand { public Vector3 basePos; public List<Comp> poles = new List<Comp>(); public int obj = -1; public string src; public string name; public bool onPart; }

        /// <summary>所見をまとめる先と、地面の高さを探すための区間の中心線の点（1m おき、ワールド）。</summary>
        class AuditCtx
        {
            public KaidoNetwork net; public Matrix4x4 M, Mi;
            public List<(int gi, Vector3 c, float r)> nodeC = new List<(int, Vector3, float)>();
            public List<(Vector3 w, int spline, bool bridge, float d, float rawY)> pts = new List<(Vector3, int, bool, float, float)>();   // rawY: 均す前の中心線の高さ
            readonly Dictionary<long, List<int>> grid = new Dictionary<long, List<int>>();
            const float Cell = 5f;
            static long Key(int x, int z) => ((long)x << 32) ^ (uint)z;

            public AuditCtx(KaidoNetwork net, List<KaidoNodes.Geometry> geoms, Matrix4x4 M)
            {
                this.net = net; this.M = M; Mi = M.inverse;
                for (int gi = 0; gi < geoms.Count; gi++)
                {
                    var g = geoms[gi];
                    if (g.approaches.Count < 2) continue;
                    float R = 0f; foreach (var a in g.approaches) R = Mathf.Max(R, a.markTrim + a.half + 8f);
                    nodeC.Add((gi, M.MultiplyPoint3x4(g.center), R));
                }
                var sps = net.splineContainer.Splines;
                for (int i = 0; i < sps.Count; i++)
                {
                    var sp = sps[i]; if (sp.Count < 2) continue;
                    float len = sp.GetLength(); int k = Mathf.Max(2, Mathf.CeilToInt(len) + 1);
                    // 坂の急カーブは路面を作る帯と同じく均した高さ（FlattenTight で動いた分を足す）
                    var fs0 = KaidoMeshBuilder.SampleSpline(sp, Matrix4x4.identity, net.minSegmentLength, net.maxSegmentLength, net.angleThreshold, 0f, 0f, net.SegmentMinRadius(i));
                    var fs = KaidoMeshBuilder.SampleSpline(sp, Matrix4x4.identity, net.minSegmentLength, net.maxSegmentLength, net.angleThreshold, 0f, 0f, net.SegmentMinRadius(i), null, KaidoMeshBuilder.FlattenHalf(net, i));
                    for (int j = 0; j < k; j++)
                    {
                        float d = len * j / (k - 1);
                        var lp = (Vector3)sp.EvaluatePosition(sp.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Normalized));
                        float rawY = M.MultiplyPoint3x4(lp).y;
                        if (fs != null && fs0 != null) { KaidoMeshBuilder.Interpolate(fs, d, out var fp, out _, out _, out _); KaidoMeshBuilder.Interpolate(fs0, d, out var fp0, out _, out _, out _); lp.y += fp.y - fp0.y; }
                        var p = M.MultiplyPoint3x4(lp);
                        int id = pts.Count;
                        pts.Add((p, i, KaidoGradeSep.OnBridge(net, i, d, len), d, rawY));
                        long key = Key(Mathf.FloorToInt(p.x / Cell), Mathf.FloorToInt(p.z / Cell));
                        if (!grid.TryGetValue(key, out var l)) grid[key] = l = new List<int>();
                        l.Add(id);
                    }
                }
            }

            /// <summary>XZ でいちばん近い中心線の点（filter を通るもの、maxDist 以内）。無ければ -1。</summary>
            public int Nearest(Vector3 w, float maxDist, System.Func<int, bool> filter)
            {
                int cx = Mathf.FloorToInt(w.x / Cell), cz = Mathf.FloorToInt(w.z / Cell);
                int best = -1; float bd = maxDist * maxDist;
                int rings = Mathf.CeilToInt(maxDist / Cell) + 1;
                for (int r = 0; r <= rings; r++)
                {
                    if (best >= 0 && (r - 1) * Cell > Mathf.Sqrt(bd)) break;
                    for (int x = cx - r; x <= cx + r; x++)
                        for (int z = cz - r; z <= cz + r; z++)
                        {
                            if (Mathf.Abs(x - cx) != r && Mathf.Abs(z - cz) != r) continue;
                            if (!grid.TryGetValue(Key(x, z), out var l)) continue;
                            foreach (int id in l)
                            {
                                if (filter != null && !filter(id)) continue;
                                var p = pts[id].w; float d = (p.x - w.x) * (p.x - w.x) + (p.z - w.z) * (p.z - w.z);
                                if (d < bd) { bd = d; best = id; }
                            }
                        }
                }
                return best;
            }

            /// <summary>まとめ先: 交差点のまわりは交差点の番号（0 以上）、それ以外はいちばん近い区間（-2 - 区間）。</summary>
            public int Owner(Vector3 w)
            {
                foreach (var n in nodeC) if (new Vector2(w.x - n.c.x, w.z - n.c.z).sqrMagnitude < n.r * n.r) return n.gi;
                int id = Nearest(w, 1000f, null);
                return id >= 0 ? -2 - pts[id].spline : -2;
            }

            /// <summary>
            /// 地面の高さ: テレインがあればその高さ。無ければ、いちばん近い橋でない中心線の高さ（地面は道路に合わせてあるとみなす）。
            /// exclude の区間は使わない（橋脚の地面に自分の坂を使わない）。見つからなければ NaN。
            /// </summary>
            public float Ground(Vector3 w, int exclude = -1)
            {
                float ty = TerrainY(w);
                if (!float.IsNaN(ty)) return ty;
                int id = Nearest(w, 60f, k => !pts[k].bridge && pts[k].spline != exclude);
                if (id < 0 && exclude >= 0) id = Nearest(w, 60f, k => !pts[k].bridge);
                return id >= 0 ? pts[id].w.y : float.NaN;
            }

            /// <summary>いちばん近い中心線の高さ（橋も含む）。</summary>
            public float RoadY(Vector3 w)
            {
                int id = Nearest(w, 40f, null);
                return id >= 0 ? pts[id].w.y : float.NaN;
            }

            /// <summary>
            /// 水平でいちばん近い中心線の点の、区間・進む向き（水平）・横の位置（右が正）。同じ高さ（中心線の均した後か前の高さから ±3m）の点から選び
            /// （立体交差の上下の道を取り違えない）、無ければ高さを問わない。filter があればその点（区間を限るなど）だけから選ぶ。
            /// </summary>
            public bool Frame(Vector3 w, out int spline, out Vector3 tan, out float lat, out float d, System.Func<int, bool> filter = null)
            {
                int id = Nearest(w, 60f, k => (Mathf.Abs(pts[k].w.y - w.y) <= 3f || Mathf.Abs(pts[k].rawY - w.y) <= 3f) && (filter == null || filter(k)));
                if (id < 0) id = Nearest(w, 60f, filter);
                spline = -1; tan = Vector3.forward; lat = 0f; d = 0f;
                if (id < 0) return false;
                spline = pts[id].spline; d = pts[id].d;
                int a = id > 0 && pts[id - 1].spline == spline ? id - 1 : id, b = id + 1 < pts.Count && pts[id + 1].spline == spline ? id + 1 : id;
                tan = pts[b].w - pts[a].w; tan.y = 0f;
                if (tan.sqrMagnitude < 1e-8f) return false;
                tan.Normalize();
                Vector3 rt = Vector3.Cross(Vector3.up, tan);
                Vector3 off = w - pts[id].w; off.y = 0f;
                lat = Vector3.Dot(off, rt);
                return true;
            }
        }

        /// <summary>道路網の子のうち、名前が name で始まる物のメッシュ。区間・交差点ごとの部品の子は 1 つにつないだ物（KaidoGenerator.CombinedFilter）。</summary>
        static List<MeshFilter> Filters(KaidoNetwork net, string name)
        {
            var res = new List<MeshFilter>();
            foreach (Transform c in net.transform)
            {
                if (!c.name.StartsWith(name)) continue;
                if (KaidoGenerator.HasParts(c)) { var cf = KaidoGenerator.CombinedFilter(c); if (cf != null && cf.sharedMesh != null && cf.sharedMesh.vertexCount > 0) res.Add(cf); continue; }
                foreach (var mf in c.GetComponentsInChildren<MeshFilter>(true)) if (mf.sharedMesh != null && mf.sharedMesh.vertexCount > 0) res.Add(mf);
            }
            return res;
        }

        /// <summary>WalkSpike: 歩ける面の縁の頂点の角度（上面の三角形の角の合計）がこれ未満ならとがり (°)。</summary>
        const float SpikeAngle = 60f;

        /// <summary>継ぎ目の隙間（WalkGap・RoadGap）: 向かい合う縁とみなす開きの上限 tan(30°)。縁に沿って 0.15m ずらして幅がこれ以上変われば、隙間の帯でなく外縁のへこんだ角。</summary>
        const float FacingTan = 0.577f;

        // 最後の検査で浮いていた（BaseFloat）立てる物: 根元、柱の下端、テレインが無い所の地面の高さ
        static readonly List<(Vector3 b, float reach, float ground)> offSurf = new List<(Vector3, float, float)>();

        /// <summary>
        /// 最後の検査で浮いていた立てる物を、今のテレインで数え直す（試験で「テレインを道に合わせる」の後に見る。面の側は変わらない）。
        /// 合わせる前に浮いていなかった物は数えない（テレインを下げた所の柱は、作り直せば地面まで伸びる。試験は作り直さない）。
        /// </summary>
        public static int BaseFloatNow()
        {
            int n = 0;
            foreach (var (b, reach, ground) in offSurf)
            {
                float ty = TerrainY(b), gy = float.IsNaN(ty) ? ground : ty;
                if (float.IsNaN(gy) || gy < reach - FloatTol) n++;
            }
            return n;
        }

        static void Stands(KaidoNetwork net, List<KaidoNodes.Geometry> geoms, Matrix4x4 M, List<Finding> list, AuditCtx ctx0 = null)
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            offSurf.Clear();
            var ctx = ctx0 ?? new AuditCtx(net, geoms, M);
            var found = new Dictionary<(Kind, int), Finding>();
            void Add(Kind k, Vector3 p, string note = null)
            {
                Trace?.Invoke(k, p, note);
                int ow = ctx.Owner(p);
                if (found.TryGetValue((k, ow), out var f)) { f.count++; return; }
                f = ow >= 0 ? new Finding { kind = k, pos = p, node = ow } : new Finding { kind = k, pos = p, spline = -2 - ow };
                f.note = note;
                found[(k, ow)] = f; list.Add(f);
            }

            var temps = new List<GameObject>();
            var sideMfs = Filters(net, KaidoNetwork.RoadsideChildName).Where(m => !m.transform.name.StartsWith(KaidoNetwork.RoadsideColliderChildName)).ToList();
            foreach (var mf in sideMfs)
            {
                var go = new GameObject("__KaidoAuditSide2") { layer = SideLayer, hideFlags = HideFlags.HideAndDontSave };
                go.transform.SetPositionAndRotation(mf.transform.position, mf.transform.rotation);
                go.transform.localScale = mf.transform.lossyScale;
                go.AddComponent<MeshCollider>().sharedMesh = mf.sharedMesh;
                temps.Add(go);
            }
            Physics.SyncTransforms();
            int surf = (1 << Layer) | (1 << SideLayer);
            long PK(int x, int z) => ((long)x << 32) ^ (uint)z;
            try
            {
                // ---- 部品を集める ----
                var sideComps = new List<Comp>();
                foreach (var mf in sideMfs) sideComps.AddRange(Components(mf.sharedMesh, mf.transform.localToWorldMatrix, "roadside", -1, true));
                var sigComps = new List<Comp>();
                foreach (var mf in Filters(net, KaidoNetwork.SignalsChildName)) sigComps.AddRange(Components(mf.sharedMesh, mf.transform.localToWorldMatrix, "signal", -1, true));
                var insts = new List<Transform>();
                foreach (var name in new[] { KaidoNetwork.SignsChildName, KaidoNetwork.AttachmentsChildName })
                {
                    var t = net.transform.Find(name);
                    if (t != null) foreach (Transform c in t) if (c.gameObject.activeInHierarchy) insts.Add(c);
                }
                var instSet = new HashSet<Transform>(insts);
                var instComps = new List<Comp>();
                for (int k = 0; k < insts.Count; k++)
                    foreach (var mf in insts[k].GetComponentsInChildren<MeshFilter>(false))
                        instComps.AddRange(Components(mf.sharedMesh, mf.transform.localToWorldMatrix, "object", k, true));
                var allComps = new List<Comp>(); allComps.AddRange(sideComps); allComps.AddRange(sigComps); allComps.AddRange(instComps);

                // 車道の上に置くのが正しい物（中央のポール・視線誘導標・サーキットの縁石など）がある区間
                var onRoadKinds = new HashSet<int>();
                foreach (var sl in net.sideLines)
                    if (sl != null && (sl.type == KaidoNetwork.RoadsideType.CircuitKerb || sl.type == KaidoNetwork.RoadsideType.CenterPole
                        || sl.type == KaidoNetwork.RoadsideType.Delineator || sl.type == KaidoNetwork.RoadsideType.Driveway || (sl.type == KaidoNetwork.RoadsideType.Gutter && sl.variant == 3) || KaidoRoadside.AutoWidth(sl))) onRoadKinds.Add(sl.spline);
                if (net.roadPaints != null) foreach (var rp in net.roadPaints) if (rp != null && rp.target == KaidoNetwork.PaintTarget.CenterPole) onRoadKinds.Add(rp.spline);

                // ================= 1 置き場所 =================
                var stands = new List<Stand>();
                void Cluster(List<Comp> comps, string src)
                {
                    var mine = new List<Stand>();
                    var grid = new Dictionary<long, List<Stand>>();
                    foreach (var c in comps)
                    {
                        if (!c.IsSlender) continue;
                        if (src == "signal" && c.sub != 1) continue;   // 信号は柱の材質の部品だけ（歩行者用の灯器は縦長でも柱でない）
                        Vector3 a = c.Center;
                        int gx = Mathf.FloorToInt(a.x / 0.5f), gz = Mathf.FloorToInt(a.z / 0.5f);
                        Stand hit = null;
                        for (int x = gx - 1; x <= gx + 1 && hit == null; x++)
                            for (int z = gz - 1; z <= gz + 1 && hit == null; z++)
                                if (grid.TryGetValue(PK(x, z), out var l))
                                    foreach (var s in l) { var q = s.poles[0].Center; if (new Vector2(q.x - a.x, q.z - a.z).magnitude < 0.03f) { hit = s; break; } }
                        if (hit == null)
                        {
                            hit = new Stand { src = src };
                            mine.Add(hit);
                            if (!grid.TryGetValue(PK(gx, gz), out var l)) grid[PK(gx, gz)] = l = new List<Stand>();
                            l.Add(hit);
                        }
                        hit.poles.Add(c);
                    }
                    var keep = new List<Stand>();
                    foreach (var s in mine)
                    {
                        // 根元: いちばん長い部品（柱の本体）の下端。地面の下へ伸ばした部品・根元の巻きは本体より短い
                        Comp main = s.poles[0];
                        foreach (var c in s.poles) if (c.Ext.y > main.Ext.y) main = c;
                        s.basePos = new Vector3(main.Center.x, main.min.y, main.Center.z);
                        // 高い所の短い縦の部品（電柱の頭の金具・碍子など、ほかの物に付く物）は立てる物でない: 2m 未満で、根元が道路の高さより 1m 以上上
                        float ry = ctx.RoadY(s.basePos);
                        if (main.Ext.y < 2f && !float.IsNaN(ry) && s.basePos.y > ry + 1f) continue;
                        // 別の部品の天端（道路より 0.4m 以上高い上向きの面）に立つ短い縦の部品（欄干の壁の上の支柱など）は、その部品に付く物: 根元の置き場所は見ない（下の部品の方で見る）
                        s.onPart = main.Ext.y < 2f && !float.IsNaN(ry) && Physics.Raycast(new Ray(s.basePos + Vector3.up * 0.05f, Vector3.down), out var onTop, 0.1f, 1 << SideLayer)
                            && onTop.normal.y > 0.8f && onTop.point.y > ry + 0.4f;
                        keep.Add(s);
                        s.name = $"{src} pole#{main.sub} h{main.Ext.y:F2} w{Mathf.Max(main.Ext.x, main.Ext.z):F2}";
                        // 同じ所に同じ部品が 2 つ（二重に作った柱）
                        for (int i = 0; i < s.poles.Count; i++)
                            for (int j = i + 1; j < s.poles.Count; j++)
                                if ((s.poles[i].min - s.poles[j].min).sqrMagnitude < 1e-4f && (s.poles[i].max - s.poles[j].max).sqrMagnitude < 1e-4f)
                                    Add(Kind.PartOverlap, s.basePos, s.name + " twice");
                    }
                    stands.AddRange(keep);
                }
                Cluster(sideComps, "roadside");
                Cluster(sigComps, "signal");
                for (int k = 0; k < insts.Count; k++)
                {
                    var s = new Stand { src = "object", obj = k, basePos = insts[k].position, name = insts[k].name };
                    foreach (var c in instComps) if (c.obj == k && c.IsSlender) s.poles.Add(c);
                    stands.Add(s);
                }
                for (int i = 0; i < insts.Count; i++)
                    for (int j = i + 1; j < insts.Count; j++)
                        if ((insts[i].position - insts[j].position).sqrMagnitude < 0.0004f) Add(Kind.PartOverlap, insts[i].position, insts[i].name + " / " + insts[j].name);

                foreach (var s in stands)
                {
                    Vector3 b = s.basePos;
                    if (s.onPart) continue;
                    // StandInWalk: 根元が横断歩道の歩く帯の中
                    if (KaidoWalkBands.Hit(net, ctx.Mi.MultiplyPoint3x4(b)) != null) Add(Kind.StandInWalk, b, s.name);
                    // BaseFloat: 根元の下 0.3m 以内に面（路面・沿道の面・地面）が無い
                    // 地面の下へ伸ばした柱（標識・信号の KaidoDecals.PoleBury）は、柱の下端が面に届けば浮いていない
                    float reach = b.y; foreach (var c in s.poles) reach = Mathf.Min(reach, c.min.y);
                    bool onSurf = Physics.Raycast(new Ray(b + Vector3.up * 0.45f, Vector3.down), 0.45f + FloatTol + (b.y - reach), surf);
                    float gy = ctx.Ground(b);
                    if (!onSurf && (float.IsNaN(gy) || gy < reach - FloatTol)) offSurf.Add((b, reach, gy));
                    if (!onSurf && (float.IsNaN(gy) || gy < reach - FloatTol)) Add(Kind.BaseFloat, b, s.name + (float.IsNaN(gy) ? " no ground" : $" ground {gy - b.y:F2}"));
                    // BaseBuried: 根元が路面・地面より 0.3m 以上下（根元の上 3m 以内の路面・地面が根元より上）
                    float top = float.NaN;
                    if (Physics.Raycast(new Ray(b + Vector3.up * 3f, Vector3.down), out var rh, 3f, 1 << Layer)) top = rh.point.y;
                    float ty = TerrainY(b); if (!float.IsNaN(ty) && ty < b.y + 3f && (float.IsNaN(top) || ty > top)) top = ty;
                    if (!float.IsNaN(top) && top - b.y > BuryTol) Add(Kind.BaseBuried, b, s.name + $" {top - b.y:F2}m");
                    // StandAway: 仕える道路のそば（水平 道の半幅＋StandReach 以内）に、根元と高さ ±StandDy の中心線が無い
                    { string why = StandAway(ctx, b); if (why != null) Add(Kind.StandAway, b, s.name + " " + why); }
                    // StandOnRoad: 根元が車道の中（まわり 0.3m も車道で、高さが近い）。車道の上に置く種類の区間は除く
                    if (Physics.Raycast(new Ray(b + Vector3.up * 0.5f, Vector3.down), out var r0, 1f, 1 << Layer))
                    {
                        bool inner = true;
                        foreach (var o in new[] { new Vector3(0.3f, 0, 0), new Vector3(-0.3f, 0, 0), new Vector3(0, 0, 0.3f), new Vector3(0, 0, -0.3f) })
                            if (!Physics.Raycast(new Ray(b + o + Vector3.up * 0.5f, Vector3.down), out var r2, 1f, 1 << Layer) || Mathf.Abs(r2.point.y - r0.point.y) > 0.3f) { inner = false; break; }
                        if (inner && ctx.Frame(b, out int sp, out _, out _, out _) && !onRoadKinds.Contains(sp) && !OnShoulder(net, ctx.M, b)) Add(Kind.StandOnRoad, b, s.name);   // 路肩（外側線の外。地面の無い所の標識はここ）は車道の上としない
                    }
                }

                // ================= 2 めり込み =================
                var poleOf = new Dictionary<Comp, Stand>();
                foreach (var s in stands) foreach (var c in s.poles) poleOf[c] = s;
                // 灯器・板・灯具どうしの食い込み（同じ置いた物の部品どうしは数えない）
                var parts = new List<Comp>();
                foreach (var c in allComps)
                {
                    if (c.IsSlender) continue;
                    var e = c.Ext; float big = Mathf.Max(e.x, Mathf.Max(e.y, e.z));
                    if (c.src == "signal") { if (c.sub == 0 && e.x * e.y * e.z >= 0.03f && big <= 1.5f) parts.Add(c); continue; }   // 灯器（庇・帯は小さいので入らない）
                    if (big < 0.2f || big > 1.5f) continue;
                    if (c.obj < 0) { float ry = ctx.RoadY(c.Center); if (float.IsNaN(ry) || c.min.y < ry + 1f) continue; }   // 沿道のメッシュの中の、道路より 1m 以上高い所の物だけ（柵・植え込みの部品を除く）
                    parts.Add(c);
                }
                bool Near(Comp a, Comp b) => a.min.x < b.max.x && b.min.x < a.max.x && a.min.z < b.max.z && b.min.z < a.max.z;
                for (int i = 0; i < parts.Count; i++)
                    for (int j = i + 1; j < parts.Count; j++)
                    {
                        var a = parts[i]; var b = parts[j];
                        if (a.obj >= 0 && a.obj == b.obj) continue;
                        if (!Near(a, b) || Mathf.Min(a.max.y, b.max.y) - Mathf.Max(a.min.y, b.min.y) < 0.01f) continue;
                        // 沿道のメッシュの中では、灯具と腕・腕木と碍子のように 1 つの物の部品が接して重なるので、同じ形が同じ所に 2 つ（二重に作った）ときだけ数える。
                        // 信号の灯器は 1 つずつが別の物、置いた物・別のメッシュどうしも別の物
                        if (a.src == "roadside" && b.src == "roadside")
                        {
                            if ((a.min - b.min).sqrMagnitude < 1e-4f && (a.max - b.max).sqrMagnitude < 1e-4f) Add(Kind.PartOverlap, a.Center, $"roadside#{a.sub} twice");
                            continue;
                        }
                        if (Penetration(a.Hull, b.Hull) >= 0.01f) Add(Kind.PartOverlap, a.Center, $"{a.src}#{a.sub}/{b.src}#{b.sub} parts");
                    }
                // Intrude: 別の物の部品の辺が、入れ物（柱・板・灯器・木・屋根など、まとまった形の部品）の中を通る
                var boxes = new List<(Comp c, float y0, float y1)>();
                foreach (var c in allComps)
                {
                    var e = c.Ext; float horiz = Mathf.Max(e.x, e.z);
                    float y0 = c.min.y;
                    if (c.IsSlender) { if (poleOf.TryGetValue(c, out var st)) y0 = Mathf.Max(y0, st.basePos.y + 0.5f); }   // 柱は根元 0.5m より上（地面・歩道・縁石に埋めた所は数えない）
                    else
                    {
                        if (horiz > (c.obj >= 0 ? 4f : 2f) || e.y < 0.05f) continue;
                        // 上から見て中身の詰まった形だけ（植えますの縁のような輪は入れ物にしない）
                        float ha = HullArea(c.Hull);
                        if (ha >= 0.05f)
                        {
                            float proj = 0f;
                            foreach (int t in c.tris) { Vector3 p0 = c.v[c.allTri[t]], p1 = c.v[c.allTri[t + 1]], p2 = c.v[c.allTri[t + 2]]; proj += Mathf.Abs((p1.x - p0.x) * (p2.z - p0.z) - (p2.x - p0.x) * (p1.z - p0.z)) * 0.5f; }
                            if (proj * 0.5f < ha * 0.8f) continue;
                        }
                    }
                    { float ry = ctx.RoadY(c.Center); if (!float.IsNaN(ry)) y0 = Mathf.Max(y0, ry - 0.05f); }   // 路面より下（地中の桝など）は見えないので数えない
                    if (c.max.y - y0 < 0.05f) continue;
                    boxes.Add((c, y0, c.max.y));
                }
                var bgrid = new Dictionary<long, List<int>>();
                for (int i = 0; i < boxes.Count; i++)
                {
                    var c = boxes[i].c;
                    for (int x = Mathf.FloorToInt(c.min.x); x <= Mathf.FloorToInt(c.max.x); x++)
                        for (int z = Mathf.FloorToInt(c.min.z); z <= Mathf.FloorToInt(c.max.z); z++)
                        { if (!bgrid.TryGetValue(PK(x, z), out var l)) bgrid[PK(x, z)] = l = new List<int>(); l.Add(i); }
                }
                var intruded = new HashSet<(Comp, Comp)>();
                // 同じメッシュ（沿道どうし・信号どうし）では、取り付け（柱が腕・腕木を通る、短い腕・金具が柱や灯具に入る）と区別するため、
                // 入る側が道に沿って長い物（柵・横木・植え込み・壁・歩道、水平 2.5m 超え）のときだけ数える。別のメッシュ・置いた物どうしは全部数える
                foreach (var a in allComps)
                {
                    bool longA = Mathf.Max(a.Ext.x, a.Ext.z) > 2.5f;
                    foreach (int t in a.tris)
                        for (int e = 0; e < 3; e++)
                        {
                            Vector3 p = a.v[a.allTri[t + e]], q = a.v[a.allTri[t + (e + 1) % 3]];
                            int x0 = Mathf.FloorToInt(Mathf.Min(p.x, q.x)), x1 = Mathf.FloorToInt(Mathf.Max(p.x, q.x)), z0 = Mathf.FloorToInt(Mathf.Min(p.z, q.z)), z1 = Mathf.FloorToInt(Mathf.Max(p.z, q.z));
                            if ((x1 - x0 + 1) * (z1 - z0 + 1) > 400) continue;   // 20m を超える長い辺（電線の 1 径間など）は調べない
                            for (int x = x0; x <= x1; x++)
                                for (int z = z0; z <= z1; z++)
                                {
                                    if (!bgrid.TryGetValue(PK(x, z), out var l)) continue;
                                    foreach (int bi in l)
                                    {
                                        var (b, y0, y1) = boxes[bi];
                                        if (b == a || b.Same(a)) continue;
                                        if (a.src == b.src && a.obj < 0 && !longA) continue;
                                        if (poleOf.TryGetValue(b, out var sb) && poleOf.TryGetValue(a, out var sa) && sa == sb) continue;
                                        if (Mathf.Max(p.y, q.y) < y0 || Mathf.Min(p.y, q.y) > y1 || Mathf.Max(p.x, q.x) < b.min.x || Mathf.Min(p.x, q.x) > b.max.x || Mathf.Max(p.z, q.z) < b.min.z || Mathf.Min(p.z, q.z) > b.max.z) continue;
                                        if (intruded.Contains((a, b))) continue;
                                        if (!SegmentInPrism(p, q, b.Hull, y0, y1, IntrudeTol)) continue;
                                        intruded.Add((a, b));
                                        Add(Kind.Intrude, (p + q) * 0.5f, $"{a.src}#{a.sub} into {b.src}#{b.sub} ({b.Ext.x:F2}x{b.Ext.y:F2}x{b.Ext.z:F2})");
                                    }
                                }
                        }
                }

                // ================= 7 橋 =================
                foreach (var c in sideComps)
                {
                    var e = c.Ext;
                    if (c.idx.Count > 36 || e.y < 1.5f || Mathf.Min(e.x, e.z) < 1f) continue;
                    bool two = true; float yb0 = c.min.y, yb1 = c.max.y;
                    foreach (int i in c.idx) { float y = c.v[i].y; if (Mathf.Abs(y - yb0) > 0.01f && Mathf.Abs(y - yb1) > 0.01f) { two = false; break; } }
                    if (!two) continue;
                    Vector3 ctr = c.Center; float top = c.max.y;
                    // 橋脚の柱の頭は桁の下（床版の路面から 1.2m 下）。近く（水平 2m 以内）に橋の範囲の中心線が無ければ橋脚でない
                    { int bid = ctx.Nearest(ctr, 2f + Mathf.Max(e.x, e.z), k => ctx.pts[k].bridge); if (bid < 0 || Mathf.Abs(ctx.pts[bid].w.y - 1.2f - top) > 0.4f) continue; }
                    var foot = new List<Vector3> { ctr };
                    foreach (var h in c.Hull) { var q = new Vector2(ctr.x, ctr.z) + (h - new Vector2(ctr.x, ctr.z)) * 0.95f; foot.Add(new Vector3(q.x, top, q.y)); }
                    bool onRoad = false; float roadY = float.NaN;
                    foreach (var q in foot)
                        if (Physics.Raycast(new Ray(new Vector3(q.x, top - 0.05f, q.z), Vector3.down), out var rh, 200f, 1 << Layer))
                        { onRoad = true; if (float.IsNaN(roadY) || rh.point.y > roadY) roadY = rh.point.y; }
                    var wTop = new Vector3(ctr.x, top, ctr.z);
                    if (onRoad) Add(Kind.PierOnRoad, wTop);
                    // 地面: テレイン。無ければ作る側（KaidoRoadside.GroundBelow）と同じく、水平 60m 以内の橋でない中心線のうち桁の下より低い所のいちばん低い高さ
                    float ground = TerrainY(ctr);
                    if (float.IsNaN(ground))
                        foreach (var q in ctx.pts)
                            if (!q.bridge && q.w.y < top && new Vector2(q.w.x - ctr.x, q.w.z - ctr.z).sqrMagnitude <= 3600f && (float.IsNaN(ground) || q.w.y < ground)) ground = q.w.y;
                    if (!float.IsNaN(roadY)) ground = float.IsNaN(ground) ? roadY : Mathf.Max(ground, roadY);
                    if (!float.IsNaN(ground) && top - ground < 2f - 0.01f) Add(Kind.PierLow, wTop, $"clearance {top - ground:F2}");
                }
                // RailOffDeck: 橋の範囲で 2m おきに、床版（路面・沿道の上面）の外の縁から内 0.4m〜外 0.3m に、床より 0.5m 以上高い物（欄干）があるか
                // o から dir へ床版の縁を探し（x0 から）、縁に欄干が無ければ数える。
                // 縁より手前で欄干（道に沿って前後 0.5m 続く高い物。柱・標識は数えない）を越えたら、その先は床版でない（隣の道路の路面が欄干の外に接していても縁としない）
                bool Tall(Vector3 q, float deckY) => Physics.Raycast(new Ray(new Vector3(q.x, deckY + 3f, q.z), Vector3.down), out var th, 3f, 1 << SideLayer) && th.point.y > deckY + 0.5f;
                // 床版の面は坂でもたどる（隣の枝が坂で下る交差点の床版）: 面を探す高さ（±0.4m）を、当たった面の方へ 1 歩（0.1m）ごとに 1.5cm まで（勾配 15%）寄せる。
                // 縁石・仕切りの段では寄らない。欄干は縁の点のまわり 0.4m（斜めに調べても同じ幅）
                void RailEdge(Vector3 o, Vector3 dir, float deckY, float x0, System.Func<Vector3, bool> beyond = null)
                {
                    float edge = float.NaN, edgeY = deckY, y = deckY;
                    Vector3 along = Vector3.Cross(Vector3.up, dir);
                    // 欄干を越えた（どれかの向きに前後 0.5m 続く高い物。柱・標識は数えない）
                    bool Across(Vector3 q, float fy)
                    {
                        if (!Tall(q, fy)) return false;
                        for (int k = 0; k < 4; k++) { Vector3 v = Quaternion.AngleAxis(45f * k, Vector3.up) * along * 0.5f; if (Tall(q + v, fy) && Tall(q - v, fy)) return true; }
                        return false;
                    }
                    for (float x = x0; x < 30f; x += 0.1f)
                    {
                        Vector3 q = o + dir * x;
                        if (!float.IsNaN(edge) && Across(q, y)) return;
                        if (Physics.Raycast(new Ray(new Vector3(q.x, y + 0.4f, q.z), Vector3.down), out var hh, 0.8f, surf) && hh.normal.y > 0.8f) { edge = x; edgeY = hh.point.y; y += Mathf.Clamp(hh.point.y - y, -0.015f, 0.015f); }
                        else if (!float.IsNaN(edge) && x - edge > 0.3f) break;
                    }
                    if (float.IsNaN(edge) || (beyond != null && beyond(o + dir * edge))) return;
                    bool rail = false;
                    Vector3 e = o + dir * edge;
                    for (float rr = 0f; rr <= 0.4f + 1e-4f && !rail; rr += 0.05f)
                        for (int k = 0; k < (rr == 0f ? 1 : 16) && !rail; k++)
                        {
                            Vector3 q = e + Quaternion.AngleAxis(22.5f * k, Vector3.up) * dir * rr;
                            if (Physics.Raycast(new Ray(new Vector3(q.x, edgeY + 3f, q.z), Vector3.down), out var hh, 3f, 1 << SideLayer) && hh.point.y > edgeY + 0.5f) rail = true;
                        }
                    if (!rail) Add(Kind.RailOffDeck, e, $"from ({o.x:F1},{o.z:F1}) x{edge:F1}");
                }
                // 枝 3 本以上の交差点の口（枝の切り口 trim）より面の側は、中心線の横の先が脇道の口に続くので区間の点では見ない。
                // 面が橋（KaidoRoadside.FaceIsBridge）なら、面の外周（角の曲線）から外へ床版の縁を探して見る（欄干は角の歩道の外縁か角の曲線に沿う）
                var faceEnds = new Dictionary<int, (float s, float e)>();
                foreach (var g in geoms)
                {
                    if (g.approaches.Count < 3) continue;
                    foreach (var ap in g.approaches)
                    {
                        var v = faceEnds.TryGetValue(ap.arm.spline, out var o) ? o : (s: 0f, e: 0f);
                        if (ap.arm.end) v.e = Mathf.Max(v.e, ap.trim); else v.s = Mathf.Max(v.s, ap.trim);
                        faceEnds[ap.arm.spline] = v;
                    }
                }
                for (int i = 0; i < ctx.pts.Count; i += 2)
                {
                    var pt = ctx.pts[i];
                    if (!pt.bridge || !ctx.Frame(pt.w, out _, out var tan, out _, out _)) continue;
                    // 区間の端の 0.5m（欄干の終わりと同じ所）は見ない
                    var fe = faceEnds.TryGetValue(pt.spline, out var fv) ? fv : (s: 0f, e: 0f);
                    if (pt.d < Mathf.Max(0.5f, fe.s) || pt.d > net.splineContainer.Splines[pt.spline].GetLength() - Mathf.Max(0.5f, fe.e)) continue;
                    Vector3 rt = Vector3.Cross(Vector3.up, tan);
                    if (!Physics.Raycast(new Ray(pt.w + Vector3.up * 1f, Vector3.down), out var deck, 2f, 1 << Layer)) continue;
                    foreach (float sg in new[] { -1f, 1f }) RailEdge(pt.w, rt * sg, deck.point.y, 0.5f);
                }
                foreach (var g in geoms)
                {
                    if (!KaidoRoadside.FaceIsBridge(net, g)) continue;
                    Vector3 C = M.MultiplyPoint3x4(g.center);
                    // 縁が枝の口より先（枝の上）なら面の縁ではない（その枝が橋なら区間の点で見る）
                    bool BeyondMouth(Vector3 e) { foreach (var ap in g.approaches) { Vector3 d = M.MultiplyVector(ap.dir); d.y = 0f; d.Normalize(); Vector3 v = e - M.MultiplyPoint3x4(ap.endPos); v.y = 0f; if (Vector3.Dot(v, d) > 0.05f && Mathf.Abs(Vector3.Dot(v, Vector3.Cross(Vector3.up, d))) < ap.half + 6f) return true; } return false; }
                    for (int ai = 0; ai < g.approaches.Count; ai++)
                    {
                        var A = g.approaches[ai];
                        if (A.partner == g.approaches[(ai + 1) % g.approaches.Count]) continue;
                        for (int k = 1; k + 1 < A.cornerToNext.Count; k++)
                        {
                            Vector3 q = M.MultiplyPoint3x4(A.cornerToNext[k]);
                            Vector3 dir = q - C; dir.y = 0f; if (dir.sqrMagnitude < 1e-6f) continue; dir.Normalize();
                            if (!Physics.Raycast(new Ray(q - dir * 0.3f + Vector3.up * 1f, Vector3.down), out var deck, 2f, 1 << Layer)) continue;
                            RailEdge(q, dir, deck.point.y, -0.3f, BeyondMouth);
                        }
                    }
                }

                // ================= 3 面のつながり =================
                var trees = new List<Vector3>();
                foreach (var t in insts) if (t.name.Contains("Tree")) trees.Add(t.position);
                var subCache = new Dictionary<Mesh, int[]>();
                int SubOfHit(RaycastHit h)
                {
                    var mc = h.collider as MeshCollider; if (mc == null || mc.sharedMesh == null) return -1;
                    if (!subCache.TryGetValue(mc.sharedMesh, out var arr))
                    {
                        var m = mc.sharedMesh; var l = new List<int>();
                        for (int s2 = 0; s2 < m.subMeshCount; s2++) { int n2 = (int)m.GetIndexCount(s2) / 3; for (int k = 0; k < n2; k++) l.Add(s2); }
                        subCache[m] = arr = l.ToArray();
                    }
                    return h.triangleIndex >= 0 && h.triangleIndex < arr.Length ? arr[h.triangleIndex] : -1;
                }
                // q の真下の上向きの面のうち、高さが y0 にいちばん近い物（y0 から range 以内）。sub が 0 以上ならそのサブメッシュの面だけ
                float Surface(Vector3 q, float y0, float range, int mask, int sub = -1, float up = UpY)
                {
                    var hits = DownAll(new Vector3(q.x, y0 + range + 0.1f, q.z), 2f * range + 0.2f, mask);
                    float best = float.NaN;
                    foreach (var h in hits)
                        if (h.normal.y > up && Mathf.Abs(h.point.y - y0) <= range && (sub < 0 || SubOfHit(h) == sub) && (float.IsNaN(best) || Mathf.Abs(h.point.y - y0) < Mathf.Abs(best - y0))) best = h.point.y;
                    return best;
                }
                bool WalkHeight(Vector3 p) { float ry = ctx.RoadY(p); return !float.IsNaN(ry) && p.y - ry >= -0.1f && p.y - ry <= 0.35f; }
                // 継ぎ目: 上向きの面の縁から外へ 3.5cm に面が無い（材質を問わず）のに、同じ材質（サブメッシュ）の面が
                //   段（3cm〜maxStep）である、または 0.3m 先に maxStep 以内の高さである（3cm 以上の隙間）。
                //   同じ材質に限る: 歩道と植え込み・柵の土台、歩道と縁石のように別の物が並ぶ所は継ぎ目ではない。
                //   歩道は道路の高さ付近（-0.1〜+0.35m）の面だけ（壁・柵の上面を除く）、街路樹の植えます（土が下がる）のまわりは数えない
                void Seams(List<MeshFilter> mfs, int mask, Kind kind, float maxStep, bool walk, float up)
                {
                    foreach (var mf in mfs)
                        foreach (var (a, b, inward, esub) in UpBoundary(mf.sharedMesh, mf.transform.localToWorldMatrix, up))
                        {
                            Vector3 n = Vector3.Cross(Vector3.up, b - a); n.y = 0f;
                            float el = n.magnitude; if (el < 0.02f) continue;
                            n /= el;
                            if (Vector3.Dot(n, inward - a) > 0f) n = -n;   // 面の外向き
                            int steps = Mathf.Max(1, Mathf.CeilToInt(el / 0.25f));
                            for (int k = 0; k < steps; k++)
                            {
                                Vector3 m = Vector3.Lerp(a, b, (k + 0.5f) / steps);
                                // 道を横切る向きの縁だけ（区間の端・角の端・曲がりの断面の継ぎ目）。道に沿う縁（歩道の外縁と側溝・植え込みなど）は別の物との並び
                                if (ctx.Frame(m, out _, out var tanM, out _, out _) && Mathf.Abs(Vector3.Dot((b - a).normalized, tanM)) > 0.5f) continue;
                                if (walk)
                                {
                                    if (!WalkHeight(m)) continue;
                                    // 見える別の面（路面・沿道）が 3cm〜0.5m 上にかぶさる面は歩けず見えない（橋の桁の天端が路面の床版の下に入る所。
                                    // 当たり判定の検査の Covered と同じ決まり）
                                    bool under = false;
                                    foreach (var h in DownAll(new Vector3(m.x, m.y + 0.5f, m.z), 0.47f, surf)) if (h.point.y > m.y + 0.03f) { under = true; break; }
                                    if (under) continue;
                                    bool nearTree = false;
                                    foreach (var t in trees) if (new Vector2(t.x - m.x, t.z - m.z).sqrMagnitude < 1.6f * 1.6f) { nearTree = true; break; }
                                    if (nearTree) continue;
                                }
                                if (!float.IsNaN(Surface(m + n * 0.035f, m.y, GapTol, mask, up: up))) continue;   // 3.5cm 先に同じ高さの面がある
                                // 段は縁の所での高さの差: 3.5cm 先と 7cm 先の面を縁まで延ばした高さが縁と同じなら、急な面が縁から続いている（3.5cm 先の差は坂の分）
                                { float y1 = Surface(m + n * 0.035f, m.y, maxStep, mask, up: up), y2 = Surface(m + n * 0.07f, m.y, maxStep, mask, up: up); if (!float.IsNaN(y1) && !float.IsNaN(y2) && Mathf.Abs(2f * y1 - y2 - m.y) < GapTol) continue; }
                                float ya = Surface(m + n * 0.035f, m.y, maxStep, mask, esub, up: up);
                                if (!float.IsNaN(ya)) { Add(kind, m, $"step {ya - m.y:F3} n({n.x:F2},{n.z:F2})"); continue; }
                                if (!float.IsNaN(Surface(m + n * 0.035f, m.y, maxStep, mask, up: up))) continue;   // 3.5cm 先に別の物の面（縁石・柵の土台など）
                                float yb = Surface(m + n * 0.3f, m.y, maxStep, mask, esub, up: up);
                                if (float.IsNaN(yb)) continue;
                                // 隙間は向かい合う縁の間の帯: 縁に沿って ±0.15m ずらしても（自分の面がある所では）向こう側に同じ面がある。
                                // 面の外周のへこんだ角（歩道の外縁が角で折れる所）では、外向きの先にあるのは同じ面の折れた先で、ずらすと外れる
                                Vector3 te = (b - a) / el; bool strip = true;
                                // ずらした先の自分の面は、縁に沿った坂の分だけ高さが違ってよい（上向きの面の傾きの上限まで。同じ高さに限ると、
                                // 坂の縁では自分の面が無いことになり、へこんだ角の先の短い辺が帯に見える）
                                float ownTol = GapTol + 0.15f * Mathf.Sqrt(1f / (up * up) - 1f);
                                // 向こう側の縁までの幅（0.3m まで）。帯なら向かいの縁はほぼ平行で、縁に沿ってずらしても幅がほとんど変わらない。
                                // 外縁の鋭いへこんだ角（鋭角の街区の角 Q）は向かいの縁が角から開いていくので、ずらすと幅が大きく変わる
                                float Width(Vector3 o) { for (float t = 0.035f; t <= 0.3f + 1e-4f; t += 0.015f) if (!float.IsNaN(Surface(o + n * t, m.y, maxStep, mask, esub, up: up))) return t; return float.NaN; }
                                float w0 = Width(m);
                                foreach (float sh in new[] { -0.15f, 0.15f })
                                {
                                    Vector3 o2 = m + te * sh;
                                    if (float.IsNaN(Surface(o2 - n * 0.035f, m.y, ownTol, mask, esub, up: up))) continue;
                                    float w2 = Width(o2);
                                    if (float.IsNaN(w2) || Mathf.Abs(w2 - w0) > 0.15f * FacingTan) { strip = false; break; }
                                }
                                if (strip) Add(kind, m, $"gap, far side {yb - m.y:F3} n({n.x:F2},{n.z:F2})");
                            }
                        }
                }
                Seams(sideMfs, 1 << SideLayer, Kind.WalkGap, 0.09f, true, UpY);
                var roadMfs = Filters(net, KaidoNetwork.MeshChildName);
                Seams(roadMfs, 1 << Layer, Kind.RoadGap, 0.5f, false, RoadTopY);

                // 縁石の切れ（CurbGap）: 車道の縁から外へ 1m までを 5cm ずつ見て、縁石の高さ（+0.10m 以上）の面より先に
                // 歩道面の高さ（+0.025〜0.10m）の面が来る所。横断歩道の歩く帯の中（縁石を下げる所）は数えない
                if (sideMfs.Count > 0)
                    foreach (var mf in roadMfs)
                        foreach (var (a, b, inward, _) in UpBoundary(mf.sharedMesh, mf.transform.localToWorldMatrix))
                        {
                            Vector3 n = Vector3.Cross(Vector3.up, b - a); n.y = 0f;
                            float el = n.magnitude; if (el < 0.02f) continue;
                            n /= el;
                            if (Vector3.Dot(n, inward - a) > 0f) n = -n;
                            int steps = Mathf.Max(1, Mathf.CeilToInt(el / 0.5f));
                            for (int k = 0; k < steps; k++)
                            {
                                Vector3 m = Vector3.Lerp(a, b, (k + 0.5f) / steps);
                                // 車道の縁が沿道の面の下に隠れている（縁の 5cm 内側の車道の上にも沿道の面がある。分離帯の切れ目の舗装がノーズの下まで続く所など）は、見える縁ではない
                                bool hidden = false;
                                {
                                    Vector3 qi = m - n * 0.05f;
                                    foreach (var h in Physics.RaycastAll(new Ray(new Vector3(qi.x, m.y + 0.5f, qi.z), Vector3.down), 0.8f, 1 << SideLayer))
                                        if (h.normal.y > 0.8f && h.point.y - m.y >= 0.025f && h.point.y - m.y < 0.4f) { hidden = true; break; }
                                }
                                if (hidden) continue;
                                for (int s = 1; s <= 20; s++)
                                {
                                    Vector3 q = m + n * (0.05f * s);
                                    var hits = Physics.RaycastAll(new Ray(new Vector3(q.x, m.y + 0.5f, q.z), Vector3.down), 0.8f, 1 << SideLayer);
                                    float top = float.NaN;
                                    foreach (var h in hits) if (h.normal.y > 0.8f && h.point.y <= m.y + 0.4f && (float.IsNaN(top) || h.point.y > top)) top = h.point.y;
                                    if (float.IsNaN(top)) continue;
                                    float dy = top - m.y;
                                    if (dy >= 0.10f) break;   // 縁石
                                    if (dy >= 0.025f)
                                    {
                                        // 調べる線が縁石と歩道面の境目にほぼ沿って進む所（分離帯の鼻先の下を通る交差点の舗装の縁など）は、境目ちょうどの点で
                                        // どちらの面にも当たらず、先で歩道面にだけ当たる: 歩道面の点の横 3cm に縁石の高さの面があれば、縁石の境目で切れていない
                                        bool besideCurb = false;
                                        Vector3 side = new Vector3(-n.z, 0f, n.x);
                                        foreach (float sx in new[] { -0.03f, 0.03f })
                                        {
                                            Vector3 qs = q + side * sx;
                                            foreach (var h in Physics.RaycastAll(new Ray(new Vector3(qs.x, m.y + 0.5f, qs.z), Vector3.down), 0.8f, 1 << SideLayer))
                                                if (h.normal.y > 0.8f && h.point.y - m.y >= 0.10f && h.point.y <= m.y + 0.4f) { besideCurb = true; break; }
                                            if (besideCurb) break;
                                        }
                                        if (besideCurb) break;
                                        // 縁石の線のある側だけ（縁石の線の無い歩道は段差の無い歩道面、側溝・柵の土台は縁石が無くて正しい）。横断歩道の歩く帯の中（縁石を下げる所）は除く
                                        // 縁石の側かは、歩道面の点 q のいちばん近い区間の側と、走査を始めた車道の縁（m の 5cm 内側）の区間の側の両方で見る
                                        // （縁石付きの歩道は、どの区間の車道に接する所でも縁石で接する。KaidoRoadside.OuterCurbs）
                                        bool CurbAt(Vector3 at)
                                        {
                                            if (!ctx.Frame(at, out int qs, out _, out float ql, out float qd)) return false;
                                            float qlen = net.splineContainer.Splines[qs].GetLength();
                                            foreach (var r in net.sideLines)
                                                if (r != null && r.spline == qs && r.type == KaidoNetwork.RoadsideType.Curb && r.layer == 0 && r.left == (ql < 0f) && qd >= Mathf.Min(r.from, r.to) * qlen - 2f && qd <= Mathf.Max(r.from, r.to) * qlen + 2f
                                                    && (KaidoRoadside.BuiltAt(net, r, Mathf.Clamp(qd, Mathf.Min(r.from, r.to) * qlen, Mathf.Max(r.from, r.to) * qlen)))
                                                    && !KaidoRoadside.CurbLowAt(net, r, qd)) return true;   // 作られない所（橋の欄干の外）・下げた所（乗り入れ）は数えない
                                            return false;
                                        }
                                        bool curbSide = CurbAt(q) || CurbAt(m - n * 0.05f);
                                        if (curbSide && !KaidoWalkBands.InCrosswalk(net, ctx.Mi.MultiplyPoint3x4(q))) Add(Kind.CurbGap, q, $"walk {dy:F3} at {0.05f * s:F2}m");
                                        break;
                                    }
                                }
                            }
                        }

                // ZFight: 道路・沿道の上向きの面を 0.5m 格子で調べ、1 点に 1cm 以内の高さで重なる別の三角形が 2 枚以上
                var upTris = new List<(Vector3 a, Vector3 b, Vector3 c, int mesh)>();
                var upLook = new List<(Material mat, Vector2 ua, Vector2 ub, Vector2 uc)>();   // 見た目（材質と UV）。同じなら重なっても同じ色になる
                var sideUp = new List<(Vector3 a, Vector3 b, Vector3 c, bool walk)>();   // 沿道の上向きの面の全部（とがりは頂点に集まる面の全部で測る）。walk は歩ける向き（UpY 以上）
                {
                    int mi = 0;
                    foreach (var mf in roadMfs.Concat(sideMfs))
                    {
                        var W = mf.transform.localToWorldMatrix; var v = mf.sharedMesh.vertices; var t = mf.sharedMesh.triangles;
                        for (int i = 0; i < v.Length; i++) v[i] = W.MultiplyPoint3x4(v[i]);
                        var uvz = mf.sharedMesh.uv; if (uvz.Length != v.Length) uvz = null;
                        var matz = mf.GetComponent<MeshRenderer>() != null ? mf.GetComponent<MeshRenderer>().sharedMaterials : new Material[0];
                        var subz = new int[t.Length / 3];
                        for (int q = 0; q < mf.sharedMesh.subMeshCount; q++) { var d = mf.sharedMesh.GetSubMesh(q); for (int k = d.indexStart / 3; k < (d.indexStart + d.indexCount) / 3 && k < subz.Length; k++) subz[k] = q; }
                        for (int i = 0; i < t.Length; i += 3)
                        {
                            Vector3 p0 = v[t[i]], p1 = v[t[i + 1]], p2 = v[t[i + 2]];
                            var nn = Vector3.Cross(p1 - p0, p2 - p0);
                            if (nn.sqrMagnitude < 1e-10f) continue;
                            if (mi >= roadMfs.Count && nn.y > 0f) sideUp.Add((p0, p1, p2, nn.normalized.y >= 0.8f));
                            if (nn.normalized.y < 0.8f) continue;
                            if (mi >= roadMfs.Count && !WalkHeight((p0 + p1 + p2) / 3f)) continue;   // 沿道は歩ける高さの面だけ（柵・壁・柱の頭を除く）
                            upTris.Add((p0, p1, p2, mi));
                            upLook.Add((subz[i / 3] < matz.Length ? matz[subz[i / 3]] : null, uvz != null ? uvz[t[i]] : default, uvz != null ? uvz[t[i + 1]] : default, uvz != null ? uvz[t[i + 2]] : default));
                        }
                        mi++;
                    }
                }
                {
                    const float S = 0.5f;
                    var cells = new Dictionary<long, List<int>>();
                    for (int i = 0; i < upTris.Count; i++)
                    {
                        var (p0, p1, p2, _) = upTris[i];
                        int x0 = Mathf.FloorToInt(Mathf.Min(p0.x, Mathf.Min(p1.x, p2.x)) / S), x1 = Mathf.FloorToInt(Mathf.Max(p0.x, Mathf.Max(p1.x, p2.x)) / S);
                        int z0 = Mathf.FloorToInt(Mathf.Min(p0.z, Mathf.Min(p1.z, p2.z)) / S), z1 = Mathf.FloorToInt(Mathf.Max(p0.z, Mathf.Max(p1.z, p2.z)) / S);
                        if ((x1 - x0 + 1) * (z1 - z0 + 1) > 4000) continue;
                        for (int x = x0; x <= x1; x++) for (int z = z0; z <= z1; z++) { if (!cells.TryGetValue(PK(x, z), out var l)) cells[PK(x, z)] = l = new List<int>(); l.Add(i); }
                    }
                    var ys = new List<(float y, int tri)>();
                    // 同じ材質・同じ UV・同じ向きの面どうしは、どちらが前に出ても同じ色なのでちらつかない（重なった道路の路面など。路面の UV は真上からの投影）
                    bool SameLook(int ta, int tb, float x, float z)
                    {
                        var A = upLook[ta]; var B = upLook[tb];
                        if (A.mat == null || A.mat != B.mat) return false;
                        var (a0, a1, a2, _) = upTris[ta]; var (b0, b1, b2, _) = upTris[tb];
                        if (Vector3.Dot(Vector3.Cross(a1 - a0, a2 - a0).normalized, Vector3.Cross(b1 - b0, b2 - b0).normalized) < 0.9998f) return false;
                        Vector2 UvAt(Vector3 p0, Vector3 p1, Vector3 p2, Vector2 u0, Vector2 u1, Vector2 u2)
                        {
                            float d = (p1.z - p2.z) * (p0.x - p2.x) + (p2.x - p1.x) * (p0.z - p2.z);
                            float l1 = ((p1.z - p2.z) * (x - p2.x) + (p2.x - p1.x) * (z - p2.z)) / d, l2 = ((p2.z - p0.z) * (x - p2.x) + (p0.x - p2.x) * (z - p2.z)) / d;
                            return u0 * l1 + u1 * l2 + u2 * (1f - l1 - l2);
                        }
                        return (UvAt(a0, a1, a2, A.ua, A.ub, A.uc) - UvAt(b0, b1, b2, B.ua, B.ub, B.uc)).sqrMagnitude < 1e-6f;
                    }
                    foreach (var kv in cells)
                    {
                        if (kv.Value.Count < 2) continue;
                        float x = ((int)(kv.Key >> 32) + 0.37f) * S, z = ((int)(kv.Key & 0xffffffffL) + 0.61f) * S;
                        ys.Clear();
                        foreach (int i in kv.Value)
                        {
                            var (p0, p1, p2, _) = upTris[i];
                            if (InTri(p0, p1, p2, x, z, 0.002f, out float y)) ys.Add((y, i));
                        }
                        if (ys.Count < 2) continue;
                        ys.Sort((p, q) => p.y.CompareTo(q.y));
                        for (int i = 0; i + 1 < ys.Count; i++)
                            if (ys[i + 1].y - ys[i].y < 0.01f && !SameLook(ys[i].tri, ys[i + 1].tri, x, z)) { Add(Kind.ZFight, new Vector3(x, ys[i].y, z), upTris[ys[i].tri].mesh == upTris[ys[i + 1].tri].mesh ? (upTris[ys[i].tri].mesh < roadMfs.Count ? "road/road" : "roadside/roadside") : "road/roadside"); break; }
                    }
                }

                // WalkSpike: 沿道の歩ける面の縁のとがり。頂点に集まる上面の三角形の角（真上から見た角度）の合計が小さい
                // （縁が外へ出てすぐ戻る、折り返しの切り残し）。縁のまっすぐな所は 180°、角は 90° 前後、とがりは SpikeAngle 未満（5° 未満の針は MeshSliver の側）
                // 角は頂点に集まる上向きの面の全部（急な坂の縁石の上面・面取りなどの急な面も）で測り、歩ける高さかは頂点で見る（面ごとに高さや向きで外すと、
                // 頂点が一部の面だけになり、とがりに見える）。針（歩ける向きの面だけの角が 5° 未満）は MeshSliver の側。
                // 同じ頂点は、水平に tol・高さ 2cm 以内の点をまとめる（丸めの格子で分けると、格子の境の両側に分かれた同じ頂点がとがりに見える）。
                // tol は 1mm か、座標の大きさでの float の刻みの 2 倍の大きい方（原点から遠い所では頂点の位置が刻みの分ずれ、mm 単位の面取りの角が
                // 刻み 1 つ分の長さの辺で測った出鱈目な角度になる）
                {
                    float far = 0f;
                    foreach (var (a, b, c, _) in sideUp) far = Mathf.Max(far, Mathf.Max(Mathf.Abs(a.x), Mathf.Abs(a.z)));
                    float tol = Mathf.Max(0.001f, far * 2.4e-7f);
                    var cells = new Dictionary<(int, int), List<int>>();
                    var pts = new List<(float ang, float walkAng, float len, Vector3 p)>();
                    int VI(Vector3 p)
                    {
                        int cx = Mathf.FloorToInt(p.x / tol), cz = Mathf.FloorToInt(p.z / tol);
                        for (int dx = -1; dx <= 1; dx++)
                            for (int dz = -1; dz <= 1; dz++)
                                if (cells.TryGetValue((cx + dx, cz + dz), out var l))
                                    foreach (int i in l) { var q = pts[i].p; if (Mathf.Abs(q.x - p.x) <= tol && Mathf.Abs(q.z - p.z) <= tol && Mathf.Abs(q.y - p.y) < 0.02f) return i; }
                        if (!cells.TryGetValue((cx, cz), out var own)) cells[(cx, cz)] = own = new List<int>();
                        own.Add(pts.Count); pts.Add((0f, 0f, 0f, p));
                        return pts.Count - 1;
                    }
                    foreach (var (a, b, c, walk) in sideUp)
                    {
                        Vector2 A = new Vector2(a.x, a.z), B = new Vector2(b.x, b.z), C = new Vector2(c.x, c.z);
                        if (Mathf.Abs((B.x - A.x) * (C.y - A.y) - (B.y - A.y) * (C.x - A.x)) < 1e-4f) continue;   // 面積ほぼ 0 は MeshDegenerate
                        void At(Vector3 p, Vector2 P, Vector2 Q, Vector2 R)
                        {
                            float ang = Vector2.Angle(Q - P, R - P), len = Mathf.Max((Q - P).magnitude, (R - P).magnitude);
                            int k = VI(p); var s = pts[k];
                            pts[k] = (s.ang + ang, s.walkAng + (walk ? ang : 0f), Mathf.Max(s.len, len), s.p);
                        }
                        At(a, A, B, C); At(b, B, C, A); At(c, C, A, B);
                    }
                    foreach (var s in pts)
                        if (s.walkAng >= 5f && s.ang < SpikeAngle && s.len >= 0.3f && WalkHeight(s.p)) Add(Kind.WalkSpike, s.p, $"{s.ang:F0}deg {s.len:F2}m");
                }

                // StripFlip: 沿道の、道路の高さ付近（-0.1〜+0.35m）で下を向いた面が、真上から見て最初に当たる面（＝上面が裏返って見えている）
                {
                    bool back = Physics.queriesHitBackfaces;
                    Physics.queriesHitBackfaces = true;
                    try
                    {
                        for (int mi = 0; mi < sideMfs.Count; mi++)
                        {
                            var mf = sideMfs[mi];
                            var W = mf.transform.localToWorldMatrix; var v = mf.sharedMesh.vertices; var t = mf.sharedMesh.triangles;
                            for (int i = 0; i < t.Length; i += 3)
                            {
                                Vector3 p0 = W.MultiplyPoint3x4(v[t[i]]), p1 = W.MultiplyPoint3x4(v[t[i + 1]]), p2 = W.MultiplyPoint3x4(v[t[i + 2]]);
                                var nn = Vector3.Cross(p1 - p0, p2 - p0);
                                if (nn.sqrMagnitude < 1e-8f || nn.normalized.y > -0.8f) continue;
                                Vector3 c = (p0 + p1 + p2) / 3f;
                                if (!WalkHeight(c)) continue;
                                if (!Physics.Raycast(new Ray(c + Vector3.up * 3f, Vector3.down), out var hh, 3.1f, surf)) continue;
                                if (hh.collider.gameObject != temps[mi] || hh.triangleIndex != i / 3) continue;
                                Add(Kind.StripFlip, c);
                            }
                        }
                    }
                    finally { Physics.queriesHitBackfaces = back; }
                }

                // SideCollapse: 道に沿った沿道の帯（歩道・縁石・柵など幅のある物）の外縁より、中心線の曲がりの半径が小さい所で、合わせて 30° 以上内側へ曲がる
                {
                    var sps = net.splineContainer.Splines;
                    var strips = new Dictionary<int, List<KaidoMeshBuilder.Sample>>();   // 区間ごとに 1 度だけ（沿道の線は 1 区間に何本もある）
                    foreach (var r in net.sideLines)
                    {
                        if (r == null || r.spline < 0 || r.spline >= sps.Count) continue;
                        float fp = KaidoSideLines.Footprint(r);
                        if (fp < 0f) continue;
                        var sp = sps[r.spline]; float len = sp.GetLength();
                        if (sp.Count < 2 || len < 3f) continue;
                        float half = net.SegmentWidth(r.spline) * 0.5f;
                        float outer = half + KaidoSideLines.BaseOf(net, r) + Mathf.Max(0f, r.offset) + fp;
                        // 中心線は路面・沿道を作る帯と同じ（SampleSpline: 折れた点は最小カーブ半径の円弧に丸めてある。スプラインの折れのままでは丸めた所までつぶれに見える）
                        if (!strips.TryGetValue(r.spline, out var st))
                            strips[r.spline] = st = KaidoMeshBuilder.SampleSpline(sp, Matrix4x4.identity, net.minSegmentLength, net.maxSegmentLength, net.angleThreshold, 0f, 0f, net.SegmentMinRadius(r.spline), null, KaidoMeshBuilder.FlattenHalf(net, r.spline));
                        if (st == null) continue;
                        float a0 = Mathf.Max(Mathf.Min(r.from, r.to) * len, st[0].distance), a1 = Mathf.Min(Mathf.Max(r.from, r.to) * len, st[st.Count - 1].distance);
                        int n = Mathf.CeilToInt(a1 - a0); if (n < 2) continue;
                        var q = new Vector2[n + 1]; var q3 = new Vector3[n + 1];
                        for (int k = 0; k <= n; k++) { KaidoMeshBuilder.Interpolate(st, a0 + (a1 - a0) * k / n, out var sp3, out _, out _, out _); q3[k] = M.MultiplyPoint3x4(sp3); q[k] = new Vector2(q3[k].x, q3[k].z); }
                        float turn = 0f; Vector3 first = default;
                        for (int k = 1; k < n; k++)
                        {
                            float ang = Vector2.SignedAngle(q[k] - q[k - 1], q[k + 1] - q[k]);   // 正 = 左へ曲がる
                            bool inner = r.left ? ang > 0f : ang < 0f;
                            if (!inner || KaidoStroke.Circumradius(q[k - 1], q[k], q[k + 1]) >= outer) { turn = 0f; continue; }
                            if (turn == 0f) first = q3[k];
                            turn += Mathf.Abs(ang);
                            if (turn >= 30f) { Add(Kind.SideCollapse, first, $"{r.type} outer {outer:F1}m"); break; }
                        }
                    }
                }

                // ================= 4 メッシュの健全さ =================
                var meshes = new List<(Mesh m, Matrix4x4 W, string name, bool top)>();
                foreach (Transform c in net.transform)
                {
                    if (c.name.StartsWith("__") || c.name == KaidoNetwork.SignsChildName || c.name == KaidoNetwork.AttachmentsChildName) continue;   // 置いた物はプレハブのメッシュ
                    if (KaidoGenerator.HasParts(c))
                    {
                        // 区間・交差点ごとの部品は 1 つにつないで見る（部品の境目の辺もつながった物として）
                        var cm = KaidoGenerator.Combined(c, out var cmats);
                        if (cm != null) meshes.Add((cm, c.localToWorldMatrix, cmats != null ? c.name : c.name + " (collider)", cmats != null && (c.name.StartsWith(KaidoNetwork.MeshChildName) || (c.name.StartsWith(KaidoNetwork.RoadsideChildName) && !c.name.StartsWith(KaidoNetwork.RoadsideColliderChildName)))));
                        continue;
                    }
                    foreach (var mf in c.GetComponentsInChildren<MeshFilter>(true))
                        if (mf.sharedMesh != null) meshes.Add((mf.sharedMesh, mf.transform.localToWorldMatrix, c.name, c.name.StartsWith(KaidoNetwork.MeshChildName) || (c.name.StartsWith(KaidoNetwork.RoadsideChildName) && !c.name.StartsWith(KaidoNetwork.RoadsideColliderChildName))));
                    foreach (var mc in c.GetComponentsInChildren<MeshCollider>(true))
                        if (mc.sharedMesh != null && (mc.GetComponent<MeshFilter>() == null || mc.GetComponent<MeshFilter>().sharedMesh != mc.sharedMesh)) meshes.Add((mc.sharedMesh, mc.transform.localToWorldMatrix, c.name + " (collider)", false));
                }
                foreach (var (m, W, name, top) in meshes)
                {
                    if (m.indexFormat == UnityEngine.Rendering.IndexFormat.UInt16 && m.vertexCount > 65535) Add(Kind.IndexOverflow, W.MultiplyPoint3x4(m.bounds.center), name);
                    var v = m.vertices;
                    var lv = m.vertices;   // 形の大きさ（面積・辺の長さ）はメッシュの座標の差で測る（原点から遠い所で、ワールドへ移した座標の丸めを数えない）
                    bool nan = false;
                    for (int i = 0; i < v.Length; i++) { var p = v[i]; if (float.IsNaN(p.x + p.y + p.z) || float.IsInfinity(p.x + p.y + p.z)) { nan = true; break; } }
                    if (nan) Add(Kind.MeshNaN, W.MultiplyPoint3x4(m.bounds.center), name);
                    var uv = top ? m.uv : null; if (uv != null && uv.Length != v.Length) uv = null;
                    for (int i = 0; i < v.Length; i++) v[i] = W.MultiplyPoint3x4(v[i]);
                    long Q(Vector3 p) => ((long)Mathf.RoundToInt(p.x * 1000f) * 73856093L) ^ ((long)Mathf.RoundToInt(p.y * 1000f) * 19349663L) ^ ((long)Mathf.RoundToInt(p.z * 1000f) * 83492791L);
                    var edgeTri = uv != null ? new Dictionary<(long, long), (Vector3 n, float dens, int sub)>() : null;
                    for (int s = 0; s < m.subMeshCount; s++)
                    {
                        var t = m.GetTriangles(s);
                        for (int i = 0; i < t.Length; i += 3)
                        {
                            Vector3 p0 = v[t[i]], p1 = v[t[i + 1]], p2 = v[t[i + 2]];
                            if (float.IsNaN(p0.x + p1.x + p2.x + p0.y + p1.y + p2.y + p0.z + p1.z + p2.z)) continue;
                            Vector3 e1 = W.MultiplyVector(lv[t[i + 1]] - lv[t[i]]), e2 = W.MultiplyVector(lv[t[i + 2]] - lv[t[i]]);
                            var nn = Vector3.Cross(e1, e2); float area = nn.magnitude * 0.5f;
                            Vector3 c = (p0 + p1 + p2) / 3f;
                            float L = Mathf.Max(e1.magnitude, Mathf.Max((e2 - e1).magnitude, e2.magnitude));
                            // 面積ほぼ 0（1mm² 未満）で 1cm 以上の長さがある（点に潰れた物は見えないので数えない）
                            if (area < 1e-6f) { if (L > 0.01f) Add(Kind.MeshDegenerate, c, name); continue; }
                            Vector3 nrm = nn / (area * 2f);
                            if (!top || nrm.y < 0.8f) continue;
                            // 細長い上面: 高さ（いちばん長い辺に対する）が 5mm 未満で長さの 1/100 未満（細い帯として作った物は高さが 5mm 以上ある。決まりは KaidoMeshBuilder.Sliver）
                            if (KaidoMeshBuilder.Sliver(Vector3.zero, e1, e2) && (name.StartsWith(KaidoNetwork.MeshChildName) || WalkHeight(c))) Add(Kind.MeshSliver, c, name + $" L{L:F2}");
                            if (edgeTri == null || area < 1e-3f) continue;
                            Vector2 u0 = uv[t[i]], u1 = uv[t[i + 1]], u2 = uv[t[i + 2]];
                            float ua = Mathf.Abs((u1.x - u0.x) * (u2.y - u0.y) - (u2.x - u0.x) * (u1.y - u0.y)) * 0.5f;
                            float dens = ua / area;
                            if (float.IsNaN(dens)) continue;   // UV の無い部品（つないだ写しでは NaN）
                            foreach (var (x, y) in new[] { (p0, p1), (p1, p2), (p2, p0) })
                            {
                                long ka = Q(x), kb = Q(y); var key = ka < kb ? (ka, kb) : (kb, ka);
                                if (edgeTri.TryGetValue(key, out var o))
                                {
                                    // 同じ材質で同じ向き（10° 以内）の隣どうしで、テクセル密度（長さあたり）が 4 倍以上違う = 面積あたり 16 倍
                                    if (o.sub != s || Vector3.Dot(o.n, nrm) < 0.985f) continue;
                                    float hi = Mathf.Max(o.dens, dens), lo = Mathf.Min(o.dens, dens);
                                    if (hi > 1e-12f && (lo <= 1e-12f || hi / lo >= 16f)) Add(Kind.UVStretch, c, name + $" x{(lo > 1e-12f ? Mathf.Sqrt(hi / lo) : 999f):F1}");
                                }
                                else edgeTri[key] = (nrm, dens, s);
                            }
                        }
                    }
                }

                // ================= 5 当たり判定 =================
                if (net.generateCollider)
                {
                    var colSet = new HashSet<Collider>();
                    foreach (var c in net.GetComponentsInChildren<Collider>(false)) if (c.enabled && !c.gameObject.name.StartsWith("__")) colSet.Add(c);
                    int colMask = ~surf;
                    // y0 にいちばん近い当たり判定の上面（上 2m〜下 0.5m）。上に箱の当たり判定があれば（植え込み・柵の中の面）その上面になる
                    // （DownAll は 1 つのコライダーの重なった面も全部返すので、箱の中の下の面より先に、いちばん上の面で箱の中かを決める）
                    float ColY(Vector3 w, float y0)
                    {
                        float best = float.NaN;
                        foreach (var h in DownAll(new Vector3(w.x, y0 + 2f, w.z), 2.5f, colMask))
                        {
                            if (!colSet.Contains(h.collider)) continue;
                            if (float.IsNaN(best) && h.point.y > y0 + 0.3f) return h.point.y;
                            if (float.IsNaN(best) || Mathf.Abs(h.point.y - y0) < Mathf.Abs(best - y0)) best = h.point.y;
                        }
                        return best;
                    }
                    // 見た目の別の面が 3cm〜0.5m 上にかぶさる面（車道の下へ沈めた歩道・縁石、路面の下の桁の天端）は上に立てないので歩ける面でない
                    bool Covered(Vector3 c)
                    {
                        foreach (var h in DownAll(new Vector3(c.x, c.y + 0.5f, c.z), 0.47f, surf)) if (h.point.y > c.y + 0.03f) return true;
                        return false;
                    }
                    // 歩ける面（路面と、道路の高さ付近の沿道の上面）を、上向きの三角形の重心で 1m 格子に 1 点ずつ
                    var done = new HashSet<long>();
                    foreach (var (p0, p1, p2, mi) in upTris)
                    {
                        Vector3 c = (p0 + p1 + p2) / 3f;
                        if (mi >= roadMfs.Count && !WalkHeight(c)) continue;
                        // 足の載らない細い面（縁石の天端の面取り 1cm など）は歩ける面でない: いちばん長い辺からの高さ（面の幅）が 3cm 未満なら見ない
                        // （細い面の真ん中は、原点から遠い所では当たり判定の計算の精度より細く、隣の面との間を素通りすることがある）
                        {
                            float lmax = Mathf.Max((p1 - p0).magnitude, Mathf.Max((p2 - p1).magnitude, (p0 - p2).magnitude));
                            if (lmax > 1e-6f && Vector3.Cross(p1 - p0, p2 - p0).magnitude / lmax < 0.03f) continue;
                        }
                        if (done.Contains(PK(Mathf.FloorToInt(c.x), Mathf.FloorToInt(c.z))) || Covered(c)) continue;
                        done.Add(PK(Mathf.FloorToInt(c.x), Mathf.FloorToInt(c.z)));
                        float cy = ColY(c, c.y);
                        if (float.IsNaN(cy)) Add(Kind.ColliderMissing, c, mi < roadMfs.Count ? "road" : "roadside");
                        else if (cy > c.y + 0.3f) continue;   // 箱の当たり判定の中（植え込み・柵の中は歩ける面でない）
                        else if (Mathf.Abs(cy - c.y) > 0.05f) Add(Kind.ColliderOff, c, $"{cy - c.y:F3}");
                    }
                    // 宙に当たり判定だけ: 見た目の無い当たり判定の上向きの面（道路の高さ付近）の上下 0.1m に、見た目の面が無い
                    foreach (var mc in net.GetComponentsInChildren<MeshCollider>(false))
                    {
                        if (mc.sharedMesh == null || mc.gameObject.name.StartsWith("__") || mc.GetComponent<MeshRenderer>() != null) continue;
                        var W = mc.transform.localToWorldMatrix; var v = mc.sharedMesh.vertices; var t = mc.sharedMesh.triangles;
                        var seen = new HashSet<long>();
                        for (int i = 0; i < t.Length; i += 3)
                        {
                            Vector3 p0 = W.MultiplyPoint3x4(v[t[i]]), p1 = W.MultiplyPoint3x4(v[t[i + 1]]), p2 = W.MultiplyPoint3x4(v[t[i + 2]]);
                            var nn = Vector3.Cross(p1 - p0, p2 - p0);
                            if (nn.sqrMagnitude < 1e-8f || nn.normalized.y < 0.8f) continue;
                            Vector3 c = (p0 + p1 + p2) / 3f;
                            if (!seen.Add(PK(Mathf.FloorToInt(c.x), Mathf.FloorToInt(c.z)))) continue;
                            if (!WalkHeight(c)) continue;
                            if (!float.IsNaN(Surface(c, c.y, 0.1f, surf))) continue;
                            // 足の入らない細いすき間（側溝の蓋の継ぎ目 1cm・端の 5mm）をまたぐ当たり判定は正しい: 3cm 横に見た目の面があれば数えない
                            bool gap = false;
                            foreach (var o in new[] { Vector3.right, Vector3.left, Vector3.forward, Vector3.back })
                                if (!float.IsNaN(Surface(c + o * 0.03f, c.y, 0.1f, surf))) { gap = true; break; }
                            if (gap) continue;
                            Add(Kind.ColliderGhost, c, mc.name);
                        }
                    }
                }

                // ================= 6 向き =================
                // 標識: 板の表（+Z）が、標識のそばの車線の車の来る向きへ 60° 以内（左側通行: 中心線の左の車は進む向き、右の車は逆向き）。
                // 一方通行・進入禁止の標識は交差点の中から曲がって入る車に向けるので、近い交差点の中心の方へ 60° 以内なら良い
                var signsT = net.transform.Find(KaidoNetwork.SignsChildName);
                if (signsT != null)
                    foreach (Transform s in signsT)
                    {
                        Vector3 face = s.forward; face.y = 0f; if (face.sqrMagnitude < 1e-6f) continue; face.Normalize();
                        bool cross = s.name.StartsWith("OneWay") || s.name.StartsWith("NoEntry");
                        bool ok = false;
                        // 交差点の標識（名前の _n番号）は、その交差点の枝のうち、標識が中心線から半幅＋3m 以内にある枝のどれかの車に向いていれば良い
                        // （枝の向きは交差点からの直線でなく、その枝の区間の中心線の向き。曲がる枝・浅い角度で並ぶ枝のあいだの標識も、立てた枝で見る）
                        var nm = System.Text.RegularExpressions.Regex.Match(s.name, @"_n(\d+)$");
                        if (!cross && nm.Success && int.TryParse(nm.Groups[1].Value, out int gi) && gi < geoms.Count)
                        {
                            foreach (var a in geoms[gi].approaches)
                            {
                                int asp = a.arm.spline;
                                if (!ctx.Frame(s.position, out _, out var tan, out float lat, out _, k => ctx.pts[k].spline == asp)) continue;
                                if (Mathf.Abs(lat) > a.half + 3f) continue;
                                Vector3 d = a.arm.end ? -tan : tan;   // 交差点から外へ
                                float latD = a.arm.end ? -lat : lat;   // 外へ向いて右が正
                                var ow = net.SegmentOneWay(asp);
                                Vector3 vel = latD < 0f ? d : -d;   // 枝の左（交差点から外へ向いて）は出ていく車、右は入ってくる車
                                if (ow != KaidoNetwork.OneWay.None) vel = KaidoParallel.Approaching(net, a.arm) ? -d : d;
                                if (Vector3.Dot(face, -vel) >= 0.5f) { ok = true; break; }
                            }
                        }
                        else if (!cross && ctx.Frame(s.position, out int sp, out var tan, out float lat, out _))
                        {
                            var ow = net.SegmentOneWay(sp);
                            Vector3 vel = ow == KaidoNetwork.OneWay.Forward ? tan : ow == KaidoNetwork.OneWay.Backward ? -tan : (lat < 0f ? tan : -tan);
                            if (Vector3.Dot(face, -vel) >= 0.5f) ok = true;
                        }
                        // 一方通行・進入禁止は、交差点の中から曲がって入ろうとする車に向けるので、近い交差点（40m 以内）の中心の方へ 60° 以内なら良い
                        if (cross)
                            foreach (var g in geoms)
                            {
                                if (g.approaches.Count < 2) continue;
                                Vector3 toC = M.MultiplyPoint3x4(g.center) - s.position; toC.y = 0f;
                                if (toC.magnitude > 40f || toC.sqrMagnitude < 1e-6f) continue;
                                if (Vector3.Dot(face, toC.normalized) >= 0.5f) ok = true;
                            }
                        if (!ok) Add(Kind.FaceWrong, s.position, s.name);
                    }
                // 灯器（車用、横長）: レンズ（信号のサブメッシュ 2）の向きが、その交差点の枝のどれかから入ってくる車の方へ 60° 以内
                foreach (var h in parts)
                {
                    if (h.src != "signal" || h.Ext.y > 0.6f) continue;
                    Vector3 lensN = Vector3.zero;
                    foreach (var c in sigComps)
                        if (c.sub == 2 && c.Center.x > h.min.x - 0.05f && c.Center.x < h.max.x + 0.05f && c.Center.z > h.min.z - 0.05f && c.Center.z < h.max.z + 0.05f && c.Center.y > h.min.y && c.Center.y < h.max.y)
                            foreach (int t in c.tris) lensN += Vector3.Cross(c.v[c.allTri[t + 1]] - c.v[c.allTri[t]], c.v[c.allTri[t + 2]] - c.v[c.allTri[t]]);
                    lensN.y = 0f; if (lensN.sqrMagnitude < 1e-10f) continue; lensN.Normalize();
                    float bestD = float.MaxValue; KaidoNodes.Geometry gBest = null;
                    foreach (var g in geoms) { if (g.approaches.Count < 3) continue; float d = (M.MultiplyPoint3x4(g.center) - h.Center).magnitude; if (d < bestD) { bestD = d; gBest = g; } }
                    if (gBest == null) continue;
                    bool ok = false;
                    foreach (var a in gBest.approaches) { Vector3 d = M.MultiplyVector(a.dir); d.y = 0f; if (Vector3.Dot(lensN, d.normalized) >= 0.5f) ok = true; }   // 入ってくる車は -dir へ進む → 灯器は +dir を向く
                    if (!ok) Add(Kind.FaceWrong, h.Center, "signal head");
                }

                // SignLevel: 道路に向けて立てる標識の板・信号の灯器の下端が、その道路の路面から決めた範囲にあるか。
                // 路面の高さは、物にいちばん近いその道路の中心線の点から横へ物の方へ進んだ路面（車道の中なら真下、外なら縁）
                float EdgeY(Vector3 p, System.Func<int, bool> splineOk, out float dist)
                {
                    dist = float.NaN;
                    int id = ctx.Nearest(p, 60f, k => splineOk(ctx.pts[k].spline));
                    if (id < 0) return float.NaN;
                    var pt = ctx.pts[id];
                    int ia = id > 0 && ctx.pts[id - 1].spline == pt.spline ? id - 1 : id, ib = id + 1 < ctx.pts.Count && ctx.pts[id + 1].spline == pt.spline ? id + 1 : id;
                    Vector3 tan = ctx.pts[ib].w - ctx.pts[ia].w; tan.y = 0f;
                    if (tan.sqrMagnitude < 1e-8f) return pt.w.y;
                    Vector3 rt = Vector3.Cross(Vector3.up, tan.normalized);
                    Vector3 off = p - pt.w; off.y = 0f;
                    float len = net.splineContainer.Splines[pt.spline].GetLength();
                    float half = Mathf.Max(0.2f, net.SegmentWidthAt(pt.spline, len > 0f ? pt.d / len : 0f) * 0.5f - 0.1f);
                    Vector3 q = pt.w + rt * Mathf.Clamp(Vector3.Dot(off, rt), -half, half);
                    dist = new Vector2(q.x - p.x, q.z - p.z).magnitude;
                    return Physics.Raycast(new Ray(q + Vector3.up * 3f, Vector3.down), out var rh, 6f, 1 << Layer) ? rh.point.y : pt.w.y;
                }
                void Level(Vector3 p, float bottom, System.Func<int, bool> splineOk, float lo, float hi, string name)
                {
                    float ey = EdgeY(p, splineOk, out float dist);
                    if (float.IsNaN(ey)) return;
                    float h = bottom - ey;
                    if (h < lo || h > hi) Add(Kind.SignLevel, new Vector3(p.x, bottom, p.z), $"{name} {h:F2}m at {dist:F1}m");
                }
                if (signsT != null)
                {
                    var instIdx = new Dictionary<Transform, int>();
                    for (int k = 0; k < insts.Count; k++) instIdx[insts[k]] = k;
                    foreach (Transform s in signsT)
                    {
                        if (!instIdx.TryGetValue(s, out int k)) continue;
                        float bottom = float.NaN; Vector3 at = s.position;
                        foreach (var c in instComps) if (c.obj == k && !c.IsSlender && (float.IsNaN(bottom) || c.min.y < bottom)) { bottom = c.min.y; at = c.Center; }
                        if (float.IsNaN(bottom)) continue;
                        // その標識の道路: 区間の標識（名前の _s番号）はその区間、交差点の標識（_n番号）はその交差点の枝の区間
                        System.Func<int, bool> ok = _ => true;
                        var nm = System.Text.RegularExpressions.Regex.Match(s.name, @"_([ns])(\d+)$");
                        if (nm.Success && int.TryParse(nm.Groups[2].Value, out int idx))
                        {
                            if (nm.Groups[1].Value == "s") ok = sp => sp == idx;
                            else if (idx < geoms.Count) { var arms = new HashSet<int>(geoms[idx].approaches.Select(a => a.arm.spline)); ok = sp => arms.Contains(sp); }
                        }
                        Level(at, bottom, ok, SignLevelMin, SignLevelMax, s.name);
                    }
                }
                // 灯器: いちばん近い交差点の枝の区間。歩行者用は路肩の板と同じ範囲、車用は車道の上の範囲
                foreach (var h in parts)
                {
                    if (h.src != "signal") continue;
                    float bestD = float.MaxValue; KaidoNodes.Geometry gBest = null;
                    foreach (var g in geoms) { if (g.approaches.Count < 3) continue; float d = (M.MultiplyPoint3x4(g.center) - h.Center).magnitude; if (d < bestD) { bestD = d; gBest = g; } }
                    if (gBest == null) continue;
                    var arms = new HashSet<int>(gBest.approaches.Select(a => a.arm.spline));
                    bool ped = Mathf.Max(h.Ext.x, h.Ext.z) < 0.6f;   // 幅で見分ける（歩行者用 0.36m、車用 1.05m。同じ柱に重ねた車用の灯器はつながって縦長になる）
                    Level(h.Center, h.min.y, sp => arms.Contains(sp), ped ? SignLevelMin : HeadLevelMin, ped ? SignLevelMax : HeadLevelMax, ped ? $"ped head {h.Ext.x:F2}x{h.Ext.y:F2}x{h.Ext.z:F2}" : "signal head");
                }
                // 路面文字（区画線のメッシュの、名前に Text・Speed を含む材質のサブメッシュの部品）: 文字の上（UV の v が増える向き）が車線の進む向きへ 60° 以内、
                // 両側通行ならその向きの側（左側通行）に収まり中心線をまたがない
                foreach (var mf in Filters(net, KaidoNetwork.MarkingsChildName))
                {
                    var mr = mf.GetComponent<MeshRenderer>(); var mats = mr != null ? mr.sharedMaterials : new Material[0];
                    var m = mf.sharedMesh; var uv = m.uv; if (uv == null || uv.Length != m.vertexCount) continue;
                    foreach (var c in Components(m, mf.transform.localToWorldMatrix, "marks"))
                    {
                        if (c.sub < 2 || c.sub >= mats.Length || mats[c.sub] == null) continue;
                        string mn = mats[c.sub].name;
                        if (!mn.Contains("Text") && !mn.Contains("Speed")) continue;
                        if (!ctx.Frame(c.Center, out int sp, out var tan, out float lat, out _)) continue;
                        Vector3 up = Vector3.zero;
                        foreach (int t in c.tris)
                        {
                            int i0 = c.allTri[t], i1 = c.allTri[t + 1], i2 = c.allTri[t + 2];
                            Vector3 e1 = c.v[i1] - c.v[i0], e2 = c.v[i2] - c.v[i0]; Vector2 d1 = uv[i1] - uv[i0], d2 = uv[i2] - uv[i0];
                            float det = d1.x * d2.y - d2.x * d1.y; if (Mathf.Abs(det) < 1e-12f) continue;
                            up += (e2 * d1.x - e1 * d2.x) / det;   // dP/dv
                        }
                        up.y = 0f; if (up.sqrMagnitude < 1e-10f) continue; up.Normalize();
                        var ow = net.SegmentOneWay(sp);
                        Vector3 vel = ow == KaidoNetwork.OneWay.Forward ? tan : ow == KaidoNetwork.OneWay.Backward ? -tan : (Vector3.Dot(up, tan) >= 0f ? tan : -tan);
                        string why = Vector3.Dot(up, vel) < 0.5f ? "direction" : null;
                        if (ow == KaidoNetwork.OneWay.None && why == null && net.SegmentMarkings(sp).lanes >= 2)   // 1 車線の両側通行（中心線の無い道）は真ん中に書く
                        {
                            bool leftSide = Vector3.Dot(vel, tan) > 0f;   // 進む向きの車線は中心線の左
                            Vector3 rt = Vector3.Cross(Vector3.up, tan);
                            float lo = float.MaxValue, hi = float.MinValue;
                            foreach (int i in c.idx) { float l = lat + Vector3.Dot(c.v[i] - c.Center, rt); lo = Mathf.Min(lo, l); hi = Mathf.Max(hi, l); }
                            if (leftSide ? hi > 0.05f : lo < -0.05f) why = "lane";
                        }
                        if (why != null) Add(Kind.TextWrong, c.Center, mn + " " + why);
                    }
                }
            }
            finally
            {
                foreach (var go in temps) Object.DestroyImmediate(go);
                LastExtraMs = sw.Elapsed.TotalMilliseconds;
            }
        }

        /// <summary>真下へ当たる面を上から順に全部（同じコライダーの重なった面も。RaycastAll は 1 つのコライダーにつき 1 か所しか返さない）。</summary>
        static List<RaycastHit> DownAll(Vector3 top, float dist, int mask)
        {
            // コライダーごとに当たりを取り（RaycastAll）、メッシュのコライダーはそのコライダーだけで下へ続けて重なった面を拾う。
            // 全部のコライダーへ続けて撃つと、テレインの下に入った所でテレインに当たり続けて下の路面まで届かない
            var res = new List<RaycastHit>();
            float end = top.y - dist;
            foreach (var h0 in Physics.RaycastAll(new Ray(top, Vector3.down), dist, mask))
            {
                res.Add(h0);
                if (!(h0.collider is MeshCollider)) continue;
                float y = h0.point.y - 0.0005f;
                for (int guard = 0; guard < 64 && y > end; guard++)
                {
                    if (!h0.collider.Raycast(new Ray(new Vector3(top.x, y, top.z), Vector3.down), out var h, y - end)) break;
                    res.Add(h);
                    y = h.point.y - 0.0005f;
                }
            }
            res.Sort((a, b) => b.point.y.CompareTo(a.point.y));   // 上から
            return res;
        }

        /// <summary>点 (x, z) が三角形の、辺から inset 以上内側にあるか。y はその点の面の高さ。</summary>
        static bool InTri(Vector3 a, Vector3 b, Vector3 c, float x, float z, float inset, out float y)
        {
            y = 0f;
            float d = (b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z);
            if (Mathf.Abs(d) < 1e-10f) return false;
            float l1 = ((b.z - c.z) * (x - c.x) + (c.x - b.x) * (z - c.z)) / d;
            float l2 = ((c.z - a.z) * (x - c.x) + (a.x - c.x) * (z - c.z)) / d;
            float l3 = 1f - l1 - l2;
            float area2 = Mathf.Abs(d);
            float e1 = new Vector2(b.x - c.x, b.z - c.z).magnitude, e2 = new Vector2(c.x - a.x, c.z - a.z).magnitude, e3 = new Vector2(a.x - b.x, a.z - b.z).magnitude;
            if (l1 * area2 / Mathf.Max(e1, 1e-6f) < inset || l2 * area2 / Mathf.Max(e2, 1e-6f) < inset || l3 * area2 / Mathf.Max(e3, 1e-6f) < inset) return false;
            y = l1 * a.y + l2 * b.y + l3 * c.y;
            return true;
        }

        /// <summary>
        /// 上向きの面（法線の y が up 以上）の縁の辺（位置で 1mm に丸めて、1 つの三角形にしか使われない辺）と、その三角形の残りの頂点。ワールド座標。
        /// 急な面（法線の y が SteepY 以上。壁でない面）が同じ辺から続いていれば縁ではない（急な面取り・島の急な斜面のとなり。面は切れていない）。
        /// </summary>
        const float SteepY = 0.3f;
        static IEnumerable<(Vector3 a, Vector3 b, Vector3 inward, int sub)> UpBoundary(Mesh mesh, Matrix4x4 W, float up = UpY)
        {
            if (mesh == null || mesh.vertexCount == 0) yield break;
            var v = mesh.vertices;
            for (int i = 0; i < v.Length; i++) v[i] = W.MultiplyPoint3x4(v[i]);
            long Q(Vector3 p) => ((long)Mathf.RoundToInt(p.x * 1000f) * 73856093L) ^ ((long)Mathf.RoundToInt(p.y * 1000f) * 19349663L) ^ ((long)Mathf.RoundToInt(p.z * 1000f) * 83492791L);
            var edges = new Dictionary<(long, long), (int count, bool up, Vector3 a, Vector3 b, Vector3 c, int sub)>();
            for (int s = 0; s < mesh.subMeshCount; s++)
            {
                var t = mesh.GetTriangles(s);
                for (int i = 0; i < t.Length; i += 3)
                {
                    Vector3 p0 = v[t[i]], p1 = v[t[i + 1]], p2 = v[t[i + 2]];
                    Vector3 nn = Vector3.Cross(p1 - p0, p2 - p0);
                    if (nn.sqrMagnitude < 1e-12f) continue;
                    float ny = nn.normalized.y;
                    if (ny < Mathf.Min(up, SteepY)) continue;
                    foreach (var (x, y, z) in new[] { (p0, p1, p2), (p1, p2, p0), (p2, p0, p1) })
                    {
                        long ka = Q(x), kb = Q(y);
                        var key = ka < kb ? (ka, kb) : (kb, ka);
                        if (edges.TryGetValue(key, out var e)) edges[key] = (e.count + 1, e.up, e.a, e.b, e.c, e.sub);
                        else edges[key] = (1, ny >= up, x, y, z, s);
                    }
                }
            }
            foreach (var e in edges.Values) if (e.count == 1 && e.up) yield return (e.a, e.b, e.c, e.sub);
        }

        // ================= 8 決定性 =================
        static string Fingerprint(KaidoNetwork net, out int verts)
        {
            verts = 0;
            unchecked
            {
                long h = 17;
                foreach (Transform c in net.transform)
                {
                    if (c.name.StartsWith("__")) continue;
                    h = h * 31 + c.name.GetHashCode();
                    foreach (var mf in c.GetComponentsInChildren<MeshFilter>(true))
                    {
                        var m = mf.sharedMesh; if (m == null) continue;
                        if (mf.transform != c && mf.transform.parent != c) continue;   // 置いた物（プレハブ）の中身は数えない（位置だけ下で数える）
                        var v = m.vertices; verts += v.Length;
                        h = h * 31 + v.Length;
                        foreach (var p in v) h = h * 1000003 + (Mathf.RoundToInt(p.x * 100f) * 73856093L ^ Mathf.RoundToInt(p.y * 100f) * 19349663L ^ Mathf.RoundToInt(p.z * 100f) * 83492791L);
                    }
                    foreach (Transform g in c) { var p = g.localPosition; h = h * 1000003 + (Mathf.RoundToInt(p.x * 100f) * 73856093L ^ Mathf.RoundToInt(p.y * 100f) * 19349663L ^ Mathf.RoundToInt(p.z * 100f) * 83492791L); }
                }
                return h.ToString("x");
            }
        }

        /// <summary>今の形の指紋を取り、作り直して比べる（同じ入力で同じ形になるか）。違えば NotRepeatable。</summary>
        static void RepeatCheck(KaidoNetwork net, List<Finding> list)
        {
            string a = Fingerprint(net, out int va);
            KaidoGenerator.Regenerate(net);
            string b = Fingerprint(net, out int vb);
            if (a != b) list.Add(new Finding { kind = Kind.NotRepeatable, pos = net.transform.position, note = $"verts {va}->{vb}" });
        }
    }
}
