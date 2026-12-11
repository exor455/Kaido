using System.Collections.Generic;
using Unity.Mathematics;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 交差点の幾何。中心に集まる各枝の向きと幅から、隣り合う枝の縁の交点を求めて隅切りし、
    /// 各枝をその外側まで切り詰め、その内側を路面ポリゴンで埋める。座標はネットワークのローカル。
    /// </summary>
    public static class KaidoNodes
    {
        public class Approach
        {
            public KaidoNetwork.Arm arm;
            public Vector3 dir, right;
            public float half, endY, trim;
            public float markTrim;             // 区画線用の切り詰め（道なりは本体を切らないが線は交差点の手前で止める）
            public bool through;               // 切らずに交差点を通す「道なり」の対
            public Vector3 endPos, endRight;   // 切り口の実位置と、そこでの右方向（道路メッシュの端と一致させる）
            public List<Vector3> cornerToNext = new List<Vector3>();
            public float cornerDistA, cornerDistB; // 次の枝との角: 自分の左縁上の接点距離 / 次の枝の右縁上の接点距離
            public List<Approach> members;     // 分離帯のある道路の上下線をまとめた広い枝なら、その 2 本
            public Approach partner;           // 上下線の対の相手（members に入っている枝のとき）
            public float sep;                  // 対の中心線どうしの間隔
            public float lat;                  // 端点の、中心からの横のずれ（right 向きが正）。縁の線はここから引く
            public float grade;                // 切り口での縦断の勾配（交差点から外へ 1m 進むと上がる高さ）
            public bool lapNext;               // 次の枝と、重なったまま切り口まで来る（間に島が無い。角の曲線も角の歩道も作らない）
        }

        /// <summary>交差点の路面の一枚（扇形モードなら全体、道なりモードなら本線の片側ごとの継ぎ足し）。</summary>
        public class Patch
        {
            public List<Vector3> polygon = new List<Vector3>();
            public List<bool> cutEdge = new List<bool>();   // polygon[i]→polygon[i+1] が道路との境なら true（側面を張らない）
            public bool fan;                                // true なら中心からの扇形で三角形化（星形）
            public bool fanFromFirst;                       // true なら polygon[0] からの扇形（隅切りの扇）
            public int materialSpline = -1;                 // 脇道パッチならその脇道のスプライン（マテリアルを継承）。-1 ならネットワーク
            public bool hasEdge;                            // 脇道の口のパッチ: 本線の縁（面）との境の線 edgeA–edgeB がある。境目をなじませるときはこの線からの距離で混ぜる
            public Vector3 edgeA, edgeB;
            public Vector3 center;
            public List<EdgeRun> runs;                      // 車道の縁に沿う辺（SnapEdgeRuns が帯の実際の縁に載せ直す）
        }

        /// <summary>
        /// 面の外形のうち、区間 spline の縁（side: -1 左 / +1 右。区間の向き）に沿う辺。polygon[i0]（距離 d0）から polygon[i1]（距離 d1）まで。
        /// i1 が polygon の数なら、終わりの点は polygon[0]（外形がひと回りして戻る所）。距離は区間の始点から。
        /// sync / syncAt: 載せ直した始まり（syncStart）か終わりの点を写す先（角の曲線の端。角の歩道が同じ点から始まるように）。
        /// </summary>
        public class EdgeRun { public int spline, side, i0, i1; public float d0, d1; public List<Vector3> sync; public int syncAt; public bool syncStart; }

        /// <summary>
        /// 車道の縁に沿う辺を、車道の帯の実際の縁の折れ線に載せ直す: 間の点は帯の分割点の縁の点、両端は折れ線の上の点。
        /// 交差点は帯より先に求めるので、外形は縁の式（中心線 ± 半幅）の点で仮に置いてある。帯の縁は分割点で折れる折れ線で、幅の変化・近すぎる道で寄せた分も入る。
        /// 別の所で折ると、曲がった縁では車道との間に細い隙間・重なりができる。帯の無い区間・帯の範囲の外の端はそのまま。
        /// 生成のたびに、どの部品を作り直すかによらず全部の交差点に掛ける（部分的な作り直しでも同じ形）。
        /// </summary>
        public static void SnapEdgeRuns(KaidoNetwork net, Geometry g, List<KaidoMeshBuilder.Sample>[] strips)
        {
            foreach (var p in g.patches)
            {
                if (p.runs == null) continue;
                for (int r = p.runs.Count - 1; r >= 0; r--)   // 後ろの辺から（前の辺の番号がずれない）
                {
                    var run = p.runs[r];
                    var strip = run.spline >= 0 && run.spline < strips.Length ? strips[run.spline] : null;
                    bool wrap = run.i1 == p.polygon.Count;
                    if (strip == null || strip.Count < 2 || run.i0 < 0 || run.i1 <= run.i0 || run.i1 > p.polygon.Count) continue;
                    KaidoMeshBuilder.EdgePoints(strip, net.SegmentWidth(run.spline) * 0.5f, out var L, out var R);
                    var E = run.side < 0 ? L : R;
                    if (E.Length != strip.Count) continue;
                    float s0 = strip[0].distance, s1 = strip[strip.Count - 1].distance;
                    Vector3 At(float dd, Vector3 keep)
                    {
                        if (dd < s0 - 1e-3f || dd > s1 + 1e-3f) return keep;   // 帯の範囲の外（切り口より交差点の側）はそのまま
                        for (int k = 0; k + 1 < strip.Count; k++)
                            if (dd <= strip[k + 1].distance) { float w = strip[k + 1].distance - strip[k].distance; return Vector3.Lerp(E[k], E[k + 1], w > 1e-5f ? Mathf.Clamp01((dd - strip[k].distance) / w) : 0f); }
                        return E[strip.Count - 1];
                    }
                    var pts = new List<Vector3> { At(run.d0, p.polygon[run.i0]) };
                    float lo = Mathf.Min(run.d0, run.d1), hi = Mathf.Max(run.d0, run.d1);
                    if (run.d0 <= run.d1) { for (int k = 0; k < strip.Count; k++) if (strip[k].distance > lo + 1e-3f && strip[k].distance < hi - 1e-3f) pts.Add(E[k]); }
                    else for (int k = strip.Count - 1; k >= 0; k--) if (strip[k].distance > lo + 1e-3f && strip[k].distance < hi - 1e-3f) pts.Add(E[k]);
                    pts.Add(At(run.d1, p.polygon[wrap ? 0 : run.i1]));
                    // 重なった点（縁の折り返しを切り落とした所・端のすぐそばの分割点）は 1 つに。両端は残す
                    for (int k = pts.Count - 2; k > 0; k--) if ((XZ(pts[k]) - XZ(pts[k + 1])).sqrMagnitude < 1e-6f || (XZ(pts[k]) - XZ(pts[k - 1])).sqrMagnitude < 1e-6f) pts.RemoveAt(k);
                    if (run.sync != null && run.syncAt >= 0 && run.syncAt < run.sync.Count) run.sync[run.syncAt] = run.syncStart ? pts[0] : pts[pts.Count - 1];
                    int end = wrap ? p.polygon.Count - 1 : run.i1;
                    bool lastCut = p.cutEdge[end];
                    if (wrap) pts.RemoveAt(pts.Count - 1);   // 終わりの点は polygon[0]（先に掛かる辺の始まりの点）
                    p.polygon.RemoveRange(run.i0, end - run.i0 + 1); p.cutEdge.RemoveRange(run.i0, end - run.i0 + 1);
                    p.polygon.InsertRange(run.i0, pts);
                    var cuts = new List<bool>(); for (int k = 0; k < pts.Count; k++) cuts.Add(wrap || k < pts.Count - 1 || lastCut);
                    p.cutEdge.InsertRange(run.i0, cuts);
                }
                p.runs = null;
            }
        }

        public class Geometry
        {
            public KaidoNetwork.Node node;
            public Vector3 center;
            public List<Approach> approaches = new List<Approach>();
            public List<Patch> patches = new List<Patch>();
            public bool throughMode;
            public bool cut;   // 切り離し方式（全部の枝を切り、交差点の中は 1 枚の面）。false なら継ぎ目の横断歩道の、切らずに通す方式
            public List<Approach> groups = new List<Approach>();   // 上下線の対をまとめた広い枝（形はこれで決める）
            public List<MedianOpening> medians = new List<MedianOpening>();   // 分離帯の切れ目
        }

        // ---- 分離帯のある道路（上下線が平行な 2 本の一方通行）----
        // 同じ交差点に来る 2 本の一方通行が、向きが逆・ほぼ平行・横に 2〜30m 離れているなら上下線の対とみなす。
        // 交差点では対を 1 本の広い枝として隅切り・切り詰めを決め、端点は 1 点に寄せずに左右へ間隔の半分ずつずらす。

        static bool Incoming(KaidoNetwork net, KaidoNetwork.Arm a)
        {
            var ow = net.SegmentOneWay(a.spline);
            return (ow == KaidoNetwork.OneWay.Forward && a.end) || (ow == KaidoNetwork.OneWay.Backward && !a.end);
        }

        /// <summary>枝の端から少し離れた点（向きと横の間隔を測る）。</summary>
        static Vector3 OutPoint(KaidoNetwork net, KaidoNetwork.Arm a)
        {
            var s = net.splineContainer.Splines[a.spline];
            float len = s.GetLength();
            float d = Mathf.Min(15f, len * 0.5f);
            float t = s.ConvertIndexUnit(a.end ? len - d : d, PathIndexUnit.Distance, PathIndexUnit.Normalized);
            return (Vector3)s.EvaluatePosition(t);
        }

        /// <summary>
        /// 枝の向き（交差点から離れる向き、水平）。端点から少し離れた所（30m 先）のスプラインの接線から取る。
        /// 端点の位置から測ると、端点を横にずらすたびに向きが回って端点が漂う（同期のたびに少しずつ動く）ため。
        /// </summary>
        /// <summary>
        /// 枝 arm から交差点に入ってくる車が、左・まっすぐ・右へ出られる枝があるか。
        /// 入ってくる向きから 45° 以内をまっすぐ、それより右・左を右折・左折と数える。一方通行で入れない枝は数えない。
        /// </summary>
        public static void Exits(KaidoNetwork net, KaidoNetwork.Node node, KaidoNetwork.Arm arm, out bool left, out bool straight, out bool right)
        {
            left = straight = right = false;
            Vector3 into = -OutDir(net, arm); into.y = 0f;
            if (into.sqrMagnitude < 1e-6f) return;
            foreach (var o in node.arms)
            {
                if (o == arm) continue;
                // その枝へ入って交差点から離れる向き（終点が交差点なら始点へ向かう）に走れるか
                var ow = net.SegmentOneWay(o.spline);
                if (ow != KaidoNetwork.OneWay.None && (ow == KaidoNetwork.OneWay.Forward) != !o.end) continue;
                Vector3 d = OutDir(net, o); d.y = 0f;
                if (d.sqrMagnitude < 1e-6f) continue;
                float ang = Vector3.SignedAngle(into, d, Vector3.up);   // 右が正
                if (Mathf.Abs(ang) <= 45f) straight = true; else if (ang > 0f) right = true; else left = true;
            }
        }

        static Vector3 OutDir(KaidoNetwork net, KaidoNetwork.Arm a)
        {
            var s = net.splineContainer.Splines[a.spline];
            float len = s.GetLength();
            float d = Mathf.Min(30f, len * 0.6f);
            float t = s.ConvertIndexUnit(a.end ? len - d : d, PathIndexUnit.Distance, PathIndexUnit.Normalized);
            Vector3 v = (Vector3)s.EvaluateTangent(t);
            if (a.end) v = -v;
            v.y = 0f;
            return v.sqrMagnitude > 1e-8f ? v.normalized : Vector3.forward;
        }

        /// <summary>交差点の上下線の対（枝の番号の組）と、その間隔。</summary>
        public static List<(int a, int b, float sep)> FindPairs(KaidoNetwork net, KaidoNetwork.Node node)
        {
            var res = new List<(int, int, float)>();
            int n = node.arms.Count;
            // 枝 2 本の点は 1 本の道の続き（一方通行のヘアピンを頂点で区切ると、30m 先の向きが平行で上下線の対に見える）。
            // 対にすると端を左右へ間隔の半分ずつ寄せ、その端から向きと間隔を測り直すので、作り直すたびに端が動く
            if (n < 3) return res;
            var q = new Vector3[n]; var d = new Vector3[n]; var ok = new bool[n];
            for (int i = 0; i < n; i++)
            {
                var a = node.arms[i];
                if (!ArmValid(net, a) || net.SegmentOneWay(a.spline) == KaidoNetwork.OneWay.None) continue;
                q[i] = OutPoint(net, a);
                d[i] = OutDir(net, a); ok[i] = true;
            }
            var cand = new List<(int, int, float)>();
            for (int i = 0; i < n; i++)
            for (int j = i + 1; j < n; j++)
            {
                if (!ok[i] || !ok[j]) continue;
                if (node.arms[i].spline == node.arms[j].spline) continue;   // 1 本の区間の両端（交差点から出て戻る輪）は上下線でない
                if (Incoming(net, node.arms[i]) == Incoming(net, node.arms[j])) continue;   // 向きが逆の 2 本だけ
                if (Vector3.Angle(d[i], d[j]) > 25f) continue;
                Vector3 dir = (d[i] + d[j]).normalized, right = Vector3.Cross(Vector3.up, dir);
                Vector3 w = q[j] - q[i]; w.y = 0f;
                float sep = Mathf.Abs(Vector3.Dot(w, right)), along = Mathf.Abs(Vector3.Dot(w, dir));
                if (sep < 2f || sep > 30f || along > 10f) continue;
                cand.Add((i, j, sep));
            }
            cand.Sort((x, y) => x.Item3.CompareTo(y.Item3));
            var used = new HashSet<int>();
            foreach (var c in cand)
            {
                if (used.Contains(c.Item1) || used.Contains(c.Item2)) continue;
                used.Add(c.Item1); used.Add(c.Item2);
                res.Add(c);
            }
            return res;
        }

        public static Vector3 KnotPosition(KaidoNetwork net, int spline, bool end)
        {
            var s = net.splineContainer.Splines[spline];
            return (Vector3)s[end ? s.Count - 1 : 0].Position;
        }

        public static bool ArmValid(KaidoNetwork net, KaidoNetwork.Arm a)
        {
            // 描き始めた直後の枝は点が 1 つなので、1 つ以上あれば有効とみなす（幾何計算側で 2 つ未満は無視する）
            return a != null && net.splineContainer != null && a.spline >= 0 && a.spline < net.splineContainer.Splines.Count
                && net.splineContainer.Splines[a.spline].Count >= 1;
        }

        /// <summary>ノード位置を枝の端点の平均にし、全枝の端点をそこへ揃える。無効な枝は外す。</summary>
        public static void SyncNodes(KaidoNetwork net)
        {
            var container = net.splineContainer;
            SyncSegments(net);
            foreach (var node in net.nodes)
            {
                node.arms.RemoveAll(a => !ArmValid(net, a));
                if (node.arms.Count == 0) continue;
                // 端点を動かすと枝の向き（右）も少し変わるので、動かした交差点は動かなくなるまで繰り返す（1 回で止めると次の生成で交差点の位置が少しずれ、作り直すたびに形が変わる）
                for (int it = 0; it < 4; it++)
                {
                // 端点 = ノード + 右 × ずれ。ずれは枝の offset（既定 0 = 中心に集まる）。上下線の対は自動で ±間隔/2
                int na = node.arms.Count;
                var right = new Vector3[na]; var off = new float[na]; var ends = new Vector3[na];
                for (int i = 0; i < na; i++)
                {
                    var a = node.arms[i];
                    ends[i] = KnotPosition(net, a.spline, a.end);
                    right[i] = Vector3.Cross(Vector3.up, OutDir(net, a));
                    off[i] = a.offset;
                }
                foreach (var (ia, ib, sep) in FindPairs(net, node))
                {
                    Vector3 qa = OutPoint(net, node.arms[ia]), qb = OutPoint(net, node.arms[ib]);
                    Vector3 dir = (OutDir(net, node.arms[ia]) + OutDir(net, node.arms[ib])).normalized;
                    Vector3 r = Vector3.Cross(Vector3.up, dir);
                    float sa = Mathf.Sign(Vector3.Dot(qa - qb, r));
                    right[ia] = right[ib] = r;
                    off[ia] = sa * sep * 0.5f; off[ib] = -sa * sep * 0.5f;
                }
                Vector3 sum = Vector3.zero;
                for (int i = 0; i < na; i++) sum += ends[i] - right[i] * off[i];
                node.position = sum / na;
                var target = new Vector3[na];
                for (int i = 0; i < na; i++) { target[i] = node.position + right[i] * off[i]; target[i].y = node.position.y; }
                bool moved = false;
                for (int i = 0; i < node.arms.Count; i++)
                {
                    var a = node.arms[i];
                    var s = container.Splines[a.spline];
                    int idx = a.end ? s.Count - 1 : 0;
                    if (math.distance(s[idx].Position, (float3)target[i]) < 0.05f) continue;   // 5cm 未満は動かさない（点が 2 つの道は端を動かすと向きも変わり、少しずつしか止まらないため）
                    var k = s[idx];
                    k.Position = target[i];
                    s.SetKnot(idx, k);
                    KaidoSoftness.Apply(s);   // 動かした端と隣の接線に柔らかさを当て直す（次の繰り返し・次の生成が同じ形から向きを測る）
                    moved = true;
                }
                if (!moved) break;
                }
            }
            net.nodes.RemoveAll(n => n.arms.Count == 0);
            KaidoParallel.SyncOneWayArms(net);
        }

        /// <summary>
        /// 切り離し方式の面のうち、道なりの 2 本にはさまれた脇道の口（道なりの縁を結ぶ線から脇道の切り口まで）を、
        /// 脇道の区間のマテリアルが面と違うなら（土の脇道など）別のパッチに分け、脇道のマテリアルでつなぐ。
        /// </summary>
        /// <summary>
        /// 口のパッチの外形から、重なった点と、両端の本線の縁の線の上の点（切り口の角から隅切りの始まりまでのまっすぐな所）を外す。
        /// 残すと外形が本線の縁の上で行って戻る形になり、耳切りの三角形が隅切りの外（歩道の所）へはみ出す。
        /// </summary>
        static void TrimOnChord(Patch p)
        {
            var pts = p.polygon; var ce = p.cutEdge;
            for (int k = pts.Count - 1; k > 0; k--)
                if ((XZ(pts[k]) - XZ(pts[k - 1])).sqrMagnitude < 1e-6f) { pts.RemoveAt(k); ce.RemoveAt(k - 1); }
            float Off(Vector3 q)
            {
                Vector2 a = XZ(pts[0]), d = XZ(pts[pts.Count - 1]) - a;
                float l = d.magnitude; if (l < 1e-4f) return float.MaxValue;
                Vector2 v = XZ(q) - a; return Mathf.Abs(v.x * d.y - v.y * d.x) / l;
            }
            while (pts.Count > 3 && Off(pts[1]) < 0.02f) { pts.RemoveAt(0); ce.RemoveAt(0); }
            while (pts.Count > 3 && Off(pts[pts.Count - 2]) < 0.02f) { pts.RemoveAt(pts.Count - 1); ce.RemoveAt(ce.Count - 2); }
        }

        /// <summary>
        /// 境目をなじませるときの交差点の面のマテリアル: 交差点の指定 > 枝の幅の合計がいちばん大きいマテリアル（同じなら先の枝）> 道路網。
        /// アスファルトの道に土の枝が 1 本つながる所は、面はアスファルトで、土の枝のほうが混ざる。
        /// </summary>
        public static Material FaceMaterial(KaidoNetwork net, Geometry g)
        {
            if (g.node.material != null) return g.node.material;
            Material best = net.material; float bestW = -1f;
            foreach (var a in g.approaches)
            {
                var m = net.SegmentMaterial(a.arm.spline);
                float sum = 0f;
                foreach (var b in g.approaches) if (net.SegmentMaterial(b.arm.spline) == m) sum += b.half;
                if (sum > bestW + 1e-4f) { best = m; bestW = sum; }
            }
            return best;
        }

        /// <summary>
        /// 境目をなじませる規則（1 つだけ）: マテリアルの違う枝は、面との境から blendLength の帯で 面のマテリアル → 自分 へ混ぜる。
        /// 面との境は、脇道の口のパッチがあれば本線の縁（口のパッチの中から混ざり、足りない分は区間の端へ続く）、無ければ区間の端。
        /// 返り値はその枝が混ぜる先（面のマテリアル）。混ぜない（同じ・長さ 0・Kaido のシェーダー同士でない）なら null で、境目は今までどおり。
        /// </summary>
        public static Material BlendTarget(KaidoNetwork net, Geometry g, int spline)
        {
            if (net.blendLength < KaidoMeshBuilder.MinBlend) return null;
            Material own = net.SegmentMaterial(spline), face = FaceMaterial(net, g);
            return KaidoPresets.CanBlend(own, face) ? face : null;
        }

        /// <summary>枝 spline の脇道の口のパッチがあれば、その本線の縁との境の線。</summary>
        public static bool MouthEdge(Geometry g, int spline, out Vector3 a, out Vector3 b)
        {
            foreach (var p in g.patches) if (p.hasEdge && p.materialSpline == spline) { a = p.edgeA; b = p.edgeB; return true; }
            a = b = default;
            return false;
        }

        /// <summary>点 p から線 a–b（延ばした直線）までの水平の距離。</summary>
        public static float EdgeDistance(Vector3 p, Vector3 a, Vector3 b)
        {
            Vector2 o = XZ(a), d = XZ(b) - o, q = XZ(p) - o;
            float l = d.magnitude;
            return l < 1e-4f ? q.magnitude : Mathf.Abs(q.x * d.y - q.y * d.x) / l;
        }

        static void MouthPatches(KaidoNetwork net, Geometry g, Patch face, int[] firstCut, int[] lastCut)
        {
            int n = g.approaches.Count, count = face.polygon.Count;
            if (!g.throughMode || n < 3) return;
            var faceMat = net.SegmentMaterial(face.materialSpline);
            var drop = new bool[count];
            var chord = new bool[count];
            for (int i = 0; i < n; i++)
            {
                var S = g.approaches[i]; int ip = (i + n - 1) % n, inx = (i + 1) % n;
                if (S.through || S.members != null || !g.approaches[ip].through || !g.approaches[inx].through) continue;
                if (net.SegmentMaterial(S.arm.spline) == faceMat) continue;
                int a = lastCut[ip], b = firstCut[inx];
                var patch = new Patch { materialSpline = S.arm.spline, hasEdge = true, edgeA = face.polygon[a], edgeB = face.polygon[b] };
                for (int k = a; ; k = (k + 1) % count)
                {
                    patch.polygon.Add(face.polygon[k]);
                    if (k == b) { patch.cutEdge.Add(true); break; }   // 道なりの縁を結ぶ線（面との境）
                    patch.cutEdge.Add(face.cutEdge[k]);
                    if (k != a) drop[k] = true;
                }
                chord[a] = true;
                TrimOnChord(patch);
                g.patches.Add(patch);
            }
            var poly = new List<Vector3>(); var cut = new List<bool>();
            for (int k = 0; k < count; k++)
            {
                if (drop[k]) continue;
                poly.Add(face.polygon[k]); cut.Add(chord[k] || face.cutEdge[k]);
            }
            face.polygon = poly; face.cutEdge = cut;
        }

        public static Geometry ComputeGeometry(KaidoNetwork net, KaidoNetwork.Node node)
        {
            var g = new Geometry { node = node, center = node.position };
            Vector3 C = g.center;
            var container = net.splineContainer;
            foreach (var a in node.arms)
            {
                if (!ArmValid(net, a)) continue;
                var spline = container.Splines[a.spline];
                spline.Evaluate(a.end ? 1f : 0f, out float3 p0, out float3 tan, out float3 _);
                Vector3 d = (Vector3)tan;
                if (a.end) d = -d;
                d.y = 0f;
                if (d.sqrMagnitude < 1e-6f) continue;
                // 向きは交差点の点の接線ではなく、少し先（8m、短い区間は 4 割）までの弦の向き。
                // 交差点の近くで曲がる道（OSM に多い）でも、隅切り・切り口を決める直線が実際の縁から離れない
                float len = spline.GetLength(), look = Mathf.Min(8f, len * 0.4f);
                if (look > 0.5f)
                {
                    float tt = spline.ConvertIndexUnit(a.end ? len - look : look, PathIndexUnit.Distance, PathIndexUnit.Normalized);
                    Vector3 q = (Vector3)spline.EvaluatePosition(tt) - (Vector3)p0; q.y = 0f;
                    if (q.sqrMagnitude > 0.01f && Vector3.Dot(q.normalized, d.normalized) > 0.5f) d = q;
                }
                g.approaches.Add(new Approach { arm = a, dir = d.normalized, half = net.SegmentWidthAtEnd(a.spline, a.end) * 0.5f + KaidoTurnLanes.FullExtra(net, a, node.arms.Count) });   // その端の幅。右左折車線の枝は広がった幅
            }
            foreach (var a in g.approaches)
            {
                a.right = Vector3.Cross(Vector3.up, a.dir).normalized;
                Vector3 e = KnotPosition(net, a.arm.spline, a.arm.end) - C; e.y = 0f;
                a.lat = Vector3.Dot(e, a.right);
            }
            // 上下線の対を 1 本の広い枝にまとめる（形はまとめた枝で決め、最後に 2 本へ戻す）
            var members = new List<Approach>(g.approaches);
            foreach (var (ia, ib, _) in FindPairs(net, node))
            {
                Approach pa = members.Find(x => x.arm == node.arms[ia]), pb = members.Find(x => x.arm == node.arms[ib]);
                if (pa == null || pb == null) continue;
                Vector3 dir = (pa.dir + pb.dir).normalized;
                Vector3 right = Vector3.Cross(Vector3.up, dir).normalized;
                Vector3 w = KnotPosition(net, pb.arm.spline, pb.arm.end) - KnotPosition(net, pa.arm.spline, pa.arm.end); w.y = 0f;
                float sep = Mathf.Abs(Vector3.Dot(w, right));
                if (sep < 1f) continue;
                pa.partner = pb; pb.partner = pa; pa.sep = pb.sep = sep;
                var m = new Approach { arm = pa.arm, dir = dir, right = right, half = sep * 0.5f + Mathf.Max(pa.half, pb.half), members = new List<Approach> { pa, pb }, sep = sep };
                g.approaches.Remove(pa); g.approaches.Remove(pb); g.approaches.Add(m);
                g.groups.Add(m);
            }
            g.approaches.Sort((a, b) => Mathf.Atan2(a.dir.z, a.dir.x).CompareTo(Mathf.Atan2(b.dir.z, b.dir.x)));

            int n = g.approaches.Count;
            if (n == 0) return g;
            float margin = net.trimMargin;
            float r = node.cornerRadius >= 0f ? node.cornerRadius : net.cornerRadius;
            CornerRadiusDefault = net.cornerRadius;
            var trimCand = new float[n];
            var cap = new float[n]; // 各枝の切り口が取れる最大距離（短い区間は両端から取りすぎない）
            var farNode = new bool[n];   // 向こうの端も交差点につながる枝
            for (int i = 0; i < n; i++)
            {
                trimCand[i] = margin;
                float len = SpanLength(container, g.approaches[i]);
                // 向こうの端が交差点につながっていない（行き止まり）枝は、その端の 1m 手前まで取ってよい（鋭角の交差で、縁どうしが重なる所を半分の所で切り残さない）
                bool farFree = true;
                foreach (var M in g.approaches[i].members ?? new List<Approach> { g.approaches[i] }) if (FindArm(net, M.arm.spline, !M.arm.end, out _) != null) farFree = false;
                cap[i] = Mathf.Max(0f, Mathf.Min(farFree ? len - 1f : len * (node.crosswalk && g.approaches.Count == 2 ? 0.45f : 0.5f), 60f) - margin);   // 切り離し方式は両端の交差点の面が区間の真ん中で出会えるよう半分まで
                farNode[i] = !farFree;
            }

            for (int i = 0; i < n && n > 1; i++)
            {
                int j = (i + 1) % n;
                var A = g.approaches[i];
                var B = g.approaches[j];
                Vector2 P0 = XZ(C + A.right * (A.lat - A.half)), u = XZ(A.dir);   // 縁の線は枝自身の端点から（ずれた枝も正しく隅切り）
                Vector2 Q0 = XZ(C + B.right * (B.lat + B.half)), v = XZ(B.dir);
                float cross = u.x * v.y - u.y * v.x;
                var pts = new List<Vector3>();
                A.cornerToNext = pts;
                if (Mathf.Abs(cross) < 1e-3f) continue; // 反対向き: 角は無い

                Vector2 w = Q0 - P0;
                float t = (w.x * v.y - w.y * v.x) / cross;
                float s = (w.x * u.y - w.y * u.x) / cross;
                float dA, dB; bool arc;
                Vector2 Xb = P0 + u * t;
                if (t < 0f && s < 0f && Vector2.Distance(Xb, XZ(C)) < Mathf.Max(A.half, B.half) * 3f)
                {
                    // 2 本の縁がどちらも交差点の中心の側（後ろ）で交わる: この角は 180° より開いた出隅で、縁の交点そのものが路面の角。
                    // 遠くの点どうしを直線で結ぶと、枝の車道を斜めに切り落として穴になる
                    pts.Add(World(Xb));
                    A.cornerDistA = 0f; A.cornerDistB = 0f;
                    continue;
                }
                if ((t < 0f || s < 0f) && Vector2.Dot(u, v) < 0f)
                {
                    // 90° より開いた角で、縁がほぼ逆向きにすれ違う（交点が片方の前・片方の後ろ）: 遠くの点どうしを結ぶと枝の車道を切り落とすので、
                    // 両方の縁を交差点の中心の脇（縁の始まり）まで戻してつなぐ
                    pts.Add(World(P0)); pts.Add(World(Q0));
                    A.cornerDistA = 0f; A.cornerDistB = 0f;
                    continue;
                }
                if (t < 0f || s < 0f)
                {
                    // 縁が C より手前で交わる（鋭角すぎる）: 近い位置同士を直線でつなぐ
                    dA = Mathf.Min(cap[i], A.half * 2f); dB = Mathf.Min(cap[j], B.half * 2f); arc = false;
                }
                else
                {
                    float phi = Vector2.Angle(u, v) * Mathf.Deg2Rad;
                    float a = phi > 0.05f ? r / Mathf.Tan(phi * 0.5f) : 0f;
                    dA = t + a; dB = s + a;
                    arc = r > 0f && a > 0f;
                    // 接点が区間の上限を超えるなら、弧をやめて上限位置同士を直線で結ぶ（短い枝や鋭角で破綻しない）
                    if (dA > cap[i] || dB > cap[j]) { dA = Mathf.Min(dA, cap[i]); dB = Mathf.Min(dB, cap[j]); arc = false; }
                }
                Vector2 T1 = P0 + u * dA, T2 = Q0 + v * dB;
                if (arc)
                {
                    Vector2 P = P0 + u * t;
                    float phi = Vector2.Angle(u, v) * Mathf.Deg2Rad;
                    Vector2 bis = (u + v).normalized;
                    Vector2 O = P + bis * (r / Mathf.Sin(phi * 0.5f));
                    const int steps = 5;
                    Vector2 e1 = T1 - O, e2 = T2 - O;
                    float ang = Vector2.SignedAngle(e1, e2);
                    for (int k = 0; k <= steps; k++) pts.Add(World(O + Rotate(e1, ang * k / steps)));
                }
                else
                {
                    pts.Add(World(T1));
                    pts.Add(World(T2));
                }
                trimCand[i] = Mathf.Max(trimCand[i], dA + margin);
                trimCand[j] = Mathf.Max(trimCand[j], dB + margin);
                A.cornerDistA = dA; A.cornerDistB = dB;
            }

            // 道なりの対: 「道なり」の枝のうち最も一直線に近い 2 本。本体は切らずに通し、線だけ交差点の手前で止める
            int ta = -1, tb = -1; float best = -1f;
            for (int i = 0; i < n; i++)
            for (int j = i + 1; j < n; j++)
            {
                if (g.approaches[i].arm.kind != KaidoNetwork.ArmKind.Through || g.approaches[j].arm.kind != KaidoNetwork.ArmKind.Through) continue;
                float opp = -Vector3.Dot(g.approaches[i].dir, g.approaches[j].dir); // 1 = 真反対
                if (opp > best) { best = opp; ta = i; tb = j; }
            }
            g.throughMode = n >= 2 && ta >= 0 && best > Mathf.Cos(30f * Mathf.Deg2Rad); // 150° 以上開いていれば直進扱い
            // 枝が 2 本だけ（道の継ぎ目・折れ点）は、角度や種別によらず通す。扇形にすると曲がりの外側に隙間が出る
            if (n == 2 && !g.throughMode && g.groups.Count == 0) { g.throughMode = true; ta = 0; tb = 1; }
            if (g.throughMode) { g.approaches[ta].through = true; g.approaches[tb].through = true; }

            // ---- 切り離し方式（既定）----
            // いちばん広い道の幅 W だけ、道なりも含めて全部の枝を交差点から離して切り、交差点の中は 1 枚の面にする。
            // 面の外形は、各枝の切り口と、隣り合う枝の角（A の左縁の切り口 → B の右縁の切り口）を両方の縁の向きを接線にした曲線でつないだもの。
            // 道路の帯どうしが重ならないので、継ぎ目の筋・区画線の潜り・折れの隙間が出ない。
            // 継ぎ目の横断歩道（枝 2 本＋横断歩道）だけは今まで通り切らずに通す（横断歩道を継ぎ目の中心に描くため）
            // 枝 2 本でほぼ一直線（150° 以上開いた道なり）、両側の幅・車線・形が同じ継ぎ目も切らずに通す: 切って角を作ると、カーブの途中の継ぎ目で角が外へ尖る
            // （幅や車線数が変わる継ぎ目は、切って面ですりつける）
            // 枝 2 本の継ぎ目のうち、両側が同じ形（SameJoint）で、端の向きが 3 次元で 2° 以内にそろって滑らかに続くものは、継ぎ目が無いのと同じなので切らずに通す
            // （円で描いた輪の継ぎ目・描き足した道）。坂や折れのある継ぎ目は切って面ですりつける（区画線が路面に潜らない）
            bool legacy = n == 2 && (node.crosswalk || (SameJoint(net, g) && Aligned(net, g)));
            if (!legacy)
            {
                g.cut = true;
                float W = 0f; foreach (var a in g.approaches) W = Mathf.Max(W, a.half * 2f);
                var need = new float[n];
                var lens = new bool[n];   // 次の枝と、同じ 2 つの交差点を結んで最後まで重なったまま
                var sameEnds = new bool[n];   // 次の枝と、同じ 2 つの交差点を結ぶ
                for (int i = 0; i < n; i++) need[i] = W;
                // 鋭角: W の所でもまだ縁どうしが重なる組は、縁が交わる所より先まで切る
                // （間の島の先端が細いくさびになる角は、切り口はそのままで、島を鼻先まで下げる。NoseBeyondCut）
                for (int i = 0; i < n && n > 1; i++)
                {
                    int j = (i + 1) % n;
                    var A = g.approaches[i]; var B = g.approaches[j];
                    Vector2 P0 = XZ(C + A.right * (A.lat - A.half)), u = XZ(A.dir);
                    Vector2 Q0 = XZ(C + B.right * (B.lat + B.half)), v = XZ(B.dir);
                    float cr = u.x * v.y - u.y * v.x;
                    if (Mathf.Abs(cr) < 1e-3f) continue;
                    Vector2 w = Q0 - P0;
                    float t = (w.x * v.y - w.y * v.x) / cr, s = (w.x * u.y - w.y * u.x) / cr;
                    float lead = Mathf.Max(margin, NoseLead(Vector2.Angle(u, v) * Mathf.Deg2Rad));
                    bool real = false;   // 実際の縁が交わる所が見つかった
                    // 曲がった枝: 縁を直線とみなした交点と、実際の縁どうしが交わる所は違う（カーブの内側へ出る枝。切り口の先で 2 本の車道が重なり、
                    // 坂では高さの違う路面が段になる）。実際の縁が交わる所を探して、そこより先まで切る。まっすぐな枝は直線の交点と同じ所なので変わらない
                    Approach ea = EdgeMember(net, A, C, true), eb = EdgeMember(net, B, C, false);
                    float maxA = cap[i] + margin, maxB = cap[j] + margin;
                    for (int st = 0; st < 2; st++)
                    {
                        float da = Mathf.Clamp(st == 0 ? t : W, 0f, maxA), db = Mathf.Clamp(st == 0 ? s : W, 0f, maxB);
                        if (!EdgeCrossing(container, ea, eb, maxA, maxB, ref da, ref db, out float ph)) continue;
                        float ld = Mathf.Max(margin, NoseLead(ph));
                        need[i] = Mathf.Max(need[i], da + ld); need[j] = Mathf.Max(need[j], db + ld);
                        real = true;
                    }
                    // 実際の縁の交わる所が見つからないときだけ、縁を直線とみなした交点で決める。曲がって離れていく枝（道なりに分かれる道）は、
                    // 直線とみなすとほぼ平行で、交点が実際よりずっと先になる（切り口が区間の上限まで飛び、交差点の面が何十 m にもなる）
                    if (!real && t > 0f && s > 0f)
                    {
                        // 接線どうしの交点へ寄せる探し方は、ほぼ平行な縁では範囲の端へ飛んで見つけられない。縁を 1m ごとの折れ線にして交わる所を探す
                        if (EdgeScan(container, ea, eb, maxA, maxB, out float sa, out float sb2, out float sph, out bool near))
                        {
                            float ld = Mathf.Max(margin, NoseLead(sph));
                            need[i] = Mathf.Max(need[i], sa + ld); need[j] = Mathf.Max(need[j], sb2 + ld);
                            // 重なったまま切り口まで来る 2 本: 間に島は無い（角の曲線も角の歩道も作らない）。同じ 2 つの交差点を結ぶ 2 本（最後まで離れない）なら、
                            // 2 本は 1 つの舗装で、両方の交差点の面は外側の縁の切り口の角どうしを結ぶ線で出会う（内側の切り口の角は外形に入れない）
                            if (near && A.members == null && B.members == null)
                            {
                                A.lapNext = true;   // 切り口が決まってから確かめる（下）
                                sameEnds[i] = FindArm(net, A.arm.spline, !A.arm.end, out var fa) != null && FindArm(net, B.arm.spline, !B.arm.end, out var fb) != null && fa == fb;
                            }
                        }
                        else { need[i] = Mathf.Max(need[i], t + lead); need[j] = Mathf.Max(need[j], s + lead); }
                    }
                }
                for (int i = 0; i < n; i++)
                {
                    var A = g.approaches[i];
                    A.trim = A.markTrim = Mathf.Min(need[i], cap[i] + margin);
                    if (A.members == null) { var spline = container.Splines[A.arm.spline]; SetEnd(A, spline, spline.GetLength(), A.trim); continue; }
                    Vector3 ep = Vector3.zero; float ey = 0f;
                    foreach (var M in A.members)
                    {
                        M.markTrim = A.markTrim; M.trim = A.trim; M.through = A.through;
                        var spline = container.Splines[M.arm.spline];
                        SetEnd(M, spline, spline.GetLength(), M.trim);
                        ep += M.endPos; ey += M.endY;
                    }
                    A.endPos = ep * 0.5f; A.endY = ey * 0.5f; A.endPos.y = A.endY;
                    A.endRight = A.right;
                }
                // 重なったまま切り口まで来たか: どちらの切り口の角も、相手の車道（縁を切り口の角からまっすぐ延ばした線の内側）の中にある。
                // 片方の切り口が交わる所より先へ出ていれば（となりの交差点が近くて短い区間と、道幅で切った長い枝の角）、間に島があるので角を作る
                for (int i = 0; i < n; i++)
                {
                    var A = g.approaches[i];
                    if (!A.lapNext) continue;
                    var B = g.approaches[(i + 1) % n];
                    Vector2 oa = XZ(Vector3.Cross(A.endRight, Vector3.up)), ob = XZ(Vector3.Cross(B.endRight, Vector3.up));
                    Vector2 w = XZ(B.endPos + B.endRight * B.half) - XZ(A.endPos - A.endRight * A.half);   // A の左の切り口の角 → B の右の切り口の角
                    bool inA = oa.x * w.y - oa.y * w.x < 0f;   // B の角が A の左の縁の右（A の車道の中）
                    bool inB = ob.x * w.y - ob.y * w.x < 0f;   // A の角が B の右の縁の左（B の車道の中）
                    if (!(inA && inB)) A.lapNext = false;
                }
                for (int i = 0; i < n; i++) lens[i] = g.approaches[i].lapNext && sameEnds[i] && !lens[(i + n - 1) % n];
                // マテリアルはいちばん広い枝の区間から（土の脇道があっても交差点はアスファルト）
                Approach widest = g.approaches[0]; foreach (var a in g.approaches) if (a.half > widest.half) widest = a;
                var face = new Patch { fan = true, center = C, materialSpline = (widest.members != null ? widest.members[0] : widest).arm.spline };
                var firstCut = new int[n]; var lastCut = new int[n];   // 枝ごとの、外形の中の切り口の最初と最後の点
                var gores = new List<Patch>();                          // 切り口より先の鼻先の手前を舗装する面（NoseBeyondCut）
                for (int i = 0; i < n; i++)
                {
                    var A = g.approaches[i];
                    var B = g.approaches[(i + 1) % n];
                    // 切り口（上下線の対は 2 本それぞれ。間は分離帯の切れ目の舗装とつながる）
                    var cuts = CutMembers(A);
                    firstCut[i] = face.polygon.Count;
                    for (int k = 0; k < cuts.Count; k++)
                    {
                        var Mm = cuts[k];
                        if (!lens[(i + n - 1) % n]) { face.polygon.Add(Mm.endPos + Mm.endRight * Mm.half); face.cutEdge.Add(true); }
                        if (!lens[i]) { face.polygon.Add(Mm.endPos - Mm.endRight * Mm.half); face.cutEdge.Add(k + 1 < cuts.Count); }
                    }
                    lastCut[i] = face.polygon.Count - 1;
                    if (A.lapNext) { A.cornerToNext = new List<Vector3>(); A.cornerDistA = A.trim; A.cornerDistB = B.trim; continue; }
                    // 角の曲線（両端は切り口の角なので除いた中の点）
                    var la = cuts[cuts.Count - 1]; var rb = CutMembers(B)[0];
                    Vector3 p0 = la.endPos - la.endRight * la.half, p3 = rb.endPos + rb.endRight * rb.half;
                    Vector3 outA = Vector3.Cross(la.endRight, Vector3.up), outB = Vector3.Cross(rb.endRight, Vector3.up);
                    bool island = KaidoRoadside.IslandAt(net, g, la, rb);   // 間に角の歩道（島）がある角だけ、先端を鼻先で閉じる
                    // 区間の真ん中で向こうの交差点の面と出会う枝（短い区間）との角で、2 本の縁の交点 X がその枝の切り口より先（向こうの交差点の側）にあるときは、
                    // 切り口の角どうしを曲線でつながず X で折る。短い区間の縁は角で終わらず向こうの面まで続く道の縁なので、面は縁の線に沿って向こうの側へ張り出し、
                    // 向こうの面と縁の線で接する。X が向こうの交差点の中心より先・相手の枝の切り口より先なら、切り口の角どうしをまっすぐ結ぶ（切り口より先が切り詰めの余裕 trimMargin 以内なら、ふつうの角と同じ曲線のまま）。
                    // 曲線でつなぐと、2 つの交差点の角が同じ切り口の角から両側へふくらみ、間に細いくさびの島や舗装の抜けができる（OSM の上下線が別々の交差点に入る所）
                    bool shA = farNode[i] && need[i] > cap[i] + margin, shB = farNode[(i + 1) % n] && need[(i + 1) % n] > cap[(i + 1) % n] + margin;
                    CornerFillet(p0, outA, p3, outB, 0f, false, out Vector2 sx, out float sta, out float stb, out float sphi, out _);
                    if (sphi > 0.05f && ((shA && sta < -margin) || (shB && stb < -margin)) && !(A.through && B.through))
                    {
                        float lenA = container.Splines[la.arm.spline].GetLength(), lenB = container.Splines[rb.arm.spline].GetLength();
                        bool okA = sta <= la.trim && sta >= (shA ? -(lenA - la.trim) : 0.05f), okB = stb <= rb.trim && stb >= (shB ? -(lenB - rb.trim) : 0.05f);
                        A.cornerToNext = okA && okB ? new List<Vector3> { new Vector3(sx.x, C.y, sx.y) } : new List<Vector3> { (p0 + p3) * 0.5f };
                    }
                    else
                        A.cornerToNext = CornerCurve(p0, outA, la.endY, p3, outB, rb.endY, C.y, r, A.through && B.through, island);   // 道なりの対が隣り合う角（間に脇道が無い側）は、枝の数によらず同じ   // 枝 2 本の道なりの継ぎ目は滑らかに（円で描いた輪の継ぎ目が尖らない）
                    A.cornerDistA = A.trim; A.cornerDistB = B.trim;
                    CornerHeights(A.cornerToNext, p0, la, p3, rb);
                    foreach (var p in A.cornerToNext) { face.polygon.Add(p); face.cutEdge.Add(false); }
                    if (island && !(A.through && B.through)) NoseBeyondCut(container, A, la, rb, p0, outA, p3, outB, r, face.materialSpline, gores);
                }
                MouthPatches(net, g, face, firstCut, lastCut);
                CleanOutline(face);
                face.center = FanCenter(face.polygon, C);
                g.patches.Add(face);
                g.patches.AddRange(gores);
                MedianOpenings(g, net, container, C);
                Expand(g, members);
                return g;
            }

            for (int i = 0; i < n; i++)
            {
                var A = g.approaches[i];
                A.markTrim = Mathf.Min(trimCand[i], cap[i] + margin);
                if (n == 2 && A.through) A.markTrim = 0f; // 2 本の継ぎ目は線も切らない
                A.trim = A.through ? 0f : A.markTrim;
                if (A.members == null) { var spline = container.Splines[A.arm.spline]; SetEnd(A, spline, spline.GetLength(), A.trim); continue; }
                // 広い枝: 2 本とも同じ距離で切り、切り口は 2 本の中点
                Vector3 ep = Vector3.zero; float ey = 0f;
                foreach (var M in A.members)
                {
                    M.markTrim = A.markTrim; M.trim = A.trim; M.through = A.through;
                    var spline = container.Splines[M.arm.spline];
                    SetEnd(M, spline, spline.GetLength(), M.trim);
                    ep += M.endPos; ey += M.endY;
                }
                A.endPos = ep * 0.5f; A.endY = ey * 0.5f; A.endPos.y = A.endY;
                A.endRight = A.right;
            }

            if (!g.throughMode)
            {
                // 扇形モード: 全枝の切り口と隅切りで 1 つの星形ポリゴン
                var patch = new Patch { fan = true, center = C };
                for (int i = 0; i < n; i++)
                {
                    var A = g.approaches[i];
                    var B = g.approaches[(i + 1) % n];
                    if (A.members != null)
                    {
                        // 上下線の対: 1 本の広い切り口ではなく、2 本それぞれの実際の切り口を右から順に（間は分離帯の切れ目の舗装とつながる）
                        var ms = new List<Approach>(A.members);
                        ms.Sort((p, q) => Vector3.Dot(q.endPos - A.endPos, A.right).CompareTo(Vector3.Dot(p.endPos - A.endPos, A.right)));
                        for (int k = 0; k < ms.Count; k++)
                        {
                            var Mm = ms[k];
                            patch.polygon.Add(Mm.endPos + Mm.endRight * Mm.half); patch.cutEdge.Add(true);
                            patch.polygon.Add(Mm.endPos - Mm.endRight * Mm.half); patch.cutEdge.Add(k + 1 < ms.Count);
                        }
                    }
                    else
                    {
                        patch.polygon.Add(A.endPos + A.endRight * A.half); patch.cutEdge.Add(true);
                        patch.polygon.Add(A.endPos - A.endRight * A.half); patch.cutEdge.Add(false);
                    }
                    int m = A.cornerToNext.Count;
                    for (int k = 0; k < m; k++)
                    {
                        var p = A.cornerToNext[k];
                        p.y = Mathf.Lerp(A.endY, B.endY, (k + 1f) / (m + 1f));
                        patch.polygon.Add(p); patch.cutEdge.Add(false);
                    }
                }
                g.patches.Add(patch);
                MedianOpenings(g, net, container, C);
                Expand(g, members);
                return g;
            }

            // 道なりモード: 本線の両側それぞれに、脇道をまとめた継ぎ足しパッチ
            BuildSidePatch(g, container, ta, tb, C);
            BuildSidePatch(g, container, tb, ta, C);
            MedianOpenings(g, net, container, C);
            Expand(g, members);
            return g;
        }

        /// <summary>
        /// 面の外形から、同じ線の上を行って戻る点（とげの先）と重なった点を取り除く（上から見て）。上下線の対の 2 本の切り口が重なる所・
        /// 切り口の角と角の曲線の端が同じ点になる所などで、外形がその場で折り返すと、面の網に細長い三角形ができる。
        /// 取り除いた点の前後の辺は 1 本にまとめ、どちらかが切り口なら切り口（側面を張らない）。
        /// </summary>
        static void CleanOutline(Patch face)
        {
            var pl = face.polygon; var ce = face.cutEdge;
            const float Sin = 0.0087f;   // 0.5°
            for (bool changed = true; changed && pl.Count > 3;)
            {
                changed = false;
                for (int i = 0; i < pl.Count && pl.Count > 3; i++)
                {
                    int h = (i + pl.Count - 1) % pl.Count, j = (i + 1) % pl.Count;
                    Vector2 d0 = XZ(pl[i] - pl[h]), d1 = XZ(pl[j] - pl[i]);
                    float l0 = d0.magnitude, l1 = d1.magnitude;
                    bool dup = false;   // 重なった点は AddRingFace がまとめる（切り口の角の高さを残す）
                    bool back = l0 >= 1e-3f && l1 >= 1e-3f && Vector2.Dot(d0, d1) < 0f && Mathf.Abs(d0.x * d1.y - d0.y * d1.x) < Sin * l0 * l1;
                    if (!dup && !back) continue;
                    ce[h] = dup ? ce[i] : (ce[h] || ce[i]);
                    pl.RemoveAt(i); ce.RemoveAt(i);
                    changed = true; i--;
                }
            }
        }

        /// <summary>
        /// 面を扇（中心から外周へ縮めた輪の格子）で張るときの要。外形の全部の辺を内側から見通せる点でないと、輪が折れて面が外形の外へはみ出す
        /// （曲がった道から分かれる角で、切り口の脇の縁が交差点の点からは裏側に見える）。交差点の点 c から全部の辺が見えればそのまま c。
        /// 見えない辺があれば、全部の辺が見える範囲（外形の核）の重心。核が無い外形は c のまま。
        /// </summary>
        static Vector3 FanCenter(List<Vector3> poly, Vector3 c)
        {
            int n = poly.Count;
            if (n < 3) return c;
            float area = 0f, minX = float.MaxValue, maxX = float.MinValue, minZ = float.MaxValue, maxZ = float.MinValue;
            for (int i = 0; i < n; i++)
            {
                Vector3 p = poly[i], q = poly[(i + 1) % n];
                area += p.x * q.z - q.x * p.z;
                minX = Mathf.Min(minX, p.x); maxX = Mathf.Max(maxX, p.x); minZ = Mathf.Min(minZ, p.z); maxZ = Mathf.Max(maxZ, p.z);
            }
            if (Mathf.Abs(area) < 1e-4f) return c;
            float sg = area > 0f ? 1f : -1f;
            const float Margin = 0.05f;   // 辺の線からこれだけ内側にいれば見えている
            // 辺 i の内側への距離
            float Side(int i, Vector2 p)
            {
                Vector2 a = XZ(poly[i]), e = XZ(poly[(i + 1) % n]) - a;
                float l = e.magnitude;
                return l < 1e-4f ? float.MaxValue : sg * (e.x * (p.y - a.y) - e.y * (p.x - a.x)) / l;
            }
            bool seen = true;
            for (int i = 0; i < n && seen; i++) seen = Side(i, XZ(c)) >= Margin;
            if (seen) return c;
            var K = new List<Vector2> { new Vector2(minX, minZ), new Vector2(maxX, minZ), new Vector2(maxX, maxZ), new Vector2(minX, maxZ) };
            var next = new List<Vector2>();
            for (int i = 0; i < n && K.Count >= 3; i++)
            {
                if ((XZ(poly[(i + 1) % n]) - XZ(poly[i])).sqrMagnitude < 1e-8f) continue;
                next.Clear();
                for (int k = 0; k < K.Count; k++)
                {
                    Vector2 p = K[k], q = K[(k + 1) % K.Count];
                    float dp = Side(i, p) - Margin, dq = Side(i, q) - Margin;
                    if (dp >= 0f) next.Add(p);
                    if ((dp >= 0f) != (dq >= 0f)) next.Add(Vector2.Lerp(p, q, dp / (dp - dq)));
                }
                K.Clear(); K.AddRange(next);
            }
            if (K.Count < 3) return c;
            // 核の重心（面積の重み）
            float ka = 0f; Vector2 kc = Vector2.zero;
            for (int k = 0; k < K.Count; k++)
            {
                Vector2 p = K[k], q = K[(k + 1) % K.Count];
                float w = p.x * q.y - q.x * p.y;
                ka += w; kc += (p + q) * w;
            }
            if (Mathf.Abs(ka) < 1e-6f) return c;
            kc /= 3f * ka;
            return new Vector3(kc.x, c.y, kc.y);
        }

        /// <summary>切り口を持つ枝（上下線の対なら 2 本を、交差点から外を見て右から順に。それ以外は自分 1 本）。</summary>
        static List<Approach> CutMembers(Approach A)
        {
            if (A.members == null) return new List<Approach> { A };
            var ms = new List<Approach>(A.members);
            ms.Sort((p, q) => Vector3.Dot(q.endPos - A.endPos, A.right).CompareTo(Vector3.Dot(p.endPos - A.endPos, A.right)));
            return ms;
        }

        /// <summary>
        /// 隣り合う枝の角の曲線。p0（A の左縁の切り口）から交差点へ向かう向き（-outA）で出て、p3（B の右縁の切り口）へ B の外向き（outB）で入る 3 次曲線。
        /// 直進側（向かい合う縁）ならほぼまっすぐ、直角の角なら隅切りの弧に近い形になる。返すのは両端を除いた中の点。
        /// 高さは両端の高さと交差点の中心の高さを 2 次でつなぐ（直進側で中心の脇を通る所は中心の高さに近づく）。
        /// </summary>
        /// <summary>
        /// 切り口から切り口へつなぐ 3 次曲線の、接線の長さ（両端の間の距離に掛ける）。交差点の面の縁（CornerCurve）と、その上に引く線（KaidoGenerator.Connector）で同じ値を使う。
        /// 違う値にすると、カーブの途中の継ぎ目で線が面の縁から外れて浮く。枝 2 本の道なりの継ぎ目は円弧に近い長さ。
        /// </summary>
        public static float CurveHandle(bool seam) => seam ? 0.34f : 0.45f;

        static List<Vector3> CornerCurve(Vector3 p0, Vector3 outA, float y0, Vector3 p3, Vector3 outB, float y3, float yC, float radius, bool smooth = false, bool island = false)
        {
            // 2 本の縁を切り口から交差点の側へ延ばした直線が交わるなら、その角 X に半径 radius の隅切りの弧（切り口から弧までは縁の直線のまま）。
            // 曲線で中心の方へ回り込むと、中心からずれた枝（上下線の対など）の車道を削ってしまう
            Vector2 ua = XZ(outA).normalized, ub = XZ(outB).normalized;
            if (!smooth)   // 枝 2 本の道なりの継ぎ目（smooth）は隅切りを作らず、下の滑らかな曲線でつなぐ
            {
                if (CornerFillet(p0, outA, p3, outB, radius, island, out Vector2 X, out float ta, out float tb, out float phi, out float fa))
                {
                    var res2 = new List<(Vector2 p, float s)>();
                    float rr = fa * Mathf.Tan(phi * 0.5f);
                    if (rr > 0.05f)
                    {
                        Vector2 T1 = X + ua * fa, T2 = X + ub * fa;
                        Vector2 O = X + (ua + ub).normalized * (rr / Mathf.Sin(phi * 0.5f));
                        Vector2 e1 = T1 - O, e2 = T2 - O;
                        float ang = Vector2.SignedAngle(e1, e2);
                        int steps = Mathf.Max(3, Mathf.CeilToInt(Mathf.Abs(ang) / 12f));
                        for (int q = 0; q <= steps; q++) res2.Add((O + Rotate(e1, ang * q / steps), 0f));
                    }
                    else res2.Add((X, 0f));
                    // 高さ: 切り口から測った道のりで両端の高さと中心の高さを 2 次でつなぐ
                    float total = 0f; Vector2 prev = XZ(p0);
                    var acc = new List<float>();
                    foreach (var q in res2) { total += Vector2.Distance(prev, q.p); acc.Add(total); prev = q.p; }
                    total += Vector2.Distance(prev, XZ(p3));
                    var outPts = new List<Vector3>();
                    for (int q = 0; q < res2.Count; q++)
                    {
                        float t = total > 1e-4f ? acc[q] / total : 0.5f, mt = 1f - t;
                        outPts.Add(new Vector3(res2[q].p.x, mt * mt * y0 + 2f * mt * t * yC + t * t * y3, res2[q].p.y));
                    }
                    return outPts;
                }
            }
            const int Steps = 8;
            var res = new List<Vector3>();
            Vector2 a = XZ(p0), d = XZ(p3);
            float k = Vector2.Distance(a, d) * CurveHandle(smooth);
            Vector2 b = a - XZ(outA).normalized * k, c = d - XZ(outB).normalized * k;
            for (int i = 1; i < Steps; i++)
            {
                float t = (float)i / Steps, mt = 1f - t;
                Vector2 q = mt * mt * mt * a + 3f * mt * mt * t * b + 3f * mt * t * t * c + t * t * t * d;
                float y = mt * mt * y0 + 2f * mt * t * yC + t * t * y3;
                res.Add(new Vector3(q.x, y, q.y));
            }
            return res;
        }

        /// <summary>
        /// 角の隅切りの弧の形: 2 本の縁（p0 から -outA、p3 から -outB へ延ばした直線）の交点 X、切り口から X までの長さ ta / tb、開き phi、
        /// 弧の接点の X からの長さ fa（間に島がある角 island は、半径を NoseFloor より小さくしない。切り口より先へは出ない）。
        /// 縁が切り口より交差点の側で交わらなければ false（X・ta・tb・phi は縁が平行でなければ入る。ta / tb が負なら X は切り口より先）。
        /// </summary>
        static bool CornerFillet(Vector3 p0, Vector3 outA, Vector3 p3, Vector3 outB, float radius, bool island, out Vector2 X, out float ta, out float tb, out float phi, out float fa)
        {
            Vector2 ua = XZ(outA).normalized, ub = XZ(outB).normalized;
            float cr = ua.x * ub.y - ua.y * ub.x;
            X = default; ta = tb = phi = fa = 0f;
            if (Mathf.Abs(cr) <= 0.05f) return false;
            // p0 - ua*ta = p3 - ub*tb
            Vector2 w = XZ(p3) - XZ(p0);
            ta = (w.x * ub.y - w.y * ub.x) / -cr; tb = (w.x * ua.y - w.y * ua.x) / -cr;
            X = XZ(p0) - ua * ta;
            phi = Vector2.Angle(ua, ub) * Mathf.Deg2Rad;
            if (ta <= 0.05f || tb <= 0.05f) return false;
            fa = phi > 0.05f ? Mathf.Min(Mathf.Max(radius, island ? NoseFloor(phi) : 0f) / Mathf.Tan(phi * 0.5f), ta, tb) : 0f;
            return true;
        }

        /// <summary>
        /// 角の曲線の弧が半径の下限 NoseFloor に届かない角（切り口が縁の交点のすぐ先にある細い鋭角）: 間の島の先端を切り口より先へ下げ、
        /// 2 本の縁に接する半径 NoseFloor 以上の弧（鼻先）で閉じる。接点は X から max(ta, tb, NoseLead) の所（どちらの切り口よりも先）。
        /// A.cornerToNext を鼻先の弧（接点を含む）に、cornerDistA / B を接点の距離に置き換え（角の歩道はこの弧に沿う）、
        /// 面の角から鼻先までの 2 本の縁の間（車道どうしの隙間）を舗装する面を gores に足す。
        /// </summary>
        static void NoseBeyondCut(SplineContainer container, Approach A, Approach la, Approach rb, Vector3 p0, Vector3 outA, Vector3 p3, Vector3 outB, float radius, int matSpline, List<Patch> gores)
        {
            bool fil = CornerFillet(p0, outA, p3, outB, radius, true, out Vector2 X, out float ta, out float tb, out float phi, out float fa);
            if (phi <= 0.05f || la.trim - ta <= 0f || rb.trim - tb <= 0f) return;   // 縁が交差点の中心より先で交わる角だけ
            float floor = NoseFloor(phi);
            if (floor <= 0f || (fil && fa * Mathf.Tan(phi * 0.5f) >= floor - 1e-3f)) return;
            float fN = Mathf.Max(Mathf.Max(ta, tb), NoseLead(phi));
            float dA = la.trim + (fN - ta), dB = rb.trim + (fN - tb);
            // 接点は実際の縁の上で決める。縁を切り口の向きの直線とみなした接点は、曲がった枝では実際の縁から離れる（弧の端が縁に載らず、角の歩道がかぎ形に折れる）。
            // 今の接点の所の接線どうしで X・開き・接点までの長さを求め直し、接点をそこへ寄せるのを繰り返すと、2 本の実際の縁に接する弧になる
            // （まっすぐな枝は 1 回目で動かない）。接点はどちらの切り口よりも先、半径は NoseFloor 以上のまま
            float lenA = container.Splines[la.arm.spline].GetLength(), lenB = container.Splines[rb.arm.spline].GetLength();
            Vector3 E1, E2; Vector2 ua, ub; float a, b, ea, eb;
            for (int it = 0; ; it++)
            {
                EdgeAt(container, la, true, dA, out E1, out ua, out ea);
                EdgeAt(container, rb, false, dB, out E2, out ub, out eb);
                float cr = ua.x * ub.y - ua.y * ub.x;
                if (Mathf.Abs(cr) <= 0.05f) return;   // 接点の所で縁が平行: 鼻先の弧は作れない（面の角の曲線のまま）
                Vector2 w = XZ(E2) - XZ(E1);
                a = (w.x * ub.y - w.y * ub.x) / -cr; b = (w.x * ua.y - w.y * ua.x) / -cr;   // X = E1 - ua*a = E2 - ub*b
                X = XZ(E1) - ua * a;
                phi = Vector2.Angle(ua, ub) * Mathf.Deg2Rad;
                if (phi <= 0.05f) return;
                ea = Mathf.Max(ea, 0.25f); eb = Mathf.Max(eb, 0.25f);
                // 切り口は、今の接線の上では X から a - (dA - trim) * ea の所
                float f = Mathf.Max(Mathf.Max(a - (dA - la.trim) * ea, b - (dB - rb.trim) * eb), floor / Mathf.Tan(phi * 0.5f));
                if (it >= 16 || (Mathf.Abs(f - a) < 1e-3f && Mathf.Abs(f - b) < 1e-3f)) break;
                float nA = Mathf.Clamp(dA + (f - a) / ea, la.trim, lenA), nB = Mathf.Clamp(dB + (f - b) / eb, rb.trim, lenB);
                if (Mathf.Abs(nA - dA) < 1e-4f && Mathf.Abs(nB - dB) < 1e-4f) break;   // 区間の端で止まった
                dA = nA; dB = nB;
            }
            if (a <= 0.02f || b <= 0.02f) return;   // 接点が縁の交点より手前（縁が開いていない）
            float half = phi * 0.5f;
            Vector2 O = X + (ua + ub).normalized * ((a + b) * 0.5f / Mathf.Cos(half));
            Vector3 Edge(Approach M, bool left, float d) { EdgeAt(container, M, left, d, out Vector3 q, out _, out _); return q; }
            Vector2 e1 = XZ(E1) - O, e2 = XZ(E2) - O;
            float ang = Vector2.SignedAngle(e1, e2), r1 = e1.magnitude, r2 = e2.magnitude;
            if (r1 < 1e-3f || r2 < 1e-3f) return;
            int steps = Mathf.Max(3, Mathf.CeilToInt(Mathf.Abs(ang) / 12f));
            var arc = new List<Vector3>();
            // 高さは 2 本の縁の、その点を縁に直角に写した所の高さを、縁からの距離の逆の比で混ぜる（縁の近くは車道と同じ高さ）
            Vector2 na = new Vector2(-ua.y, ua.x), nb = new Vector2(-ub.y, ub.x);
            for (int q = 0; q <= steps; q++)
            {
                // 両端は実際の縁の点そのもの（繰り返しが収まり切らなくても縁から離れない）
                Vector2 p = O + Rotate(e1 / r1, ang * q / steps) * Mathf.Lerp(r1, r2, (float)q / steps), v = p - X;
                float sa = Mathf.Abs(Vector2.Dot(v, na)), sb = Mathf.Abs(Vector2.Dot(v, nb));
                float ha = Edge(la, true, dA + (Vector2.Dot(v, ua) - a) / ea).y, hb = Edge(rb, false, dB + (Vector2.Dot(v, ub) - b) / eb).y;
                arc.Add(new Vector3(p.x, sa + sb > 1e-4f ? Mathf.Lerp(ha, hb, sa / (sa + sb)) : ha, p.y));
            }
            arc[0] = E1; arc[steps] = E2;   // 両端は車道の縁の上
            // 隙間の面: p0 →（A の縁）→ 鼻先の弧 →（B の縁）→ p3 → 面の角の曲線を戻って p0。縁と面との境は側面なし、鼻先の弧の下だけ側面。
            // 縁が切り口より先で交わる（切り口が区間の長さで止まった）ときは、X → 鼻先の弧 → X（X より手前は 2 本の車道が重なって覆っている）。
            // 縁に沿う辺は実際の縁の点を通す（曲がった枝で弦にすると、車道の縁との間に細い隙間・重なりができる）
            var pts = new List<Vector3>(); var cut = new List<bool>();
            void Put(Vector3 p, bool c)
            {
                if (pts.Count > 0 && (XZ(p) - XZ(pts[pts.Count - 1])).sqrMagnitude < 4e-4f) { cut[cut.Count - 1] = c; return; }
                pts.Add(p); cut.Add(c);
            }
            void Along(Approach M, bool left, float d0, float d1, Vector3 from, Vector3 to)
            {
                int n = Mathf.CeilToInt(Mathf.Abs(d1 - d0));
                Vector2 f2 = XZ(from), ch = XZ(to) - f2; float cl = ch.magnitude;
                for (int k = 1; k < n; k++)
                {
                    Vector3 q = Edge(M, left, Mathf.Lerp(d0, d1, (float)k / n));
                    Vector2 qv = XZ(q) - f2;
                    if (cl > 1e-4f && Mathf.Abs(qv.x * ch.y - qv.y * ch.x) / cl < 0.005f) continue;   // 弦の上（まっすぐな縁）
                    Put(q, true);
                }
            }
            float xA = dA - a / ea, xB = dB - b / eb;   // 縁が交わる所の距離
            if (!fil) EdgeCrossing(container, la, rb, lenA, lenB, ref xA, ref xB, out _);
            Vector3 X3 = !fil ? (Edge(la, true, xA) + Edge(rb, false, xB)) * 0.5f : default;
            // 縁に沿う 2 本の辺は、帯ができてから実際の縁の折れ線に載せ直す（SnapEdgeRuns）。ここで置く点は帯の無いときの仮の点
            float Along0(Approach M, float dd) => M.arm.end ? container.Splines[M.arm.spline].GetLength() - dd : dd;   // 交差点からの距離 → 区間の始点からの距離
            var runs = new List<EdgeRun>();
            Put(fil ? p0 : X3, true);
            int ra0 = pts.Count - 1;
            Along(la, true, fil ? la.trim : xA, dA, fil ? p0 : X3, E1);
            int ra1 = -1, rb0 = -1;
            for (int q = 0; q < arc.Count; q++) { Put(arc[q], q == arc.Count - 1); if (q == 0) ra1 = pts.Count - 1; }
            rb0 = pts.Count - 1;
            Along(rb, false, dB, fil ? rb.trim : xB, E2, fil ? p3 : X3);
            int rb1 = -1;
            if (fil)
            {
                Put(p3, true);
                rb1 = pts.Count - 1;
                for (int k = A.cornerToNext.Count - 1; k >= 0; k--) Put(A.cornerToNext[k], true);
            }
            if (pts.Count > 1 && (XZ(pts[0]) - XZ(pts[pts.Count - 1])).sqrMagnitude < 4e-4f && pts.Count - 1 != rb1 && pts.Count - 1 != rb0) { pts.RemoveAt(pts.Count - 1); cut.RemoveAt(cut.Count - 1); }
            if (!fil) rb1 = pts.Count;   // 終わりは外形の最初の点（X）
            if (ra1 > ra0) runs.Add(new EdgeRun { spline = la.arm.spline, side = la.arm.end ? 1 : -1, i0 = ra0, i1 = ra1, d0 = Along0(la, fil ? la.trim : xA), d1 = Along0(la, dA), sync = arc, syncAt = 0 });
            if (rb1 > rb0 && rb0 >= ra1) runs.Add(new EdgeRun { spline = rb.arm.spline, side = rb.arm.end ? -1 : 1, i0 = rb0, i1 = rb1, d0 = Along0(rb, dB), d1 = Along0(rb, fil ? rb.trim : xB), sync = arc, syncAt = arc.Count - 1, syncStart = true });
            if (pts.Count >= 3) gores.Add(new Patch { polygon = pts, cutEdge = cut, materialSpline = matSpline, runs = runs });
            A.cornerToNext = arc; A.cornerDistA = dA; A.cornerDistB = dB;
        }

        /// <summary>
        /// 枝 M の、交差点から d の所の車道の縁（left: 枝の向き＝交差点から外へ、に対して左）。p: 縁の点（車道の帯の縁と同じ所・高さ）、
        /// dir: 縁が交差点から離れる向き（水平）、speed: 中心線を 1m 進む間に縁が進む長さ（カーブの内側の縁は 1 より小さい）。
        /// </summary>
        static void EdgeAt(SplineContainer container, Approach M, bool left, float d, out Vector3 p, out Vector2 dir, out float speed)
        {
            var sp = container.Splines[M.arm.spline]; float len = sp.GetLength();
            Vector3 At(float dd, out Vector3 f)
            {
                float tt = sp.ConvertIndexUnit(Mathf.Clamp(M.arm.end ? len - dd : dd, 0f, len), PathIndexUnit.Distance, PathIndexUnit.Normalized);
                sp.Evaluate(tt, out float3 pos, out float3 tan, out _);
                f = ((Vector3)tan).normalized; if (M.arm.end) f = -f;
                Vector3 rt = Vector3.Cross(Vector3.up, f).normalized;   // 車道の帯と同じ水平の断面（KaidoMeshBuilder.Evaluate。スプラインの up は使わない）
                if (rt.sqrMagnitude < 1e-6f) rt = Vector3.right;
                return (Vector3)pos + (left ? -rt : rt) * M.half;
            }
            d = Mathf.Clamp(d, 0f, len);
            p = At(d, out Vector3 fw);
            float d0 = Mathf.Max(0f, d - 0.25f), d1 = Mathf.Min(len, d + 0.25f);
            Vector2 e = d1 - d0 > 1e-3f ? XZ(At(d1, out _)) - XZ(At(d0, out _)) : Vector2.zero;
            if (e.sqrMagnitude > 1e-8f) { dir = e.normalized; speed = e.magnitude / (d1 - d0); }
            else { dir = XZ(fw).normalized; speed = 1f; }
        }

        /// <summary>
        /// 枝 la の左縁と枝 rb の右縁（実際の縁）が交わる所の、交差点からの距離（dA, dB）と、そこでの縁の開き phi（ラジアン）。
        /// 渡した (dA, dB) から始めて、その所の接線どうしの交点へ寄せるのを繰り返す。[0, maxA] × [0, maxB] の中で交わらなければ false（dA, dB は不定）。
        /// </summary>
        static bool EdgeCrossing(SplineContainer container, Approach la, Approach rb, float maxA, float maxB, ref float dA, ref float dB, out float phi)
        {
            phi = 0f;
            for (int it = 0; it < 24; it++)
            {
                EdgeAt(container, la, true, dA, out Vector3 pa, out Vector2 ua, out float ea);
                EdgeAt(container, rb, false, dB, out Vector3 pb, out Vector2 ub, out float eb);
                float cr = ua.x * ub.y - ua.y * ub.x;
                if (Mathf.Abs(cr) <= 0.05f) return false;
                Vector2 w = XZ(pb) - XZ(pa);
                float a = (w.x * ub.y - w.y * ub.x) / cr, b = (w.x * ua.y - w.y * ua.x) / cr;   // pa + ua*a = pb + ub*b
                if (Mathf.Abs(a) < 1e-3f && Mathf.Abs(b) < 1e-3f) { phi = Vector2.Angle(ua, ub) * Mathf.Deg2Rad; return true; }
                float nA = Mathf.Clamp(dA + a / Mathf.Max(ea, 0.25f), 0f, maxA), nB = Mathf.Clamp(dB + b / Mathf.Max(eb, 0.25f), 0f, maxB);
                if (Mathf.Abs(nA - dA) < 1e-4f && Mathf.Abs(nB - dB) < 1e-4f) return false;   // 範囲の端で止まった
                dA = nA; dB = nB;
            }
            return false;
        }

        /// <summary>
        /// EdgeCrossing と同じ交わる所を、2 本の縁を 1m ごとの折れ線にして探す（いちばん交差点に近い所）。見つけたら EdgeCrossing で詰める。
        /// near: 範囲の中では交わらず、重なったまま範囲の端に来た（返すのは、その端と相手の縁のいちばん近い所）。
        /// </summary>
        static bool EdgeScan(SplineContainer container, Approach la, Approach rb, float maxA, float maxB, out float dA, out float dB, out float phi, out bool near)
        {
            dA = dB = phi = 0f; near = false;
            int na = Mathf.Max(1, Mathf.CeilToInt(maxA)), nb = Mathf.Max(1, Mathf.CeilToInt(maxB));
            var pa = new Vector2[na + 1]; var pb = new Vector2[nb + 1];
            for (int k = 0; k <= na; k++) { EdgeAt(container, la, true, maxA * k / na, out Vector3 q, out _, out _); pa[k] = XZ(q); }
            for (int k = 0; k <= nb; k++) { EdgeAt(container, rb, false, maxB * k / nb, out Vector3 q, out _, out _); pb[k] = XZ(q); }
            for (int i = 0; i < na; i++)
                for (int j = 0; j < nb; j++)
                {
                    Vector2 u = pa[i + 1] - pa[i], v = pb[j + 1] - pb[j], w = pb[j] - pa[i];
                    float cr = u.x * v.y - u.y * v.x;
                    if (Mathf.Abs(cr) < 1e-9f) continue;
                    float ta = (w.x * v.y - w.y * v.x) / cr, tb = (w.x * u.y - w.y * u.x) / cr;
                    if (ta < 0f || ta > 1f || tb < 0f || tb > 1f) continue;
                    dA = maxA * (i + ta) / na; dB = maxB * (j + tb) / nb;
                    float ra = dA, rb2 = dB;
                    if (EdgeCrossing(container, la, rb, maxA, maxB, ref ra, ref rb2, out phi) && Mathf.Abs(ra - dA) < 2f && Mathf.Abs(rb2 - dB) < 2f) { dA = ra; dB = rb2; return true; }
                    EdgeAt(container, la, true, dA, out _, out Vector2 da, out _);
                    EdgeAt(container, rb, false, dB, out _, out Vector2 db, out _);
                    phi = Vector2.Angle(da, db) * Mathf.Deg2Rad;
                    return true;
                }
            // 範囲の中では交わらない: 短い方の枝が、まだ相手の縁のそば（道幅より近く）で範囲の端に来たなら、交わる所はそのすぐ先。
            // その端と、相手の縁のいちばん近い所で決める（直線とみなした交点まで相手を切らない）
            float best = float.MaxValue, dA2 = 0f, dB2 = 0f;
            void Near(Vector2 end, Vector2[] line, float max, bool endIsA, float endD)
            {
                int n = line.Length - 1;
                for (int k = 0; k < n; k++)
                {
                    Vector2 e = line[k + 1] - line[k];
                    float tt = e.sqrMagnitude > 1e-10f ? Mathf.Clamp01(Vector2.Dot(end - line[k], e) / e.sqrMagnitude) : 0f;
                    float d = (line[k] + e * tt - end).magnitude, at = max * (k + tt) / n;
                    if (d >= best || at > max - 0.5f) continue;
                    best = d;
                    if (endIsA) { dA2 = endD; dB2 = at; } else { dA2 = at; dB2 = endD; }
                }
            }
            Near(pa[na], pb, maxB, true, maxA);
            Near(pb[nb], pa, maxA, false, maxB);
            if (best > Mathf.Min(la.half, rb.half) * 2f) return false;
            dA = dA2; dB = dB2; near = true;
            EdgeAt(container, la, true, dA, out _, out Vector2 ea2, out _);
            EdgeAt(container, rb, false, dB, out _, out Vector2 eb2, out _);
            phi = Vector2.Angle(ea2, eb2) * Mathf.Deg2Rad;
            return true;
        }

        /// <summary>枝 A の縁（left: 枝の向きに対して左）を持つ枝。上下線の対をまとめた枝なら、その側の 1 本。</summary>
        static Approach EdgeMember(KaidoNetwork net, Approach A, Vector3 C, bool left)
        {
            if (A.members == null) return A;
            Approach best = null; float bv = 0f;
            foreach (var M in A.members)
            {
                float v = Vector3.Dot(KnotPosition(net, M.arm.spline, M.arm.end) - C, A.right) * (left ? -1f : 1f);
                if (best == null || v > bv) { best = M; bv = v; }
            }
            return best;
        }

        /// <summary>
        /// 切り離し方式の交差点の面の中の高さ。面の外周（切り口と角の曲線）の高さだけから決める（枝のスプラインの縦断は使わない）。
        /// 外周の各辺を、点からの距離 r で 1/r³ の重みを辺に沿って足した重み（近い辺ほど強く、辺の上では辺の高さそのもの）で混ぜる。
        /// 辺の高さは両端の高さの直線（外周の輪を区切る AddRingFace と同じ）。切り口の辺だけは、帯の縦断の勾配で面の中へ延ばす
        /// （切り口で面が帯の縦断に接してなめらかにつながる）。延ばし方は枝の半幅の長さで弱め、外周の高さの範囲に収める。
        /// 枝の縦断（交差点の点に向けて盛り上がる・沈む所がある）を面の中に持ち込まず、面の高さは外周の範囲を出ない（こぶ・くぼみができない）。
        /// </summary>
        public static float FaceHeight(KaidoNetwork net, Geometry g, Vector3 p)
        {
            Patch face = null;
            foreach (var pt in g.patches) if (pt.fan) { face = pt; break; }
            if (face == null || face.polygon.Count < 3) return g.center.y;
            var poly = face.polygon; int n = poly.Count;
            float lo = float.MaxValue, hi = float.MinValue;
            foreach (var q in poly) { lo = Mathf.Min(lo, q.y); hi = Mathf.Max(hi, q.y); }
            Vector2 P = XZ(p);
            double ws = 0.0, hs = 0.0;
            for (int i = 0; i < n; i++)
            {
                Vector3 a = poly[i], b = poly[(i + 1) % n];
                Vector2 A = XZ(a), e = XZ(b) - A;
                float L = e.magnitude;
                if (L < 1e-4f) continue;
                Vector2 u = e / L;
                float t = Vector2.Dot(P - A, u), d = Mathf.Abs(u.x * (P.y - A.y) - u.y * (P.x - A.x));
                float h = Mathf.Lerp(a.y, b.y, Mathf.Clamp01(t / L));
                if (i < face.cutEdge.Count && face.cutEdge[i])
                {
                    var ap = CutOf(g, A + e * 0.5f);
                    if (ap != null)
                    {
                        Vector3 f = Vector3.Cross(ap.endRight, Vector3.up);   // 切り口から外への向き
                        float din = -Vector2.Dot(P - XZ(ap.endPos), XZ(f).normalized);   // 切り口から面の中への距離
                        h -= ap.grade * din / (1f + Mathf.Abs(din) / Mathf.Max(0.5f, ap.half));
                    }
                }
                h = Mathf.Clamp(h, lo, hi);
                // 辺に沿った ∫ ds / r³（辺の線までの距離 d、足の位置からの道のり s0〜s1）
                double dd = Mathf.Max(d, 1e-3f), s0 = -t, s1 = L - t;
                double w = (s1 / System.Math.Sqrt(s1 * s1 + dd * dd) - s0 / System.Math.Sqrt(s0 * s0 + dd * dd)) / (dd * dd);
                ws += w; hs += w * h;
            }
            return ws > 0.0 ? (float)(hs / ws) : g.center.y;
        }

        // 外周の切り口の辺の中点 m を持つ枝（その切り口の線分の上にある枝）
        static Approach CutOf(Geometry g, Vector2 m)
        {
            foreach (var a in g.approaches)
            {
                Vector2 c0 = XZ(a.endPos - a.endRight * a.half), ce = XZ(a.endPos + a.endRight * a.half) - c0;
                float tt = ce.sqrMagnitude > 1e-8f ? Mathf.Clamp01(Vector2.Dot(m - c0, ce) / ce.sqrMagnitude) : 0f;
                if ((c0 + ce * tt - m).sqrMagnitude < 4e-4f) return a;
            }
            return null;
        }

        /// <summary>
        /// 角の曲線の点の高さ: 切り口の角 p0（枝 a）から p3（枝 b）までの道のりで、両端の高さと両端の縦断の勾配を 3 次でつなぐ
        /// （角の縁石・歩道が両側の帯の縁となめらかにつながり、高さの違いを角の長さ全体で受け持つ）。
        /// </summary>
        static void CornerHeights(List<Vector3> pts, Vector3 p0, Approach a, Vector3 p3, Approach b)
        {
            if (pts.Count == 0) return;
            var acc = new float[pts.Count];
            float total = 0f; Vector2 prev = XZ(p0);
            for (int k = 0; k < pts.Count; k++) { total += Vector2.Distance(prev, XZ(pts[k])); acc[k] = total; prev = XZ(pts[k]); }
            total += Vector2.Distance(prev, XZ(p3));
            float y0 = a.endY, y1 = b.endY, m0 = -a.grade * total, m1 = b.grade * total;   // a の縁を交差点の方へ進み、b の縁を外へ出る
            for (int k = 0; k < pts.Count; k++)
            {
                float t = total > 1e-4f ? acc[k] / total : 0.5f, t2 = t * t, t3 = t2 * t;
                var q = pts[k];
                q.y = (2f * t3 - 3f * t2 + 1f) * y0 + (t3 - 2f * t2 + t) * m0 + (-2f * t3 + 3f * t2) * y1 + (t3 - t2) * m1;
                pts[k] = q;
            }
        }

        /// <summary>
        /// 切り離し方式の交差点の路面の高さ（中心からの扇の三角形で補間）。面の外なら false。区画線を面の上に乗せるのに使う。
        /// </summary>
        public static bool SurfaceHeight(Geometry g, Vector3 p, out float y)
        {
            y = 0f;
            foreach (var patch in g.patches)
            {
                if (!patch.fan) continue;
                var poly = patch.polygon; var c = patch.center;
                for (int i = 0; i < poly.Count; i++)
                {
                    Vector3 a = poly[i], b = poly[(i + 1) % poly.Count];
                    float den = (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x);
                    if (Mathf.Abs(den) < 1e-8f) continue;
                    float w0 = ((b.x - p.x) * (c.z - p.z) - (b.z - p.z) * (c.x - p.x)) / den;
                    float w1 = ((c.x - p.x) * (a.z - p.z) - (c.z - p.z) * (a.x - p.x)) / den;
                    float w2 = 1f - w0 - w1;
                    if (w0 < -1e-3f || w1 < -1e-3f || w2 < -1e-3f) continue;
                    y = w0 * a.y + w1 * b.y + w2 * c.y;
                    return true;
                }
            }
            return false;
        }

        static float SpanLength(SplineContainer container, Approach A)
        {
            if (A.members == null) return container.Splines[A.arm.spline].GetLength();
            float len = float.MaxValue;
            foreach (var M in A.members) len = Mathf.Min(len, container.Splines[M.arm.spline].GetLength());
            return len;
        }

        /// <summary>形を決め終えたら、枝の一覧を元の 1 本ずつに戻す（区画線・標識・歩道は 1 本ずつ扱う）。対の 2 本は外から見た角度順に並べる。</summary>
        static void Expand(Geometry g, List<Approach> members)
        {
            if (g.groups.Count == 0) return;
            foreach (var A in g.approaches)
            {
                if (A.members == null) continue;
                foreach (var M in A.members) { M.cornerToNext = new List<Vector3>(); }
                // 角度順で後ろの方（左側）の 1 本が、次の枝との角を受け持つ
                var a = A.members[0]; var b = A.members[1];
                bool aLeft = Vector3.Dot(a.endPos - b.endPos, A.right) < 0f;
                var left = aLeft ? a : b;
                left.cornerToNext = A.cornerToNext; left.cornerDistA = A.cornerDistA; left.cornerDistB = A.cornerDistB;
            }
            Vector3 C = g.center;
            float Key(Approach x) { Vector3 v = x.dir * 20f + (x.partner != null ? KnotOffset(x, C) : Vector3.zero); return Mathf.Atan2(v.z, v.x); }
            members.Sort((x, y) => Key(x).CompareTo(Key(y)));
            g.approaches = members;
        }

        static Vector3 KnotOffset(Approach x, Vector3 C)
        {
            Vector3 o = x.endPos - x.dir * Vector3.Dot(x.endPos - C, x.dir) - C; o.y = 0f;   // 切り口の、中心線からの横のずれ
            return o;
        }

        /// <summary>
        /// 上下線の対の間（分離帯の切れ目）の舗装と、そこを渡る横断歩道の範囲。
        /// 道なりの対は中心から、脇道の対は切り口から、横断歩道の外側の縁（無ければ区画線の切れ目）まで。
        /// 横断歩道は分離帯の上もつなげて描く（Generator が Medians を見て縞を足す）。
        /// </summary>
        public class MedianOpening
        {
            public Approach group; public float near, far, inner, cwFrom, cwTo; public bool crosswalk;
            public Vector3 cwA0, cwB0, cwA1, cwB1;   // 分離帯を渡る横断歩道の四隅（2 本の内側の縁の、横断歩道の手前・奥）
            public List<Vector3> outline;            // 切れ目の舗装の外形（道路網のローカル）
        }

        /// <summary>上下線の対の片方 M の、交差点から d 進んだ所の内側（相手の側）の縁の点（道路網のローカル）。</summary>
        static Vector3 InnerEdge(Approach M, Approach other, SplineContainer container, float d)
        {
            var sp = container.Splines[M.arm.spline];
            float len = sp.GetLength();
            float dd = Mathf.Clamp(M.arm.end ? len - d : d, 0f, len);
            sp.Evaluate(sp.ConvertIndexUnit(dd, PathIndexUnit.Distance, PathIndexUnit.Normalized), out float3 p, out float3 t, out _);
            Vector3 f = (Vector3)t; if (M.arm.end) f = -f; f.y = 0f;
            Vector3 r = f.sqrMagnitude > 1e-8f ? Vector3.Cross(Vector3.up, f.normalized) : M.endRight;
            var osp = container.Splines[other.arm.spline];
            float olen = osp.GetLength();
            Vector3 op = (Vector3)osp.EvaluatePosition(osp.ConvertIndexUnit(Mathf.Clamp(other.arm.end ? olen - d : d, 0f, olen), PathIndexUnit.Distance, PathIndexUnit.Normalized));
            Vector3 toO = op - (Vector3)p; toO.y = 0f;
            if (Vector3.Dot(toO, r) < 0f) r = -r;
            return (Vector3)p + r * M.half;
        }

        static void MedianOpenings(Geometry g, KaidoNetwork net, SplineContainer container, Vector3 C)
        {
            var x = net.intersection;
            bool big = g.approaches.Count >= 3;
            foreach (var A in g.approaches)
            {
                if (A.members == null) continue;
                float inner = A.sep * 0.5f - Mathf.Max(A.members[0].half, A.members[1].half);
                if (inner < 0.05f) continue;
                bool cw = big && A.members[0].arm.crosswalk && A.members[1].arm.crosswalk;
                float cwFrom = A.markTrim + x.crosswalkInset, cwTo = cwFrom + x.crosswalkLength;
                float near = A.trim <= 0.01f ? 0f : Mathf.Max(0f, A.trim - 0.05f);
                // 分離帯の端は半径 inner の丸いノーズ（Roadside.Nose）なので、その長さまで舗装する
                float far = (cw ? cwTo + 0.3f : A.markTrim) + inner + 0.18f;
                if (far - near < 0.1f) continue;
                var M = A.members[0]; var N = A.members[1];
                // 2 本の実際の内側の縁に沿った形（2 本が平行でなく開いていく対でも、はみ出さず縁どうしの間だけを埋める）
                var patch = new Patch { materialSpline = M.arm.spline };
                int steps = Mathf.Max(1, Mathf.CeilToInt((far - near) / 1.5f));
                for (int k = 0; k <= steps; k++) { patch.polygon.Add(InnerEdge(M, N, container, Mathf.Lerp(near, far, k / (float)steps))); patch.cutEdge.Add(true); }
                for (int k = steps; k >= 0; k--) { patch.polygon.Add(InnerEdge(N, M, container, Mathf.Lerp(near, far, k / (float)steps))); patch.cutEdge.Add(true); }
                // 2 本の内側の縁に沿う辺は、帯ができてから実際の縁の折れ線に載せ直す（SnapEdgeRuns）
                {
                    float Along0(Approach X, float dd) { float len = container.Splines[X.arm.spline].GetLength(); return Mathf.Clamp(X.arm.end ? len - dd : dd, 0f, len); }
                    int InnerSide(Approach X, Approach O)
                    {
                        // 区間の向きに対して、相手 O のある側（-1 左 / +1 右）
                        var sp = container.Splines[X.arm.spline];
                        float t = sp.ConvertIndexUnit(Along0(X, (near + far) * 0.5f), PathIndexUnit.Distance, PathIndexUnit.Normalized);
                        sp.Evaluate(t, out float3 p3, out float3 t3, out _);
                        Vector3 f = (Vector3)t3; f.y = 0f;
                        Vector3 toO = InnerEdge(O, X, container, (near + far) * 0.5f) - (Vector3)p3; toO.y = 0f;
                        return Vector3.Dot(Vector3.Cross(Vector3.up, f), toO) >= 0f ? 1 : -1;
                    }
                    patch.runs = new List<EdgeRun>
                    {
                        new EdgeRun { spline = M.arm.spline, side = InnerSide(M, N), i0 = 0, i1 = steps, d0 = Along0(M, near), d1 = Along0(M, far) },
                        new EdgeRun { spline = N.arm.spline, side = InnerSide(N, M), i0 = steps + 1, i1 = 2 * steps + 1, d0 = Along0(N, far), d1 = Along0(N, near) },
                    };
                }
                Center(patch);
                g.patches.Add(patch);
                g.medians.Add(new MedianOpening
                {
                    group = A, near = near, far = far, inner = inner, crosswalk = cw, cwFrom = cwFrom, cwTo = cwTo,
                    cwA0 = InnerEdge(M, N, container, cwFrom), cwB0 = InnerEdge(N, M, container, cwFrom),
                    cwA1 = InnerEdge(M, N, container, cwTo), cwB1 = InnerEdge(N, M, container, cwTo),
                    outline = patch.polygon,
                });
            }
        }

        static void SetEnd(Approach A, Spline spline, float len, float trim)
        {
            float dist = A.arm.end ? len - trim : trim;
            float tt = spline.ConvertIndexUnit(dist, PathIndexUnit.Distance, PathIndexUnit.Normalized);
            spline.Evaluate(tt, out float3 ep, out float3 et, out float3 _);
            A.endPos = (Vector3)ep;
            A.endY = A.endPos.y;
            Vector3 ed = (Vector3)et;
            if (A.arm.end) ed = -ed;
            float run = new Vector2(ed.x, ed.z).magnitude;
            A.grade = run > 1e-6f ? ed.y / run : 0f;
            ed.y = 0f;
            if (ed.sqrMagnitude < 1e-6f) ed = A.dir;
            A.endRight = Vector3.Cross(Vector3.up, ed.normalized).normalized;
        }

        /// <summary>本線の縁上、中心から dist 進んだ所の路面高さ。</summary>
        public static float MainHeight(Approach A, Spline spline, float dist)
        {
            float len = spline.GetLength();
            float d = Mathf.Clamp(A.arm.end ? len - dist : dist, 0f, len);
            float tt = spline.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Normalized);
            return ((Vector3)spline.EvaluatePosition(tt)).y;
        }

        /// <summary>
        /// 角度順で from の次から to の手前までにある脇道を、本線（from の左縁 = to の右縁）に継ぎ足すパッチ。
        /// 境界: from 側の接点 → 隅切り → 脇道の切り口 → … → to 側の接点 → 本線の縁を戻る。
        /// </summary>
        static void BuildSidePatch(Geometry g, SplineContainer container, int from, int to, Vector3 C)
        {
            int n = g.approaches.Count;
            var A = g.approaches[from];
            var B = g.approaches[to];
            var sides = new List<int>();
            for (int k = (from + 1) % n; k != to; k = (k + 1) % n) sides.Add(k);
            if (sides.Count == 0) return;

            var splA = container.Splines[A.arm.spline];
            var splB = container.Splines[B.arm.spline];
            // 上下線の対の脇道は、1 本の広い切り口ではなく 2 本それぞれの切り口を通す一般形で作る（広い切り口だと切り口沿いに細い隙間ができる）
            if (sides.Count == 1 && g.approaches[sides[0]].members == null && BuildStructuredSidePatch(g, A, B, g.approaches[sides[0]], splA, splB, C)) return;

            var patch = new Patch { fan = false };

            float yA = MainHeight(A, splA, A.cornerDistA);
            var cornerA = A.cornerToNext;
            var S0 = g.approaches[sides[0]];
            for (int k = 0; k < cornerA.Count; k++)
            {
                var p = cornerA[k];
                p.y = Mathf.Lerp(yA, S0.endY, (float)k / Mathf.Max(1, cornerA.Count - 1));
                patch.polygon.Add(p); patch.cutEdge.Add(false);
            }
            for (int si = 0; si < sides.Count; si++)
            {
                var S = g.approaches[sides[si]];
                if (S.members != null)
                {
                    var ms = new List<Approach>(S.members);
                    ms.Sort((p, q) => Vector3.Dot(q.endPos - S.endPos, S.right).CompareTo(Vector3.Dot(p.endPos - S.endPos, S.right)));
                    for (int k = 0; k < ms.Count; k++)
                    {
                        patch.polygon.Add(ms[k].endPos + ms[k].endRight * ms[k].half); patch.cutEdge.Add(true);
                        patch.polygon.Add(ms[k].endPos - ms[k].endRight * ms[k].half); patch.cutEdge.Add(k + 1 < ms.Count);
                    }
                }
                else
                {
                    patch.polygon.Add(S.endPos + S.endRight * S.half); patch.cutEdge.Add(true);   // 切り口 R→L
                    patch.polygon.Add(S.endPos - S.endRight * S.half); patch.cutEdge.Add(false);
                }
                bool last = si == sides.Count - 1;
                float yNext = last ? MainHeight(B, splB, S.cornerDistB) : g.approaches[sides[si + 1]].endY;
                var corner = S.cornerToNext;
                for (int k = 0; k < corner.Count; k++)
                {
                    var p = corner[k];
                    p.y = Mathf.Lerp(S.endY, yNext, (k + 1f) / Mathf.Max(1, corner.Count));
                    patch.polygon.Add(p); patch.cutEdge.Add(false);
                }
            }
            // 本線の縁を戻る: to 側の接点 → 中心の脇 → from 側の接点。この辺は道路との境なので側面なし
            if (patch.cutEdge.Count > 0) patch.cutEdge[patch.cutEdge.Count - 1] = true;
            Vector3 edgeC = C + A.right * (A.lat - A.half); edgeC.y = MainHeight(A, splA, 0f);
            patch.polygon.Add(edgeC); patch.cutEdge.Add(true);
            Vector3 sum = Vector3.zero; foreach (var p in patch.polygon) sum += p;
            patch.center = sum / patch.polygon.Count;
            g.patches.Add(patch);
        }

        /// <summary>
        /// 脇道 1 本の継ぎ足しを 3 枚に分ける: 脇道の縁をそのまま本線の縁（A の左縁 = B の右縁）まで延長した四角形と、
        /// その両脇の隅切り扇形（延長線と本線の縁の交点を要にした扇）。直進側のトポロジーが乱れず、三角形が細長くならない。
        /// </summary>
        static bool BuildStructuredSidePatch(Geometry g, Approach A, Approach B, Approach S, Spline splA, Spline splB, Vector3 C)
        {
            float r = g.node.cornerRadius >= 0f ? g.node.cornerRadius : CornerRadiusDefault;
            // 脇道の縁の直線（青）: 実際の切り口の角を通り、切り口での向き（交差点から離れる向き）に沿う
            Vector2 ed = XZ(Vector3.Cross(S.endRight, Vector3.up)).normalized;
            if (Vector2.Dot(ed, XZ(S.dir)) < 0f) ed = -ed;
            Vector3 cutR = S.endPos + S.endRight * S.half, cutL = S.endPos - S.endRight * S.half;
            // 本線の縁（赤）: A の左縁 = B の右縁。A 側は A.dir、B 側は B.dir に沿う
            Vector2 E0 = XZ(C + A.right * (A.lat - A.half));
            if (!Corner(E0, XZ(A.dir), XZ(cutR), ed, r, splA, A, C, S.endY, out Vector3 pbR, out var arcA, out Vector3 T2)) return false;
            Vector2 E1 = XZ(C + B.right * (B.lat + B.half));
            if (!Corner(E1, XZ(B.dir), XZ(cutL), ed, r, splB, B, C, S.endY, out Vector3 pbL, out var arcB, out Vector3 T3)) return false;

            // 1) 切り口 → 接点（脇道の縁の直線に沿う）
            // 接点が切り口の角と一致する側は点を重ねない（接点が両方とも角なら q1 は不要）
            bool t2AtCut = Vector3.Distance(T2, cutR) < 0.01f, t3AtCut = Vector3.Distance(T3, cutL) < 0.01f;
            if (t2AtCut) { T2 = cutR; if (arcA.Count > 0) arcA[arcA.Count - 1] = cutR; }
            if (t3AtCut) { T3 = cutL; if (arcB.Count > 0) arcB[arcB.Count - 1] = cutL; }
            if (!(t2AtCut && t3AtCut))
            {
                // 辺: 切り口（壁なし）、cutL→T3 は青の外側区間（壁あり）、T3→T2 は q2 との境（壁なし）、T2→cutR は青の外側区間（壁あり）
                var q1 = new Patch { materialSpline = S.arm.spline, hasEdge = true, edgeA = pbL, edgeB = pbR };
                q1.polygon.Add(cutR); q1.cutEdge.Add(true);
                q1.polygon.Add(cutL); q1.cutEdge.Add(t3AtCut);
                if (!t3AtCut) { q1.polygon.Add(T3); q1.cutEdge.Add(true); }
                if (!t2AtCut) { q1.polygon.Add(T2); q1.cutEdge.Add(false); }
                Center(q1); g.patches.Add(q1);
            }
            // 2) 接点 → 本線の縁
            var q2 = new Patch { materialSpline = S.arm.spline, hasEdge = true, edgeA = pbL, edgeB = pbR };
            q2.polygon.Add(T2); q2.cutEdge.Add(true);
            q2.polygon.Add(T3); q2.cutEdge.Add(true);
            q2.polygon.Add(pbL); q2.cutEdge.Add(true);
            q2.polygon.Add(pbR); q2.cutEdge.Add(true);
            Center(q2); g.patches.Add(q2);
            // 3) 隅切り扇（要 = 縁同士の交点。弧の辺だけ側面）
            if (arcA.Count >= 2)
            {
                var fanA = new Patch { fanFromFirst = true, materialSpline = S.arm.spline, hasEdge = true, edgeA = pbL, edgeB = pbR };
                fanA.polygon.Add(pbR); fanA.cutEdge.Add(true);
                // 辺: 要→T1 は赤（壁なし）、弧の各辺は外周（壁あり）、T2→要 は青（壁なし）
                for (int k = 0; k < arcA.Count; k++) { fanA.polygon.Add(arcA[k]); fanA.cutEdge.Add(k == arcA.Count - 1); }
                Center(fanA); g.patches.Add(fanA);
            }
            if (arcB.Count >= 2)
            {
                var fanB = new Patch { fanFromFirst = true, materialSpline = S.arm.spline, hasEdge = true, edgeA = pbL, edgeB = pbR };
                fanB.polygon.Add(pbL); fanB.cutEdge.Add(true);
                // B 側は T3（脇道側）から本線側へ並べ、最後の辺（本線の縁）は壁なし
                for (int k = arcB.Count - 1; k >= 0; k--) { fanB.polygon.Add(arcB[k]); fanB.cutEdge.Add(k == 0); }
                Center(fanB); g.patches.Add(fanB);
            }
            return true;
        }

        public static float CornerRadiusDefault = 3f;

        /// <summary>
        /// 角の曲線の半径の下限（m）。枝の間の角の歩道（島）の先端は、この半径の丸い鼻先で閉じる（交通島のノーズ半径 0.5〜1.0m の小さい方）。
        /// 先端の幅 1.0m = 縁石 2 本（0.18m × 2）＋ 歩道面 0.64m。これより細い所まで島を延ばすと縁石どうしが重なる
        /// </summary>
        public const float IslandNoseR = 0.5f;

        /// <summary>
        /// 開き phi（ラジアン）の角の、角の曲線の半径の下限。角で 2 本の縁石が出会う留め継ぎの尖り（角から縁石の裏の角まで 0.18/sin(phi/2)）が
        /// 縁石 2 本分（0.36m）より長い角（開きが 60° 未満 = 間の島が細いくさびになる角）だけ IslandNoseR、それ以外は 0（隅切り半径のまま。0 なら尖った角）
        /// </summary>
        public static float NoseFloor(float phi) => phi > 0.01f && 0.18f / Mathf.Sin(phi * 0.5f) > 0.36f ? IslandNoseR : 0f;

        /// <summary>開き phi（ラジアン）の角で、半径 NoseFloor の鼻先の弧が縁の交点から縁に沿って占める長さ（下限が無い角は 0）。</summary>
        public static float NoseLead(float phi) => phi > 0.01f ? NoseFloor(phi) / Mathf.Tan(phi * 0.5f) : float.MaxValue;

        /// <summary>
        /// 本線の縁（赤: E0 + t*md）と脇道の縁の延長（青: P0 + t*sd、P0 は切り口の角）の角。交点 b と、半径 r の隅切り弧（紫: 本線側 T1 → 脇道側 T2）を返す。
        /// 弧の両端は必ず赤・青の線上（接線）。接点が切り口を越えるなら、青の線上に収まる所まで半径を縮める。
        /// 縮めた半径が 0.3m 未満（鋭角で切り口が近い）なら弧は作らず、青がそのまま赤に突き当たる角にする（arc は空、Tside = b）。
        /// </summary>
        static bool Corner(Vector2 E0, Vector2 md, Vector2 P0, Vector2 sd, float r, Spline mainSpline, Approach M, Vector3 C, float sideY,
            out Vector3 pb, out List<Vector3> arc, out Vector3 Tside)
        {
            arc = new List<Vector3>(); pb = default; Tside = default;
            if (!Intersect(E0, md, P0, sd, out Vector2 b)) return false;
            float yb = MainHeight(M, mainSpline, Vector2.Dot(b - XZ(C), md));
            pb = new Vector3(b.x, yb, b.y);
            // 角の開き: 本線は交点から M.dir 向き、脇道は交点から切り口向き（sd）
            Vector2 u = md, v = sd;
            float phi = Vector2.Angle(u, v) * Mathf.Deg2Rad;
            bool angleOk = phi > 0.05f && phi < Mathf.PI - 0.05f;
            float a = angleOk ? r / Mathf.Tan(phi * 0.5f) : 0f;
            float maxA = Vector2.Distance(b, P0); // 接点は切り口を越えない（青の線上に留める。ぴったりなら接点＝切り口の角）
            if (a >= maxA - 1e-3f)
            {
                a = Mathf.Max(0f, maxA);
                r = a * Mathf.Tan(phi * 0.5f);
            }
            bool useArc = angleOk && r >= 0.3f && a > 0.01f;
            if (!useArc)
            {
                // 弧なし: 青が赤に直接突き当たる角
                Tside = pb;
                return true;
            }
            Vector2 T1 = b + u * a, T2 = b + v * a;
            // 高さ: 赤の線上は本線の高さ、切り口は脇道の高さ。その間は赤の線からの距離で直線に傾斜（脇道が坂でも盛り上がらない）
            float dCut = Mathf.Max(0.01f, Mathf.Abs(Cross(md, P0 - E0)));
            float H(Vector2 p)
            {
                float yMain = MainHeight(M, mainSpline, Vector2.Dot(p - XZ(C), md));
                float t = Mathf.Clamp01(Mathf.Abs(Cross(md, p - E0)) / dCut);
                return Mathf.Lerp(yMain, sideY, t);
            }
            {
                Vector2 bis = (u + v).normalized;
                Vector2 O = b + bis * (r / Mathf.Sin(phi * 0.5f));
                Vector2 e1 = T1 - O, e2 = T2 - O;
                float ang = Vector2.SignedAngle(e1, e2);
                int steps = Mathf.Max(3, Mathf.CeilToInt(Mathf.Abs(ang) / 12f));
                for (int k = 0; k <= steps; k++)
                {
                    Vector2 e = Rotate(e1, ang * k / steps);
                    Vector2 q = O + e;
                    arc.Add(new Vector3(q.x, H(q), q.y));
                }
            }
            if (a >= maxA - 1e-3f) arc[arc.Count - 1] = new Vector3(P0.x, sideY, P0.y); // 接点＝切り口の角
            Tside = arc[arc.Count - 1];
            return true;
        }

        static void Center(Patch p)
        {
            Vector3 sum = Vector3.zero; foreach (var v in p.polygon) sum += v;
            p.center = p.fanFromFirst ? p.polygon[0] : sum / p.polygon.Count;
        }

        static bool Intersect(Vector2 p, Vector2 u, Vector2 q, Vector2 v, out Vector2 x)
        {
            float cross = u.x * v.y - u.y * v.x;
            x = p;
            if (Mathf.Abs(cross) < 1e-4f) return false;
            Vector2 w = q - p;
            float t = (w.x * v.y - w.y * v.x) / cross;
            x = p + u * t;
            return true;
        }

        static float Cross(Vector2 a, Vector2 b) => a.x * b.y - a.y * b.x;
        /// <summary>枝 2 本の継ぎ目で、両側の区間の端の接線（3 次元）が 2° 以内で一直線に続いているか。</summary>
        static bool Aligned(KaidoNetwork net, Geometry g)
        {
            if (g.approaches.Count != 2) return false;
            Vector3 Away(KaidoNetwork.Arm a)
            {
                var sp = net.splineContainer.Splines[a.spline];
                Vector3 t = ((Vector3)sp.EvaluateTangent(a.end ? 1f : 0f)).normalized;
                return a.end ? -t : t;   // 交差点から離れる向き
            }
            return Vector3.Dot(Away(g.approaches[0].arm), Away(g.approaches[1].arm)) < -Mathf.Cos(2f * Mathf.Deg2Rad);
        }

        /// <summary>枝 2 本の継ぎ目の両側が同じ形か（端の幅・車線の数・一方通行が同じで、右左折車線も上下線の対も無い）。</summary>
        static bool SameJoint(KaidoNetwork net, Geometry g)
        {
            if (g.approaches.Count != 2) return false;
            var A = g.approaches[0]; var B = g.approaches[1];
            if (A.members != null || B.members != null || A.partner != null || B.partner != null) return false;
            if (KaidoTurnLanes.Has(A.arm) || KaidoTurnLanes.Has(B.arm)) return false;
            if (net.SegmentOneWay(A.arm.spline) != net.SegmentOneWay(B.arm.spline)) return false;
            float wa = net.SegmentWidthAtEnd(A.arm.spline, A.arm.end), wb = net.SegmentWidthAtEnd(B.arm.spline, B.arm.end);
            if (Mathf.Abs(wa - wb) > 0.01f) return false;
            int Lanes(KaidoNetwork.Arm a)
            {
                var seg = net.Segment(a.spline); if (seg == null) return -1;
                int ow = KaidoMarkings.OneWayDir(seg.oneWay);
                float w0 = seg.width, w1 = seg.endWidth > 0f ? seg.endWidth : seg.width;
                int f, b;
                if (a.end) KaidoMarkings.EndCounts(net.SegmentMarkings(a.spline), ow, w0, w1, out f, out b);
                else KaidoMarkings.Counts(net.SegmentMarkings(a.spline), ow, out f, out b);
                return f + b;
            }
            // 両側とも一様な区間（途中で幅も車線の数も変わらない）であること。車線の増減のすりつけは切った面で作るので、それに関わる継ぎ目は切る
            bool Uniform(int s) { var seg = net.Segment(s); if (seg == null) return false; return (seg.endWidth <= 0f || Mathf.Abs(seg.endWidth - seg.width) < 0.01f) && seg.markings.endForwardLanes < 0 && seg.markings.endBackwardLanes < 0; }
            return Uniform(A.arm.spline) && Uniform(B.arm.spline) && Lanes(A.arm) == Lanes(B.arm);
        }

        static Vector2 XZ(Vector3 v) => new Vector2(v.x, v.z);
        static Vector3 World(Vector2 p) => new Vector3(p.x, 0f, p.y);
        static Vector2 Rotate(Vector2 v, float deg)
        {
            float r = deg * Mathf.Deg2Rad, c = Mathf.Cos(r), s = Mathf.Sin(r);
            return new Vector2(v.x * c - v.y * s, v.x * s + v.y * c);
        }

        /// <summary>スプライン index の端にある枝を返す。無ければ null。</summary>
        public static KaidoNetwork.Arm FindArm(KaidoNetwork net, int spline, bool end, out KaidoNetwork.Node node)
        {
            foreach (var nd in net.nodes)
                foreach (var a in nd.arms)
                    if (a.spline == spline && a.end == end) { node = nd; return a; }
            node = null;
            return null;
        }

        /// <summary>区間の表示名。「Spline N」＋任意の名前。Splines パッケージの一覧と同じ番号。</summary>
        public static string SplineLabel(KaidoNetwork net, int index)
        {
            var seg = net.Segment(index);
            string name = seg != null ? seg.name : null;
            return string.IsNullOrEmpty(name) ? $"Spline {index}" : $"Spline {index}  {name}";
        }

        /// <summary>区間設定のリストをスプライン数に揃える。足りない区間（新しく引いた区間）はブラシの値で作る。</summary>
        public static void SyncSegments(KaidoNetwork net)
        {
            Migrate(net);
            int n = net.splineContainer != null ? net.splineContainer.Splines.Count : 0;
            while (net.segments.Count < n) net.segments.Add(BrushSegment(net));
            while (net.segments.Count > n) net.segments.RemoveAt(net.segments.Count - 1);
            for (int i = 0; i < n; i++) if (net.segments[i] == null) net.segments[i] = BrushSegment(net);
        }

        /// <summary>今のブラシ（ネットワークの幅・マテリアル・区画線）を書き写した区間設定。</summary>
        public static KaidoNetwork.SegmentSettings BrushSegment(KaidoNetwork net)
        {
            var s = new KaidoNetwork.SegmentSettings();
            CopyBrush(net, s);
            return s;
        }

        /// <summary>ブラシの幅・マテリアル・区画線・一方通行を区間へ書き写す（名前・速度・平行などは変えない）。</summary>
        public static void CopyBrush(KaidoNetwork net, KaidoNetwork.SegmentSettings s)
        {
            s.width = net.width; s.endWidth = -1f;
            s.material = net.material;
            s.oneWay = net.brushOneWay;
            s.markings = CloneMarkings(net.markings);
            s.customMarkings = true;
            s.autoWidth = net.brushAutoWidth;
            KaidoMarkings.SyncAutoWidth(s);   // 自動なら引くときの幅も車線から決める
        }

        public static KaidoNetwork.MarkingSettings CloneMarkings(KaidoNetwork.MarkingSettings m)
            => JsonUtility.FromJson<KaidoNetwork.MarkingSettings>(JsonUtility.ToJson(m ?? new KaidoNetwork.MarkingSettings()));

        /// <summary>古い保存データを今の形に直す（一度だけ）。</summary>
        static void Migrate(KaidoNetwork net)
        {
            if (net.dataVersion < 6) MigrateTo6(net);
            // 縁石付き歩道の廃止: 縁石付きの歩道を、歩道＋同じ範囲の縁石の 2 本に（見た目は変わらない）
            if (net.dataVersion < 7) { KaidoSideLines.SplitSidewalkCurbs(net); net.dataVersion = 7; }
            if (net.dataVersion < 8) { MigratePoles(net); net.dataVersion = 8; }
            // 幅・車線のすり付け: 以前は区間全体で直線だった。変わる区間は「区間全体（以前の形）」のままにして見た目を保つ
            if (net.dataVersion < 9)
            {
                foreach (var seg in net.segments)
                {
                    if (seg == null) continue;
                    bool widthVaries = seg.endWidth > 0f && Mathf.Abs(seg.endWidth - seg.width) > 1e-4f;
                    bool lanesSet = seg.markings != null && (seg.markings.endForwardLanes >= 0 || seg.markings.endBackwardLanes >= 0);
                    if (widthVaries || lanesSet) seg.laneChangeAt = KaidoNetwork.LaneChangeAt.Linear;
                }
                net.dataVersion = 9;
            }
            // 道幅の自動化: 以前の区間とブラシは今の幅のまま（手で決めた幅）。新しい道路網と新しく引く区間は自動
            if (net.dataVersion < 10)
            {
                foreach (var s in net.segments) if (s != null) s.autoWidth = false;
                net.brushAutoWidth = false;
                net.dataVersion = 10;
            }
            // 余った道幅は路肩へ（新しく引く道）。引いてある区間は今までどおり中央の導流帯・終点が広ければ車線を足す
            if (net.dataVersion < 11)
            {
                foreach (var s in net.segments) if (s != null && s.markings != null) s.markings.extraToShoulder = false;
                net.dataVersion = 11;
            }
            // 点の tension は Splines では点の間隔の重みだった。Kaido の柔らかさ（接線の長さ）になったので、標準の 0.5 にそろえる（形は変わらない）
            if (net.dataVersion < 12)
            {
                if (net.splineContainer != null)
                    foreach (var sp in net.splineContainer.Splines)
                        for (int k = 0; k < sp.Count; k++)
                            if (sp.GetAutoSmoothTension(k) != KaidoSoftness.Standard) sp.SetAutoSmoothTensionNoNotify(k, KaidoSoftness.Standard);
                net.dataVersion = 12;
            }
            // 法面の勾配（テレインを道に合わせるときの帯）を導入。引いてある道路網にも既定値
            if (net.dataVersion < 13) { net.terrainSlope = 0.67f; net.dataVersion = 13; }
            // 法面の最大幅を導入。引いてある道路網にも既定値
            if (net.dataVersion < 14) { net.terrainSlopeWidth = 10f; net.dataVersion = 14; }
            KaidoSideLines.FillDefaults(net);   // 沿道の 0（以前の「既定」）を実際の値に。何度呼んでも同じなので版は上げない
        }

        /// <summary>中央線のポール: 沿道の線（種類 CenterPole）は路面の塗りの「中央線のポール」へ移す。ブラシの沿道には塗りを持たせないので外す。</summary>
        static void MigratePoles(KaidoNetwork net)
        {
            if (net.roadPaints == null) net.roadPaints = new List<KaidoNetwork.RoadPaint>();
            if (net.sideLines != null)
            {
                foreach (var r in net.sideLines)
                    if (r != null && r.type == KaidoNetwork.RoadsideType.CenterPole)
                        net.roadPaints.Add(new KaidoNetwork.RoadPaint { target = KaidoNetwork.PaintTarget.CenterPole, spline = r.spline, left = false, from = r.from, to = r.to, size = r.size > 0.5f ? r.size : 3f });
                net.sideLines.RemoveAll(r => r != null && r.type == KaidoNetwork.RoadsideType.CenterPole);
            }
            if (net.brushSides != null) net.brushSides.RemoveAll(r => r != null && r.type == KaidoNetwork.RoadsideType.CenterPole);
        }

        static void MigrateTo6(KaidoNetwork net)
        {
            if (net.dataVersion >= 6) return;
            if (net.dataVersion == 4) { MigrateLanes(net); net.dataVersion = 5; }
            if (net.dataVersion < 5) MigrateTo5(net);
            // 未舗装の導入前: 土のプリセットの区間を未舗装に（土の上に塗っていた区画線・停止線などが消える）
            var dirt = new[] { KaidoPresets.FindPreset("Dirt", KaidoNetwork.Style.Realistic), KaidoPresets.FindPreset("Dirt", KaidoNetwork.Style.Toon) };
            foreach (var s in net.segments)
                if (s != null && s.markings != null && s.material != null && System.Array.IndexOf(dirt, s.material) >= 0) s.markings.unpaved = true;
            net.dataVersion = 6;
        }

        static void MigrateTo5(KaidoNetwork net)
        {
            if (net.dataVersion < 1)
            {
                // 枝の停止線フラグ導入前のデータ: 種別から埋める
                foreach (var node in net.nodes) foreach (var a in node.arms) a.stopLine = a.kind == KaidoNetwork.ArmKind.SideRoad;
                net.dataVersion = 1;
            }
            if (net.dataVersion < 2)
            {
                // 一時停止（stop）導入前: 停止線フラグをそのまま一時停止に、停止線自体は ON に
                foreach (var node in net.nodes) foreach (var a in node.arms) { a.stop = a.stopLine; a.stopLine = true; }
                net.dataVersion = 2;
            }
            if (net.dataVersion < 3)
            {
                // 区間がネットワークの値を既定として借りていた所へ、今のネットワークの値を書き写す（見た目は変わらない）
                for (int i = 0; i < net.segments.Count; i++)
                {
                    var s = net.segments[i];
                    if (s == null) continue;
                    if (s.width <= 0f) s.width = net.width;
                    if (s.material == null) s.material = net.material;
                    if (!s.customMarkings || s.markings == null) { s.markings = CloneMarkings(net.markings); s.customMarkings = true; }
                }
                net.dataVersion = 3;
            }
            // 沿道を塗り方式に: 付属物をプレハブの沿道へ移し、重なる・つながる線をまとめる
            KaidoSideLines.MigrateAttachments(net);
            KaidoSideLines.Normalize(net);
            MigrateLanes(net);
            net.dataVersion = 5;
        }

        /// <summary>
        /// 車線数: 以前は対面通行の奇数を切り捨てて偶数（最低 2）で描いていた。今は 1 = 中央線の無い狭い道なので、
        /// 対面通行の区間とブラシの奇数を、以前描いていた偶数に直す（見た目は変わらない）。
        /// </summary>
        static void MigrateLanes(KaidoNetwork net)
        {
            int Even(int n) => Mathf.Max(2, n / 2 * 2);
            if (net.markings != null && net.markings.lanes % 2 == 1) net.markings.lanes = Even(net.markings.lanes);
            foreach (var s in net.segments)
                if (s != null && s.markings != null && s.oneWay == KaidoNetwork.OneWay.None && s.markings.lanes % 2 == 1) s.markings.lanes = Even(s.markings.lanes);
        }

        public static KaidoNetwork.SegmentSettings CloneSegment(KaidoNetwork.SegmentSettings s)
        {
            return JsonUtility.FromJson<KaidoNetwork.SegmentSettings>(JsonUtility.ToJson(s));
        }

        /// <summary>スプライン削除に伴う枝のインデックス更新。削除された枝は外す。</summary>
        public static void OnSplineRemoved(KaidoNetwork net, int removed)
        {
            if (removed < net.segments.Count) net.segments.RemoveAt(removed);
            KaidoParallel.OnRemoved(net, removed);
            net.roadPaints.RemoveAll(p => p.spline == removed);   // 路面の塗りも沿道の線と同じく消すか番号を詰める
            foreach (var p in net.roadPaints) if (p.spline > removed) p.spline--;
            foreach (var node in net.nodes)
            {
                node.arms.RemoveAll(a => a.spline == removed);
                foreach (var a in node.arms) if (a.spline > removed) a.spline--;
            }
            net.nodes.RemoveAll(n => n.arms.Count == 0);
        }
    }
}
