using System.Collections.Generic;
using Unity.Mathematics;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 立体交差: 交差点を作らずに交わる 2 本の区間の高さを分ける（上の区間を持ち上げて橋にする）。
    /// 交わる所は下の路面から Clearance だけ上げた平らな橋で、その前後を MaxGrade 以下のなだらかな坂でもとの高さへ戻す。
    /// 地面（テレイン。無ければもとの高さ）より 1.5m 以上高い所は区間の「橋の範囲」になり、欄干・桁・橋脚が付き、テレインを合わせる範囲から外れる。
    /// </summary>
    public static class KaidoGradeSep
    {
        public const float Clearance = 6f;   // 下の路面から上の路面まで（桁の厚みを含む）
        const float MaxGrade = 0.06f;
        public const float BridgeAbove = 1.5f;      // 地面よりこれ以上高い所を橋にする（橋から続く道も、地面からこれ未満になる所まで橋）

        /// <summary>坂を通す道のりの 1 区間。sStart はつなぎ目（join）での道のりの座標、dir は離れるほど増える(+1)か減る(-1)か。</summary>
        class Piece { public int spline; public bool joinAtEnd; public float sStart; public int dir; public float len; }

        static float PathS(Piece p, float d) => p.sStart + p.dir * (p.joinAtEnd ? p.len - d : d);
        static float SplineD(Piece p, float s) { float dist = (s - p.sStart) * p.dir; return p.joinAtEnd ? p.len - dist : dist; }

        static KaidoNetwork.Node NodeAt(KaidoNetwork net, int spline, bool end)
        {
            foreach (var n in net.nodes) foreach (var a in n.arms) if (a.spline == spline && a.end == end) return n;
            return null;
        }

        /// <summary>
        /// 区間 upper を、点 crossLocal（道路網のローカル）で区間 lower の上を通るように持ち上げる。Ctrl+Z で戻せる。
        /// 坂が区間に収まらなければ、枝 2 本のつなぎ目の先の区間まで 1 本の道として続ける（枝 3 本以上の交差点の手前で止める）。
        /// </summary>
        public static bool Separate(KaidoNetwork net, int upper, int lower, Vector3 crossLocal) => Separate(net, upper, lower, crossLocal, out _);

        /// <summary>
        /// tooClose: 交わる所と、上の区間がつながる交差点（枝 3 本以上）のあいだに、ブラシの最大勾配で上がりきる長さが無いので持ち上げなかった
        /// （無理に上げると坂が立ち、交差点の面が坂を平らに潰す）。その交わりは同じ高さの交差点にする（呼ぶ側）。
        /// </summary>
        public static bool Separate(KaidoNetwork net, int upper, int lower, Vector3 crossLocal, out bool tooClose)
        {
            tooClose = false;
            var sps = net.splineContainer.Splines;
            if (upper < 0 || lower < 0 || upper >= sps.Count || lower >= sps.Count || upper == lower) return false;
            var up = sps[upper]; var lo = sps[lower];
            float lenU = up.GetLength();
            SplineUtility.GetNearestPoint(up, (float3)crossLocal, out var pu, out float tu);
            SplineUtility.GetNearestPoint(lo, (float3)crossLocal, out var pl, out _);
            float dc = tu * lenU;
            float target = pl.y + Clearance;
            float rise = target - pu.y;
            if (rise <= 0.2f) return false;   // もう十分上を通っている
            // 平らな所: 下の道路の幅＋両側 6m。坂: 勾配 MaxGrade で戻す（なめらかな坂の最大勾配は平均の 1.5 倍）
            float flat = net.SegmentWidth(lower) * 0.5f + 6f;
            float ramp = Mathf.Max(20f, rise / MaxGrade * 1.5f);
            Undo.RecordObject(net, "Grade separation");
            Undo.RecordObject(net.splineContainer, "Grade separation");
            KaidoNodes.SyncSegments(net);

            // 道のり: 上の区間から、枝 2 本のつなぎ目を越えて前後へ
            var pieces = new List<Piece> { new Piece { spline = upper, joinAtEnd = false, sStart = 0f, dir = 1, len = lenU } };
            var used = new HashSet<int> { upper };
            float sMax = lenU, sMin = 0f;
            bool openMax = false, openMin = false;   // その向きが行き止まり（坂を縮めず、端も坂の途中の高さまで上げる）
            foreach (int dir in new[] { 1, -1 })
            {
                int cur = upper; bool atEnd = dir > 0;   // 進む先の端
                float s = dir > 0 ? lenU : 0f;
                float need = dir > 0 ? dc + flat + ramp : dc - flat - ramp;
                while (true)
                {
                    var node = NodeAt(net, cur, atEnd);
                    if (node == null) { if (dir > 0) openMax = true; else openMin = true; break; }   // 行き止まり: 端まで上げてよい
                    if (node.arms.Count != 2) { s -= dir * 0.5f; break; }   // 交差点: 手前で止める
                    if (dir > 0 ? s >= need : s <= need) break;
                    KaidoNetwork.Arm other = null;
                    foreach (var a in node.arms) if (!(a.spline == cur && a.end == atEnd)) other = a;
                    if (other == null || used.Contains(other.spline)) { s -= dir * 0.5f; break; }
                    float len = sps[other.spline].GetLength();
                    pieces.Add(new Piece { spline = other.spline, joinAtEnd = other.end, sStart = s, dir = dir, len = len });
                    used.Add(other.spline);
                    s += dir * len;
                    cur = other.spline; atEnd = !other.end;
                }
                if (dir > 0) sMax = s; else sMin = s;
            }
            {
                float g = net.brushMaxGrade > 0f ? net.brushMaxGrade : 0.12f, need = flat + rise / g;
                if ((!openMin && dc - sMin < need) || (!openMax && sMax - dc < need)) { tooClose = true; return false; }
            }
            // 上の区間自体の端が交差点なら、その手前まで。行き止まりなら坂は縮めない（端の手前で急に上がって路面が立つ）
            float a0 = openMin ? dc - flat - ramp : Mathf.Max(dc - flat - ramp, sMin), a3 = openMax ? dc + flat + ramp : Mathf.Min(dc + flat + ramp, sMax);
            float a1 = Mathf.Max(a0, dc - flat), a2 = Mathf.Min(a3, dc + flat);
            float W(float x) => x < a1 ? Smooth((x - a0) / Mathf.Max(0.01f, a1 - a0)) : x > a2 ? Smooth((a3 - x) / Mathf.Max(0.01f, a3 - a2)) : 1f;

            foreach (var p in pieces)
            {
                var sp = sps[p.spline];
                // 形を作るため 5m ごとに点を足す（坂の形が点の間で崩れない）
                float lo0 = Mathf.Min(PathS(p, 0f), PathS(p, p.len)), hi0 = Mathf.Max(PathS(p, 0f), PathS(p, p.len));
                float b0 = Mathf.Max(lo0, a0), b1 = Mathf.Min(hi0, a3);
                if (b1 <= b0) continue;
                for (float x = b0; x <= b1 + 1e-3f; x += 5f) InsertAt(sp, SplineD(p, x));
                foreach (float x in new[] { a0, a1, dc, a2, a3 }) if (x > lo0 && x < hi0) InsertAt(sp, SplineD(p, x));
                p.len = sp.GetLength();   // 点を足すと長さがわずかに変わる
                for (int k = 0; k < sp.Count; k++)
                {
                    float x = PathS(p, sp.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance));
                    if (x < a0 - 1e-3f || x > a3 + 1e-3f) continue;
                    var kn = sp[k];
                    float y0 = kn.Position.y, y = Mathf.Lerp(y0, target, W(x));
                    kn.Position = new float3(kn.Position.x, Mathf.Max(y0, y), kn.Position.z);
                    sp.SetKnot(k, kn);
                }
                // 坂の範囲で点の最低間隔より近い点をまとめる（元の点と 5m おきの点が混ざって密集すると S 字に折れる）。
                // 坂の始まり・平らな所の始まりと終わり・交わる所の点（形を決める点）は残す
                var keep = new List<Vector3>();
                foreach (float x in new[] { a0, a1, dc, a2, a3 })
                {
                    if (x <= lo0 || x >= hi0) continue;
                    float d = SplineD(p, x); int bk = -1; float bd = 1.6f;
                    for (int k = 0; k < sp.Count; k++) { float dd = Mathf.Abs(sp.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance) - d); if (dd < bd) { bd = dd; bk = k; } }
                    if (bk >= 0) keep.Add((Vector3)sp[bk].Position);
                }
                float r0 = SplineD(p, Mathf.Max(lo0, a0)), r1 = SplineD(p, Mathf.Min(hi0, a3));
                KaidoStroke.MergeCloseKnots(net, sp, keep, Mathf.Min(r0, r1) - 0.5f, Mathf.Max(r0, r1) + 0.5f);
                p.len = sp.GetLength();
                // 橋の範囲: 地面より BridgeAbove 以上高い所。地面はテレイン（無ければもとの高さ = 持ち上げた量で測る）。
                // 先に高く描いてあった道（持ち上げた量が少ない）でも、下の道の上は橋になる
                // 道のりの座標は負にもなるので、見つかったかはフラグで持つ
                float Above(float x)
                {
                    float dd = Mathf.Clamp(SplineD(p, x), 0f, p.len);
                    Vector3 w = net.transform.TransformPoint((Vector3)sp.EvaluatePosition(sp.ConvertIndexUnit(dd, PathIndexUnit.Distance, PathIndexUnit.Normalized)));
                    float g = KaidoTerrainTool.TerrainY(w);
                    return float.IsNaN(g) ? W(x) * rise : w.y - g;
                }
                float bf = 0f, bt = 0f; bool found = false;
                for (float x = b0; x <= b1 + 1e-3f; x += 1f) if (Above(x) >= BridgeAbove) { if (!found) bf = x; bt = x; found = true; }
                if (found)
                {
                    float d0 = SplineD(p, bf), d1 = SplineD(p, bt);
                    AddBridge(net.segments[p.spline], Mathf.Min(d0, d1) / p.len, Mathf.Max(d0, d1) / p.len);
                }
            }
            // 枝 2 本のつなぎ目の点の高さを、両側の端の点にそろえる
            KaidoNodes.SyncNodes(net);
            EditorUtility.SetDirty(net); EditorUtility.SetDirty(net.splineContainer);
            return true;
        }

        static float Smooth(float t) { t = Mathf.Clamp01(t); return t * t * (3f - 2f * t); }

        static float HeightAt(Spline s, float d)
        {
            float t = s.ConvertIndexUnit(Mathf.Clamp(d, 0f, s.GetLength()), PathIndexUnit.Distance, PathIndexUnit.Normalized);
            return ((Vector3)s.EvaluatePosition(t)).y;
        }

        /// <summary>距離 d に点を足す（近くに点があれば足さない）。</summary>
        static void InsertAt(Spline s, float d)
        {
            float len = s.GetLength();
            if (d <= 0.5f || d >= len - 0.5f) return;
            float tk = s.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Knot);
            int k = Mathf.FloorToInt(tk);
            float frac = tk - k;
            if (k < 0 || k + 1 >= s.Count) return;
            float segLen = s.GetCurveLength(k);
            if (frac * segLen < 1.5f || (1f - frac) * segLen < 1.5f) return;
            var p = s.EvaluatePosition(s.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Normalized));
            bool linear = s.GetTangentMode(k) == TangentMode.Linear && s.GetTangentMode(k + 1) == TangentMode.Linear;
            s.Insert(k + 1, new BezierKnot(p), linear ? TangentMode.Linear : TangentMode.AutoSmooth);
        }

        static bool HasArm(KaidoNetwork net, int spline, bool end)
        {
            foreach (var n in net.nodes) foreach (var a in n.arms) if (a.spline == spline && a.end == end) return true;
            return false;
        }

        /// <summary>橋の範囲を足す（重なる範囲はまとめる）。</summary>
        public static void AddBridge(KaidoNetwork.SegmentSettings seg, float a, float b)
        {
            if (seg.bridges == null) seg.bridges = new List<Vector2>();
            var r = new Vector2(Mathf.Clamp01(Mathf.Min(a, b)), Mathf.Clamp01(Mathf.Max(a, b)));
            for (int i = seg.bridges.Count - 1; i >= 0; i--)
            {
                var o = seg.bridges[i];
                if (o.y < r.x || o.x > r.y) continue;
                r = new Vector2(Mathf.Min(r.x, o.x), Mathf.Max(r.y, o.y));
                seg.bridges.RemoveAt(i);
            }
            seg.bridges.Add(r);
            seg.bridges.Sort((p, q) => p.x.CompareTo(q.x));
        }

        /// <summary>橋の範囲から a..b（割合）を外す。残りが min（割合）より短ければ捨てる。</summary>
        public static void RemoveBridge(KaidoNetwork.SegmentSettings seg, float a, float b, float min)
        {
            if (seg == null || seg.bridges == null) return;
            float lo = Mathf.Min(a, b), hi = Mathf.Max(a, b);
            var res = new List<Vector2>();
            foreach (var o in seg.bridges)
            {
                if (o.y <= lo || o.x >= hi) { res.Add(o); continue; }
                if (lo - o.x >= min) res.Add(new Vector2(o.x, lo));
                if (o.y - hi >= min) res.Add(new Vector2(hi, o.y));
            }
            res.Sort((p, q) => p.x.CompareTo(q.x));
            seg.bridges = res;
        }

        /// <summary>区間 spline の距離 d（m）が橋の範囲か。</summary>
        public static bool OnBridge(KaidoNetwork net, int spline, float d, float len, float margin = 0f)
        {
            var seg = net.Segment(spline);
            if (seg == null || seg.bridges == null || seg.bridges.Count == 0 || len <= 0f) return false;
            foreach (var r in seg.bridges) if (d >= r.x * len - margin && d <= r.y * len + margin) return true;
            return false;
        }

        /// <summary>
        /// 交わり（交差点の無い交わり）を全部探し、上を通す区間を決めて高さを分ける。upperOf(i, j) が上にする区間を返す（-1 なら何もしない）。
        /// OSM の取り込みで使う。返り値は分けた数。
        /// </summary>
        public static int SeparateAll(KaidoNetwork net, System.Func<int, int, int> upperOf)
        {
            int done = 0;
            foreach (var (i, j, p) in Crossings(net))
            {
                int u = upperOf(i, j);
                if (u < 0) continue;
                if (Separate(net, u, u == i ? j : i, p)) done++;
            }
            return done;
        }

        /// <summary>交差点の無い交わり（同じ高さ ±3m で中心線が交わる所）の一覧。区間の組とローカルの位置。</summary>
        public static List<(int a, int b, Vector3 p)> Crossings(KaidoNetwork net)
        {
            var res = new List<(int, int, Vector3)>();
            var sps = net.splineContainer.Splines;
            var polys = new List<List<Vector3>>(); var boxes = new List<Rect>();
            for (int i = 0; i < sps.Count; i++)
            {
                var sp = sps[i]; float len = sp.GetLength();
                var pts = new List<Vector3>();
                int n = Mathf.Max(2, Mathf.CeilToInt(len / 3f) + 1);
                for (int k = 0; k < n; k++) pts.Add((Vector3)sp.EvaluatePosition(sp.ConvertIndexUnit(len * k / (n - 1), PathIndexUnit.Distance, PathIndexUnit.Normalized)));
                polys.Add(pts);
                float x0 = float.MaxValue, z0 = float.MaxValue, x1 = float.MinValue, z1 = float.MinValue;
                foreach (var p in pts) { x0 = Mathf.Min(x0, p.x); z0 = Mathf.Min(z0, p.z); x1 = Mathf.Max(x1, p.x); z1 = Mathf.Max(z1, p.z); }
                boxes.Add(Rect.MinMaxRect(x0, z0, x1, z1));
            }
            for (int i = 0; i < polys.Count; i++)
                for (int j = i + 1; j < polys.Count; j++)
                {
                    if (!boxes[i].Overlaps(boxes[j])) continue;
                    var A = polys[i]; var B = polys[j];
                    for (int a = 0; a + 1 < A.Count; a++)
                        for (int b = 0; b + 1 < B.Count; b++)
                        {
                            if (!SegX(A[a], A[a + 1], B[b], B[b + 1], out float ta, out float tb)) continue;
                            Vector3 pa = Vector3.Lerp(A[a], A[a + 1], ta), pb = Vector3.Lerp(B[b], B[b + 1], tb);
                            if (Mathf.Abs(pa.y - pb.y) > 3f) continue;
                            // 同じ交差点につながる 2 本の付け根の近く（15m）は数えない
                            bool near = false;
                            foreach (var node in net.nodes)
                            {
                                bool hi = false, hj = false;
                                foreach (var arm in node.arms) { if (arm.spline == i) hi = true; if (arm.spline == j) hj = true; }
                                if (hi && hj && Vector3.Distance(node.position, pa) < 15f) { near = true; break; }
                            }
                            if (!near) res.Add((i, j, pa));
                        }
                }
            return res;
        }

        static bool SegX(Vector3 a, Vector3 b, Vector3 c, Vector3 d, out float t, out float u)
        {
            t = u = 0f;
            float rx = b.x - a.x, rz = b.z - a.z, sx = d.x - c.x, sz = d.z - c.z;
            float den = rx * sz - rz * sx;
            if (Mathf.Abs(den) < 1e-6f) return false;
            float qx = c.x - a.x, qz = c.z - a.z;
            t = (qx * sz - qz * sx) / den; u = (qx * rz - qz * rx) / den;
            return t > 0.001f && t < 0.999f && u > 0.001f && u < 0.999f;
        }
    }
}
