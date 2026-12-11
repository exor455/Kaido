using System.Collections.Generic;
using System.Linq;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 検査の続き 9: 出来上がりが満たすべき条件（不変条件）。一覧と、どの試験で回るかは Assets/KaidoDev/INVARIANTS.md。
    /// - 路面は点の線を通る（RoadOffLine）: 中心は点の線の高さ（均しの ±TightSmooth の窓の中の高さの範囲まで許す）、両縁（幅 − EdgeInset）に路面がある
    /// - 区画線・文字・◇ は面のどこも路面から浮かない・潜らない（MarkFloat / MarkBuried。許しは KaidoAudit の MarkSink・MarkFloatTol）: 三角形ごとに頂点・辺の上 MarkStep おき・面の中に入る路面の頂点の所、外れた三角形を 1 件
    /// - 立てる物は仕える道路のそば（StandAway）: 根元から水平に 道の半幅＋StandReach 以内に、高さ ±StandDy の中心線がある
    /// - つながり: 交差点の枝の端が交差点の位置にある・枝 2 本以上・同じ端を 2 度使わない（NodeLoose）、重なった交差点（NodeDup）、
    ///   交差点に入っていない端が別の道（自分の離れた所も）の路面に乗る（EndLoose）
    /// - 点の間隔（KnotClose）
    /// - 作り直しで増え続ける物（Leak）、保存→読み込みで形が変わる（SaveLoad。試験のときだけ）
    /// </summary>
    public static partial class KaidoAudit
    {
        public static bool CheckSaveLoad = false;   // 保存→読み込みを調べる（複製の道路網を作るので試験のときだけ）

        const float RoadTol = 0.15f;      // 路面の高さの許し (m)。区画線の浮かせ量＋継ぎ目の段の許しより大きく、見て分かる段（縁石の高さ）より小さい
        const float EdgeInset = 0.3f;     // 縁を見る位置（縁から内へ）。縁の折り返しの切り落とし・側溝の分
        const float CrossFall = 0.1f;     // 片勾配（横の傾き）の上限。道路構造令の片勾配の最大 10%
        const float RoadStep = 2f;        // 中心線を見る間隔 (m)
        const float MarkStep = 0.25f;     // 区画線の辺の上を見る間隔 (m)。破線・◇ の辺の長さより短い
        const float StandReach = 12f;     // 立てる物と道の縁の水平の距離の上限 (m)。歩道＋沿道の帯の幅
        const float StandDy = KaidoDecals.PoleBury;   // 立てる物の根元と道の高さの差の上限 (m)。盛土・切土の脇の地面に立つ物（柱を地面の下へ伸ばせる長さ）までは道のそば。板の高さは SignLevel が見る
        const float LinkTol = 0.1f;       // 枝の端と交差点の位置の許し。SyncNodes が揃える 5cm の 2 倍
        const float NodeDupDist = 1f;     // これより近い交差点は重なっている (m)。車線 1 本の幅より狭い
        const float KnotMinGap = 0.5f;    // 隣り合う点の距離の下限 (m)。描く道具の点の間隔より十分小さい
        const float SaveLoadTol = 0.01f;  // 保存→読み込みで許す頂点・物のずれ (m)。形の指紋の丸め（1cm）と同じ

        static void Invariants(KaidoNetwork net, List<KaidoNodes.Geometry> geoms, KaidoGenerator.SplineInfo[] infos, Matrix4x4 M, List<Finding> list, AuditCtx ctx0 = null)
        {
            var ctx = ctx0 ?? new AuditCtx(net, geoms, M);
            var found = new Dictionary<(Kind, int), Finding>();
            void Add(Kind k, Vector3 p, string note)
            {
                Trace?.Invoke(k, p, note);
                int ow = ctx.Owner(p);
                if (found.TryGetValue((k, ow), out var f)) { f.count++; return; }
                f = ow >= 0 ? new Finding { kind = k, pos = p, node = ow } : new Finding { kind = k, pos = p, spline = -2 - ow };
                f.note = note;
                found[(k, ow)] = f; list.Add(f);
            }
            var temps = new List<GameObject>();
            foreach (var mf in Filters(net, KaidoNetwork.RoadsideChildName).Where(m => !m.transform.name.StartsWith(KaidoNetwork.RoadsideColliderChildName)))
            {
                var go = new GameObject("__KaidoAuditSide3") { layer = SideLayer, hideFlags = HideFlags.HideAndDontSave };
                go.transform.SetPositionAndRotation(mf.transform.position, mf.transform.rotation);
                go.transform.localScale = mf.transform.lossyScale;
                go.AddComponent<MeshCollider>().sharedMesh = mf.sharedMesh;
                temps.Add(go);
            }
            Physics.SyncTransforms();
            try
            {
                RoadOnLine(net, infos, M, Add);
                MarksOnRoad(net, Add);
                Links(net, M, Add);
            }
            finally { foreach (var go in temps) Object.DestroyImmediate(go); }
        }

        /// <summary>w の真下の路面（上向きの面。側面だけ除く: 崖を登るような急な坂の路面も路面）のうち、高さが w.y にいちばん近い物（w.y から range 以内）。無ければ NaN。</summary>
        static float RoadAt(Vector3 w, float range)
        {
            foreach (var o in Jitter)
            {
                float best = float.NaN;
                foreach (var h in DownAll(new Vector3(w.x + o.x, w.y + range, w.z + o.z), 2f * range, 1 << Layer))
                    if (h.normal.y > 0.2f && (float.IsNaN(best) || Mathf.Abs(h.point.y - w.y) < Mathf.Abs(best - w.y))) best = h.point.y;
                if (!float.IsNaN(best)) return best;
            }
            return float.NaN;
        }

        /// <summary>
        /// 真下へ撃つ位置: 真ん中（near 以内の面に当たればそれ）、でなければ真ん中と少しずらした 4 本で高さのいちばん近い面。面の縁・三角形の継ぎ目をちょうど通った光線はすり抜けることがある（RoadsideHoles と同じ 3cm）。
        /// </summary>
        static readonly Vector3[] Jitter = { Vector3.zero, new Vector3(0.03f, 0, 0), new Vector3(-0.03f, 0, 0), new Vector3(0, 0, 0.03f), new Vector3(0, 0, -0.03f) };
        static bool DownHit(Vector3 p, float up, float dist, int mask, float near, out RaycastHit h)
        {
            bool any = false; h = default;
            foreach (var o in Jitter)
            {
                if (!Physics.Raycast(new Ray(p + o + Vector3.up * up, Vector3.down), out var hh, dist, mask)) continue;
                if (o == Vector3.zero && Mathf.Abs(hh.point.y - p.y) <= near) { h = hh; return true; }   // 真ん中が near 以内の面に当たればそれ
                if (!any || Mathf.Abs(hh.point.y - p.y) < Mathf.Abs(h.point.y - p.y)) h = hh;   // 5 本の中で高さのいちばん近い面（縁ちょうどで下の別の面に抜けた光線を使わない）
                any = true;
            }
            return any;
        }

        // 路面が点の線を通る: 交差点の面（切り詰め）の外を RoadStep ごとに。中心は点の線そのものの高さと比べる（均しは ±TightSmooth の窓の中の高さの範囲まで）。
        // 縁は点の線の横 ±(幅/2 − EdgeInset) に路面があるか（横のずれ・幅の不足）
        static void RoadOnLine(KaidoNetwork net, KaidoGenerator.SplineInfo[] infos, Matrix4x4 M, System.Action<Kind, Vector3, string> Add)
        {
            var sps = net.splineContainer.Splines;
            for (int i = 0; i < sps.Count; i++)
            {
                var sp = sps[i]; if (sp.Count < 2) continue;
                float len = sp.GetLength();
                float t0 = infos != null && i < infos.Length && infos[i] != null ? infos[i].startTrim : 0f, t1 = infos != null && i < infos.Length && infos[i] != null ? infos[i].endTrim : 0f;
                if (len - t0 - t1 < RoadStep) continue;
                int n = Mathf.Max(2, Mathf.CeilToInt(len) + 1);
                // 水平の位置は路面を作る帯と同じ中心線（SampleSpline: 折れた点の円弧・急すぎる曲がりのならし EaseTight。点の線から路面の半幅以内）。高さは点の線
                var st = KaidoMeshBuilder.SampleSpline(sp, Matrix4x4.identity, net.minSegmentLength, net.maxSegmentLength, net.angleThreshold, 0f, 0f, net.SegmentMinRadius(i), null, KaidoMeshBuilder.FlattenHalf(net, i));
                Vector3 On(float dd)
                {
                    var q = (Vector3)sp.EvaluatePosition(sp.ConvertIndexUnit(Mathf.Clamp(dd, 0f, len), PathIndexUnit.Distance, PathIndexUnit.Normalized));
                    if (st != null) { KaidoMeshBuilder.Interpolate(st, Mathf.Clamp(dd, 0f, len), out var c, out _, out _, out _); q.x = c.x; q.z = c.z; }
                    return M.MultiplyPoint3x4(q);
                }
                var ry = new float[n]; var pxz = new Vector2[n];
                for (int j = 0; j < n; j++) { var q = On(len * j / (n - 1)); ry[j] = q.y; pxz[j] = new Vector2(q.x, q.z); }
                for (float d = t0 + RoadStep * 0.5f; d <= len - t1 - EdgeInset; d += RoadStep)   // 端（行き止まりの切り口）からも EdgeInset 内側
                {
                    float lo = float.MaxValue, hi = float.MinValue;
                    int j0 = Mathf.Max(0, Mathf.FloorToInt((d - KaidoMeshBuilder.TightSmooth) / len * (n - 1))), j1 = Mathf.Min(n - 1, Mathf.CeilToInt((d + KaidoMeshBuilder.TightSmooth) / len * (n - 1)));
                    for (int j = j0; j <= j1; j++) { lo = Mathf.Min(lo, ry[j]); hi = Mathf.Max(hi, ry[j]); }
                    float tol = RoadTol + (hi - lo);   // 窓の中の平均は窓の中の高さの範囲（hi − lo）より動かない
                    Vector3 w = On(d);
                    float y = RoadAt(w, tol + 3f);
                    if (float.IsNaN(y)) Add(Kind.RoadOffLine, w, $"S{i} d{d:F0} no road");
                    else if (Mathf.Abs(y - w.y) > tol) Add(Kind.RoadOffLine, w, $"S{i} d{d:F0} dy {y - w.y:F2} tol {tol:F2}");
                    // 縁: 点の線の横 ±(狭い方の設定の幅/2 − EdgeInset) に、中心の路面から（片勾配の上限 CrossFall × 横の距離＋RoadTol）以内の路面。
                    // 縁の点がほかの所の中心線から半幅より近ければ、断面が重なって（急な曲がりの内側・折れた点の角・引き返し）縁が決まらないので見ない（InnerCollapse・SideCollapse の側）
                    float half = Mathf.Min(net.SegmentWidth(i), net.SegmentEndWidth(i)) * 0.5f - EdgeInset;
                    if (half < 0.1f) continue;
                    Vector3 pa = On(d - 1f), pb = On(d + 1f);
                    Vector3 f = pb - pa; f.y = 0f; if (f.sqrMagnitude < 1e-6f) continue;
                    Vector3 r = Vector3.Cross(Vector3.up, f.normalized);
                    float cy = float.IsNaN(y) ? w.y : y;
                    KaidoClearance.Cut(net, i, d, false, out float cutL, out float cutR);   // 縁は生成と同じ: 帯が重なる道と中間の線で切った所はそこまで
                    foreach (float side in new[] { -1f, 1f })
                    {
                        float hs = half - (side < 0 ? cutL : cutR);
                        if (hs < 0.1f) continue;
                        Vector3 e = w + r * (side * hs); e.y = cy;
                        bool cut = false;
                        for (int j = 0; j < n && !cut; j++) cut = (pxz[j] - new Vector2(e.x, e.z)).magnitude < half - 0.05f;
                        if (cut) continue;
                        float etol = RoadTol + CrossFall * half;
                        float ey = RoadAt(e, etol + 3f);
                        if (float.IsNaN(ey) || Mathf.Abs(ey - cy) > etol) Add(Kind.RoadOffLine, e, $"S{i} d{d:F0} edge {(side < 0 ? "L" : "R")} " + (float.IsNaN(ey) ? "no road" : $"dy {ey - cy:F2}"));
                    }
                }
            }
        }

        // 区画線・路面文字・◇（1 つの規則: 面のどこも）: 路面の上 lift〜lift+MarkFloatTol にある。路面との差は面の中で 1 次なので、
        // 三角形ごとに 頂点・辺の上 MarkStep おき（路面の辺と交わる所）・面の中に入る路面の頂点の所を見れば足りる。
        // 1 点でも外れたらその三角形を 1 件と数える（潜りは深い点、浮きは最初の点）
        static void MarksOnRoad(KaidoNetwork net, System.Action<Kind, Vector3, string> Add)
        {
            var mt = net.transform.Find(KaidoNetwork.MarkingsChildName);
            var mesh = mt != null ? KaidoGenerator.Combined(mt) : null;
            var rt = net.transform.Find(KaidoNetwork.MeshChildName);
            var road = rt != null ? KaidoGenerator.Combined(rt) : null;
            if (mesh == null || mesh.vertexCount == 0 || road == null) return;
            // 区画線は路面から lift（区画線の浮かせ量）だけ上に乗る。線は格子の折れ目で沈まないようさらに 1.5cm 浮かせる
            float lift = 0f;
            for (int si = 0; si < net.splineContainer.Splines.Count; si++) lift = Mathf.Max(lift, net.SegmentMarkings(si).heightOffset);
            int surf = (1 << Layer) | (1 << SideLayer);
            // 点 → 路面との差（上が正）。NaN = 真下に面が無い、+∞ = 沿道の面の下（縁石の下などは隠れるので数えない）
            var cache = new Dictionary<long, float>();
            long Q(Vector3 p) => ((long)Mathf.RoundToInt(p.x * 1000f) * 73856093L) ^ ((long)Mathf.RoundToInt(p.y * 1000f) * 19349663L) ^ ((long)Mathf.RoundToInt(p.z * 1000f) * 83492791L);
            float Gap(Vector3 p)
            {
                long k = Q(p);
                if (cache.TryGetValue(k, out float g)) return g;
                if (!DownHit(p, 0.5f, 1.5f, surf, lift + MarkFloatTol, out var h)) g = float.NaN;
                else if (h.point.y > p.y + MarkSink && h.collider.gameObject.layer != Layer) g = float.PositiveInfinity;
                else g = p.y - h.point.y;
                cache[k] = g;
                return g;
            }
            var tm = mt.localToWorldMatrix;
            var v = mesh.vertices;
            for (int i = 0; i < v.Length; i++) v[i] = tm.MultiplyPoint3x4(v[i]);
            var tris = new List<int>(); var subs = new List<int>();
            for (int s = 0; s < mesh.subMeshCount; s++)
            {
                var t = mesh.GetTriangles(s);
                for (int i = 0; i < t.Length; i += 3)
                {
                    Vector3 nrm = Vector3.Cross(v[t[i + 1]] - v[t[i]], v[t[i + 2]] - v[t[i]]);
                    if (nrm.sqrMagnitude < 1e-12f || Mathf.Abs(nrm.normalized.y) < 0.5f) continue;   // 立った面（路面鋲などの側面）は乗る物でない
                    tris.Add(t[i]); tris.Add(t[i + 1]); tris.Add(t[i + 2]); subs.Add(s);
                }
            }
            // 面の中に入る路面の頂点（上向きの面の頂点）: 1m の格子に区画線の三角形を入れて、三角形ごとに集める
            const float C = 1f;
            var grid = new Dictionary<long, List<int>>();
            long GK(int x, int z) => ((long)x << 32) ^ (uint)z;
            for (int i = 0; i < tris.Count; i += 3)
            {
                Vector3 a = v[tris[i]], b = v[tris[i + 1]], c = v[tris[i + 2]];
                int x0 = Mathf.FloorToInt(Mathf.Min(a.x, b.x, c.x) / C), x1 = Mathf.FloorToInt(Mathf.Max(a.x, b.x, c.x) / C);
                int z0 = Mathf.FloorToInt(Mathf.Min(a.z, b.z, c.z) / C), z1 = Mathf.FloorToInt(Mathf.Max(a.z, b.z, c.z) / C);
                for (int x = x0; x <= x1; x++)
                    for (int z = z0; z <= z1; z++) { if (!grid.TryGetValue(GK(x, z), out var l)) grid[GK(x, z)] = l = new List<int>(); l.Add(i); }
            }
            var inner = new Dictionary<int, List<Vector3>>();
            var rm = rt.localToWorldMatrix;
            var rv = road.vertices; var rtri = road.triangles;
            var top = new HashSet<int>();
            for (int i = 0; i < rtri.Length; i += 3)
            {
                Vector3 n = Vector3.Cross(rv[rtri[i + 1]] - rv[rtri[i]], rv[rtri[i + 2]] - rv[rtri[i]]);
                if (n.sqrMagnitude > 1e-12f && n.normalized.y > 0.5f) { top.Add(rtri[i]); top.Add(rtri[i + 1]); top.Add(rtri[i + 2]); }
            }
            foreach (int vi in top)
            {
                Vector3 q = rm.MultiplyPoint3x4(rv[vi]);
                if (!grid.TryGetValue(GK(Mathf.FloorToInt(q.x / C), Mathf.FloorToInt(q.z / C)), out var l)) continue;
                foreach (int i in l)
                    if (InTri(v[tris[i]], v[tris[i + 1]], v[tris[i + 2]], q.x, q.z, 0.01f, out float y) && Mathf.Abs(q.y - y) < 0.5f)
                    { if (!inner.TryGetValue(i, out var pl)) inner[i] = pl = new List<Vector3>(); pl.Add(new Vector3(q.x, y, q.z)); }
            }
            var pts = new List<Vector3>();
            for (int i = 0; i < tris.Count; i += 3)
            {
                pts.Clear();
                for (int e = 0; e < 3; e++)
                {
                    Vector3 a = v[tris[i + e]], b = v[tris[i + (e + 1) % 3]];
                    int k = Mathf.Max(1, Mathf.CeilToInt(new Vector2(b.x - a.x, b.z - a.z).magnitude / MarkStep));
                    for (int j = 0; j < k; j++) pts.Add(Vector3.Lerp(a, b, j / (float)k));
                }
                if (inner.TryGetValue(i, out var ip)) pts.AddRange(ip);
                bool floating = false; Vector3 bp = default, fp = default; float bd = 0f, fd = 0f;
                foreach (var p in pts)
                {
                    float g = Gap(p);
                    if (float.IsPositiveInfinity(g)) continue;
                    if (float.IsNaN(g)) { if (!floating) { floating = true; fp = p; fd = float.NaN; } continue; }
                    if (-g > MarkSink && -g > bd) { bp = p; bd = -g; }
                    else if (g - lift >= MarkFloatTol && !floating) { floating = true; fp = p; fd = g; }
                }
                int sub = subs[i / 3];
                if (bd > 0f) Add(Kind.MarkBuried, bp, $"sub{sub} {bd:F3}");
                if (floating) Add(Kind.MarkFloat, fp, float.IsNaN(fd) ? $"sub{sub} no surface" : $"sub{sub} {fd:F3}");
            }
            // 表示どうしの重なり（MarkOverlap）: 同じ高さ（MarkLayerTol 以内。線に重ねて塗る物は StackLift 上げてあるので数えない）の上向きの面が 2 枚以上かぶる所を、OverlapCell の格子点で数える。
            // 線どうしのつなぎ目（停止線と外側線など）の小さな重なりは数えず、まとまって OverlapArea 以上かぶる所だけ（矢印と ◇、速度の数字と文字）
            {
                var cov = new Dictionary<long, List<float>>();
                for (int i = 0; i < tris.Count; i += 3)
                {
                    Vector3 a = v[tris[i]], b = v[tris[i + 1]], c = v[tris[i + 2]];
                    Vector3 nn = Vector3.Cross(b - a, c - a);
                    if (nn.sqrMagnitude < 1e-12f || nn.normalized.y < 0.9f) continue;
                    float den = (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x);
                    int x0 = Mathf.CeilToInt(Mathf.Min(a.x, b.x, c.x) / OverlapCell), x1 = Mathf.FloorToInt(Mathf.Max(a.x, b.x, c.x) / OverlapCell);
                    int z0 = Mathf.CeilToInt(Mathf.Min(a.z, b.z, c.z) / OverlapCell), z1 = Mathf.FloorToInt(Mathf.Max(a.z, b.z, c.z) / OverlapCell);
                    if ((long)(x1 - x0 + 1) * (z1 - z0 + 1) > 20000) continue;
                    for (int gx = x0; gx <= x1; gx++)
                        for (int gz = z0; gz <= z1; gz++)
                        {
                            float px = gx * OverlapCell, pz = gz * OverlapCell;
                            float u = ((px - a.x) * (c.z - a.z) - (pz - a.z) * (c.x - a.x)) / den, w = ((b.x - a.x) * (pz - a.z) - (b.z - a.z) * (px - a.x)) / den;
                            if (u <= 1e-4f || w <= 1e-4f || u + w >= 1f - 1e-4f) continue;   // 辺の上（となりの三角形との境）は数えない
                            if (!cov.TryGetValue(GK(gx, gz), out var l)) cov[GK(gx, gz)] = l = new List<float>();
                            l.Add(a.y + u * (b.y - a.y) + w * (c.y - a.y));
                        }
                }
                var over = new List<Vector3>();
                foreach (var kv in cov)
                {
                    var l = kv.Value; if (l.Count < 2) continue;
                    bool ov = false;
                    for (int p = 0; p < l.Count && !ov; p++) for (int q = p + 1; q < l.Count; q++) if (Mathf.Abs(l[p] - l[q]) < MarkLayerTol) { ov = true; break; }
                    if (ov) over.Add(new Vector3((int)(kv.Key >> 32) * OverlapCell, l[0], (int)(uint)(kv.Key & 0xffffffffL) * OverlapCell));
                }
                // 2m 以内の格子点をまとめて、面積が OverlapArea 以上で、幅（まとまりの短い向きの広がり）が OverlapWidth 以上のまとまりごとに 1 件。
                // 細長い重なり（導流帯の先で 2 本の線が寄り合う所など。同じ色の線が 1 本に見えるだけ）は数えない
                var clusters = new List<(Vector3 p, List<Vector3> cells)>();
                foreach (var h in over)
                {
                    int k = clusters.FindIndex(cl => new Vector2(cl.p.x - h.x, cl.p.z - h.z).sqrMagnitude < 4f);
                    if (k < 0) clusters.Add((h, new List<Vector3> { h })); else clusters[k].cells.Add(h);
                }
                foreach (var cl in clusters)
                {
                    float area = cl.cells.Count * OverlapCell * OverlapCell;
                    if (area < OverlapArea) continue;
                    // 短い向きの広がり: 格子点の位置の共分散のいちばん小さい固有値から（一様な帯なら幅 = √12 σ）。1 目の帯でも幅 1 目になるよう目の幅を足す
                    float mx = 0f, mz = 0f; foreach (var c in cl.cells) { mx += c.x; mz += c.z; }
                    mx /= cl.cells.Count; mz /= cl.cells.Count;
                    float sxx = 0f, szz = 0f, sxz = 0f; foreach (var c in cl.cells) { float dx = c.x - mx, dz = c.z - mz; sxx += dx * dx; szz += dz * dz; sxz += dx * dz; }
                    sxx /= cl.cells.Count; szz /= cl.cells.Count; sxz /= cl.cells.Count;
                    float tr = sxx + szz, det = sxx * szz - sxz * sxz, lmin = Mathf.Max(0f, tr * 0.5f - Mathf.Sqrt(Mathf.Max(0f, tr * tr * 0.25f - det)));
                    float width = Mathf.Sqrt(12f * lmin) + OverlapCell;
                    if (width < OverlapWidth) continue;
                    Add(Kind.MarkOverlap, cl.p, $"{area:F2}m2 w{width:F2}");
                }
            }
        }

        /// <summary>MarkOverlap: 格子の目 (m)、同じ高さとみなす差 (m)、数える重なりの面積 (m²)。</summary>
        const float OverlapCell = 0.25f, MarkLayerTol = 0.001f, OverlapArea = 0.5f, OverlapWidth = 0.5f;

        /// <summary>StandAway: 根元 b から水平に 道の半幅＋StandReach 以内に、高さ ±StandDy の中心線（均した後か前）があるか。無ければ理由、あれば null。</summary>
        static string StandAway(AuditCtx ctx, Vector3 b)
        {
            var net = ctx.net; float maxHalf = 0f;
            for (int i = 0; i < net.splineContainer.Splines.Count; i++) maxHalf = Mathf.Max(maxHalf, net.SegmentMaxWidth(i) * 0.5f);
            int id = ctx.Nearest(b, maxHalf + StandReach, k =>
            {
                var p = ctx.pts[k];
                if (Mathf.Abs(p.w.y - b.y) > StandDy && Mathf.Abs(p.rawY - b.y) > StandDy) return false;
                float r = net.SegmentMaxWidth(p.spline) * 0.5f + StandReach;
                return (p.w.x - b.x) * (p.w.x - b.x) + (p.w.z - b.z) * (p.w.z - b.z) <= r * r;
            });
            if (id >= 0) return null;
            int near = ctx.Nearest(b, 200f, null);
            if (near < 0) return "no road";
            var q = ctx.pts[near].w;
            return $"S{ctx.pts[near].spline} dist {new Vector2(q.x - b.x, q.z - b.z).magnitude:F1} dy {b.y - q.y:F2}";
        }

        // つながり: 交差点（枝の端の位置・枝の数・端の重複・重なり）、交差点に入っていない端、点の間隔。データだけを見る
        static void Links(KaidoNetwork net, Matrix4x4 M, System.Action<Kind, Vector3, string> Add)
        {
            var sps = net.splineContainer.Splines;
            var used = new Dictionary<(int, bool), int>();
            for (int ni = 0; ni < net.nodes.Count; ni++)
            {
                var node = net.nodes[ni];
                Vector3 nw = M.MultiplyPoint3x4(node.position);
                if (node.arms.Count < 2) Add(Kind.NodeLoose, nw, $"node{ni} arms {node.arms.Count}");
                bool valid = node.arms.All(a => a != null && a.spline >= 0 && a.spline < sps.Count && sps[a.spline].Count >= 2);
                if (!valid) { Add(Kind.NodeLoose, nw, $"node{ni} bad arm"); continue; }
                // 端の位置 = 交差点 + 右 × ずれ（枝の offset。上下線の対は ±間隔/2）。KaidoNodes.SyncNodes と同じ
                var off = node.arms.Select(a => Mathf.Abs(a.offset)).ToArray();
                foreach (var (a, b, sep) in KaidoNodes.FindPairs(net, node)) off[a] = off[b] = Mathf.Abs(sep) * 0.5f;
                for (int k = 0; k < node.arms.Count; k++)
                {
                    var a = node.arms[k];
                    if (used.TryGetValue((a.spline, a.end), out int other)) Add(Kind.NodeLoose, nw, $"S{a.spline} {(a.end ? "end" : "start")} in node{other} and node{ni}");
                    else used[(a.spline, a.end)] = ni;
                    Vector3 e = KaidoNodes.KnotPosition(net, a.spline, a.end);
                    float dxz = new Vector2(e.x - node.position.x, e.z - node.position.z).magnitude;
                    if (Mathf.Abs(dxz - off[k]) > LinkTol || Mathf.Abs(e.y - node.position.y) > LinkTol)
                        Add(Kind.NodeLoose, nw, $"S{a.spline} {(a.end ? "end" : "start")} {dxz:F2}m (offset {off[k]:F2}) dy {e.y - node.position.y:F2}");
                }
            }
            for (int i = 0; i < net.nodes.Count; i++)
                for (int j = i + 1; j < net.nodes.Count; j++)
                {
                    Vector3 a = net.nodes[i].position, b = net.nodes[j].position;
                    if (new Vector2(a.x - b.x, a.z - b.z).magnitude < NodeDupDist && Mathf.Abs(a.y - b.y) < 3f) Add(Kind.NodeDup, M.MultiplyPoint3x4(a), $"node{i} node{j}");
                }
            // 交差点に入っていない端が、別の道（自分の 幅×2＋10m より離れた所も）の中心線から その端の半幅 より近く、高さも近い
            var polys = new List<(Vector3[] p, float step)>();
            foreach (var sp in sps)
            {
                float len = sp.Count >= 2 ? sp.GetLength() : 0f; int n = Mathf.Max(2, Mathf.CeilToInt(len) + 1);
                var p = new Vector3[n];
                for (int k = 0; k < n; k++) p[k] = sp.Count >= 2 ? (Vector3)sp.EvaluatePosition(sp.ConvertIndexUnit(len * k / (n - 1), PathIndexUnit.Distance, PathIndexUnit.Normalized)) : Vector3.zero;
                polys.Add((p, len / (n - 1)));
            }
            for (int i = 0; i < sps.Count; i++)
            {
                var sp = sps[i];
                if (sp.Count < 2 || sp.Closed) continue;
                foreach (bool end in new[] { false, true })
                {
                    if (used.ContainsKey((i, end))) continue;
                    var A = polys[i].p; Vector3 e = end ? A[A.Length - 1] : A[0];
                    float half = net.SegmentWidthAtEnd(i, end) * 0.5f, gap = net.SegmentMaxWidth(i) * 2f + 10f;
                    bool hit = false;
                    for (int j = 0; j < sps.Count && !hit; j++)
                    {
                        if (sps[j].Count < 2) continue;
                        var B = polys[j].p;
                        for (int k = 0; k < B.Length; k++)
                        {
                            if (j == i && Mathf.Abs((end ? A.Length - 1 : 0) - k) * polys[i].step < gap) continue;
                            if (new Vector2(B[k].x - e.x, B[k].z - e.z).magnitude < half && Mathf.Abs(B[k].y - e.y) < 3f) { Add(Kind.EndLoose, M.MultiplyPoint3x4(e), $"S{i} {(end ? "end" : "start")} on S{j}"); hit = true; break; }
                        }
                    }
                }
            }
            for (int i = 0; i < sps.Count; i++)
            {
                var sp = sps[i]; int n = sp.Count;
                for (int k = 1; k < n + (sp.Closed ? 1 : 0); k++)
                {
                    Vector3 a = (Vector3)sp[k - 1].Position, b = (Vector3)sp[k % n].Position;
                    if ((a - b).magnitude < KnotMinGap) Add(Kind.KnotClose, M.MultiplyPoint3x4(b), $"S{i} k{k % n} {(a - b).magnitude:F2}m");
                }
            }
        }

        // ================= 作り直し・保存 =================
        static readonly string[] CensusNames = { "objects", "meshes", "materials", "free meshes", "free materials" };

        /// <summary>道路網の子の数・使っているメッシュとマテリアルの数・どこにも保存されていないメッシュとマテリアルの数。</summary>
        static int[] Census(KaidoNetwork net)
        {
            var meshes = new HashSet<Mesh>(); var mats = new HashSet<Material>();
            foreach (var mf in net.GetComponentsInChildren<MeshFilter>(true)) if (mf.sharedMesh != null) meshes.Add(mf.sharedMesh);
            foreach (var mc in net.GetComponentsInChildren<MeshCollider>(true)) if (mc.sharedMesh != null) meshes.Add(mc.sharedMesh);
            foreach (var r in net.GetComponentsInChildren<Renderer>(true)) foreach (var m in r.sharedMaterials) if (m != null) mats.Add(m);
            return new[]
            {
                net.GetComponentsInChildren<Transform>(true).Length, meshes.Count, mats.Count,
                Resources.FindObjectsOfTypeAll<Mesh>().Count(m => !EditorUtility.IsPersistent(m) && !m.name.StartsWith(KaidoGenerator.CombinedPrefix)),   // 部品をつないだ検査用の写しは数えない
                Resources.FindObjectsOfTypeAll<Material>().Count(m => !EditorUtility.IsPersistent(m)),
            };
        }

        /// <summary>Leak: 作り直す前（before）より後の方が多い数があれば。</summary>
        static void LeakCheck(KaidoNetwork net, int[] before, List<Finding> list)
        {
            var after = Census(net);
            var grew = new List<string>();
            for (int i = 0; i < after.Length; i++) if (after[i] > before[i]) grew.Add($"{CensusNames[i]} {before[i]}->{after[i]}");
            if (grew.Count > 0) list.Add(new Finding { kind = Kind.Leak, pos = net.transform.position, note = string.Join(", ", grew) });
        }

        /// <summary>2 つの道路網の生成物の違い（無い・余る物、SaveLoadTol を超える位置・頂点のずれ、頂点の数）。同じなら空。
        /// 物は道路網からの道（名前と、同じ名前の兄弟の中の順番。鏡の「Mirror」のように同じ名前が並ぶため）で対応させる。</summary>
        static string MeshDiff(KaidoNetwork x, KaidoNetwork y)
        {
            var sb = new System.Text.StringBuilder();
            // 形のある物（頂点のあるメッシュを持つ物、またはその親）だけが比べる相手。中身の無い入れ物（道が無くなった後の空の「Road Mesh」など）は形でない
            bool HasShape(Transform t) { foreach (var m in t.GetComponentsInChildren<MeshFilter>(true)) if (m.sharedMesh != null && m.sharedMesh.vertexCount > 0) return true; foreach (var m in t.GetComponentsInChildren<MeshCollider>(true)) if (m.sharedMesh != null && m.sharedMesh.vertexCount > 0) return true; return false; }
            Dictionary<string, Transform> Paths(Transform root)
            {
                var d = new Dictionary<string, Transform>();
                void Walk(Transform t, string pre)
                {
                    var seen = new Dictionary<string, int>();
                    foreach (Transform c in t)
                    {
                        seen.TryGetValue(c.name, out int k); seen[c.name] = k + 1;
                        string p = pre + "/" + c.name + "#" + k;
                        d[p] = c; Walk(c, p);
                    }
                }
                Walk(root, "");
                return d;
            }
            var px = Paths(x.transform); var py = Paths(y.transform);
            foreach (var kv in py) if (!px.ContainsKey(kv.Key) && !kv.Key.Contains("/__") && HasShape(kv.Value)) sb.Append($"[{kv.Key} extra]");
            foreach (var kv in px)
            {
                if (kv.Key.Contains("/__")) continue;   // 検査の一時的な物
                if (!py.TryGetValue(kv.Key, out var t2)) { if (HasShape(kv.Value)) sb.Append($"[{kv.Key} missing]"); continue; }
                var t1 = kv.Value;
                if ((t1.localPosition - t2.localPosition).magnitude > SaveLoadTol) sb.Append($"[{kv.Key} moved {(t1.localPosition - t2.localPosition).magnitude:F3}]");
                var m1 = t1.TryGetComponent<MeshFilter>(out var f1) ? f1.sharedMesh : null; var m2 = t2.TryGetComponent<MeshFilter>(out var f2) ? f2.sharedMesh : null;
                if (m1 == null && m2 == null) continue;
                var v1 = m1 != null ? m1.vertices : new Vector3[0]; var v2 = m2 != null ? m2.vertices : new Vector3[0];
                if (v1.Length != v2.Length) { sb.Append($"[{kv.Key} verts {v1.Length}->{v2.Length}]"); continue; }
                float mx = 0f; int at = -1;
                for (int i = 0; i < v1.Length; i++) { float dd = (v1[i] - v2[i]).magnitude; if (dd > mx) { mx = dd; at = i; } }
                if (mx > SaveLoadTol) sb.Append($"[{kv.Key} max {mx:F3} at {(at >= 0 ? v1[at].ToString() : "")}]");
                if (sb.Length > 400) break;
            }
            return sb.ToString();
        }

        /// <summary>SaveLoad: データを書き出して新しい道路網に読み込み、作り直した形が今の形と同じか（シーンの保存・報告ファイルと同じ直列化）。</summary>
        static void SaveLoadCheck(KaidoNetwork net, List<Finding> list)
        {

            var sel = Selection.activeGameObject;
            var go = new GameObject(net.gameObject.name);
            go.transform.SetPositionAndRotation(net.transform.position, net.transform.rotation);
            go.transform.localScale = net.transform.localScale;
            try
            {
                var copy = go.AddComponent<KaidoNetwork>();
                KaidoGenerator.EnsureHierarchy(copy);
                var container = copy.splineContainer;
                EditorJsonUtility.FromJsonOverwrite(EditorJsonUtility.ToJson(net), copy);
                copy.splineContainer = container;
                copy.generatedMesh = copy.generatedColliderMesh = copy.generatedMarkingsMesh = null;
                copy.netId = KaidoGenerator.NewId();
                EditorJsonUtility.FromJsonOverwrite(EditorJsonUtility.ToJson(net.splineContainer), container);
                KaidoGenerator.Regenerate(copy);
                string b = MeshDiff(net, copy);
                if (b.Length > 0) list.Add(new Finding { kind = Kind.SaveLoad, pos = net.transform.position, note = b });
            }
            finally { Object.DestroyImmediate(go); Selection.activeGameObject = sel; }
        }
    }
}
