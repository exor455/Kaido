using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 検査: 生成した道路の壊れ方を探して、場所の一覧にする（Inspector の「検査」）。シーンビューに印を出し、一覧から飛べる。
    /// - 交差点: 路面の穴、裏返った三角形、区画線の浮き・潜り、車道の中の標識、テレインへの潜り
    /// - 区間: テレインへの潜り、交差点の無い交わり（高さが近いのに節点を共有していない＝重なって見える所）、区間どうしの重なり（同じ所に 2 本）
    /// 調べるだけで、データは書き換えない。
    /// </summary>
    public static partial class KaidoAudit
    {
        public enum Kind { Hole, Flip, MarkFloat, MarkBuried, SignInRoad, UnderTerrain, Crossing, Overlap, WalkHole, SideOnRoad, InnerCollapse,
            StandInWalk, BaseFloat, PartOverlap, WalkGap, CurbGap, PierOnRoad, PierLow,
            BaseBuried, StandOnRoad, Intrude, RoadGap, ZFight, StripFlip, SideCollapse, MeshNaN, MeshDegenerate, MeshSliver, UVStretch, IndexOverflow,
            ColliderMissing, ColliderOff, ColliderGhost, FaceWrong, TextWrong, RailOffDeck, NotRepeatable, WalkSpike, SignLevel,
            RoadOffLine, StandAway, NodeLoose, NodeDup, EndLoose, KnotClose, Leak, SaveLoad, TerrainRange, MarkOverlap }

        public class Finding
        {
            public Kind kind;
            public Vector3 pos;      // ワールド座標
            public int node = -1, spline = -1, count = 1;
            public int spline2 = -1;       // 交わり: 相手の区間
            public Vector3 local;          // 交わり: 道路網のローカルの位置
            public string note;            // 何が・どれだけ（調べる人向けの手がかり）
            public string Label()
            {
                bool ja = L10n.Japanese;
                string where = node >= 0 ? $"Node {node}" : spline2 >= 0 ? $"Spline {spline} × {spline2}" : spline >= 0 ? $"Spline {spline}" : "";
                string what;
                switch (kind)
                {
                    case Kind.Hole: what = ja ? "路面の穴" : "Hole in road"; break;
                    case Kind.Flip: what = ja ? "裏返った面" : "Flipped faces"; break;
                    case Kind.MarkFloat: what = ja ? "区画線が浮いている" : "Markings floating"; break;
                    case Kind.MarkBuried: what = ja ? "区画線が路面に潜る" : "Markings buried"; break;
                    case Kind.SignInRoad: what = ja ? "車道の中の標識" : "Sign in the roadway"; break;
                    case Kind.UnderTerrain: what = ja ? "テレインに潜る" : "Under terrain"; break;
                    case Kind.Overlap: what = ja ? "道路が重なっている（同じ所に 2 本）" : "Segments overlap"; break;
                    case Kind.WalkHole: what = ja ? "歩道・沿道の穴（裏返り・抜け）" : "Hole in sidewalk/roadside (flipped or missing)"; break;
                    case Kind.SideOnRoad: what = ja ? "沿道が車道に乗っている（歩道・柵が車道の上）" : "Roadside on the roadway"; break;
                    case Kind.InnerCollapse: what = ja ? "内側の縁がつぶれている（曲がりが道幅に対して急すぎる）" : "Inner edge collapsed (curve too tight for the width)"; break;
                    case Kind.StandInWalk: what = ja ? "横断歩道の歩く帯に立てる物" : "Standing object on the crosswalk path"; break;
                    case Kind.BaseFloat: what = ja ? "立てる物の根元が浮いている" : "Standing object base floating"; break;
                    case Kind.PartOverlap: what = ja ? "立てる物どうしが重なる" : "Standing objects overlap"; break;
                    case Kind.WalkGap: what = ja ? "歩道の継ぎ目の隙間・段" : "Gap or step at a sidewalk seam"; break;
                    case Kind.CurbGap: what = ja ? "縁石が切れて歩道が車道に接する" : "Curb missing between sidewalk and roadway"; break;
                    case Kind.PierOnRoad: what = ja ? "橋脚が下の道路の上" : "Pier on a road below"; break;
                    case Kind.PierLow: what = ja ? "橋脚の桁下が低い（2m 未満）" : "Pier with less than 2 m clearance"; break;
                    case Kind.BaseBuried: what = ja ? "立てる物の根元が埋まっている" : "Standing object base buried"; break;
                    case Kind.StandOnRoad: what = ja ? "車道の上に立てる物" : "Standing object on the roadway"; break;
                    case Kind.Intrude: what = ja ? "部品が別の物にめり込む" : "Part intrudes into another object"; break;
                    case Kind.RoadGap: what = ja ? "路面の継ぎ目の隙間・段" : "Gap or step at a road seam"; break;
                    case Kind.ZFight: what = ja ? "同じ高さで重なる面（ちらつき）" : "Coplanar overlapping faces (z-fighting)"; break;
                    case Kind.StripFlip: what = ja ? "沿道の上面が裏返っている" : "Roadside top face flipped"; break;
                    case Kind.SideCollapse: what = ja ? "沿道の帯の内側がつぶれる（曲がりが急すぎる）" : "Roadside strip collapses on the inside"; break;
                    case Kind.MeshNaN: what = ja ? "メッシュに NaN・無限大" : "NaN/Infinity in mesh"; break;
                    case Kind.MeshDegenerate: what = ja ? "面積ほぼ 0 の三角形" : "Degenerate triangles"; break;
                    case Kind.MeshSliver: what = ja ? "細長すぎる上面の三角形" : "Sliver triangles on top faces"; break;
                    case Kind.UVStretch: what = ja ? "UV の伸び（隣と 4 倍以上違う）" : "UV stretch (4x density change)"; break;
                    case Kind.IndexOverflow: what = ja ? "16bit 索引で頂点が 65k 超え" : "16-bit index overflow"; break;
                    case Kind.ColliderMissing: what = ja ? "歩ける面に当たり判定が無い" : "Walkable surface without collider"; break;
                    case Kind.ColliderOff: what = ja ? "当たり判定が見た目とずれる（5cm 超え）" : "Collider off the surface (>5 cm)"; break;
                    case Kind.ColliderGhost: what = ja ? "見た目の無い所に当たり判定" : "Collider without visible surface"; break;
                    case Kind.FaceWrong: what = ja ? "標識・灯器が車の方を向いていない" : "Sign or signal not facing traffic"; break;
                    case Kind.TextWrong: what = ja ? "路面文字が車線の外・逆向き" : "Road text off its lane or reversed"; break;
                    case Kind.RailOffDeck: what = ja ? "欄干が床版の縁に無い" : "Bridge rail not at the deck edge"; break;
                    case Kind.NotRepeatable: what = ja ? "作り直すと形が変わる" : "Regeneration is not repeatable"; break;
                    case Kind.WalkSpike: what = ja ? "歩道・沿道の縁のとがり" : "Spike on a sidewalk/roadside edge"; break;
                    case Kind.SignLevel: what = ja ? "標識・灯器の高さが路面に合わない" : "Sign or signal head at the wrong height above the road"; break;
                    case Kind.RoadOffLine: what = ja ? "路面が点の線を通らない" : "Road surface off the spline"; break;
                    case Kind.StandAway: what = ja ? "立てる物が道路の高さ・そばに無い" : "Standing object away from its road"; break;
                    case Kind.NodeLoose: what = ja ? "交差点と道路の端がつながっていない" : "Intersection not joined to segment ends"; break;
                    case Kind.NodeDup: what = ja ? "同じ所に交差点が 2 つ" : "Two intersections at one place"; break;
                    case Kind.EndLoose: what = ja ? "道路の端が交差点無しで別の道に接する" : "Segment end touches a road without an intersection"; break;
                    case Kind.KnotClose: what = ja ? "点が近すぎる" : "Knots too close"; break;
                    case Kind.Leak: what = ja ? "作り直すたびに増える物がある" : "Objects grow with each regeneration"; break;
                    case Kind.SaveLoad: what = ja ? "保存して読み込むと形が変わる" : "Save and load changes the shape"; break;
                    case Kind.TerrainRange: what = ja ? "路面がテレインの高さの範囲の外（テレインを合わせられない）" : "Road outside the terrain height range (terrain cannot be fitted)"; break;
                    case Kind.MarkOverlap: what = ja ? "路面の表示が重なっている（矢印と ◇、数字と文字など）" : "Road markings overlap (arrows and diamonds, numbers and text)"; break;
                    default: what = ja ? "交差点の無い交わり（重なり）" : "Roads cross without an intersection"; break;
                }
                return $"{where}  {what}" + (count > 1 ? $" ×{count}" : "");
            }
        }

        static readonly Dictionary<KaidoNetwork, List<Finding>> results = new Dictionary<KaidoNetwork, List<Finding>>();
        public static List<Finding> Get(KaidoNetwork net) => net != null && results.TryGetValue(net, out var l) ? l : null;
        public static void Clear(KaidoNetwork net) { if (net != null) results.Remove(net); }

        const int Layer = 31;   // 検査のあいだだけ使う一時的なコライダーの層

        /// <summary>w（ワールド）の下のテレインの底（高さ 0 の所）の高さ。テレインの外なら NaN。</summary>
        static float TerrainBase(Vector3 w)
        {
            foreach (var t in Terrain.activeTerrains)
            {
                var d = t.terrainData; var o = t.transform.position;
                if (w.x < o.x || w.x > o.x + d.size.x || w.z < o.z || w.z > o.z + d.size.z) continue;
                return o.y;
            }
            return float.NaN;
        }

        static float TerrainY(Vector3 w)
        {
            foreach (var t in Terrain.activeTerrains)
            {
                var d = t.terrainData; var o = t.transform.position;
                if (w.x < o.x || w.x > o.x + d.size.x || w.z < o.z || w.z > o.z + d.size.z) continue;
                return t.SampleHeight(w) + o.y;
            }
            return float.NaN;
        }

        /// <summary>w（ワールド）が、同じ高さ（±3m）の区間の路肩（外側線の外から路面の縁まで）にあるか。</summary>
        static bool OnShoulder(KaidoNetwork net, Matrix4x4 M, Vector3 w)
        {
            Vector3 l = M.inverse.MultiplyPoint3x4(w);
            var sps = net.splineContainer.Splines;
            for (int i = 0; i < sps.Count; i++)
            {
                if (sps[i].Count < 2 || KaidoGenerator.FarXZ(net, i, l, net.SegmentMaxWidth(i) * 0.5f + 1f)) continue;
                SplineUtility.GetNearestPoint(sps[i], (Unity.Mathematics.float3)l, out var np, out float t, 4, 2);
                if (Mathf.Abs(np.y - l.y) > 3f) continue;
                float lat = new Vector2(np.x - l.x, np.z - l.z).magnitude, half = net.SegmentWidthAt(i, t) * 0.5f;
                if (lat >= half - net.SegmentMarkings(i).edgeLineInset - 0.05f && lat <= half + 0.3f) return true;
            }
            return false;
        }

        // 光線は数 mm だけ横へずらして落とす（中心線の上など、三角形の辺のちょうど真上に落とすと PhysX は両側の三角形とも外すことがある）
        static readonly Vector3 RayNudge = new Vector3(0.0031f, 0f, 0.0047f);   // 座標 16000m までの量。それより遠くは座標に比例して大きく（float の刻みの 2 倍ほど）
        static bool Hit(Vector3 p, out RaycastHit h) => Physics.Raycast(new Ray(p + RayNudge * Mathf.Max(1f, Mathf.Max(Mathf.Abs(p.x), Mathf.Abs(p.z)) / 16000f) + Vector3.up * 3f, Vector3.down), out h, 6f, 1 << Layer);   // ずらしは float の刻み（座標に比例）より大きく

        const int SideLayer = 30;   // 沿道の検査のあいだだけ使う一時的なコライダーの層

        /// <summary>
        /// 歩道・沿道の上面の穴: 沿道のメッシュがある所全部（交差点のまわりも区間の途中も）を 0.4m 格子で上から調べ、
        /// 沿道のメッシュに（裏も含めて）当たるのに、表（上を向いた面）では同じ高さに当たらない所を数える（上面が裏返っている・三角形が抜けている）。
        /// 交差点のまわりは Node、それ以外はいちばん近い Spline の所見にまとめる。
        /// </summary>
        static string TriStr(Mesh m, Matrix4x4 tm, int ti) { var tr = m.triangles; if (ti < 0 || ti * 3 + 2 >= tr.Length) return "?"; var v = m.vertices; return $"{tm.MultiplyPoint3x4(v[tr[ti * 3]])}{tm.MultiplyPoint3x4(v[tr[ti * 3 + 1]])}{tm.MultiplyPoint3x4(v[tr[ti * 3 + 2]])}"; }
        static void RoadsideHoles(KaidoNetwork net, List<KaidoNodes.Geometry> geoms, Matrix4x4 M, List<Finding> list)
        {
            var t = net.transform.Find(KaidoNetwork.RoadsideChildName);
            var mesh = t != null ? KaidoGenerator.Combined(t) : null;
            if (mesh == null || mesh.vertexCount == 0) return;
            var go = new GameObject("__KaidoAuditSide") { layer = SideLayer, hideFlags = HideFlags.HideAndDontSave };
            go.transform.SetPositionAndRotation(t.position, t.rotation);
            go.transform.localScale = t.lossyScale;
            go.AddComponent<MeshCollider>().sharedMesh = mesh;
            Physics.SyncTransforms();
            bool back = Physics.queriesHitBackfaces;
            try
            {
                // 調べる格子: 沿道の三角形が（上から見て）かかる 0.4m のマス
                const float S = 0.4f;
                var tm = t.localToWorldMatrix;
                var v = mesh.vertices;
                for (int i = 0; i < v.Length; i++) v[i] = tm.MultiplyPoint3x4(v[i]);
                var cells = new HashSet<long>();
                float yMin = float.MaxValue, yMax = float.MinValue;
                for (int s = 0; s < mesh.subMeshCount; s++)
                {
                    var tri = mesh.GetTriangles(s);
                    for (int i = 0; i < tri.Length; i += 3)
                    {
                        Vector3 a = v[tri[i]], b = v[tri[i + 1]], c = v[tri[i + 2]];
                        yMin = Mathf.Min(yMin, a.y, b.y, c.y); yMax = Mathf.Max(yMax, a.y, b.y, c.y);
                        int x0 = Mathf.FloorToInt(Mathf.Min(a.x, b.x, c.x) / S), x1 = Mathf.FloorToInt(Mathf.Max(a.x, b.x, c.x) / S);
                        int z0 = Mathf.FloorToInt(Mathf.Min(a.z, b.z, c.z) / S), z1 = Mathf.FloorToInt(Mathf.Max(a.z, b.z, c.z) / S);
                        for (int x = x0; x <= x1; x++)
                            for (int z = z0; z <= z1; z++) cells.Add(((long)x << 32) ^ (uint)z);
                    }
                }
                float top = yMax + 1f, dist = yMax - yMin + 2f;

                // 所見のまとめ先: 交差点のまわり（中心から R 以内）は Node、それ以外は近い Spline
                var nodeC = new List<(int gi, Vector3 c, float r)>();
                for (int gi = 0; gi < geoms.Count; gi++)
                {
                    var g = geoms[gi];
                    if (g.approaches.Count < 2) continue;
                    float R = 0f; foreach (var a in g.approaches) R = Mathf.Max(R, a.markTrim + a.half + 8f);
                    nodeC.Add((gi, M.MultiplyPoint3x4(g.center), R));
                }
                List<List<Vector3>> polys = null;
                int Owner(Vector3 p)
                {
                    foreach (var n in nodeC) if (new Vector2(p.x - n.c.x, p.z - n.c.z).sqrMagnitude < n.r * n.r) return n.gi;
                    return -2 - NearestSpline(p);
                }
                // 車道の上に置くのが正しい沿道（サーキットの縁石・センターポール・視線誘導標・乗入れ部・L 形側溝）がある区間
                var onRoadKinds = new HashSet<int>();
                foreach (var sl in net.sideLines)
                    if (sl != null && (sl.type == KaidoNetwork.RoadsideType.CircuitKerb || sl.type == KaidoNetwork.RoadsideType.CenterPole
                        || sl.type == KaidoNetwork.RoadsideType.Delineator || sl.type == KaidoNetwork.RoadsideType.Driveway || (sl.type == KaidoNetwork.RoadsideType.Gutter && sl.variant == 3) || KaidoRoadside.AutoWidth(sl))) onRoadKinds.Add(sl.spline);   // 幅が自動の歩道（中央分離帯）は向かいの車道まで埋める物
                if (net.roadPaints != null) foreach (var rp in net.roadPaints) if (rp != null && rp.target == KaidoNetwork.PaintTarget.CenterPole) onRoadKinds.Add(rp.spline);   // 路面の塗りの中央のポール
                var Mi = M.inverse;
                bool InMedianOpening(Vector3 p)
                {
                    Vector3 l = Mi.MultiplyPoint3x4(p);
                    foreach (var g in geoms)
                        foreach (var mo in g.medians)
                        {
                            var pl = mo.outline; if (pl == null || pl.Count < 3) continue;
                            bool inside = false;
                            for (int i = 0, j = pl.Count - 1; i < pl.Count; j = i++)
                                if ((pl[i].z > l.z) != (pl[j].z > l.z) && l.x < (pl[j].x - pl[i].x) * (l.z - pl[i].z) / (pl[j].z - pl[i].z) + pl[i].x) inside = !inside;
                            if (inside) return true;
                        }
                    return false;
                }
                int NearestSpline(Vector3 p)
                {
                    if (polys == null)
                    {
                        polys = new List<List<Vector3>>();
                        foreach (var sp in net.splineContainer.Splines)
                        {
                            float len = sp.GetLength(); int k = Mathf.Max(2, Mathf.CeilToInt(len / 2f) + 1);
                            var pts = new List<Vector3>();
                            for (int j = 0; j < k; j++) pts.Add(M.MultiplyPoint3x4((Vector3)sp.EvaluatePosition(j / (k - 1f))));
                            polys.Add(pts);
                        }
                    }
                    int best = -1; float bd = float.MaxValue;
                    for (int i = 0; i < polys.Count; i++)
                        foreach (var q in polys[i]) { float d = new Vector2(p.x - q.x, p.z - q.z).sqrMagnitude; if (d < bd) { bd = d; best = i; } }
                    return best;
                }
                var found = new Dictionary<int, Finding>();
                var onRoad = new Dictionary<int, Finding>();

                int done = 0;
                foreach (long key in cells)
                {
                    if (++done % 50000 == 0) EditorUtility.DisplayProgressBar("Kaido", L10n.Japanese ? "検査中…（歩道・沿道）" : "Checking roadside...", 0.7f + 0.1f * done / cells.Count);
                    float x = ((int)(key >> 32) + 0.5f) * S, z = ((int)(key & 0xffffffffL) + 0.5f) * S;
                    var ray = new Ray(new Vector3(x, top, z), Vector3.down);
                    Physics.queriesHitBackfaces = true;
                    if (!Physics.Raycast(ray, out var any, dist, 1 << SideLayer)) continue;
                    Physics.queriesHitBackfaces = false;
                    bool front = Physics.Raycast(ray, out var hit, dist, 1 << SideLayer);
                    if (front && hit.point.y >= any.point.y - 0.05f)
                    {
                        // 車道の上に出ている（縁から 0.3m 以上内側で、路面より上・40cm 以内に沿道の上面がある。ポール類は高いので数えない）
                        if (!Physics.Raycast(ray, out var rd, dist + 2f, 1 << Layer)) continue;
                        float up = hit.point.y - rd.point.y;
                        if (up < 0.01f || up > 0.4f) continue;
                        bool inner = true;
                        foreach (var o in new[] { new Vector3(0.3f, 0, 0), new Vector3(-0.3f, 0, 0), new Vector3(0, 0, 0.3f), new Vector3(0, 0, -0.3f) })
                            if (!Physics.Raycast(new Ray(ray.origin + o, Vector3.down), out var r2, dist + 2f, 1 << Layer) || Mathf.Abs(r2.point.y - rd.point.y) > 0.3f) { inner = false; break; }
                        if (!inner) continue;
                        if (onRoadKinds.Count > 0 && onRoadKinds.Contains(NearestSpline(hit.point))) continue;   // 車道に置く種類の沿道
                        if (InMedianOpening(hit.point)) continue;   // 分離帯の切れ目の舗装の上（分離帯の端・ノーズはその上に載せる物）
                        int ow = Owner(hit.point);
                        Trace?.Invoke(Kind.SideOnRoad, hit.point, $"up {up:F2}");
                        if (onRoad.TryGetValue(ow, out var g2)) g2.count++;
                        else { g2 = ow >= 0 ? new Finding { kind = Kind.SideOnRoad, pos = hit.point, node = ow } : new Finding { kind = Kind.SideOnRoad, pos = hit.point, spline = -2 - ow }; onRoad[ow] = g2; list.Add(g2); }
                        continue;
                    }
                    // 路面の下（縁石を下げた所の底など）は路面が隠すので穴ではない
                    if (Physics.Raycast(ray, out var road, dist + 2f, 1 << Layer) && road.point.y > any.point.y - 0.01f) continue;
                    // 三角形の継ぎ目をちょうど通った光線は表をすり抜けることがあるので、少しずらした 4 本でも確かめる
                    bool covered = false;
                    foreach (var o in new[] { new Vector3(0.03f, 0, 0), new Vector3(-0.03f, 0, 0), new Vector3(0, 0, 0.03f), new Vector3(0, 0, -0.03f) })
                        if (Physics.Raycast(new Ray(ray.origin + o, Vector3.down), out var t2, dist, 1 << SideLayer) && t2.point.y >= any.point.y - 0.05f) { covered = true; break; }
                    if (covered) continue;
                    int own = Owner(any.point);
                    Trace?.Invoke(Kind.WalkHole, any.point, $"back {any.point.y:F2} front {(front ? hit.point.y : float.NaN):F2} road {(road.collider != null ? road.point.y : float.NaN):F2} BT {TriStr(mesh, tm, any.triangleIndex)} FT {(front ? TriStr(mesh, tm, hit.triangleIndex) : "")}");
                    if (found.TryGetValue(own, out var f)) f.count++;
                    else
                    {
                        f = own >= 0 ? new Finding { kind = Kind.WalkHole, pos = any.point, node = own } : new Finding { kind = Kind.WalkHole, pos = any.point, spline = -2 - own };
                        found[own] = f; list.Add(f);
                    }
                }
            }
            finally
            {
                Physics.queriesHitBackfaces = back;
                Object.DestroyImmediate(go);
            }
        }

        /// <summary>検査して結果を覚える（シーンビューの印と Inspector の一覧に出る）。生成済みのメッシュを調べる。</summary>
        public static List<Finding> Run(KaidoNetwork net)
        {
            var list = new List<Finding>();
            results[net] = list;
            bool basic = System.Environment.GetEnvironmentVariable("KAIDO_AUDIT_BASIC") == "1";   // 時間を比べる用: 前からの検査だけ
            if (CheckRepeat && !basic && net.splineContainer != null)
            {
                var census = Census(net);
                RepeatCheck(net, list);   // 作り直しの決定性（先に作り直してから、その形を調べる）
                LeakCheck(net, census, list);
                if (CheckSaveLoad) SaveLoadCheck(net, list);
            }
            var roadT = net.transform.Find(KaidoNetwork.MeshChildName);
            var road = roadT != null ? KaidoGenerator.Combined(roadT) : null;
            if (road == null || net.splineContainer == null) return list;
            var M = net.transform.localToWorldMatrix;
            var go = new GameObject("__KaidoAudit") { layer = Layer, hideFlags = HideFlags.HideAndDontSave };
            go.transform.SetPositionAndRotation(net.transform.position, net.transform.rotation);
            go.transform.localScale = net.transform.lossyScale;
            var mc = go.AddComponent<MeshCollider>(); mc.sharedMesh = road;
            bool autoSync = Physics.autoSyncTransforms;
            Physics.SyncTransforms();
            try
            {
                EditorUtility.DisplayProgressBar("Kaido", L10n.Japanese ? "検査中…" : "Checking...", 0f);
                var geoms = KaidoGenerator.ComputeNodes(net, out var infos);
                var splines = net.splineContainer.Splines;
                // 裏返った上面（法線が下を向く三角形）
                var rv = road.vertices; var rt = road.triangles;
                var flips = new List<Vector3>();
                for (int i = 0; i < rt.Length; i += 3)
                {
                    Vector3 a = rv[rt[i]], b = rv[rt[i + 1]], c = rv[rt[i + 2]];
                    Vector3 n = Vector3.Cross(b - a, c - a);
                    if (n.sqrMagnitude < 1e-10f) continue;
                    if (n.normalized.y < -0.5f) flips.Add(M.MultiplyPoint3x4((a + b + c) / 3f));
                }
                var signs = net.transform.Find(KaidoNetwork.SignsChildName);

                for (int gi = 0; gi < geoms.Count; gi++)
                {
                    if (gi % 20 == 0) EditorUtility.DisplayProgressBar("Kaido", L10n.Japanese ? "検査中…（交差点）" : "Checking intersections...", 0.7f * gi / Mathf.Max(1, geoms.Count));
                    var g = geoms[gi];
                    if (g.approaches.Count < 2) continue;
                    var c = new Dictionary<Kind, Finding>();
                    void Add(Kind k, Vector3 p) { if (c.TryGetValue(k, out var f)) f.count++; else c[k] = new Finding { kind = k, pos = p, node = gi }; }
                    float R = 0f; foreach (var a in g.approaches) R = Mathf.Max(R, a.markTrim + a.half + 2f);
                    Vector3 Cw = M.MultiplyPoint3x4(g.center);
                    foreach (var a in g.approaches)
                    {
                        var sp = splines[a.arm.spline]; float len = sp.GetLength();
                        float half = net.SegmentWidthAtEnd(a.arm.spline, a.arm.end) * 0.5f - 0.25f;   // その端の幅（幅の変わる区間）
                        // 水平の位置と向きは路面を作る帯そのもの（生成と同じ切り詰めの SampleSpline: 急すぎる曲がりのならしは切り詰めで窓が変わる）。帯の外（交差点の面の中）は切り詰めない帯。高さは点の線
                        var st = KaidoMeshBuilder.SampleSpline(sp, Matrix4x4.identity, net.minSegmentLength, net.maxSegmentLength, net.angleThreshold, infos[a.arm.spline].startTrim, infos[a.arm.spline].endTrim, net.SegmentMinRadius(a.arm.spline), null, KaidoMeshBuilder.FlattenHalf(net, a.arm.spline));
                        var stAll = KaidoMeshBuilder.SampleSpline(sp, Matrix4x4.identity, net.minSegmentLength, net.maxSegmentLength, net.angleThreshold, 0f, 0f, net.SegmentMinRadius(a.arm.spline), null, KaidoMeshBuilder.FlattenHalf(net, a.arm.spline));   // 帯の外（交差点の面の中）は切り詰めない帯
                        for (float s = 0.5f; s < Mathf.Min(a.markTrim + 3f, len * 0.5f); s += 0.5f)
                        {
                            float d = a.arm.end ? len - s : s;
                            float t = sp.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Normalized);
                            sp.Evaluate(t, out var pp, out var tan, out _);
                            var sd = st != null && st.Count >= 2 && d >= st[0].distance && d <= st[st.Count - 1].distance ? st : stAll;
                            if (sd != null && sd.Count >= 2) { KaidoMeshBuilder.Interpolate(sd, d, out var sc, out var sf, out _, out _); pp.x = sc.x; pp.z = sc.z; tan = sf; }
                            Vector3 f = (Vector3)tan; if (a.arm.end) f = -f; f.y = 0f;
                            if (f.sqrMagnitude < 1e-8f) continue;
                            Vector3 r = Vector3.Cross(Vector3.up, f.normalized);
                            // 切り口の先で幅が変わる区間は、その場所の幅（狭い方）で調べる
                            float hs = Mathf.Min(half, net.SegmentWidthAt(a.arm.spline, d / len) * 0.5f - 0.25f);
                            for (float l = -hs; l <= hs + 0.01f; l += Mathf.Max(0.5f, hs / 3f))
                            {
                                Vector3 lp0 = (Vector3)pp + r * l;
                                // 切り口より内側（交差点の面の側）は、面の多角形の中だけを数える（幅の違う枝・鋭角の枝の側は面の外になる）
                                if (s < a.trim)
                                {
                                    bool inside = false;
                                    foreach (var pt in g.patches) if (InPoly(pt.polygon, lp0) && EdgeDistXZ(pt.polygon, lp0) >= 0.25f) { inside = true; break; }   // 外周から 0.25m 内側だけ（帯の縁から 0.25m 内側を見るのと同じ。縁の上は座標の誤差で外れる）
                                    if (!inside) continue;
                                    // 面の中は面の高さで調べる（枝の帯が重なる所では、この枝の高さと面の高さが大きく違うことがある）
                                    if (g.cut) lp0.y = KaidoNodes.FaceHeight(net, g, lp0);
                                }
                                Vector3 p = M.MultiplyPoint3x4(lp0);
                                if (!Hit(p, out _)) Add(Kind.Hole, p);   // テレインへの潜りは路面の全部の三角形で見る（FaceChecks）
                            }
                        }
                        foreach (float side in new[] { -1f, 1f })
                        {
                            Vector3 e = a.endPos + a.endRight * (side * (a.half - 0.3f));
                            for (float k = 0.05f; k < 0.96f; k += 0.1f)
                            {
                                Vector3 lp = Vector3.Lerp(g.center, e, k);
                                if (g.cut) lp.y = KaidoNodes.FaceHeight(net, g, lp);
                                Vector3 p = M.MultiplyPoint3x4(lp);
                                // 面の多角形の外（隅切りで削った角など）は舗装しない所なので数えない
                                bool inside = false;
                                foreach (var pt in g.patches) if (InPoly(pt.polygon, lp)) { inside = true; break; }
                                if (!inside) continue;
                                if (!Hit(p, out _)) Add(Kind.Hole, p);
                            }
                        }
                    }
                    foreach (var f in flips) if (new Vector2(f.x - Cw.x, f.z - Cw.z).magnitude < R) Add(Kind.Flip, f);
                    if (signs)
                        foreach (Transform s in signs)
                        {
                            Vector3 w = s.position;
                            if (new Vector2(w.x - Cw.x, w.z - Cw.z).magnitude > R) continue;
                            if (Hit(w, out var sh) && Mathf.Abs(sh.point.y - w.y) < 0.5f && !OnShoulder(net, M, w)) Add(Kind.SignInRoad, w);   // 根元の高さの車道だけ（下を通る車道の上の歩道などは別）。路肩（外側線の外。橋の上の標識はここ）は車道の中としない
                        }
                    list.AddRange(c.Values);
                }

                // 歩道・沿道（交差点のまわりも区間の途中も）: 上から 0.4m 格子で光線を落とし、
                // 沿道の面（裏も含む）には当たるのに、上を向いた面には当たらない所 = 上面が裏返っているか抜けている
                RoadsideHoles(net, geoms, M, list);

                // 立てる物（歩く帯・根元の浮き・重なり）、歩道の継ぎ目・縁石の切れ、橋脚
                var ctx = new AuditCtx(net, geoms, M);
                // 路面のテレインへの潜り: 面のどこも（三角形の頂点・辺の中点・重心）。区画線の浮き・潜りは Invariants の MarksOnRoad
                FaceChecks(net, ctx, list);

                if (!basic) Stands(net, geoms, M, list, ctx);

                // 出来上がりの不変条件（路面が点の線を通る・区画線が面の中まで路面に乗る・交差点と端のつながり・点の間隔）
                Invariants(net, geoms, infos, M, list, ctx);

                // 区間どうしの交差点の無い交わり（同じ高さで中心線が交わる所）
                EditorUtility.DisplayProgressBar("Kaido", L10n.Japanese ? "検査中…（交わり）" : "Checking crossings...", 0.85f);
                var polys = new List<List<Vector3>>();
                var boxes = new List<Rect>();
                for (int i = 0; i < splines.Count; i++)
                {
                    var sp = splines[i]; float len = sp.GetLength();
                    var pts = new List<Vector3>();
                    int n = Mathf.Max(2, Mathf.CeilToInt(len / 3f) + 1);
                    for (int k = 0; k < n; k++) pts.Add((Vector3)sp.EvaluatePosition(sp.ConvertIndexUnit(len * k / (n - 1), PathIndexUnit.Distance, PathIndexUnit.Normalized)));
                    polys.Add(pts);
                    float x0 = float.MaxValue, z0 = float.MaxValue, x1 = float.MinValue, z1 = float.MinValue;
                    foreach (var p in pts) { x0 = Mathf.Min(x0, p.x); z0 = Mathf.Min(z0, p.z); x1 = Mathf.Max(x1, p.x); z1 = Mathf.Max(z1, p.z); }
                    boxes.Add(Rect.MinMaxRect(x0, z0, x1, z1));
                }
                // 区間どうしの重なり: 中心線が両方の半幅の 8 割より近く、高さも近い所が 9m 以上続く（同じ所に引いた 2 本など）。
                // 何本も重なっていても 1 区間につき 1 件（後の方の区間）
                var overlapped = new HashSet<int>();
                for (int i = 0; i < polys.Count; i++)
                    for (int j = i + 1; j < polys.Count; j++)
                    {
                        if (overlapped.Contains(j) || !boxes[i].Overlaps(boxes[j])) continue;
                        float lim = (net.SegmentWidth(i) + net.SegmentWidth(j)) * 0.5f * 0.8f;
                        // 同じ交差点につながる 2 本は、その交差点のそば（25m）を数えない（付け根は近くて当然）
                        var shared = new List<Vector3>();
                        foreach (var node in net.nodes)
                        {
                            bool hi = false, hj = false;
                            foreach (var a in node.arms) { if (a.spline == i) hi = true; if (a.spline == j) hj = true; }
                            if (hi && hj) shared.Add(node.position);
                        }
                        int run = 0; Vector3 first = default; bool found = false;
                        foreach (var p in polys[i])
                        {
                            bool nearShared = false;
                            foreach (var c in shared) if (new Vector2(c.x - p.x, c.z - p.z).magnitude < 25f) { nearShared = true; break; }
                            if (nearShared) { run = 0; continue; }
                            float best = float.MaxValue, dy = 0f;
                            var B = polys[j];
                            for (int b = 0; b + 1 < B.Count; b++)
                            {
                                Vector3 q = Closest(B[b], B[b + 1], p);
                                float dd = new Vector2(q.x - p.x, q.z - p.z).magnitude;
                                if (dd < best) { best = dd; dy = Mathf.Abs(q.y - p.y); }
                            }
                            if (best < lim && dy < 3f) { if (run++ == 0) first = p; if (run >= 4) { found = true; break; } }
                            else run = 0;
                        }
                        if (found) { overlapped.Add(j); list.Add(new Finding { kind = Kind.Overlap, pos = M.MultiplyPoint3x4(first), spline = j }); }
                    }
                // 区間が自分と交わる・重なる（8 の字に引いた・ヘアピンが道幅より急で行きと帰りが重なる・同じ所を往復した）。
                // 線の上で（幅の 2 倍＋10m）以上離れた所どうしだけを比べる（すぐ隣は近くて当然）
                for (int i = 0; i < polys.Count; i++)
                {
                    var A = polys[i]; if (A.Count < 4) continue;
                    float w = net.SegmentWidth(i), step = splines[i].GetLength() / (A.Count - 1);
                    int gap = Mathf.CeilToInt((w * 2f + 10f) / Mathf.Max(0.1f, step));
                    bool crossed = false;
                    for (int a = 0; a + 1 < A.Count && !crossed; a++)
                        for (int b = a + gap; b + 1 < A.Count; b++)
                        {
                            if (!SegX(A[a], A[a + 1], A[b], A[b + 1], out float ta, out float tb)) continue;
                            Vector3 pa = Vector3.Lerp(A[a], A[a + 1], ta), pb = Vector3.Lerp(A[b], A[b + 1], tb);
                            if (Mathf.Abs(pa.y - pb.y) > 3f) continue;
                            // 端どうしが出会う所（輪の継ぎ目）は交わりではない
                            if (new Vector2(pa.x - A[0].x, pa.z - A[0].z).magnitude < w + 2f || new Vector2(pa.x - A[A.Count - 1].x, pa.z - A[A.Count - 1].z).magnitude < w + 2f) continue;
                            list.Add(new Finding { kind = Kind.Crossing, pos = M.MultiplyPoint3x4(pa), spline = i, spline2 = i, local = pa });
                            crossed = true; break;
                        }
                    if (crossed || overlapped.Contains(i)) continue;
                    int run = 0; Vector3 first = default;
                    // 閉じた輪（始点と終点が同じ所）は継ぎ目の向こうも隣（線に沿った近さを輪で数える）
                    bool ring = new Vector2(A[0].x - A[A.Count - 1].x, A[0].z - A[A.Count - 1].z).magnitude < 0.1f;
                    for (int a = 0; a < A.Count; a++)
                    {
                        float best = float.MaxValue, dy = 0f;
                        for (int b = 0; b + 1 < A.Count; b++)
                        {
                            int ab = Mathf.Abs(b - a);
                            if (ring) ab = Mathf.Min(ab, A.Count - 1 - ab);
                            if (ab < gap) continue;
                            Vector3 q = Closest(A[b], A[b + 1], A[a]);
                            float dd = new Vector2(q.x - A[a].x, q.z - A[a].z).magnitude;
                            if (dd < best) { best = dd; dy = Mathf.Abs(q.y - A[a].y); }
                        }
                        if (best < w * 0.8f && dy < 3f) { if (run++ == 0) first = A[a]; if (run >= 4) { list.Add(new Finding { kind = Kind.Overlap, pos = M.MultiplyPoint3x4(first), spline = i }); break; } }
                        else run = 0;
                    }
                }
                // 内側の縁がつぶれた区間: 中心線の曲がりの半径が道の半幅より小さい所が続き、そこで合わせて 150° 以上曲がる
                // （小さすぎる輪・道幅より急なヘアピン。内側の縁が中心を越えて、路面が円盤のように詰まる）。1 区間につき 1 件
                for (int i = 0; i < splines.Count; i++)
                {
                    var sp = splines[i]; float len = sp.GetLength();
                    if (sp.Count < 2 || len < 3f) continue;
                    int n = Mathf.CeilToInt(len);
                    var q = new Vector2[n + 1]; var q3 = new Vector3[n + 1];
                    for (int k = 0; k <= n; k++) { q3[k] = (Vector3)sp.EvaluatePosition(sp.ConvertIndexUnit(len * k / n, PathIndexUnit.Distance, PathIndexUnit.Normalized)); q[k] = new Vector2(q3[k].x, q3[k].z); }
                    float turn = 0f; Vector3 first = default;
                    for (int k = 1; k < n; k++)
                    {
                        float half = net.SegmentWidthAt(i, k / (float)n) * 0.5f;
                        if (KaidoStroke.Circumradius(q[k - 1], q[k], q[k + 1]) >= half) { turn = 0f; continue; }
                        if (turn == 0f) first = q3[k];
                        turn += Mathf.Abs(Vector2.SignedAngle(q[k] - q[k - 1], q[k + 1] - q[k]));
                        if (turn >= 150f) { list.Add(new Finding { kind = Kind.InnerCollapse, pos = M.MultiplyPoint3x4(first), spline = i }); break; }
                    }
                }
                var nodeEnds = new HashSet<(int, int)>();   // 同じ交差点につながる区間の組（端どうしの交わりは数えない）
                foreach (var node in net.nodes)
                    foreach (var a in node.arms) foreach (var b in node.arms) if (a.spline != b.spline) nodeEnds.Add((a.spline, b.spline));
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
                                if (Mathf.Abs(pa.y - pb.y) > 3f) continue;   // 高さが離れていれば立体交差
                                // 交差点のそば（つながっている端の近く）は数えない
                                if (nodeEnds.Contains((i, j)))
                                {
                                    bool nearNode = false;
                                    foreach (var node in net.nodes) if (Vector3.Distance(node.position, pa) < 15f) { nearNode = true; break; }
                                    if (nearNode) continue;
                                }
                                list.Add(new Finding { kind = Kind.Crossing, pos = M.MultiplyPoint3x4(pa), spline = i, spline2 = j, local = pa });
                            }
                    }
            }
            finally
            {
                Object.DestroyImmediate(go);
                Physics.autoSyncTransforms = autoSync;
                EditorUtility.ClearProgressBar();
            }
            SceneView.RepaintAll();
            return list;
        }

        const float MarkSink = 0.004f;      // 区画線の面が路面よりこれ以上下なら潜り
        const float MarkFloatTol = 0.05f;   // 区画線の面が路面＋浮かせ量よりこれ以上上なら浮き（線は格子の折れ目で沈まないようさらに 1.5cm 浮かせる）
        const float TerrainSink = 0.05f;    // テレインが路面よりこれ以上上なら潜り

        /// <summary>三角形の面の上の調べる点: 頂点・辺の中点・重心（頂点だけでは、辺の途中・面の中が潜る・浮くのを拾えない）。</summary>
        static readonly Vector3[] facePts = new Vector3[7];
        /// inset: 縁の点を重心の側へこれだけ寄せる（路面の縁・端とちょうど同じ所に乗る印の頂点で、光線が路面の外をすり抜けないように）。
        static Vector3[] FacePoints(Vector3 a, Vector3 b, Vector3 c, float inset = 0f)
        {
            facePts[0] = a; facePts[1] = b; facePts[2] = c;
            facePts[3] = (a + b) * 0.5f; facePts[4] = (b + c) * 0.5f; facePts[5] = (c + a) * 0.5f;
            Vector3 g = (a + b + c) / 3f; facePts[6] = g;
            if (inset > 0f) for (int i = 0; i < 6; i++) { Vector3 d = g - facePts[i]; float m = d.magnitude; if (m > 1e-6f) facePts[i] += d * (Mathf.Min(inset, m * 0.5f) / m); }
            return facePts;
        }

        /// <summary>
        /// 面全体の検査（1 つの規則: 面のどこも）。三角形ごとに頂点・辺の中点・重心を調べ、1 点でも外れたらその三角形を 1 件と数える。
        /// 区画線（MarkFloat・MarkBuried）は同じ規則を辺の上と面の中の路面の頂点まで広げた KaidoAuditInvariants の MarksOnRoad が見る（許しはここの MarkSink・MarkFloatTol）。
        /// - 路面（UnderTerrain）: 上を向いた三角形の上にテレインが TerrainSink 以上出る
        /// まとめ先は交差点のまわりは Node、それ以外は近い Spline。
        /// </summary>
        static void FaceChecks(KaidoNetwork net, AuditCtx ctx, List<Finding> list)
        {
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

            // ---- 路面のテレインへの潜り ----
            TerrainChecks(net, Add);
        }

        /// <summary>路面のテレインへの潜りだけを数える（UnderTerrain の件数）。試験で「テレインを道に合わせる」の後に見る（路面はテレインによらないので作り直さなくてよい）。</summary>
        public static int UnderTerrain(KaidoNetwork net)
        {
            int n = 0;
            TerrainChecks(net, (k, p, note) => { if (k == Kind.UnderTerrain) n++; });
            return n;
        }

        static void TerrainChecks(KaidoNetwork net, System.Action<Kind, Vector3, string> Add)
        {
            if (Terrain.activeTerrains.Length == 0) return;
            var zones = KaidoTerrainTool.NoFitZones(net);   // 「テレインを合わせない」範囲はテレインを路面に合わせないので数えない
            foreach (var mf in Filters(net, KaidoNetwork.MeshChildName))
            {
                var W = mf.transform.localToWorldMatrix; var v = mf.sharedMesh.vertices; var t = mf.sharedMesh.triangles;
                for (int i = 0; i < v.Length; i++) v[i] = W.MultiplyPoint3x4(v[i]);
                for (int i = 0; i < t.Length; i += 3)
                {
                    Vector3 a = v[t[i]], b = v[t[i + 1]], c = v[t[i + 2]];
                    var nn = Vector3.Cross(b - a, c - a);
                    if (nn.sqrMagnitude < 1e-10f || nn.normalized.y < 0.5f) continue;   // 上を向いた面だけ（縁の側面・床版の下は地面に入ってよい）
                    if (zones.Count > 0 && KaidoTerrainTool.InNoFit(zones, (a + b + c) / 3f)) continue;
                    float worst = 0f; Vector3 wp = default; bool below = false;
                    foreach (var w in FacePoints(a, b, c))
                    {
                        float ty = TerrainY(w);
                        if (!float.IsNaN(ty) && ty - w.y > TerrainSink && ty - w.y > worst) { worst = ty - w.y; wp = w; below = w.y < TerrainBase(w) - TerrainSink; }
                    }
                    // テレインの底（高さ 0）より下の路面は「テレインを道に合わせる」でも出せない（テレインは底より下げられない）ので、別の所見で知らせる
                    if (worst > 0f) Add(below ? Kind.TerrainRange : Kind.UnderTerrain, wp, $"{worst:F2}");
                }
            }
        }


        /// <summary>点 p から多角形の外周までの水平の距離。</summary>
        static float EdgeDistXZ(List<Vector3> poly, Vector3 p)
        {
            float best = float.MaxValue;
            for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++)
            {
                Vector2 a = new Vector2(poly[j].x, poly[j].z), e = new Vector2(poly[i].x, poly[i].z) - a, q = new Vector2(p.x, p.z);
                float t = e.sqrMagnitude > 1e-12f ? Mathf.Clamp01(Vector2.Dot(q - a, e) / e.sqrMagnitude) : 0f;
                best = Mathf.Min(best, (a + e * t - q).magnitude);
            }
            return best;
        }
        static bool InPoly(List<Vector3> poly, Vector3 p)
        {
            bool c = false;
            for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++)
                if (((poly[i].z > p.z) != (poly[j].z > p.z)) && (p.x < (poly[j].x - poly[i].x) * (p.z - poly[i].z) / (poly[j].z - poly[i].z) + poly[i].x)) c = !c;
            return c;
        }

        static Vector3 Closest(Vector3 a, Vector3 b, Vector3 p)
        {
            Vector2 ab = new Vector2(b.x - a.x, b.z - a.z), ap = new Vector2(p.x - a.x, p.z - a.z);
            float t = ab.sqrMagnitude > 1e-8f ? Mathf.Clamp01(Vector2.Dot(ap, ab) / ab.sqrMagnitude) : 0f;
            return Vector3.Lerp(a, b, t);
        }

        /// <summary>XZ 平面の線分の交わり（端を少し除く）。</summary>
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

        /// <summary>シーンビューに印（紫の輪と番号）。KaidoSceneLabels が道路網を選んでいる間に呼ぶ。</summary>
        public static void DrawMarkers(KaidoNetwork net, Camera cam)
        {
            var list = Get(net);
            if (list == null) return;
            Handles.color = new Color(0.9f, 0.2f, 1f, 1f);
            for (int i = 0; i < list.Count; i++)
            {
                var f = list[i];
                if (!KaidoSceneLabels.InView(cam, f.pos, KaidoSceneLabels.LabelViewDistance)) continue;
                float size = Mathf.Max(1.2f, HandleUtility.GetHandleSize(f.pos) * 0.2f);
                Handles.DrawWireDisc(f.pos + Vector3.up * 0.3f, Vector3.up, size);
                Handles.DrawLine(f.pos, f.pos + Vector3.up * 3f);
                Handles.Label(f.pos + Vector3.up * 3.3f, $"#{i + 1}", EditorStyles.whiteBoldLabel);
            }
        }

        /// <summary>シーンビューをその場所へ。</summary>
        public static void Frame(Finding f)
        {
            var v = SceneView.lastActiveSceneView;
            if (v == null) return;
            v.LookAt(f.pos, v.rotation, 25f);
        }
    }
}
