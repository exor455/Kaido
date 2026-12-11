using System;
using System.Collections.Generic;
using System.IO;
using UnityEditor;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.Splines;
using Unity.Mathematics;

namespace KaidoTool.Editor
{
    /// <summary>地形を変更する前の状態。TerrainData ごとに領域と値を持つ。</summary>
    public class KaidoTerrainBackup : ScriptableObject
    {
        [Serializable]
        public struct Tree
        {
            public Vector3 position;
            public float widthScale, heightScale, rotation;
            public Color32 color, lightmapColor;
            public int prototypeIndex;
        }

        [Serializable]
        /// <summary>変更したセルだけを (index, 元の値) で持つ。index は領域内の y*w+x（草は layer*w*h+index、Splat は index*layers+layer）。</summary>
        public class Entry
        {
            public TerrainData data;
            public int hx, hy, hw, hh;
            public int[] hIdx; public float[] hVal;
            public int dx, dy, dw, dh, detailLayers;
            public int[] dIdx; public int[] dVal;
            public int ax, ay, aw, ah, alphaLayers;
            public int[] aIdx; public float[] aVal;
            public Tree[] removedTrees;
        }

        public List<Entry> entries = new List<Entry>();
    }

    /// <summary>
    /// 地形合わせはシーン内の全道路と交差点をまとめて 1 回で適用する。
    /// 道路ごとに別々にかけると、後からかけた道路の Falloff が先に平らにした道路を元の高さへ戻してしまうため。
    /// </summary>
    public static class KaidoTerrainTool
    {
        public const string BackupName = "_terrain_backup";

        /// <summary>路面 1 本分。pts の周囲 half m が路面、polygon があればその内側も路面。</summary>
        public class Line
        {
            public List<Vector3> pts;        // ワールド座標の折れ線（高さ込み）
            public List<Vector3> polygon;    // 閉じた路面ポリゴン（交差点）。高さは頂点ごと
            public Vector3 polygonCenter;    // 扇形の中心（路面メッシュと同じ三角形分割で高さを補間する）
            public float polygonY;
            public System.Func<float, float, float> faceY;   // 面の中の高さ（ワールドの x, z → y）。null なら扇形の三角形で補間
            public float half, shoulder, falloff, heightOffset;
            public float slope;              // 法面の勾配（rise/run）。肩の外から距離 e のテレインは路面 ± slope × e に収める。0 なら収めない
            public float slopeWidth;         // 法面の最大幅 (m)。0 なら法面なし
            public float reach;              // 肩の外で地形を変える帯の幅（falloff 以上。法面の終わり＋falloff。BandReach）
            public Daylight day;             // 法面の終わる所（線に沿って決める。BandReach）。null なら法面なし
            public float[] capEnd, capCorr;  // open の端の先（道に沿って外へ）の法面の終わりと、そこで動かす量（Daylight と同じ意味）。[0] = 始点、[1] = 終点
            public bool removeTrees, removeDetails, paintSplat;
            public int splatLayer;
            public bool cutOnly;             // 橋の上: 路面より上に出たテレインを削るだけ（盛らない。谷や下の道路はそのまま）
            public bool openStart, openEnd;  // 端が合わせ方の違う範囲（橋・「テレインを合わせない」）との境: 四角く切り、その先は道に沿って元の地形へなだらかに戻す（丸い端で隣の範囲へ食い込まない）
        }

        /// <summary>
        /// 法面の終わる所を線に沿って並べた表。線の点ごと・左右ごとに、肩の外から法面の終わりまでの距離 end と、
        /// そこで法面が元の地形（なだらかにつないだ高さ）を動かす量 corr (m)。end より先は corr を falloff の幅で 0 へ戻す。
        /// </summary>
        public class Daylight
        {
            public float[] cum;   // pts[s] までの水平の長さ
            public float[] u;     // 表の点の、線に沿った位置
            public float[] end, corr;   // [k * 2 + side]（side 0 = 左、1 = 右）

            public void At(float at, int side, out float e, out float c)
            {
                int n = u.Length;
                if (n == 0) { e = 0f; c = 0f; return; }
                int lo = 0, hi = n - 1;
                if (at <= u[0]) hi = 0;
                else if (at >= u[n - 1]) lo = n - 1;
                else while (hi - lo > 1) { int m = (lo + hi) >> 1; if (u[m] <= at) lo = m; else hi = m; }
                float t = hi == lo ? 0f : Mathf.InverseLerp(u[lo], u[hi], at);
                e = Mathf.Lerp(end[lo * 2 + side], end[hi * 2 + side], t);
                c = Mathf.Lerp(corr[lo * 2 + side], corr[hi * 2 + side], t);
            }
        }

        /// <summary>区間 spline の距離 d が「テレインを合わせない」を塗った範囲（roadPaints の NoTerrain）の中か。</summary>
        public static bool NoFit(KaidoNetwork net, int spline, float d, float len)
        {
            if (net.roadPaints == null) return false;
            foreach (var p in net.roadPaints)
                if (p != null && p.target == KaidoNetwork.PaintTarget.NoTerrain && p.spline == spline && d >= Mathf.Min(p.from, p.to) * len && d <= Mathf.Max(p.from, p.to) * len) return true;
            return false;
        }

        /// <summary>
        /// 折れ線を、合わせる所（kind 0）・橋の上（1、削るだけ）・「テレインを合わせない」範囲（2、何もしない）に分ける。
        /// 境は距離で求めた点を両方に入れて続け、境で切れた端は open にする（橋も範囲の端までが橋。地面に付くまで橋にしてあるので端を盛らない）。
        /// </summary>
        const float JoinTol = 0.3f;

        static List<(List<Vector3> pts, int kind, bool openStart, bool openEnd)> FitRuns(KaidoNetwork net, int spline, List<KaidoMeshBuilder.Sample> strip, int from, int to, float lat)
        {
            float len = net.splineContainer.Splines[spline].GetLength();
            int KindAt(float d) => NoFit(net, spline, d, len) ? 2 : KaidoGradeSep.OnBridge(net, spline, d, len, 0f) ? 1 : 0;
            var runs = new List<(List<Vector3> pts, int kind, bool openStart, bool openEnd)>();
            // 見る点: 路面の行と、範囲（「テレインを合わせない」・橋）の中ほど（行の間に収まる短い範囲も拾う）
            var items = new List<(float d, Vector3 p)>();
            for (int k = from; k <= to; k++) items.Add((strip[k].distance, strip[k].pos + strip[k].right * lat));
            float d0 = strip[from].distance, d1 = strip[to].distance;
            var mids = new List<float>();
            if (net.roadPaints != null) foreach (var rp in net.roadPaints) if (rp != null && rp.target == KaidoNetwork.PaintTarget.NoTerrain && rp.spline == spline) mids.Add((rp.from + rp.to) * 0.5f * len);
            var sg = net.Segment(spline); if (sg != null && sg.bridges != null) foreach (var br0 in sg.bridges) mids.Add((br0.x + br0.y) * 0.5f * len);
            foreach (float md in mids)
                if (md > d0 && md < d1) { KaidoMeshBuilder.Interpolate(strip, md, out var mp, out _, out var mr, out _); items.Add((md, mp + mr * lat)); }
            items.Sort((x, y) => x.d.CompareTo(y.d));
            int prev = -1; float pd = 0f;
            foreach (var s in items)
            {
                int kind = KindAt(s.d);
                if (prev < 0) runs.Add((new List<Vector3>(), kind, false, false));
                else if (kind != prev)
                {
                    // 境（前の種類が続く最後の距離）を二分で探し、その点で前の折れ線を閉じて次を始める
                    float lo = pd, hi = s.d;
                    for (int it = 0; it < 16; it++) { float m = (lo + hi) * 0.5f; if (KindAt(m) == prev) lo = m; else hi = m; }
                    float bd = (lo + hi) * 0.5f;
                    KaidoMeshBuilder.Interpolate(strip, bd, out var bp, out _, out var br, out _);
                    Vector3 b = bp + br * lat;
                    // 境が点のすぐそば（JoinTol 内）なら、その点を境の点に置き換える（長さ 0 に近い線は向きが決まらず、端の先の法面が外れる）
                    var last = runs[runs.Count - 1];
                    if (bd - pd < JoinTol && last.pts.Count > 1) last.pts[last.pts.Count - 1] = b; else last.pts.Add(b);
                    last.openEnd = true; runs[runs.Count - 1] = last;
                    runs.Add((new List<Vector3> { b }, kind, true, false));
                    if (s.d - bd < JoinTol) { prev = kind; pd = s.d; continue; }
                }
                runs[runs.Count - 1].pts.Add(s.p);
                prev = kind; pd = s.d;
            }
            return runs;
        }

        /// <summary>「テレインを合わせない」を塗った範囲の路面（ワールドの中心の折れ線と半幅）。テレイン合わせ（路面の上限）と検査（路面の潜り）が外す。</summary>
        public static List<(List<Vector3> pts, float half)> NoFitZones(KaidoNetwork net)
        {
            var res = new List<(List<Vector3> pts, float half)>();
            if (net == null || net.roadPaints == null || net.splineContainer == null) return res;
            var container = net.splineContainer;
            foreach (var p in net.roadPaints)
            {
                if (p == null || p.target != KaidoNetwork.PaintTarget.NoTerrain || p.spline < 0 || p.spline >= container.Splines.Count) continue;
                var sp = container.Splines[p.spline];
                float len = sp.GetLength();
                var strip = KaidoMeshBuilder.SampleSpline(sp, net.transform.localToWorldMatrix, net.minSegmentLength, net.maxSegmentLength, net.angleThreshold, 0f, 0f, net.SegmentMinRadius(p.spline), null, KaidoMeshBuilder.FlattenHalf(net, p.spline));
                if (strip == null || strip.Count < 2) continue;
                float a = Mathf.Min(p.from, p.to) * len, b = Mathf.Max(p.from, p.to) * len;
                var pts = new List<Vector3>();
                KaidoMeshBuilder.Interpolate(strip, a, out var pa, out _, out _, out _); pts.Add(pa);
                foreach (var q in strip) if (q.distance > a && q.distance < b) pts.Add(q.pos);
                KaidoMeshBuilder.Interpolate(strip, b, out var pb, out _, out _, out _); pts.Add(pb);
                res.Add((pts, net.SegmentMaxWidth(p.spline) * 0.5f + KaidoTurnLanes.MaxExtra(net, p.spline) + KaidoBusBays.MaxWidth(net, p.spline)));
            }
            return res;
        }

        /// <summary>点 w が範囲 zones の路面の上か下か（範囲の両端の間で、水平に半幅の内、高さの差 3m 未満）。</summary>
        public static bool InNoFit(List<(List<Vector3> pts, float half)> zones, Vector3 w)
        {
            var q = new Vector2(w.x, w.z);
            foreach (var (pts, half) in zones)
                for (int k = 0; k + 1 < pts.Count; k++)
                {
                    Vector2 a = new Vector2(pts[k].x, pts[k].z), ab = new Vector2(pts[k + 1].x, pts[k + 1].z) - a;
                    float raw = ab.sqrMagnitude > 1e-8f ? Vector2.Dot(q - a, ab) / ab.sqrMagnitude : 0f;
                    if ((k == 0 && raw < 0f) || (k + 2 == pts.Count && raw > 1f)) continue;   // 範囲の端の先は外
                    float t = Mathf.Clamp01(raw);
                    if ((a + ab * t - q).magnitude <= half && Mathf.Abs(Mathf.Lerp(pts[k].y, pts[k + 1].y, t) - w.y) < 3f) return true;
                }
            return false;
        }

        public static string BackupPath(Scene scene) => KaidoGenerator.AssetPath(scene, BackupName);
        public static bool HasBackup(Scene scene) => AssetDatabase.LoadAssetAtPath<KaidoTerrainBackup>(BackupPath(scene)) != null;

        /// <summary>シーン内の全ネットワーク（道路と交差点）で地形を合わせる。既に合わせてあれば元に戻してからやり直す。</summary>
        public static void FlattenAll(Scene scene)
        {
            bool restored = RestoreTerrain(scene);
            var nets = new List<KaidoNetwork>();
            foreach (var net in KaidoGenerator.FindNetworks(scene))
            {
                if (net.splineContainer == null || !net.isActiveAndEnabled) continue;   // 非表示の道路網は地形を変えない
                KaidoGenerator.RegenerateChanged(net);   // 路面のメッシュを今の道路に（下でテレインの上限に使う）
                nets.Add(net);
            }
            var backup = Fit(nets, out bool any);
            if (!any) { Debug.LogWarning("Kaido: no roads in scene"); if (restored) RegenerateAll(scene); return; }
            if (backup == null) { if (restored) RegenerateAll(scene); return; }
            Directory.CreateDirectory(Path.GetDirectoryName(BackupPath(scene)));
            AssetDatabase.CreateAsset(backup, BackupPath(scene));
            AssetDatabase.SaveAssets();
            RegenerateAll(scene);
        }

        /// <summary>
        /// テレインを道路網 nets（路面のメッシュは作ってあること）に合わせる。返り値は元の高さ（保存はしない。テレインが変わらなければ null）。
        /// any = 合わせる道路があった。「テレインを道に合わせる」（FlattenAll）と試験（合わせた後に路面が潜らないか）が使う。
        /// </summary>
        public static KaidoTerrainBackup Fit(IList<KaidoNetwork> nets, out bool any, bool full = true)
        {
            var lines = new List<Line>();
            var roof = new List<Roof>();
            foreach (var net in nets)
            {
                int roof0 = roof.Count;
                AddRoof(net, roof);
                // 「テレインを合わせない」範囲の路面は上限にもしない（削りも盛りもしない）
                var zones = NoFitZones(net);
                if (zones.Count > 0)
                    for (int r = roof.Count - 1; r >= roof0; r--)
                        if (InNoFit(zones, (roof[r].a + roof[r].b + roof[r].c) / 3f)) roof.RemoveAt(r);
                var geoms = KaidoGenerator.ComputeNodes(net, out var infos);
                var container = net.splineContainer;
                for (int i = 0; i < container.Splines.Count; i++)
                {
                    // 道路メッシュと同じ分割で折れ線にする。メッシュは分割点の間を直線で結ぶので、地形もその直線に合わせる
                    // （スプラインの正確な高さに合わせると、尾根で道路が埋まり谷で浮く）
                    var strip = KaidoMeshBuilder.SampleSpline(container.Splines[i], net.transform.localToWorldMatrix,
                        net.minSegmentLength, net.maxSegmentLength, net.angleThreshold, infos[i].startTrim, infos[i].endTrim, net.SegmentMinRadius(i), null, KaidoMeshBuilder.FlattenHalf(net, i));
                    if (strip == null) continue;
                    // 橋の上は路面より上のテレインを削るだけ（盛らない）、「テレインを合わせない」範囲は何もしない。境で折れ線を分ける
                    foreach (var (pts, kind, os, oe) in FitRuns(net, i, strip, 0, strip.Count - 1, 0f))
                    {
                        if (pts.Count < 2 || kind == 2) continue;
                        bool bridge = kind == 1;
                        lines.Add(new Line
                        {
                            pts = pts, openStart = os, openEnd = oe, half = net.SegmentMaxWidth(i) * 0.5f + KaidoTurnLanes.MaxExtra(net, i) + KaidoBusBays.MaxWidth(net, i), shoulder = net.terrainShoulder, falloff = net.terrainFalloff, slope = net.terrainSlope, slopeWidth = net.terrainSlopeWidth, heightOffset = net.terrainHeightOffset,
                            removeTrees = !bridge && net.removeTrees, removeDetails = !bridge && net.removeDetails, paintSplat = !bridge && net.paintSplat, splatLayer = net.splatLayerIndex, cutOnly = bridge,
                        });
                    }
                    AddSideLines(net, i, strip, lines);
                }
                foreach (var g in geoms)
                foreach (var patch in g.patches)
                {
                    if (patch.polygon.Count < 3) continue;
                    // 合わせ方はつながる道の端と同じ: 1 本でも合わせる道なら合わせる。全部が橋なら削るだけ、全部が「テレインを合わせない」なら何もしない
                    int nodeKind = 2;
                    foreach (var ap in g.approaches)
                    {
                        int sa = ap.arm.spline; if (sa < 0 || sa >= net.splineContainer.Splines.Count) continue;
                        float la = net.splineContainer.Splines[sa].GetLength(), da = ap.arm.end ? la : 0f;
                        int ka = NoFit(net, sa, da, la) ? 2 : KaidoGradeSep.OnBridge(net, sa, da, la, 0f) ? 1 : 0;
                        nodeKind = Mathf.Min(nodeKind, ka);
                    }
                    if (g.approaches.Count > 0 && nodeKind == 2) continue;
                    bool nodeBridge = g.approaches.Count > 0 && nodeKind == 1;
                    // 交差点の角の歩道: つながる区間の歩道の幅だけパッチの周りも路面の高さにする
                    float walk = 0f;
                    foreach (var ap in g.approaches)
                    foreach (var r in net.sideLines)
                        if (r != null && r.type == KaidoNetwork.RoadsideType.Sidewalk && r.spline == ap.arm.spline)
                            walk = Mathf.Max(walk, r.offset + KaidoRoadside.SidewalkWidth(r) + 0.2f);
                    var poly = new List<Vector3>(patch.polygon.Count);
                    foreach (var p in patch.polygon) poly.Add(net.transform.TransformPoint(p));
                    var ring = new List<Vector3>(poly) { poly[0] };
                    // 中心からの輪の面（patch.fan）は、路面メッシュと同じ高さの式（枝の縦断を混ぜた高さ）で合わせる
                    var tr = net.transform; var gg = g;
                    System.Func<float, float, float> faceY = null;
                    if (patch.fan) faceY = (x, z) => { var lp = tr.InverseTransformPoint(new Vector3(x, 0f, z)); lp.y = KaidoNodes.FaceHeight(net, gg, lp); return tr.TransformPoint(lp).y; };
                    lines.Add(new Line
                    {
                        pts = ring, polygon = poly, polygonCenter = net.transform.TransformPoint(patch.center), polygonY = net.transform.TransformPoint(patch.center).y, half = walk, faceY = faceY,
                        shoulder = net.terrainShoulder, falloff = net.terrainFalloff, slope = net.terrainSlope, slopeWidth = net.terrainSlopeWidth, heightOffset = net.terrainHeightOffset,
                        removeTrees = !nodeBridge && net.removeTrees, removeDetails = !nodeBridge && net.removeDetails, cutOnly = nodeBridge,
                    });
                }
            }
            any = lines.Count > 0;
            if (!any) return null;
            foreach (var l in lines) l.reach = BandReach(l);
            return Apply(lines, roof, full);
        }

        /// <summary>
        /// 沿道の線（歩道・縁石・壁など）の範囲は、道路の縁から構造物の外縁までを路面の高さにする。
        /// 肩（既定 1m）だけだと 2.5m の歩道は一部が埋まるか浮くため。
        /// </summary>
        static void AddSideLines(KaidoNetwork net, int spline, List<KaidoMeshBuilder.Sample> strip, List<Line> lines)
        {
            float len = net.splineContainer.Splines[spline].GetLength();
            float half = net.SegmentMaxWidth(spline) * 0.5f + KaidoTurnLanes.MaxExtra(net, spline) + KaidoBusBays.MaxWidth(net, spline);   // 右左折車線・バスベイで広がる区間は広い方で
            foreach (var r in net.sideLines)
            {
                if (r == null || r.spline != spline || r.type == KaidoNetwork.RoadsideType.Driveway || r.type == KaidoNetwork.RoadsideType.Prefab) continue;
                float a = Mathf.Max(Mathf.Min(r.from, r.to) * len, strip[0].distance);
                float c = Mathf.Min(Mathf.Max(r.from, r.to) * len, strip[strip.Count - 1].distance);
                if (c - a < 0.3f) continue;
                // 道路の縁 (half) から外縁 (half + SideReach) までの帯。中心と半幅に直す
                float inner = half, outer = half + SideReach(net, r);
                float lat = (r.left ? -1f : 1f) * (inner + outer) * 0.5f;
                // 橋の上・「テレインを合わせない」範囲は路面と同じ（削るだけ・何もしない）
                int k0 = -1, k1 = -1;
                for (int k = 0; k < strip.Count; k++)
                {
                    var s = strip[k];
                    if (s.distance < a && (k + 1 >= strip.Count || strip[k + 1].distance < a)) continue;
                    if (s.distance > c && (k == 0 || strip[k - 1].distance > c)) break;
                    if (k0 < 0) k0 = k;
                    k1 = k;
                }
                if (k0 < 0) continue;
                foreach (var (pts, kind, os, oe) in FitRuns(net, spline, strip, k0, k1, lat))
                {
                    if (pts.Count < 2 || kind == 2) continue;
                    bool bridge = kind == 1;
                    lines.Add(new Line
                    {
                        pts = pts, openStart = os, openEnd = oe, half = (outer - inner) * 0.5f, shoulder = net.terrainShoulder, falloff = net.terrainFalloff, slope = net.terrainSlope, slopeWidth = net.terrainSlopeWidth, heightOffset = net.terrainHeightOffset,
                        removeTrees = !bridge && net.removeTrees, removeDetails = !bridge && net.removeDetails, cutOnly = bridge,
                    });
                }
            }
        }

        // 点を足す基準: 区間の途中で道路と地面の高さの差がこれを超えたら、いちばん離れた所に点を足す
        const float SnapTolerance = 0.3f;
        const float SnapMinGap = 6f;      // 足す点どうし・既存の点との最小間隔 (m)。細かい凸凹まで追わない
        const int SnapMaxAdded = 300;     // 1 本あたりの上限

        /// <summary>シーン内の全道路網を、テレインを戻してから FollowTerrain で沿わせる（試験・旧い呼び出し用の入口）。</summary>
        public static int SnapKnotsToTerrain(Scene scene, out int added)
        {
            RestoreTerrain(scene);
            int moved = 0; added = 0;
            foreach (var net in KaidoGenerator.FindNetworks(scene))
            {
                if (net.splineContainer == null || !net.isActiveAndEnabled) continue;   // 非表示の道路網は触らない
                moved += FollowTerrain(net, null, out int a, null, true, net.brushMaxGrade); added += a;
            }
            return moved;
        }

        /// <summary>道路網 net の全区間を FollowTerrain で沿わせる（旧い呼び出し用の入口）。</summary>
        public static int LiftToTerrain(KaidoNetwork net, out int added) => FollowTerrain(net, null, out added, null, true, net.brushMaxGrade);

        /// <summary>
        /// 道をテレインに沿わせる（テレインは変えない）。区間 splines（null なら全部）について:
        /// 点の高さを、道の中心の地面 + liftClearance にし、点の間で起伏から SnapTolerance 以上離れる所に点を足して沿わせ、
        /// 点の間で中心が地面に埋まる所は点を足すか近くの点を上げ、上げた量を最大勾配 brushMaxGrade の内で前後へ配る（TaperLifts）。
        /// 交差点は、つながる区間が全部 splines にあるときだけまとめて動かし（交差点の中心の地面 + liftClearance）、それ以外の交差点の端の点・
        /// 橋の範囲の点・keep(区間, 点) が true の点は動かさない（動かさない点のそばは、そこから最大勾配の内に収める）。keep の点どうしの間には点を足さない。
        /// 交差点の切り口より内側の点は地面で測らず、端の点と外の点を直線で結ぶ高さにする。
        /// 平行な区間は親から作られるので触らない。
        /// </summary>
        public static int FollowTerrain(KaidoNetwork net, IList<int> splines, out int added, Func<int, int, bool> keep = null, bool regenerate = true, float maxGrade = 0f)
        {
            added = 0;
            if (net == null || net.splineContainer == null) return 0;
            var container = net.splineContainer;
            Undo.RecordObject(container, "Follow terrain");
            Undo.RecordObject(net, "Follow terrain");
            KaidoNodes.SyncSegments(net);
            float clr = net.liftClearance;
            var nodeEnds = new HashSet<(int, bool)>();
            foreach (var node in net.nodes) foreach (var a in node.arms) nodeEnds.Add((a.spline, a.end));
            var targets = new List<int>();
            for (int si = 0; si < container.Splines.Count; si++)
            {
                if (splines != null && !splines.Contains(si)) continue;
                if (si < net.segments.Count && net.segments[si].parallelOf >= 0) continue;   // 平行の区間は親から作り直される
                if (container.Splines[si].Count < 2) continue;
                targets.Add(si);
            }
            var before = new List<(float[] d, float[] y)>();
            foreach (var s in container.Splines) before.Add(KnotProfile(s));
            int moved = 0, addedAll = 0;

            KaidoGenerator.SplineInfo[] infos = null;   // 交差点の切り口（区間の両端から交差点の路面になる長さ）
            if (net.nodes.Count > 0) KaidoGenerator.ComputeNodes(net, out infos);

            // 交差点: つながる区間が全部ここで沿わせる区間なら、交差点の中心の地面 + 余裕へまとめて動かす。
            // ほかの交差点（描いた道がつながる前からの交差点など）の端は動かさない
            var tset = new HashSet<int>(targets);
            var movable = new List<KaidoNetwork.Node>();
            void SetNodeY(KaidoNetwork.Node node, float y)
            {
                node.position.y = y;
                foreach (var a in node.arms)
                {
                    var s = container.Splines[a.spline];
                    int idx = a.end ? s.Count - 1 : 0;
                    var k = s[idx]; k.Position = new Unity.Mathematics.float3(k.Position.x, y, k.Position.z); s.SetKnot(idx, k);
                    moved++;
                }
            }
            foreach (var node in net.nodes)
            {
                if (node.arms.Count == 0 || !node.arms.TrueForAll(q => tset.Contains(q.spline))) continue;
                if (node.arms.Exists(q => { var sq = container.Splines[q.spline]; float L = sq.GetLength(); return KaidoGradeSep.OnBridge(net, q.spline, q.end ? L : 0f, L, 2f); })) continue;
                float nh = 0f;
                foreach (var a in node.arms) nh = Mathf.Max(nh, net.SegmentMaxWidth(a.spline) * 0.5f);
                float h = float.NaN;
                for (int r = 0; r < 8; r++)
                {
                    float ang = r * Mathf.PI / 4f;
                    h = MaxY(h, CenterY(net, node.position + new Vector3(Mathf.Cos(ang), 0f, Mathf.Sin(ang)) * nh));
                }
                h = MaxY(h, CenterY(net, node.position));
                if (float.IsNaN(h)) continue;
                SetNodeY(node, h + clr);
                movable.Add(node);
            }

            void FollowSpline(int si)
            {
                KaidoStroke.EvenSpans(net, si, keep);   // 先に点の間隔をそろえる（足した点も地面に沿わせる）
                var s = container.Splines[si];
                bool Fixed(int k) => (k == 0 && nodeEnds.Contains((si, false))) || (k == s.Count - 1 && nodeEnds.Contains((si, true)))
                    || (keep != null && keep(si, k)) || KaidoGradeSep.OnBridge(net, si, s.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance), s.GetLength(), 2f);
                // 交差点の切り口より内側（交差点の路面の下）は地面で高さを決めない（交差点の路面に覆われる。端の点と外の点を直線で結ぶ）
                float t0 = infos != null && si < infos.Length ? infos[si].startTrim : 0f, t1 = infos != null && si < infos.Length ? infos[si].endTrim : 0f;
                bool Inside(float d) => d < t0 || d > s.GetLength() - t1;
                bool Hold(int k) => Fixed(k) || Inside(s.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance));
                // keep の点どうしの間（前からある所）と交差点の内側には点を足さない
                List<(float d, float dev, float need)> Free(List<(float d, float dev, float need)> c)
                {
                    var kd = new float[s.Count];
                    for (int k = 0; k < s.Count; k++) kd[k] = s.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance);
                    return c.FindAll(x =>
                    {
                        if (Inside(x.d)) return false;
                        if (keep == null) return true;
                        int k = 0; while (k + 2 < s.Count && kd[k + 1] <= x.d) k++;
                        return !(keep(si, k) && keep(si, k + 1));
                    });
                }
                // 点そのもの: 縦の形（地面の凸凹をならし、どこでも路面の地面 + 余裕より下にならない高さ。ProfileOf）
                var pinned = new List<(float d, float y)>();
                for (int k = 0; k < s.Count; k++) if (Fixed(k)) pinned.Add((s.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance), s[k].Position.y));
                // 交差点（枝 3 本以上）の手前の緩和区間: 描く処理と同じ踊り場（KaidoStroke.LandLengthAt・Land）
                var landings = new List<(float d, float y, float L)>();
                {
                    float sl = s.GetLength(), y0s = s[0].Position.y, y1s = s[s.Count - 1].Position.y;
                    if (nodeEnds.Contains((si, false))) landings.Add((0f, y0s, KaidoStroke.LandLengthAt(net, si, false, sl, Mathf.Abs(y1s - y0s), maxGrade)));
                    if (nodeEnds.Contains((si, true))) landings.Add((sl, y1s, KaidoStroke.LandLengthAt(net, si, true, sl, Mathf.Abs(y1s - y0s), maxGrade)));
                    landings.RemoveAll(x => x.L <= 0f);
                }
                var prof = ProfileOf(net, s, clr, pinned, landings, maxGrade);
                for (int k = 0; k < s.Count; k++)
                {
                    if (Hold(k)) continue;
                    var kn = s[k];
                    float h = ProfileAt(prof, s.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance));
                    if (float.IsNaN(h) || Mathf.Abs(h - kn.Position.y) < 1e-4f) continue;
                    kn.Position = new Unity.Mathematics.float3(kn.Position.x, h, kn.Position.z); s.SetKnot(k, kn);
                    moved++;
                }
                // 起伏に沿わせる: 実際に描く路面の折れ線で、縦の形から SnapTolerance 以上離れる所（上下どちらも）に、山ごとに 1 点足して測り直す
                int addedHere = 0;
                for (int pass = 0; pass < 20 && addedHere < SnapMaxAdded; pass++)
                {
                    var cands = Free(ChordDeviations(net, s, clr, false, prof));
                    var picks = Pick(s, cands, SnapTolerance, SnapMinGap, out _);
                    if (picks.Count == 0) break;
                    picks.Sort((x, y) => y.d.CompareTo(x.d));   // 後ろから足す（前の点の番号がずれない）
                    foreach (var p in picks)
                    {
                        InsertAt(s, p.d, p.need);
                        if (++addedHere >= SnapMaxAdded) break;
                    }
                }
                // 路面が埋まらないようにする: 路面の地面より低い所を探し、山ごとに 1 点足すか近くの点を上げる（上げるだけなので必ず収まる）。
                // 横の斜面で低い側が浮く所は、テレインを道に合わせる（FlattenAll）で埋める
                int lifted = 0;
                for (int pass = 0; pass < 30 && lifted < LiftMaxAdded; pass++)
                {
                    var cands = Free(ChordDeviations(net, s, clr, true, prof));
                    var picks = Pick(s, cands, LiftTolerance, LiftMinGap, out var nearKnot);
                    if (picks.Count == 0 && nearKnot.Count == 0) break;
                    bool changed = false;
                    // 点の近く: その点を足りない分だけ上げる（動かさない点なら、足りない所の側の隣の点）
                    foreach (var n in nearKnot)
                    {
                        int k = n.knot;
                        if (Hold(k)) k += n.d < s.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance) ? -1 : 1;
                        if (k < 0 || k >= s.Count || Hold(k)) continue;
                        var kn = s[k]; kn.Position = new Unity.Mathematics.float3(kn.Position.x, kn.Position.y + n.dev + 0.01f, kn.Position.z); s.SetKnot(k, kn);
                        moved++; changed = true;
                    }
                    picks.Sort((x, y) => y.d.CompareTo(x.d));
                    foreach (var p in picks)
                    {
                        InsertAt(s, p.d, p.need + 0.01f);
                        lifted++; changed = true;
                        if (lifted >= LiftMaxAdded) break;
                    }
                    if (!changed) break;
                }
                // 交差点の内側の点: 端の点と、内側の外でいちばん近い点を直線で結ぶ高さ（交差点の切り口で道がへこまない・とがらない）
                if (s.Count >= 3)
                {
                    int n = s.Count;
                    var kd = new float[n];
                    for (int k = 0; k < n; k++) kd[k] = s.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance);
                    void Line(int a, int b)
                    {
                        float ya = s[a].Position.y, yb = s[b].Position.y;
                        if (Mathf.Abs(kd[b] - kd[a]) < 1e-4f) return;
                        for (int k = Mathf.Min(a, b) + 1; k < Mathf.Max(a, b); k++)
                        {
                            if (Fixed(k)) continue;
                            var kn = s[k];
                            float y = Mathf.Lerp(ya, yb, (kd[k] - kd[a]) / (kd[b] - kd[a]));
                            if (Mathf.Abs(y - kn.Position.y) < 1e-4f) continue;
                            kn.Position = new Unity.Mathematics.float3(kn.Position.x, y, kn.Position.z); s.SetKnot(k, kn);
                            moved++;
                        }
                    }
                    if (t0 > 0f) { int ko = 1; while (ko < n - 1 && Inside(kd[ko])) ko++; Line(0, ko); }
                    if (t1 > 0f) { int ko = n - 2; while (ko > 0 && Inside(kd[ko])) ko--; Line(n - 1, ko); }
                }
                addedAll += addedHere + lifted;
            }
            foreach (int si in targets) FollowSpline(si);
            added = addedAll;
            moved += TaperLifts(net, before, targets, keep, maxGrade);
            foreach (int si in targets) KaidoStroke.EvenSpans(net, si, keep);   // 点の間隔をそろえる（自動の接線が行き過ぎない）
            EditorUtility.SetDirty(container);
            EditorUtility.SetDirty(net);
            if (regenerate) KaidoGenerator.Regenerate(net);
            return moved;
        }

        internal static float TerrainY(Vector3 world)
        {
            foreach (var terrain in Terrain.activeTerrains)
            {
                var d = terrain.terrainData; var o = terrain.transform.position;
                if (world.x < o.x || world.x > o.x + d.size.x || world.z < o.z || world.z > o.z + d.size.z) continue;
                return terrain.SampleHeight(world) + o.y;
            }
            return float.NaN;
        }

        /// <summary>world の真下のテレインの底の高さ（テレインはこれより下へ掘れない）。テレインが無ければ NaN。</summary>
        internal static float TerrainFloorY(Vector3 world)
        {
            foreach (var terrain in Terrain.activeTerrains)
            {
                var d = terrain.terrainData; var o = terrain.transform.position;
                if (world.x < o.x || world.x > o.x + d.size.x || world.z < o.z || world.z > o.z + d.size.z) continue;
                return o.y;
            }
            return float.NaN;
        }

        internal static int SnapHeights(KaidoNetwork net, Spline spline)
        {
            int moved = 0;
            int si = -1;
            for (int i = 0; i < net.splineContainer.Splines.Count; i++) if (net.splineContainer.Splines[i] == spline) { si = i; break; }
            float slen = spline.GetLength();
            for (int k = 0; k < spline.Count; k++)
            {
                if (si >= 0 && KaidoGradeSep.OnBridge(net, si, spline.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance), slen, 2f)) continue;   // 橋の点は動かさない
                var knot = spline[k];
                Vector3 world = net.transform.TransformPoint((Vector3)knot.Position);
                float y = TerrainY(world);
                if (float.IsNaN(y) || Mathf.Abs(y - world.y) < 1e-4f) continue;
                world.y = y;
                knot.Position = net.transform.InverseTransformPoint(world);
                spline.SetKnot(k, knot);
                moved++;
            }
            return moved;
        }

        /// <summary>
        /// 点と点の間で地面から SnapTolerance 以上離れる所に、地面の高さの点を足す（いちばん離れた所から順に）。
        /// 点が 2 つしかない長い道路でも起伏に沿うようにするため。足す点は今の線の上に置く（直線ツールの区間は直線のまま、角の点は折れたまま。
        /// なめらかな区間は前後の曲がり方がわずかに変わる）。
        /// </summary>
        internal static int Densify(KaidoNetwork net, Spline spline)
        {
            // 実際に描く路面の折れ線（分割点の間は直線）で地面との差を測り、離れている所に地面の高さの点を足す。
            // 1 回に、離れている所の山ごとに 1 点ずつまとめて足し、路面を作り直して測り直す
            int added = 0;
            for (int pass = 0; pass < 20 && added < SnapMaxAdded; pass++)
            {
                var cands = ChordDeviations(net, spline, 0f, false);
                var picks = Pick(spline, cands, SnapTolerance, SnapMinGap, out _);
                if (picks.Count == 0) break;
                picks.Sort((x, y) => y.d.CompareTo(x.d));   // 後ろから足す（前の点の番号がずれない）
                foreach (var p in picks)
                {
                    InsertAt(spline, p.d, p.need);
                    if (++added >= SnapMaxAdded) break;
                }
            }
            return added;
        }

        /// <summary>縦の形をならす幅 (m)。地面の高さを ±2 倍の幅の最大で包み、±この幅の平均を 2 回かける（勾配の変わり目が 4 倍の長さに広がる）</summary>
        const float ProfileSmooth = 5f, ProfileStep = 1f;

        /// <summary>動かさない点（交差点の端など）の高さから、道の縦の形へなめらかに寄せる長さ (m)。勾配の上限が無いときのすり付けもこれ</summary>
        internal const float JoinBlend = 16f;

        /// <summary>動かさない点から距離 x の所で、その点の高さに寄せる割合（点で 1、JoinBlend で 0、なめらか）</summary>
        internal static float JoinWeight(float x) => x >= JoinBlend ? 0f : 1f - Mathf.SmoothStep(0f, 1f, x / JoinBlend);

        /// <summary>
        /// 区間 s の縦の形: 始点からの距離 ProfileStep ごとの高さ（ローカル。地面が無ければ NaN）。
        /// h = 路面（中心と左右の端）の地面のいちばん高い所 + clr を 1m おきに取り、S = ±ProfileSmooth の平均を 2 回（三角形の重み）とすると
        /// y = S(h) + S(M(max(0, h − S(h))))（M = ±2·ProfileSmooth の最大）。S の窓は M の窓の内なので y ≥ h（端が埋まらない）。
        /// ならして足りない所（山の頂・凸凹の出っ張り）だけを、なめらかに足し戻す（谷を埋めて浮かせない）。点の高さと足す点の高さは全部これから取る。
        /// pinned（動かさない点の距離と高さ）があれば、S(h) をその点の高さへ JoinBlend の長さでなめらかに寄せてから足し戻す（段を作らず、寄せても埋まらない）
        /// </summary>
        static float[] ProfileOf(KaidoNetwork net, Spline s, float clr, List<(float d, float y)> pinned = null, List<(float d, float y, float L)> landings = null, float maxGrade = 0f)
        {
            float L = s.GetLength();
            int n = Mathf.Max(2, Mathf.CeilToInt(L / ProfileStep) + 1);
            var h = new float[n];
            int si = -1;
            for (int i = 0; i < net.splineContainer.Splines.Count; i++) if (net.splineContainer.Splines[i] == s) { si = i; break; }
            float half = si >= 0 ? net.SegmentMaxWidth(si) * 0.5f : net.width * 0.5f;
            for (int i = 0; i < n; i++)
            {
                float t = s.ConvertIndexUnit(Mathf.Min(L, i * ProfileStep), PathIndexUnit.Distance, PathIndexUnit.Normalized);
                Vector3 p = (Vector3)s.EvaluatePosition(t), tan = (Vector3)s.EvaluateTangent(t);
                Vector3 rt = Vector3.Cross(Vector3.up, tan); rt.y = 0f; rt = rt.sqrMagnitude > 1e-8f ? rt.normalized : Vector3.right;
                h[i] = SurfaceY(net, p, rt, half) + clr;
            }
            int w = Mathf.Max(1, Mathf.RoundToInt(ProfileSmooth / ProfileStep));
            float[] Box(float[] a) => Window(a, w, false);
            var sh = Box(Box(h));
            if (pinned != null && pinned.Count > 0)
            {
                var dy = new List<(float d, float dy)>();
                foreach (var p in pinned) { float v = ProfileAt(sh, p.d); if (!float.IsNaN(v)) dy.Add((p.d, p.y - v)); }
                var off = new float[n];
                for (int i = 0; i < n; i++)
                {
                    float sum = 0f, ws = 0f;
                    foreach (var q in dy) { float wq = JoinWeight(Mathf.Abs(i * ProfileStep - q.d)); sum += wq * q.dy; ws += wq; }
                    off[i] = sum / Mathf.Max(1f, ws);
                }
                for (int i = 0; i < n; i++) if (!float.IsNaN(sh[i])) sh[i] += off[i];
            }
            var lack = new float[n];
            for (int i = 0; i < n; i++) lack[i] = float.IsNaN(h[i]) ? float.NaN : float.IsNaN(sh[i]) ? 0f : Mathf.Max(0f, h[i] - sh[i]);
            var add = Box(Box(Window(lack, 2 * w, true)));
            var y = new float[n];
            for (int i = 0; i < n; i++) y[i] = float.IsNaN(h[i]) ? float.NaN : sh[i] + (float.IsNaN(add[i]) ? 0f : add[i]);
            // 交差点の手前の踊り場
            if (landings != null)
                foreach (var ld in landings)
                {
                    var dd = new float[n];
                    for (int i = 0; i < n; i++) dd[i] = Mathf.Abs(Mathf.Min(L, i * ProfileStep) - ld.d);
                    KaidoStroke.LandProfile(dd, y, ld.y, ld.L, L);
                }
            // 踊り場で地面 + clr より下がった所は、山の足し戻しと同じ作り（±2·ProfileSmooth の最大を 2 回ならす）でなめらかに足し戻す（テレインを道に合わせない所で路面が埋まらない。点ごとに持ち上げるとジグザグになる）
            if (landings != null && landings.Count > 0)
            {
                var deficit = new float[n];
                for (int i = 0; i < n; i++) deficit[i] = float.IsNaN(h[i]) || float.IsNaN(y[i]) ? float.NaN : Mathf.Max(0f, h[i] - y[i]);
                var lift = Box(Box(Window(deficit, 2 * w, true)));
                for (int i = 0; i < n; i++) if (!float.IsNaN(y[i]) && !float.IsNaN(lift[i])) y[i] += lift[i];
            }
            return y;
        }

        /// <summary>±r 個の窓の平均（max なら最大）。NaN は数えない（窓が全部 NaN なら NaN）。端では窓を切る。</summary>
        static float[] Window(float[] a, int r, bool max)
        {
            int n = a.Length; var res = new float[n];
            for (int i = 0; i < n; i++)
            {
                float acc = max ? float.NegativeInfinity : 0f; int c = 0;
                for (int j = Mathf.Max(0, i - r); j <= Mathf.Min(n - 1, i + r); j++)
                {
                    if (float.IsNaN(a[j])) continue;
                    acc = max ? Mathf.Max(acc, a[j]) : acc + a[j]; c++;
                }
                res[i] = c == 0 ? float.NaN : max ? acc : acc / c;
            }
            return res;
        }

        static float ProfileAt(float[] prof, float d)
        {
            float x = Mathf.Clamp(d / ProfileStep, 0f, prof.Length - 1);
            int i = Mathf.Min(prof.Length - 2, Mathf.FloorToInt(x));
            float a = prof[i], b = prof[i + 1];
            if (float.IsNaN(a)) return b; if (float.IsNaN(b)) return a;
            return Mathf.Lerp(a, b, x - i);
        }

        /// <summary>
        /// 路面の折れ線に沿って 1.5m ごとに、路面（中心と左右の端）の地面のいちばん高い所 + clr と路面の差（signed なら 来るべき高さ − 路面、そうでなければその絶対値）。
        /// need はその位置で路面が来るべき高さ（ローカル）。prof（縦の形）があれば、signed でない差と need はそれで測り、signed の need は縦の形と地面 + clr の高い方。
        /// </summary>
        static List<(float d, float dev, float need)> ChordDeviations(KaidoNetwork net, Spline spline, float clr, bool signed, float[] prof = null)
        {
            var res = new List<(float d, float dev, float need)>();
            int si = -1;
            for (int i = 0; i < net.splineContainer.Splines.Count; i++) if (net.splineContainer.Splines[i] == spline) { si = i; break; }
            if (si < 0) return res;
            var strip = KaidoMeshBuilder.SampleSpline(spline, Matrix4x4.identity, net.minSegmentLength, net.maxSegmentLength, net.angleThreshold, 0f, 0f, net.SegmentMinRadius(si), null, KaidoMeshBuilder.FlattenHalf(net, si));
            if (strip == null) return res;
            float len = strip[strip.Count - 1].distance, half = net.SegmentMaxWidth(si) * 0.5f;
            for (float d = 0.75f; d < len - 0.5f; d += 1.5f)
            {
                if (KaidoGradeSep.OnBridge(net, si, d, len, 2f)) continue;   // 橋の上はテレインに合わせない
                KaidoMeshBuilder.Interpolate(strip, d, out var p, out _, out var rt, out _);
                float h = SurfaceY(net, p, rt, half);
                if (float.IsNaN(h)) continue;
                float need = h + clr, pv = prof != null ? ProfileAt(prof, d) : float.NaN;
                if (float.IsNaN(pv)) res.Add((d, signed ? need - p.y : Mathf.Abs(need - p.y), need));
                // 縦の形があれば、点の高さも足す点の高さも全部それから取る（縦の形は地面 + clr より下にならない。踊り場で下がる所はテレインを道に合わせる側で削る）。
                // 地面だけで持ち上げると、持ち上げた点と縦の形の点が交互になって高さがジグザグになり、自動の接線で平面の曲がりも変わる
                else res.Add((d, signed ? pv - p.y : Mathf.Abs(pv - p.y), pv));
            }
            return res;
        }

        /// <summary>道路網のローカルの点 local の真下の地面の高さ（ローカル）。地面が無ければ NaN。</summary>
        static float CenterY(KaidoNetwork net, Vector3 local)
        {
            var w = net.transform.TransformPoint(local); float y = TerrainY(w);
            if (float.IsNaN(y)) return float.NaN;
            w.y = y; return net.transform.InverseTransformPoint(w).y;
        }

        /// <summary>路面が埋まらない高さ: 中心と、right 方向に ±half の端の地面のいちばん高い所（ローカル）。地面が無ければ NaN。</summary>
        static float SurfaceY(KaidoNetwork net, Vector3 local, Vector3 right, float half)
        {
            right.y = 0f;
            return MaxY(MaxY(CenterY(net, local), CenterY(net, local + right * half)), CenterY(net, local - right * half));
        }

        static float MaxY(float a, float b) => float.IsNaN(a) ? b : float.IsNaN(b) ? a : Mathf.Max(a, b);

        /// <summary>
        /// 差が tol を超える所を、山ごと（minGap 以内はひとまとめ）にいちばん大きい所を 1 つずつ選ぶ。
        /// 既存の点から minGap 以内は nearKnot に入れる（点を足さずに、その点を動かす候補）。
        /// </summary>
        static List<(float d, float dev, float need)> Pick(Spline spline, List<(float d, float dev, float need)> cands, float tol, float minGap,
            out List<(float d, float dev, float need, int knot)> nearKnot)
        {
            nearKnot = new List<(float d, float dev, float need, int knot)>();
            var picks = new List<(float d, float dev, float need)>();
            var over = cands.FindAll(c => c.dev > tol);
            over.Sort((x, y) => y.dev.CompareTo(x.dev));
            var kds = new List<float>();
            for (int k = 0; k < spline.Count; k++) kds.Add(spline.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance));
            foreach (var c in over)
            {
                bool close = false;
                foreach (var p in picks) if (Mathf.Abs(p.d - c.d) < minGap) { close = true; break; }
                foreach (var n in nearKnot) if (Mathf.Abs(n.d - c.d) < minGap) { close = true; break; }
                if (close) continue;
                int nk = -1; float nd = float.MaxValue;
                for (int k = 0; k < kds.Count; k++) { float dd = Mathf.Abs(kds[k] - c.d); if (dd < nd) { nd = dd; nk = k; } }
                if (nd < minGap) nearKnot.Add((c.d, c.dev, c.need, nk));
                else picks.Add(c);
            }
            return picks;
        }

        /// <summary>点の高さの並び: 始点からの水平の距離（点を結ぶ折れ線）と高さ。</summary>
        static (float[] d, float[] y) KnotProfile(Spline s)
        {
            var d = new float[s.Count]; var y = new float[s.Count];
            for (int k = 0; k < s.Count; k++) { y[k] = s[k].Position.y; if (k > 0) d[k] = d[k - 1] + KaidoStroke.Flat((Vector3)s[k - 1].Position, (Vector3)s[k].Position); }
            return (d, y);
        }
        static float ProfileY((float[] d, float[] y) p, float at)
        {
            int n = p.d.Length; if (n == 0) return 0f;
            if (at <= p.d[0]) return p.y[0];
            for (int k = 1; k < n; k++) if (at <= p.d[k]) return Mathf.Lerp(p.y[k - 1], p.y[k], (at - p.d[k - 1]) / Mathf.Max(1e-5f, p.d[k] - p.d[k - 1]));
            return p.y[n - 1];
        }

        /// <summary>
        /// 上げたことで道が急な段にならないように、前後の点も上げる。隣り合う点の間の勾配を、
        /// 最大勾配 g（描き終わりはブラシの値、「道をテレインに沿わせる」は 0。0 なら上限なしで何もしない）と元の勾配の大きい方までにする（元から急な坂はそのまま。上げた点の前後へ上げた量がなだらかに配られる）。
        /// 交差点の端・橋の点・keep の点は動かさない（そこから前後へ配る）。動かさない点から同じ勾配で届く高さより上の点は下げる（動かさない点のそばで段にしない）。targets の区間だけ。
        /// </summary>
        static int TaperLifts(KaidoNetwork net, List<(float[] d, float[] y)> before, List<int> targets, Func<int, int, bool> keep, float g)
        {
            if (g <= 0f) return 0;   // 上限なし: 持ち上げない（動かさない点のそばは縦の形で寄せてある）
            var sps = net.splineContainer.Splines;
            var nodeEnds = new HashSet<(int, bool)>();
            foreach (var node in net.nodes) foreach (var a in node.arms) nodeEnds.Add((a.spline, a.end));
            int moved = 0;
            foreach (int si in targets)
            {
                if (si >= sps.Count || si >= before.Count) continue;
                var s = sps[si]; var b = before[si];
                if (s.Count < 2 || b.d.Length < 2) continue;
                var c = KnotProfile(s);
                int n = s.Count;
                float lenB = b.d[b.d.Length - 1], lenC = c.d[n - 1], len = s.GetLength();
                float sc = lenC > 1e-4f ? lenB / lenC : 1f;   // 点を足すと折れ線の長さが少し変わる。元の並びの距離に合わせる
                var fix = new bool[n]; var lim = new float[n];   // lim[k]: 点 k と k+1 の間で許す高さの差
                for (int k = 0; k < n; k++)
                {
                    fix[k] = (k == 0 && nodeEnds.Contains((si, false))) || (k == n - 1 && nodeEnds.Contains((si, true))) || (keep != null && keep(si, k))
                        || KaidoGradeSep.OnBridge(net, si, s.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance), len, 2f);
                    if (k < n - 1) lim[k] = Mathf.Max(g * (c.d[k + 1] - c.d[k]), Mathf.Abs(ProfileY(b, c.d[k + 1] * sc) - ProfileY(b, c.d[k] * sc))) + 0.005f;
                }
                var y = (float[])c.y.Clone();
                var up = new float[n];   // 動かさない点から勾配 lim で届く高さの上限
                for (int k = 0; k < n; k++) up[k] = fix[k] ? c.y[k] : float.PositiveInfinity;
                for (int k = 1; k < n; k++) up[k] = Mathf.Min(up[k], up[k - 1] + lim[k - 1]);
                for (int k = n - 2; k >= 0; k--) up[k] = Mathf.Min(up[k], up[k + 1] + lim[k]);
                for (int k = 0; k < n; k++) if (!fix[k]) y[k] = Mathf.Min(y[k], up[k]);
                for (int k = 1; k < n; k++) if (!fix[k]) y[k] = Mathf.Max(y[k], y[k - 1] - lim[k - 1]);
                for (int k = n - 2; k >= 0; k--) if (!fix[k]) y[k] = Mathf.Max(y[k], y[k + 1] - lim[k]);
                for (int k = 0; k < n; k++)
                {
                    if (Mathf.Abs(y[k] - c.y[k]) <= 0.005f) continue;
                    var kn = s[k];
                    kn.Position = new Unity.Mathematics.float3(kn.Position.x, y[k], kn.Position.z); s.SetKnot(k, kn);
                    moved++;
                }
            }
            return moved;
        }

        /// <summary>スプラインの距離 d の所に、高さ y（ローカル）の点を足す。</summary>
        static void InsertAt(Spline spline, float d, float y)
        {
            float tk = spline.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Knot);
            int k = Mathf.Clamp(Mathf.FloorToInt(tk), 0, spline.Count - 2);
            float t = spline.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Normalized);
            Vector3 p = (Vector3)spline.EvaluatePosition(t);
            spline.Insert(k + 1, new BezierKnot(new Unity.Mathematics.float3(p.x, y, p.z)), TangentMode.AutoSmooth);
        }

        // ---- 地形を変えずに道路を地面の上に出す ----

        /// <summary>沿道の線（歩道・壁など）が片側に出る幅 (m)。乗入れ部は数えない。</summary>
        internal static float SideWidth(KaidoNetwork net, int spline, bool left)
        {
            float side = 0f;
            foreach (var l in net.sideLines)
            {
                if (l == null || l.spline != spline || l.left != left) continue;
                if (l.type == KaidoNetwork.RoadsideType.Driveway || l.type == KaidoNetwork.RoadsideType.Prefab) continue;
                side = Mathf.Max(side, SideReach(net, l));
            }
            return side;
        }

        /// <summary>
        /// 沿道の線 r が道路の縁から外へ出る距離（m）。地形を路面の高さにする帯の外縁と、道を地面の上に出すときの幅はこれだけで決める。
        /// 外の層は基準（歩道の外縁など）から。点で立つ物（照明・電柱・カーブミラー）は柱の外の面まで、バス停は標識（待合所があればその奥）まで。
        /// </summary>
        internal static float SideReach(KaidoNetwork net, KaidoNetwork.SideLine r)
        {
            float b = Mathf.Max(0f, KaidoSideLines.BaseOf(net, r) + r.offset);
            float w = 0.3f;
            switch (r.type)
            {
                case KaidoNetwork.RoadsideType.Sidewalk: w = KaidoRoadside.SidewalkWidth(r) + 0.2f; break;
                case KaidoNetwork.RoadsideType.ConcreteWall: case KaidoNetwork.RoadsideType.SoundWall: case KaidoNetwork.RoadsideType.BridgeRail: w = 0.5f; break;
                case KaidoNetwork.RoadsideType.BusStop:
                {
                    float x = KaidoSideLines.BusSignX(net, r, (r.from + r.to) * 0.5f, out float shelter, out _);
                    return Mathf.Max(b + w, r.prefab != null ? shelter + KaidoAttachments.PrefabR : x + 0.3f);
                }
            }
            if (KaidoRoadside.StandsAt(r.type, out float px, out float pr)) w = Mathf.Max(w, px + pr + 0.3f);
            return b + w;
        }

        const float LiftTolerance = 0.03f, LiftMinGap = 3f;
        const int LiftMaxAdded = 400;

        public static void RestoreAll(Scene scene, bool regenerate = true)
        {
            bool changed = RestoreTerrain(scene);
            if (changed && regenerate) RegenerateAll(scene);
        }

        /// <summary>テレインを元に戻すだけ（作り直さない）。戻した物があれば true。</summary>
        static bool RestoreTerrain(Scene scene)
        {
            var backup = AssetDatabase.LoadAssetAtPath<KaidoTerrainBackup>(BackupPath(scene));
            bool changed = backup != null && RestoreBackup(backup);
            AssetDatabase.SaveAssets();
            return changed;
        }

        /// <summary>
        /// テレインを変えた後: 道路網を作り直す。立てる物（標識・信号・電柱など）の根元と、テレインで決まる物はテレインの高さで決まるので、
        /// 合わせた・戻したテレインに置き直す（作り直さないと、根元が地面の下・上に残る）。
        /// </summary>
        static void RegenerateAll(Scene scene)
        {
            foreach (var net in KaidoGenerator.FindNetworks(scene))
                if (net.splineContainer != null && net.isActiveAndEnabled) KaidoGenerator.Regenerate(net);
        }

        // ---- ラスタライズ ----

        class Field
        {
            public int x0, y0, w, h;
            public float[] edge;     // 路面の縁からの外側距離（内側は 0）
            public float[] dist;     // 中心線までの距離（内側の同点を実距離で決める）
            public float[] height;   // 路面高さ
            public int[] line, seg;
            public float[] segT;
            public int Index(int x, int y) => (y - y0) * w + (x - x0);
        }

        /// <summary>面の中の高さ。faceY があれば路面メッシュと同じ式、無ければ扇形（中心＋ポリゴン）の三角形で補間する。外なら polygonY。</summary>
        static float PolygonHeight(Line l, float x, float z)
        {
            if (l.faceY != null) return l.faceY(x, z);
            var poly = l.polygon; var c = l.polygonCenter;
            int n = poly.Count;
            for (int i = 0; i < n; i++)
            {
                Vector3 a = poly[i], b = poly[(i + 1) % n];
                float d = (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x);
                if (Mathf.Abs(d) < 1e-6f) continue;
                float w0 = ((b.x - x) * (c.z - z) - (b.z - z) * (c.x - x)) / d;   // a の重み
                float w1 = ((c.x - x) * (a.z - z) - (c.z - z) * (a.x - x)) / d;   // b の重み
                float w2 = 1f - w0 - w1;                                          // c の重み
                if (w0 < -1e-4f || w1 < -1e-4f || w2 < -1e-4f) continue;
                return w0 * a.y + w1 * b.y + w2 * c.y;
            }
            return l.polygonY;
        }

        static bool InsidePolygon(List<Vector3> poly, float x, float z)
        {
            bool inside = false;
            for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++)
            {
                if ((poly[i].z > z) != (poly[j].z > z) &&
                    x < (poly[j].x - poly[i].x) * (z - poly[i].z) / (poly[j].z - poly[i].z) + poly[i].x)
                    inside = !inside;
            }
            return inside;
        }

        static float MaxReach(Line l, float extra) => l.half + l.shoulder + Band(l) + extra;

        /// <summary>肩の外で地形を変える帯の幅: なだらかにつなぐ幅と、法面が元の地形に届く幅の広い方。</summary>
        static float Band(Line l) => Mathf.Max(l.falloff, l.reach);

        /// <summary>法面の端で残った差 corr を 0 へ戻す幅: falloff 以上で、なめらかなつなぎの最も急な所（平均の 1.5 倍）が法面の勾配を超えない幅（残った差が大きくても崖にしない）。</summary>
        static float Fall(Line l, float corr) => Mathf.Max(l.falloff, 1.5f * Mathf.Abs(corr) / Mathf.Max(0.05f, l.slope));

        const int DaySmooth = 3;   // 法面の終わりを滑らかにする前後の点の数

        /// <summary>
        /// 法面の終わる所の表（l.day）を作り、肩の外で地形を変える帯の幅（法面の終わりの最大＋falloff、上限 slopeWidth + falloff）を返す。
        /// 線の点ごと（間隔はテレインの格子の大きさ）・左右ごとに、肩の外へ元の地形が路面 ± slope × e の内に入る距離（無ければ slopeWidth）を測り、
        /// 前後 DaySmooth 点の最小の移動平均にする（隣どうしでそろえる）。橋の上（削るだけ）は地形が路面より上の所だけ。
        /// </summary>
        static float BandReach(Line l)
        {
            l.day = null;
            if (l.slope <= 0f || l.slopeWidth <= 0f) return 0f;
            float cell = float.MaxValue, diag = 0f;
            foreach (var t in Terrain.activeTerrains)
            {
                var d = t.terrainData; if (d == null) continue;
                float cx = d.size.x / (d.heightmapResolution - 1), cz = d.size.z / (d.heightmapResolution - 1);
                if (Mathf.Min(cx, cz) < cell) { cell = Mathf.Min(cx, cz); diag = Mathf.Sqrt(cx * cx + cz * cz); }
            }
            if (cell == float.MaxValue) return 0f;
            float step = Mathf.Clamp(cell, 0.25f, 4f), W = l.slopeWidth, flat = l.half + l.shoulder + diag;   // Apply の肩の外（shoulder + 格子の対角）に合わせる
            var pts = l.pts;
            var day = new Daylight { cum = new float[pts.Count] };
            var us = new List<float>(); var ps = new List<Vector3>(); var rs = new List<Vector3>();
            for (int s = 0; s + 1 < pts.Count; s++)
            {
                Vector3 a = pts[s], b = pts[s + 1];
                Vector3 dir = b - a; dir.y = 0f;
                float len = dir.magnitude;
                day.cum[s + 1] = day.cum[s] + len;
                if (len < 1e-4f) continue;
                dir /= len;
                Vector3 right = new Vector3(dir.z, 0f, -dir.x);
                int steps = Mathf.Max(1, Mathf.CeilToInt(len / step));
                for (int k = 0; k <= steps; k++)
                {
                    if (k == steps && s + 2 < pts.Count) continue;   // 次の区間の始めで測る
                    us.Add(day.cum[s] + len * k / steps); ps.Add(Vector3.Lerp(a, b, k / (float)steps)); rs.Add(right);
                }
            }
            int n = us.Count;
            if (n == 0) return 0f;
            float Diff(int k, int side, float e)
            {
                float ty = TerrainY(ps[k] + rs[k] * ((side == 0 ? -1f : 1f) * (flat + e)));
                return float.IsNaN(ty) ? float.NaN : ty - ps[k].y;
            }
            var raw = new float[n * 2];
            for (int k = 0; k < n; k++)
                for (int side = 0; side < 2; side++)
                {
                    float end = W;
                    for (float e = 0f; e < W; e += step)
                    {
                        float diff = Diff(k, side, e);
                        if (float.IsNaN(diff)) continue;
                        if ((l.cutOnly ? diff : Mathf.Abs(diff)) <= l.slope * e + 0.01f) { end = e; break; }
                    }
                    raw[k * 2 + side] = end;
                }
            var mn = new float[n * 2];
            day.u = us.ToArray(); day.end = new float[n * 2]; day.corr = new float[n * 2];
            for (int side = 0; side < 2; side++)
            {
                for (int k = 0; k < n; k++)
                {
                    float m = float.MaxValue;
                    for (int j = Mathf.Max(0, k - DaySmooth); j <= Mathf.Min(n - 1, k + DaySmooth); j++) m = Mathf.Min(m, raw[j * 2 + side]);
                    mn[k * 2 + side] = m;
                }
                for (int k = 0; k < n; k++)
                {
                    float sum = 0f; int c = 0;
                    for (int j = Mathf.Max(0, k - DaySmooth); j <= Mathf.Min(n - 1, k + DaySmooth); j++) { sum += mn[j * 2 + side]; c++; }
                    day.end[k * 2 + side] = sum / c;
                }
            }
            float need = 0f, reach = 0f;
            for (int k = 0; k < n; k++)
                for (int side = 0; side < 2; side++)
                {
                    // 法面の端で、法面が「なだらかにつないだ高さ」を動かす量。その先はこれを falloff の幅で 0 へ戻す（段を作らない）
                    float e = day.end[k * 2 + side], diff = Diff(k, side, e);
                    need = Mathf.Max(need, e);
                    if (float.IsNaN(diff)) continue;
                    float bv = diff * Blend(e, 0f, l.falloff), lim = l.slope * e;
                    day.corr[k * 2 + side] = (l.cutOnly ? Mathf.Min(bv, lim) : Mathf.Clamp(bv, -lim, lim)) - bv;
                    reach = Mathf.Max(reach, e + Fall(l, day.corr[k * 2 + side]));
                }
            // open の端の先（道に沿って外へ）も同じ決まりで測る（横の表は横へ測った物なので使わない）
            l.capEnd = new float[2]; l.capCorr = new float[2];
            for (int end2 = 0; end2 < 2; end2++)
            {
                if (!(end2 == 0 ? l.openStart : l.openEnd) || pts.Count < 2) continue;
                Vector3 p0 = end2 == 0 ? pts[0] : pts[pts.Count - 1], p1 = end2 == 0 ? pts[1] : pts[pts.Count - 2];
                Vector3 dir = p0 - p1; dir.y = 0f;
                if (dir.sqrMagnitude < 1e-8f) continue;
                dir.Normalize();
                float flatA = l.shoulder + diag;   // 端からの肩（Apply の flatW）
                float CapDiff(float e) { float ty = TerrainY(p0 + dir * (flatA + e)); return float.IsNaN(ty) ? float.NaN : ty - p0.y; }
                float ce = W;
                for (float e = 0f; e < W; e += step)
                {
                    float diff = CapDiff(e);
                    if (float.IsNaN(diff)) continue;
                    if ((l.cutOnly ? diff : Mathf.Abs(diff)) <= l.slope * e + 0.01f) { ce = e; break; }
                }
                l.capEnd[end2] = ce;
                need = Mathf.Max(need, ce);
                float cd = CapDiff(ce);
                if (float.IsNaN(cd)) continue;
                float cbv = cd * Blend(ce, 0f, l.falloff), clim = l.slope * ce;
                l.capCorr[end2] = (l.cutOnly ? Mathf.Min(cbv, clim) : Mathf.Clamp(cbv, -clim, clim)) - cbv;
                reach = Mathf.Max(reach, ce + Fall(l, l.capCorr[end2]));
            }
            l.day = day;
            return Mathf.Max(need + l.falloff, reach);
        }

        /// <summary>
        /// 法面: 肩の外から距離 e の高さ v（正規化、路面 tgt）を、法面の終わり（l.day）までは tgt ± slope × e に収め（橋の上は上だけ）、
        /// その先は法面の端で動かした量を falloff の幅で 0 へ戻す。c は格子のワールド位置、seg / segT は最寄りの路面の点。
        /// </summary>
        static float SlopeClamp(Line l, int seg, float segT, Vector2 c, float v, float tgt, float e, float sizeY)
        {
            if (l.day == null || e <= 0f || seg < 0 || seg + 1 >= l.pts.Count) return v;
            Vector3 a = l.pts[seg], b = l.pts[seg + 1];
            var dir = new Vector2(b.x - a.x, b.z - a.z);
            if (dir.sqrMagnitude < 1e-8f) return v;
            var P = Vector2.Lerp(new Vector2(a.x, a.z), new Vector2(b.x, b.z), segT);
            float end, corr;
            // open の端の先は、道に沿って外へ測った法面（capEnd）
            int cap = -1;
            if (l.capEnd != null)
            {
                if (seg == 0 && segT <= 0f && l.openStart && Vector2.Dot(c - P, dir) < 0f) cap = 0;
                else if (seg + 2 == l.pts.Count && segT >= 1f && l.openEnd && Vector2.Dot(c - P, dir) > 0f) cap = 1;
            }
            int side = Vector2.Dot(c - P, new Vector2(dir.y, -dir.x)) >= 0f ? 1 : 0;
            l.day.At(Mathf.Lerp(l.day.cum[seg], l.day.cum[seg + 1], segT), side, out end, out corr);
            // 端の先は、その側の横の法面と、道に沿って外へ測った法面の広い方（端の行の横の法面から続くので、斜面を横切る道でも境で段にならない）
            if (cap >= 0 && l.capEnd[cap] > end) { end = l.capEnd[cap]; corr = l.capCorr[cap]; }
            if (e <= end)
            {
                float lim = l.slope * e / sizeY;
                return l.cutOnly ? Mathf.Min(v, tgt + lim) : Mathf.Clamp(v, tgt - lim, tgt + lim);
            }
            return v + corr / sizeY * (1f - Blend(e, end, Fall(l, corr)));
        }

        /// <summary>
        /// 各セルについて、最も近い路面の縁からの距離と路面高さ。
        /// window > 0 なら高さを「最寄り点の前後 window m で最も低い高さ」に置き換える（格子点間の直線補間が路面を超えないため）。
        /// </summary>
        static Field Rasterize(List<Line> lines, Vector3 origin, float cellX, float cellY, int resX, int resY, float half, float extra, float window, bool cut = false)
        {
            float minX = float.MaxValue, minZ = float.MaxValue, maxX = float.MinValue, maxZ = float.MinValue;
            foreach (var l in lines)
            {
                float r = MaxReach(l, extra);
                foreach (var p in l.pts)
                {
                    minX = Mathf.Min(minX, p.x - r); maxX = Mathf.Max(maxX, p.x + r);
                    minZ = Mathf.Min(minZ, p.z - r); maxZ = Mathf.Max(maxZ, p.z + r);
                }
            }
            int X0 = Mathf.Clamp(Mathf.FloorToInt((minX - origin.x) / cellX - half), 0, resX - 1);
            int X1 = Mathf.Clamp(Mathf.CeilToInt((maxX - origin.x) / cellX - half), 0, resX - 1);
            int Y0 = Mathf.Clamp(Mathf.FloorToInt((minZ - origin.z) / cellY - half), 0, resY - 1);
            int Y1 = Mathf.Clamp(Mathf.CeilToInt((maxZ - origin.z) / cellY - half), 0, resY - 1);
            var f = new Field { x0 = X0, y0 = Y0, w = X1 - X0 + 1, h = Y1 - Y0 + 1 };
            if (f.w <= 0 || f.h <= 0) return null;
            int count = f.w * f.h;
            f.edge = new float[count]; f.dist = new float[count]; f.height = new float[count];
            f.line = new int[count]; f.seg = new int[count]; f.segT = new float[count];
            for (int i = 0; i < count; i++) { f.edge[i] = float.MaxValue; f.dist[i] = float.MaxValue; f.line[i] = -1; }

            for (int li = 0; li < lines.Count; li++)
            {
                var l = lines[li];
                if (l.cutOnly != cut) continue;   // 橋の上の線（削るだけ）は別に描く
                float radius = MaxReach(l, extra);
                var line = l.pts;
                // open の端の先（端の線分の向きで端を越えた側）は端の線分だけが受け持つ（ほかの線分の丸い端を境の先へはみ出させない）
                Vector2 s0 = new Vector2(line[0].x, line[0].z), d0 = line.Count > 1 ? new Vector2(line[1].x, line[1].z) - s0 : Vector2.zero;
                Vector2 e0 = new Vector2(line[line.Count - 1].x, line[line.Count - 1].z), d1 = line.Count > 1 ? e0 - new Vector2(line[line.Count - 2].x, line[line.Count - 2].z) : Vector2.zero;
                for (int s = 0; s < line.Count - 1; s++)
                {
                    Vector3 a = line[s], b = line[s + 1];
                    int sx0 = Mathf.Clamp(Mathf.FloorToInt((Mathf.Min(a.x, b.x) - radius - origin.x) / cellX - half), X0, X1);
                    int sx1 = Mathf.Clamp(Mathf.CeilToInt((Mathf.Max(a.x, b.x) + radius - origin.x) / cellX - half), X0, X1);
                    int sy0 = Mathf.Clamp(Mathf.FloorToInt((Mathf.Min(a.z, b.z) - radius - origin.z) / cellY - half), Y0, Y1);
                    int sy1 = Mathf.Clamp(Mathf.CeilToInt((Mathf.Max(a.z, b.z) + radius - origin.z) / cellY - half), Y0, Y1);
                    Vector2 pa = new Vector2(a.x, a.z), pb = new Vector2(b.x, b.z);
                    Vector2 ab = pb - pa;
                    float abLen2 = Mathf.Max(1e-6f, ab.sqrMagnitude);
                    for (int y = sy0; y <= sy1; y++)
                    for (int x = sx0; x <= sx1; x++)
                    {
                        var p = new Vector2(origin.x + (x + half) * cellX, origin.z + (y + half) * cellY);
                        float raw = Vector2.Dot(p - pa, ab) / abLen2, t = Mathf.Clamp01(raw);
                        // 切るのは線分の丸い端だけ（線分の真横は、折り返して境の向こうへ戻ってきた道でもその線分の受け持ち）
                        if ((raw < 0f || raw > 1f) && ((s != 0 && l.openStart && Vector2.Dot(p - s0, d0) < 0f) || (s != line.Count - 2 && l.openEnd && Vector2.Dot(p - e0, d1) > 0f))) continue;
                        float d = Vector2.Distance(p, pa + ab * t);
                        float e = Mathf.Max(0f, d - l.half);
                        // 境で切れた端（open）の先は四角く: 縁からの距離は「横に縁を越えた分」と「端を越えた分」の合わせ
                        if ((raw < 0f && s == 0 && l.openStart) || (raw > 1f && s == line.Count - 2 && l.openEnd))
                        {
                            float abLen = Mathf.Sqrt(abLen2), over = (raw < 0f ? -raw : raw - 1f) * abLen;
                            float side = Mathf.Max(0f, Mathf.Abs(ab.x * (p.y - pa.y) - ab.y * (p.x - pa.x)) / abLen - l.half);
                            e = Mathf.Sqrt(side * side + over * over);
                        }
                        int i = f.Index(x, y);
                        // 路面の内側は縁距離が全区間で 0 になるので、同じ線の中では実距離が最も近い区間（真下の路面）を選ぶ。
                        // 別の線の面が重なる所（近い道路・交差点の手前の帯どうし）は低い方: 地形はどの路面の上にも出ない
                        float hy = Mathf.Lerp(a.y, b.y, t);
                        bool take = e < f.edge[i];
                        if (!take && e == f.edge[i]) take = e == 0f && f.line[i] != li ? hy < f.height[i] : d < f.dist[i];
                        if (take)
                        { f.edge[i] = e; f.dist[i] = d; f.height[i] = hy; f.line[i] = li; f.seg[i] = s; f.segT[i] = t; }
                    }
                }
            }

            if (window > 0f)
            {
                for (int i = 0; i < count; i++)
                {
                    if (f.line[i] < 0) continue;
                    var line = lines[f.line[i]].pts;
                    int s = f.seg[i];
                    float t = f.segT[i];
                    float minY = f.height[i];
                    float acc = Vector3.Distance(line[s], line[s + 1]) * t;
                    for (int k = s; k >= 0 && acc <= window; k--)
                    {
                        minY = Mathf.Min(minY, line[k].y);
                        if (k > 0) acc += Vector3.Distance(line[k - 1], line[k]);
                    }
                    acc = Vector3.Distance(line[s], line[s + 1]) * (1f - t);
                    for (int k = s + 1; k < line.Count && acc <= window; k++)
                    {
                        minY = Mathf.Min(minY, line[k].y);
                        if (k + 1 < line.Count) acc += Vector3.Distance(line[k], line[k + 1]);
                    }
                    f.height[i] = minY;
                }
            }

            for (int li = 0; li < lines.Count; li++)
            {
                var l = lines[li];
                if (l.polygon == null || l.cutOnly != cut) continue;   // 橋の上の交差点の面は、削るだけの方で
                // 多角形を囲む範囲の格子だけ（外の格子は InsidePolygon が偽なので答えは同じ）
                float pminX = float.MaxValue, pminZ = float.MaxValue, pmaxX = float.MinValue, pmaxZ = float.MinValue;
                foreach (var q in l.polygon) { pminX = Mathf.Min(pminX, q.x); pmaxX = Mathf.Max(pmaxX, q.x); pminZ = Mathf.Min(pminZ, q.z); pmaxZ = Mathf.Max(pmaxZ, q.z); }
                int px0 = Mathf.Max(X0, Mathf.FloorToInt((pminX - origin.x) / cellX - half)), px1 = Mathf.Min(X1, Mathf.CeilToInt((pmaxX - origin.x) / cellX - half));
                int py0 = Mathf.Max(Y0, Mathf.FloorToInt((pminZ - origin.z) / cellY - half)), py1 = Mathf.Min(Y1, Mathf.CeilToInt((pmaxZ - origin.z) / cellY - half));
                for (int y = py0; y <= py1; y++)
                for (int x = px0; x <= px1; x++)
                {
                    float px = origin.x + (x + half) * cellX, pz = origin.z + (y + half) * cellY;
                    if (!InsidePolygon(l.polygon, px, pz)) continue;
                    int i = f.Index(x, y);
                    f.edge[i] = 0f; f.dist[i] = 0f; f.height[i] = PolygonHeight(l, px, pz); f.line[i] = li;
                }
            }
            return f;
        }

        /// <summary>点が路面の内側にある路面（木・草の除去判定用）。無ければ null。</summary>
        static Line InsideRoad(List<Line> lines, Vector3 p)
        {
            var pp = new Vector2(p.x, p.z);
            foreach (var l in lines)
            {
                if (l.polygon != null) { if (InsidePolygon(l.polygon, p.x, p.z)) return l; continue; }
                var line = l.pts;
                for (int s = 0; s < line.Count - 1; s++)
                {
                    Vector2 pa = new Vector2(line[s].x, line[s].z), pb = new Vector2(line[s + 1].x, line[s + 1].z);
                    Vector2 ab = pb - pa;
                    float t = Mathf.Clamp01(Vector2.Dot(pp - pa, ab) / Mathf.Max(1e-6f, ab.sqrMagnitude));
                    if (Vector2.Distance(pp, pa + ab * t) <= l.half) return l;
                }
            }
            return null;
        }

        /// <summary>0=平坦 … 1=影響なし の重み（smoothstep）。</summary>
        /// <summary>
        /// 合わせて変えた所の崖を均す: 変えたセル（idx）のうち fixedCell でない物で、隣との差が lim（45°、正規化した高さ）を超え、しかも元（before）より急になった所を、
        /// 超えた分だけ寄せる（相手も動かせるなら半分ずつ）。法面の終わり・近い道の帯の切り替わり・折り返す道の脚の間など、どこでできた段でも同じ決まりで均す。
        /// 路面・肩・橋の下（削るだけ）と、変えていないセルは動かさない。
        /// </summary>
        static void SmoothCliffs(float[,] h, float[,] before, List<int> idx, int w, int hgt, System.Func<int, bool> fixedCell, float lim)
        {
            var mov = new bool[w * hgt];
            foreach (int i in idx) mov[i] = !fixedCell(i);
            for (int it = 0; it < 256; it++)
            {
                bool any = false;
                for (int q = 0; q < idx.Count; q++)
                {
                    int i = idx[(it & 1) == 0 ? q : idx.Count - 1 - q];   // 行きと帰りを交互に（段が両方向へ早く行き渡る）
                    if (!mov[i]) continue;
                    int y = i / w, x = i % w;
                    for (int k = 0; k < 4; k++)
                    {
                        int nx = x + (k == 0 ? 1 : k == 1 ? -1 : 0), ny = y + (k == 2 ? 1 : k == 3 ? -1 : 0);
                        if (nx < 0 || ny < 0 || nx >= w || ny >= hgt) continue;
                        float d = h[y, x] - h[ny, nx], ex = Mathf.Abs(d) - Mathf.Max(lim, Mathf.Abs(before[y, x] - before[ny, nx]));
                        if (ex <= 1e-6f) continue;
                        float sgn = Mathf.Sign(d);
                        if (mov[ny * w + nx]) { h[y, x] -= sgn * ex * 0.5f; h[ny, nx] += sgn * ex * 0.5f; }
                        else h[y, x] -= sgn * ex;
                        any = true;
                    }
                }
                if (!any) break;
            }
        }

        static float Blend(float e, float flat, float falloff)
        {
            if (e <= flat) return 0f;
            if (falloff <= 0f || e >= flat + falloff) return 1f;
            float t = (e - flat) / falloff;
            return t * t * (3f - 2f * t);
        }

        /// <summary>
        /// 格子 1 辺の間を直線補間した地形が路面を超える量。谷型（下に凹む）の区間でだけ正になる。
        /// 路面高さは V1 の最寄り区間の前後を探して求める。
        /// </summary>
        /// <summary>点 (px, pz) が線 l の面（多角形の内側か、折れ線から half 以内）にあれば、そこの路面高さ。</summary>
        static bool CoverHeight(Line l, int segHint, float px, float pz, int reach, out float y)
        {
            if (l.polygon != null && InsidePolygon(l.polygon, px, pz)) { y = PolygonHeight(l, px, pz); return true; }
            y = RoadHeightNear(l, segHint, px, pz, reach, out float d);
            return d <= l.half;
        }

        static float RoadHeightNear(Line l, int segHint, float px, float pz, int reach, out float dist)
        {
            var line = l.pts;
            dist = float.MaxValue;
            if (line.Count == 0) return 0f;
            if (line.Count == 1) { dist = Vector2.Distance(new Vector2(px, pz), new Vector2(line[0].x, line[0].z)); return line[0].y; }
            // 手がかりの線分番号が線の範囲外（別の線の番号など）なら線全体を探す。
            // 探す範囲が空だと高さ 0 を返し、標高の高い場所で地形を何十 m も掘ってしまうため
            if (segHint < 0 || segHint > line.Count - 2) { segHint = 0; reach = line.Count; }
            float best = float.MaxValue, y = line[0].y;
            int s0 = Mathf.Max(0, segHint - reach), s1 = Mathf.Min(line.Count - 2, segHint + reach);
            var p = new Vector2(px, pz);
            for (int s = s0; s <= s1; s++)
            {
                Vector2 a = new Vector2(line[s].x, line[s].z), b = new Vector2(line[s + 1].x, line[s + 1].z);
                Vector2 ab = b - a;
                float t = Mathf.Clamp01(Vector2.Dot(p - a, ab) / Mathf.Max(1e-6f, ab.sqrMagnitude));
                float d = Vector2.Distance(p, a + ab * t);
                if (d < best) { best = d; y = Mathf.Lerp(line[s].y, line[s + 1].y, t); }
            }
            dist = best;
            return y;
        }

        /// <summary>路面のメッシュの上を向いた三角形 1 つ（ワールド）。テレインはこの下に収める。</summary>
        struct Roof { public Vector3 a, b, c; public float offset; }

        /// <summary>道路網の路面のメッシュ（上を向いた面）を集める。</summary>
        static void AddRoof(KaidoNetwork net, List<Roof> roof)
        {
            foreach (Transform t in net.transform)
            {
                if (!t.name.StartsWith(KaidoNetwork.MeshChildName)) continue;
                foreach (var mf in t.GetComponentsInChildren<MeshFilter>(false))
                {
                    var m = mf.sharedMesh; if (m == null) continue;
                    var v = m.vertices; var M = mf.transform.localToWorldMatrix;
                    for (int i = 0; i < v.Length; i++) v[i] = M.MultiplyPoint3x4(v[i]);
                    for (int sub = 0; sub < m.subMeshCount; sub++)
                    {
                        var tri = m.GetTriangles(sub);
                        for (int k = 0; k + 2 < tri.Length; k += 3)
                        {
                            Vector3 a = v[tri[k]], b = v[tri[k + 1]], c = v[tri[k + 2]];
                            var n = Vector3.Cross(b - a, c - a);
                            if (n.sqrMagnitude < 1e-10f || n.normalized.y < 0.7f) continue;   // 上を向いた面だけ（側面・裏は入れない）
                            roof.Add(new Roof { a = a, b = b, c = c, offset = net.terrainHeightOffset });
                        }
                    }
                }
            }
        }

        /// <summary>三角形 r の上で (x, z) にいちばん近い点の高さ（水平で測る）と、その水平の距離。</summary>
        static float RoofHeight(Roof r, float x, float z, out float dist)
        {
            Vector2 p = new Vector2(x, z), A = new Vector2(r.a.x, r.a.z), B = new Vector2(r.b.x, r.b.z), C = new Vector2(r.c.x, r.c.z);
            float den = (B.y - C.y) * (A.x - C.x) + (C.x - B.x) * (A.y - C.y);
            if (Mathf.Abs(den) > 1e-9f)
            {
                float u = ((B.y - C.y) * (p.x - C.x) + (C.x - B.x) * (p.y - C.y)) / den, w = ((C.y - A.y) * (p.x - C.x) + (A.x - C.x) * (p.y - C.y)) / den;
                if (u >= 0f && w >= 0f && u + w <= 1f) { dist = 0f; return u * r.a.y + w * r.b.y + (1f - u - w) * r.c.y; }
            }
            float best = float.MaxValue, y = r.a.y;
            void Edge(Vector2 P, Vector2 Q, float yp, float yq)
            {
                var pq = Q - P; float t = pq.sqrMagnitude > 1e-12f ? Mathf.Clamp01(Vector2.Dot(p - P, pq) / pq.sqrMagnitude) : 0f;
                float d = (P + pq * t - p).magnitude;
                if (d < best) { best = d; y = Mathf.Lerp(yp, yq, t); }
            }
            Edge(A, B, r.a.y, r.b.y); Edge(B, C, r.b.y, r.c.y); Edge(C, A, r.c.y, r.a.y);
            dist = best;
            return y;
        }

        const float BandChange = 0.1f;    // これ以上高さを変えた所（法面）は木・草を除き、Splat を塗り始める (m)
        const float SplatChange = 0.5f;   // これ以上高さを変えた所は Splat を濃さ 1 で塗る (m)

        /// <summary>world にいちばん近い高さの格子点を受け持つ線（無ければ null）。</summary>
        static Line NearLine(Field f, List<Line> lines, Vector3 origin, float cellX, float cellZ, Vector3 world)
        {
            if (f == null) return null;
            int x = Mathf.RoundToInt((world.x - origin.x) / cellX), z = Mathf.RoundToInt((world.z - origin.z) / cellZ);
            if (x < f.x0 || z < f.y0 || x >= f.x0 + f.w || z >= f.y0 + f.h) return null;
            int i = f.Index(x, z);
            return f.line[i] >= 0 ? lines[f.line[i]] : null;
        }

        /// <param name="full">false なら高さだけ（取り消しの記録・草・Splat・木はしない。試験で合わせた後の路面の潜りを見るとき）</param>
        static KaidoTerrainBackup Apply(List<Line> lines, List<Roof> roof = null, bool full = true)
        {
            Bounds bb = new Bounds(lines[0].pts[0], Vector3.zero);
            float far = 0f;
            foreach (var l in lines) { far = Mathf.Max(far, MaxReach(l, 0f)); foreach (var p in l.pts) bb.Encapsulate(p); }
            bb.Expand(60f + far * 2f);

            var backup = ScriptableObject.CreateInstance<KaidoTerrainBackup>();
            foreach (var terrain in Terrain.activeTerrains)
            {
                var data = terrain.terrainData;
                if (data == null) continue;
                var tb = new Bounds(terrain.transform.position + data.size * 0.5f, data.size);
                if (!tb.Intersects(bb)) continue;

                if (full) Undo.RegisterCompleteObjectUndo(data, "Kaido Flatten Terrain");
                var e = new KaidoTerrainBackup.Entry { data = data };
                Vector3 origin = terrain.transform.position;
                Vector3 size = data.size;

                // ---- 高さ（頂点グリッド: 端が 0 と size）----
                int hres = data.heightmapResolution;
                float cellX = size.x / (hres - 1), cellZ = size.z / (hres - 1);
                float cellDiag = Mathf.Sqrt(cellX * cellX + cellZ * cellZ);
                var hf = Rasterize(lines, origin, cellX, cellZ, hres, hres, 0f, cellDiag, 0f);
                float[,] hBefore = null, hAfter = null;
                // 高さを変えた量 (m)。world を囲む 4 つの格子点の最大。木・草・Splat の帯は高さを変えた所（法面を含む）に合わせる
                float Changed(Vector3 world)
                {
                    if (hBefore == null) return 0f;
                    float fx = (world.x - origin.x) / cellX - hf.x0, fz = (world.z - origin.z) / cellZ - hf.y0;
                    int x0 = Mathf.FloorToInt(fx), z0 = Mathf.FloorToInt(fz);
                    float m = 0f;
                    for (int z = z0; z <= z0 + 1; z++)
                    for (int x = x0; x <= x0 + 1; x++)
                        if (x >= 0 && z >= 0 && x < hf.w && z < hf.h) m = Mathf.Max(m, Mathf.Abs(hAfter[z, x] - hBefore[z, x]));
                    return m * size.y;
                }
                if (hf != null)
                {
                    float[,] heights = data.GetHeights(hf.x0, hf.y0, hf.w, hf.h);
                    hBefore = (float[,])heights.Clone(); hAfter = heights;
                    int count = hf.w * hf.h;
                    var target = new float[count];   // 路面 + オフセット（ワールド高さ）
                    var flat = new bool[count];      // 完全に平らにする範囲
                    var touched = new bool[count];
                    for (int i = 0; i < count; i++)
                    {
                        if (hf.line[i] < 0) continue;
                        var l = lines[hf.line[i]];
                        float edge = hf.edge[i];
                        float flatW = l.shoulder + cellDiag;
                        if (edge > flatW + Band(l)) continue;
                        // 路面の内側と、縁に接する格子 1 マスまでは少し下げる。その外側の肩は路面と同じ高さ
                        float offset = edge <= cellDiag ? l.heightOffset : 0f;
                        target[i] = hf.height[i] + offset;
                        flat[i] = edge <= flatW;
                        touched[i] = true;
                    }

                    // 格子の辺ごとに、直線補間が路面を超える分（谷型の区間）だけ両端を下げる。
                    // 尾根や一定勾配では下げないので、地形が路面から離れない
                    var drop = new float[count];
                    int reach = Mathf.CeilToInt(cellDiag * 2f) + 2;
                    int[] dx = { 1, 0, 1, -1 }, dy = { 0, 1, 1, 1 };
                    for (int y = 0; y < hf.h; y++)
                    for (int x = 0; x < hf.w; x++)
                    {
                        int i = y * hf.w + x;
                        if (!flat[i]) continue;
                        var l = lines[hf.line[i]];
                        float wx0 = origin.x + (hf.x0 + x) * cellX, wz0 = origin.z + (hf.y0 + y) * cellZ;
                        for (int k = 0; k < 4; k++)
                        {
                            int nx = x + dx[k], ny = y + dy[k];
                            if (nx < 0 || ny < 0 || nx >= hf.w || ny >= hf.h) continue;
                            int j = ny * hf.w + nx;
                            if (!flat[j]) continue;
                            float wx1 = origin.x + (hf.x0 + nx) * cellX, wz1 = origin.z + (hf.y0 + ny) * cellZ;
                            var lj = lines[hf.line[j]];
                            float offset = Mathf.Min(hf.edge[i] <= cellDiag ? l.heightOffset : 0f, hf.edge[j] <= cellDiag ? lj.heightOffset : 0f);
                            float over = 0f;
                            for (int q = 1; q <= 3; q++)
                            {
                                float t = q / 4f;
                                float chord = Mathf.Lerp(target[i], target[j], t);
                                float px = Mathf.Lerp(wx0, wx1, t), pz = Mathf.Lerp(wz0, wz1, t);
                                // 比べるのはその点を覆う路面（両端の格子の線のうち、点が面の内側にあるもの）だけ。
                                // 覆う路面の無い点（肩・別の高さの道路どうしの間の崖）は、片方の道路の高さで削らない
                                if (CoverHeight(l, hf.seg[i], px, pz, reach, out float ri)) over = Mathf.Max(over, chord - (ri + offset));
                                if (lj != l && CoverHeight(lj, hf.seg[j], px, pz, reach, out float rj)) over = Mathf.Max(over, chord - (rj + offset));
                            }
                            if (over > 0f) { drop[i] = Mathf.Max(drop[i], over); drop[j] = Mathf.Max(drop[j], over); }
                        }
                    }

                    var idx = new List<int>(); var val = new List<float>();
                    // 橋の上の線（cutOnly）: 路面（＋オフセット）より上に出たテレインを削るだけ。ほかの道路の合わせ方の後に重ねる（低い方）。
                    // 地面の高さの橋で床版が埋まらず、高い橋の下の谷・下の道路の肩はそのまま
                    var cf = lines.Exists(q => q.cutOnly) ? Rasterize(lines, origin, cellX, cellZ, hres, hres, 0f, cellDiag, 0f, true) : null;
                    // 路面のメッシュの上限: 格子の点から 1 マス（対角）以内に路面の三角形があれば、テレインはその高さ（＋オフセット）を超えない。
                    // 線から作る形（帯・交差点の面）と実際の路面が違う所（急カーブの均し・帯の縁の折り返し・地面の高さの橋など）でも路面が埋まらない
                    float[] cap = null;
                    if (roof != null && roof.Count > 0)
                    {
                        cap = new float[count];
                        for (int i = 0; i < count; i++) cap[i] = float.PositiveInfinity;
                        foreach (var r in roof)
                        {
                            float minX = Mathf.Min(r.a.x, Mathf.Min(r.b.x, r.c.x)) - cellDiag, maxX = Mathf.Max(r.a.x, Mathf.Max(r.b.x, r.c.x)) + cellDiag;
                            float minZ = Mathf.Min(r.a.z, Mathf.Min(r.b.z, r.c.z)) - cellDiag, maxZ = Mathf.Max(r.a.z, Mathf.Max(r.b.z, r.c.z)) + cellDiag;
                            int gx0 = Mathf.Max(0, Mathf.CeilToInt((minX - origin.x) / cellX) - hf.x0), gx1 = Mathf.Min(hf.w - 1, Mathf.FloorToInt((maxX - origin.x) / cellX) - hf.x0);
                            int gy0 = Mathf.Max(0, Mathf.CeilToInt((minZ - origin.z) / cellZ) - hf.y0), gy1 = Mathf.Min(hf.h - 1, Mathf.FloorToInt((maxZ - origin.z) / cellZ) - hf.y0);
                            for (int y = gy0; y <= gy1; y++)
                            for (int x = gx0; x <= gx1; x++)
                            {
                                float ry = RoofHeight(r, origin.x + (hf.x0 + x) * cellX, origin.z + (hf.y0 + y) * cellZ, out float d);
                                if (d > cellDiag) continue;
                                int i = y * hf.w + x;
                                cap[i] = Mathf.Min(cap[i], ry + r.offset);
                            }
                        }
                    }
                    for (int y = 0; y < hf.h; y++)
                    for (int x = 0; x < hf.w; x++)
                    {
                        int i = y * hf.w + x;
                        float orig = heights[y, x];
                        float nv = orig;
                        var cw = new Vector2(origin.x + (hf.x0 + x) * cellX, origin.z + (hf.y0 + y) * cellZ);
                        if (touched[i])
                        {
                            var l = lines[hf.line[i]];
                            float tgt = Mathf.Clamp01((target[i] - drop[i] - origin.y) / size.y);
                            float flatW = l.shoulder + cellDiag;
                            if (flat[i]) nv = tgt;
                            else
                            {
                                float bv = Mathf.Lerp(tgt, orig, Blend(hf.edge[i], flatW, l.falloff));
                                nv = SlopeClamp(l, hf.seg[i], hf.segT[i], cw, bv, tgt, hf.edge[i] - flatW, size.y);   // 法面の終わり（元の地形に届いた所か最大幅）の先は戻す
                            }
                        }
                        if (cf != null && cf.line[i] >= 0)
                        {
                            var c = lines[cf.line[i]];
                            float flatW = c.shoulder + cellDiag;
                            if (cf.edge[i] <= flatW + Band(c))
                            {
                                float ctgt = Mathf.Clamp01((cf.height[i] + (cf.edge[i] <= cellDiag ? c.heightOffset : 0f) - origin.y) / size.y);
                                float cv = Mathf.Lerp(ctgt, nv, Blend(cf.edge[i], flatW, c.falloff));
                                cv = SlopeClamp(c, cf.seg[i], cf.segT[i], cw, cv, ctgt, cf.edge[i] - flatW, size.y);   // 削るだけなので上だけ収める
                                nv = Mathf.Min(nv, cv);
                            }
                        }
                        if (cap != null && !float.IsInfinity(cap[i])) nv = Mathf.Min(nv, Mathf.Clamp01((cap[i] - origin.y) / size.y));
                        if (Mathf.Abs(nv - orig) < 1e-7f) continue;
                        idx.Add(i); val.Add(orig);
                        heights[y, x] = nv;
                    }
                    SmoothCliffs(heights, hBefore, idx, hf.w, hf.h, i => (touched[i] && flat[i]) || (cap != null && !float.IsInfinity(cap[i])) || (cf != null && cf.line[i] >= 0), Mathf.Min(cellX, cellZ) / size.y);
                    e.hx = hf.x0; e.hy = hf.y0; e.hw = hf.w; e.hh = hf.h;
                    e.hIdx = idx.ToArray(); e.hVal = val.ToArray();
                    data.SetHeights(hf.x0, hf.y0, heights);
                }

                // ---- 草 (Detail): 路面の内側と、高さを BandChange 以上変えた所（法面）を消す ----
                if (full && lines.Exists(l => l.removeDetails) && data.detailPrototypes.Length > 0)
                {
                    int dres = data.detailResolution;
                    var df = Rasterize(lines, origin, size.x / dres, size.z / dres, dres, dres, 0.5f, 0f, 0f);
                    if (df != null)
                    {
                        int layers = data.detailPrototypes.Length;
                        var idx = new List<int>(); var val = new List<int>();
                        for (int l = 0; l < layers; l++)
                        {
                            int[,] layer = data.GetDetailLayer(df.x0, df.y0, df.w, df.h, l);
                            bool any = false;
                            for (int y = 0; y < df.h; y++)
                            for (int x = 0; x < df.w; x++)
                            {
                                int i = y * df.w + x;
                                if (df.line[i] < 0 || !lines[df.line[i]].removeDetails || layer[y, x] == 0) continue;
                                if (df.edge[i] > 0f && Changed(new Vector3(origin.x + (df.x0 + x + 0.5f) * size.x / dres, 0f, origin.z + (df.y0 + y + 0.5f) * size.z / dres)) < BandChange) continue;
                                idx.Add(l * df.w * df.h + i); val.Add(layer[y, x]);
                                layer[y, x] = 0; any = true;
                            }
                            if (any) data.SetDetailLayer(df.x0, df.y0, l, layer);
                        }
                        e.dx = df.x0; e.dy = df.y0; e.dw = df.w; e.dh = df.h; e.detailLayers = layers;
                        e.dIdx = idx.ToArray(); e.dVal = val.ToArray();
                    }
                }

                // ---- Splatmap ----
                if (full && lines.Exists(l => l.paintSplat) && data.alphamapLayers > 0)
                {
                    int ares = data.alphamapResolution;
                    var af = Rasterize(lines, origin, size.x / ares, size.z / ares, ares, ares, 0.5f, 0f, 0f);
                    if (af != null)
                    {
                        int layers = data.alphamapLayers;
                        float[,,] a = data.GetAlphamaps(af.x0, af.y0, af.w, af.h);
                        var idx = new List<int>(); var val = new List<float>();
                        bool any = false;
                        for (int y = 0; y < af.h; y++)
                        for (int x = 0; x < af.w; x++)
                        {
                            int i = y * af.w + x;
                            if (af.line[i] < 0) continue;
                            var ln = lines[af.line[i]];
                            if (!ln.paintSplat || af.edge[i] > ln.shoulder + Band(ln)) continue;
                            int li = Mathf.Clamp(ln.splatLayer, 0, layers - 1);
                            // 路面の下からなだらかにつなぐ帯まで、と法面（高さを変えた量で BandChange から SplatChange までで濃くする）の濃い方
                            float ch = Changed(new Vector3(origin.x + (af.x0 + x + 0.5f) * size.x / ares, 0f, origin.z + (af.y0 + y + 0.5f) * size.z / ares));
                            float wgt = Mathf.Max(1f - Blend(af.edge[i], ln.shoulder, ln.falloff), Mathf.InverseLerp(BandChange, SplatChange, ch));
                            if (wgt <= 0f) continue;
                            for (int l = 0; l < layers; l++)
                            {
                                idx.Add(i * layers + l); val.Add(a[y, x, l]);
                                a[y, x, l] = Mathf.Lerp(a[y, x, l], l == li ? 1f : 0f, wgt);
                            }
                            any = true;
                        }
                        if (any) data.SetAlphamaps(af.x0, af.y0, a);
                        e.ax = af.x0; e.ay = af.y0; e.aw = af.w; e.ah = af.h; e.alphaLayers = layers;
                        e.aIdx = idx.ToArray(); e.aVal = val.ToArray();
                    }
                }

                // ---- 木: 路面の内側と、高さを BandChange 以上変えた所（法面）を消す ----
                if (full && lines.Exists(l => l.removeTrees) && data.treeInstanceCount > 0)
                {
                    var trees = data.treeInstances;
                    var keep = new List<TreeInstance>(trees.Length);
                    var removed = new List<KaidoTerrainBackup.Tree>();
                    for (int i = 0; i < trees.Length; i++)
                    {
                        var t = trees[i];
                        Vector3 world = origin + Vector3.Scale(t.position, size);
                        var inside = InsideRoad(lines, world);
                        bool cut = inside != null ? inside.removeTrees : NearLine(hf, lines, origin, cellX, cellZ, world)?.removeTrees == true && Changed(world) >= BandChange;
                        if (!cut) { keep.Add(t); continue; }
                        removed.Add(new KaidoTerrainBackup.Tree
                        {
                            position = t.position, widthScale = t.widthScale, heightScale = t.heightScale,
                            rotation = t.rotation, color = t.color, lightmapColor = t.lightmapColor, prototypeIndex = t.prototypeIndex
                        });
                    }
                    if (removed.Count > 0)
                    {
                        data.SetTreeInstances(keep.ToArray(), true);
                        e.removedTrees = removed.ToArray();
                    }
                }

                backup.entries.Add(e);
                if (full) EditorUtility.SetDirty(data);
            }

            if (backup.entries.Count == 0)
            {
                UnityEngine.Object.DestroyImmediate(backup);
                Debug.LogWarning("Kaido: no terrain under the roads");
                return null;
            }
            return backup;
        }

        static bool RestoreBackup(KaidoTerrainBackup backup)
        {
            if (backup == null) return false;
            foreach (var e in backup.entries)
            {
                var data = e.data;
                if (data == null) continue;
                Undo.RegisterCompleteObjectUndo(data, "Kaido Restore Terrain");
                if (e.hIdx != null && e.hIdx.Length > 0 && e.hw > 0)
                {
                    var h = data.GetHeights(e.hx, e.hy, e.hw, e.hh);
                    for (int k = 0; k < e.hIdx.Length; k++) h[e.hIdx[k] / e.hw, e.hIdx[k] % e.hw] = e.hVal[k];
                    data.SetHeights(e.hx, e.hy, h);
                }
                if (e.dIdx != null && e.dIdx.Length > 0 && e.dw > 0)
                {
                    int per = e.dw * e.dh;
                    int layers = Mathf.Min(e.detailLayers, data.detailPrototypes.Length);
                    for (int l = 0; l < layers; l++)
                    {
                        var layer = data.GetDetailLayer(e.dx, e.dy, e.dw, e.dh, l);
                        bool any = false;
                        for (int k = 0; k < e.dIdx.Length; k++)
                        {
                            if (e.dIdx[k] / per != l) continue;
                            int i = e.dIdx[k] % per;
                            layer[i / e.dw, i % e.dw] = e.dVal[k]; any = true;
                        }
                        if (any) data.SetDetailLayer(e.dx, e.dy, l, layer);
                    }
                }
                if (e.aIdx != null && e.aIdx.Length > 0 && e.aw > 0 && e.alphaLayers == data.alphamapLayers)
                {
                    var a = data.GetAlphamaps(e.ax, e.ay, e.aw, e.ah);
                    for (int k = 0; k < e.aIdx.Length; k++)
                    {
                        int i = e.aIdx[k] / e.alphaLayers, l = e.aIdx[k] % e.alphaLayers;
                        a[i / e.aw, i % e.aw, l] = e.aVal[k];
                    }
                    data.SetAlphamaps(e.ax, e.ay, a);
                }
                if (e.removedTrees != null && e.removedTrees.Length > 0)
                {
                    var list = new List<TreeInstance>(data.treeInstances);
                    foreach (var t in e.removedTrees)
                        list.Add(new TreeInstance
                        {
                            position = t.position, widthScale = t.widthScale, heightScale = t.heightScale,
                            rotation = t.rotation, color = t.color, lightmapColor = t.lightmapColor, prototypeIndex = t.prototypeIndex
                        });
                    data.SetTreeInstances(list.ToArray(), true);
                }
                EditorUtility.SetDirty(data);
            }
            string path = AssetDatabase.GetAssetPath(backup);
            if (!string.IsNullOrEmpty(path)) AssetDatabase.DeleteAsset(path);
            return true;
        }
    }
}
