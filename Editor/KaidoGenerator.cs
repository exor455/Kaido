using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.Splines;
using Builder = KaidoTool.Editor.KaidoMeshBuilder.Builder;
using Sample = KaidoTool.Editor.KaidoMeshBuilder.Sample;

[assembly: System.Runtime.CompilerServices.InternalsVisibleTo("Kaido.Dev.Editor")]   // 開発用（配布しない KaidoDev）から中の関数を使う

namespace KaidoTool.Editor
{
    /// <summary>ネットワーク全体のメッシュ生成、アセット保存、孤立アセットの削除。</summary>
    public static class KaidoGenerator
    {
        public const string GeneratedRoot = KaidoPaths.Data + "/Generated";

        static readonly HashSet<KaidoNetwork> regenerating = new HashSet<KaidoNetwork>();
        /// <summary>生成中にノットを揃える際、Spline.Changed からの再生成を抑止する。</summary>
        public static bool Suppress { get; private set; }

        [MenuItem("GameObject/Kaido/Create Road Network", false, 10)]
        public static void CreateNetworkMenu() => KaidoStroke.Start(CreateNetwork());

        public static KaidoNetwork CreateNetwork()
        {
            var go = new GameObject("Kaido Network");
            Undo.RegisterCreatedObjectUndo(go, "Create Kaido Network");
            var net = go.AddComponent<KaidoNetwork>();
            net.dataVersion = 14;   // 新しい道路網は今の形（道幅は自動）。移行は走らせない
            net.batchingStatic = true;
            net.brushMaxGrade = 0f;   // 新しい道路網は勾配の上限なし（地形なりに沿わせる）
            GameObjectUtility.SetStaticEditorFlags(go, DefaultStatic);
            EnsureHierarchy(net);
            net.material = KaidoPresets.FindPreset("Asphalt", net.style);   // 同梱のプリセット（無ければ空のまま）
            Selection.activeGameObject = go;
            return net;
        }

        public static string NewId() => Guid.NewGuid().ToString("N").Substring(0, 12);

        public static void EnsureHierarchy(KaidoNetwork net)
        {
            if (string.IsNullOrEmpty(net.netId)) { net.netId = NewId(); EditorUtility.SetDirty(net); }
            if (net.splineContainer == null)
            {
                var t = net.transform.Find(KaidoNetwork.SplineChildName);
                if (t == null)
                {
                    var go = new GameObject(KaidoNetwork.SplineChildName);
                    Undo.RegisterCreatedObjectUndo(go, "Create spline child");
                    go.transform.SetParent(net.transform, false);
                    t = go.transform;
                }
                net.splineContainer = t.GetComponent<SplineContainer>() ?? Undo.AddComponent<SplineContainer>(t.gameObject);
                EditorUtility.SetDirty(net);
            }
            var st = net.splineContainer.transform;
            st.gameObject.tag = "EditorOnly";
            if (st.localPosition != Vector3.zero || st.localRotation != Quaternion.identity || st.localScale != Vector3.one)
            {
                st.localPosition = Vector3.zero; st.localRotation = Quaternion.identity; st.localScale = Vector3.one;
            }
        }

        // 生成物（メッシュ・標識・付属物の子）は Undo に載せない。Undo するのはスプラインと交差点のデータだけで、
        // Undo/Redo の後に KaidoSplineWatcher が再生成して生成物を合わせる（Ctrl+Z 1 回 = 操作 1 つ）
        public static GameObject EnsureChild(Transform parent, string name)
        {
            var t = parent.Find(name);
            if (t != null) return t.gameObject;
            var go = new GameObject(name);
            go.transform.SetParent(parent, false);
            return go;
        }

        public static T EnsureComponent<T>(GameObject go) where T : Component
        {
            var c = go.GetComponent<T>();
            return c != null ? c : go.AddComponent<T>();
        }

        static void DestroyChild(Transform parent, string name)
        {
            var t = parent.Find(name);
            if (t != null) UnityEngine.Object.DestroyImmediate(t.gameObject);
        }

        public static void Regenerate(KaidoNetwork net)
        {
            if (net == null || regenerating.Contains(net)) return;
            regenerating.Add(net);
            Suppress = true;
            terrainVersion++;   // 全体の作り直しではテレインの高さも読み直す（高さを変える道具の後で全体を作り直すので）
            try { RegenerateInternal(net); }
            finally { FlushBakes(); regenerating.Remove(net); Suppress = false; boxNet = null; boxes = null; }
        }

        /// <summary>道路網ごとの、テレインに潜っている道の長さ (m)。作り直すたびに測る（Inspector の案内用）。</summary>
        public static readonly Dictionary<KaidoNetwork, float> Buried = new Dictionary<KaidoNetwork, float>();

        /// <summary>中心線を 2m ごとに見て、テレインが路面より 0.3m 以上高い所の長さ。テレインが無ければ 0。橋の範囲は数えない。</summary>
        public static float BuriedLength(KaidoNetwork net)
        {
            if (net == null || net.splineContainer == null) return 0f;
            float total = 0f;
            for (int i = 0; i < net.splineContainer.Splines.Count; i++) total += BuriedLength(net, i);
            return total;
        }

        /// <summary>区間 i の分。</summary>
        static float BuriedLength(KaidoNetwork net, int i)
        {
            if (Terrain.activeTerrains.Length == 0) return 0f;
            float total = 0f;
            var sp = net.splineContainer.Splines[i]; if (sp.Count < 2) return 0f;
            float len = sp.GetLength();
            var zones = KaidoTerrainTool.NoFitZones(net);
            for (float d = 1f; d < len; d += 2f)
            {
                if (KaidoGradeSep.OnBridge(net, i, d, len, 0f)) continue;
                var w = net.transform.TransformPoint((Vector3)sp.EvaluatePosition(sp.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Normalized)));
                if (zones.Count > 0 && KaidoTerrainTool.InNoFit(zones, w)) continue;   // 「テレインを合わせない」範囲は数えない（検査と同じ）
                float ty = KaidoTerrainTool.TerrainY(w);
                if (!float.IsNaN(ty) && ty > w.y + 0.3f) total += 2f;
            }
            return total;
        }

        /// <summary>各スプラインの両端の切り詰め長と、端の区画線。</summary>
        public class SplineInfo
        {
            public float startTrim, endTrim;          // メッシュの切り詰め（道なりは 0）
            public float startMarkTrim, endMarkTrim;  // 区画線の切り詰め（交差点の手前で止める）
            public KaidoMarkings.EndMarks start, end;
            public bool startSpeedText, endSpeedText;  // その端の交差点から出る車向けに路面の速度数字を描く
            public Material startBlend, endBlend;      // その端の境目の帯で混ぜる先（交差点の面のマテリアル。KaidoNodes.BlendTarget）。混ぜなければ null
            public float startBlendLen, endBlendLen;   // その端の帯の長さ（blendLength から、脇道の口のパッチの中で混ぜた分を引いた残り）
        }

        public static List<KaidoNodes.Geometry> ComputeNodes(KaidoNetwork net, out SplineInfo[] infos)
        {
            int count = net.splineContainer.Splines.Count;
            infos = new SplineInfo[count];
            for (int i = 0; i < count; i++) infos[i] = new SplineInfo();
            var geoms = new List<KaidoNodes.Geometry>();
            foreach (var node in net.nodes)
            {
                var g = KaidoNodes.ComputeGeometry(net, node);
                geoms.Add(g);
                foreach (var a in g.approaches)
                {
                    var info = infos[a.arm.spline];
                    KaidoMarkings.EndMarks marks;
                    if (KaidoWalkBands.MidCrosswalk(g))
                    {
                        // 継ぎ目の横断歩道: 中心に揃えて 1 つだけ描く（終点側の枝が描き、始点側は線を切るだけ）。設定はノードのもの
                        marks = new KaidoMarkings.EndMarks
                        {
                            midNode = true, crosswalk = true, draw = a.arm.end, cwHalf = 0.5f * Mathf.Min(net.SegmentWidthAtEnd(a.arm.spline, a.arm.end), net.SegmentWidthAtEnd(g.approaches[0] == a ? g.approaches[1].arm.spline : g.approaches[0].arm.spline, g.approaches[0] == a ? g.approaches[1].arm.end : g.approaches[0].arm.end)),
                            stopLine = node.stopLines, stopText = false, diamond = node.diamond, warningText = node.warningText,
                        };
                    }
                    else
                    {
                        bool big = g.approaches.Count >= 3;
                        bool signal = big && node.signal != null && node.signal.mode != KaidoNetwork.SignalMode.None;
                        marks = new KaidoMarkings.EndMarks
                        {
                            // 信号のある交差点: どの枝も停止線あり、「止まれ」の文字は無し
                            stopLine = (signal ? a.arm.stopLine : a.arm.HasStopLine) && big, stopText = !signal && a.arm.stopText,
                            crosswalk = a.arm.crosswalk && big, diamond = a.arm.diamond, warningText = a.arm.warningText,
                        };
                    }
                    marks.junction = g.approaches.Count >= 3;
                    if (marks.junction) KaidoNodes.Exits(net, node, a.arm, out marks.exitL, out marks.exitS, out marks.exitR);
                    if (g.approaches.Count >= 3 && a.arm.speedText) { if (a.arm.end) info.endSpeedText = true; else info.startSpeedText = true; }
                    if (KaidoTurnLanes.FullExtra(net, a.arm, g.approaches.Count) > 0f)
                    {
                        // 交差点の手前だけの車線（区画線の境の線と矢印）
                        marks.turnR = a.arm.rightTurnLane; marks.turnL = a.arm.leftTurnLane;
                        marks.turnLength = a.arm.turnLaneLength; marks.turnTaper = a.arm.turnTaperLength; marks.turnWidth = a.arm.turnLaneWidth;
                    }
                    // 中央線を交差点の中心に揃える: 「本線の中央線を続ける」交差点と、切らずに通す枝 2 本の継ぎ目（破線が継ぎ目で途切れず 1 本につながる）
                    if (a.through && ((node.centerLineThrough && g.approaches.Count >= 3) || (g.approaches.Count == 2 && !g.cut)))
                    {
                        marks.centerAnchor = true;
                        marks.nodeDist = a.arm.end ? net.splineContainer.Splines[a.arm.spline].GetLength() : 0f;
                    }
                    if (a.arm.end) { info.endTrim = Mathf.Max(info.endTrim, a.trim); info.endMarkTrim = Mathf.Max(info.endMarkTrim, a.markTrim); info.end = marks; }
                    else { info.startTrim = Mathf.Max(info.startTrim, a.trim); info.startMarkTrim = Mathf.Max(info.startMarkTrim, a.markTrim); info.start = marks; }
                    var blendTo = KaidoNodes.BlendTarget(net, g, a.arm.spline);
                    float blendLen = blendTo == null ? 0f
                        : Mathf.Max(0f, net.blendLength - (KaidoNodes.MouthEdge(g, a.arm.spline, out var ea, out var eb) ? KaidoNodes.EdgeDistance(a.endPos, ea, eb) : 0f));
                    if (a.arm.end) { info.endBlend = blendTo; info.endBlendLen = blendLen; } else { info.startBlend = blendTo; info.startBlendLen = blendLen; }
                }
            }
            return geoms;
        }

        // ---- 部品の覚え（エディタのメモリだけ。保存しない）----
        // 区間ごと・交差点ごとに、組み立てた頂点と三角形を覚えておき、点を動かしたときは変わった範囲の部品だけ作り直してつなぎ合わせる

        class Unit
        {
            public readonly Builder road = new Builder(), col = new Builder(), marks = new Builder(), side = new Builder(), sideCol = new Builder();
            public readonly List<Material> roadMats = new List<Material>(), markMats = new List<Material>(), sideMats = new List<Material>();
            public KaidoRoadCover cover;   // road の車道の面（沿道・標識が車道をよける。road と一緒に作り直す）
            public KaidoRoadCover sideCover;   // side の上を向いた面（標識・信号の根元を合わせる。side と一緒に作り直す）
            public readonly Mesh[] outMesh = new Mesh[PartKinds.Length];   // 種類ごとに、書き出した子のメッシュ（子がこれを持っていれば書き直さない。作り直すと空）
            // 組み立て台ごとの、見える三角形（Builder.Visible で落とした残り）。部品は作った後は変わらない（沿道は ClearSide で捨てる）
            readonly Dictionary<Builder, List<List<int>>> vis = new Dictionary<Builder, List<List<int>>>();
            public List<List<int>> Visible(Builder b)
            {
                if (vis.TryGetValue(b, out var l)) return l;
                l = new List<List<int>>(b.tri.Count);
                foreach (var t in b.tri)
                {
                    var o = new List<int>(t.Count);
                    for (int i = 0; i + 2 < t.Count; i += 3) if (b.Visible(t[i], t[i + 1], t[i + 2])) { o.Add(t[i]); o.Add(t[i + 1]); o.Add(t[i + 2]); }
                    l.Add(o);
                }
                vis[b] = l;
                return l;
            }
            /// <summary>種類 kind（PartKinds の番号）の組み立て台。</summary>
            public Builder Of(int kind) => kind == 0 ? road : kind == 1 ? col : kind == 2 ? marks : kind == 3 ? side : sideCol;
            public void ClearSide() { sideCover = null; outMesh[3] = outMesh[4] = null; vis.Remove(side); vis.Remove(sideCol); side.v.Clear(); side.n.Clear(); side.uv.Clear(); side.tri.Clear(); side.tri.Add(new List<int>()); sideCol.v.Clear(); sideCol.n.Clear(); sideCol.uv.Clear(); sideCol.tri.Clear(); sideCol.tri.Add(new List<int>()); sideMats.Clear(); KaidoRoadside.ForgetLamps(side); }
        }

        class SplineUnit : Unit { public List<Sample> strip, mstrip; public float width; }

        class GenCache
        {
            public string global;            // 道路網全体の設定（区間・交差点・沿道・塗りの並びを除く）。変わったら全部作り直す
            public string[] splineSig;       // 区間ごとの入力（番号・端・区間の設定・沿道・塗り）
            public int[][] knots;            // 区間ごとの点（位置・接線・回転・接線の種類のビット）
            public string[] nodeSig;         // 交差点ごとの入力（番号・設定・枝）
            public Bounds[] box;             // 区間の曲線の範囲（沿道を作り直す近さを測る。消えた・動いた区間の前の位置にも使う）
            public Vector3[] nodePos;
            public int[][] softKnots;   // 区間ごとの、柔らかさを当てた直後の点
            public float[] buried; public int terrains;   // 区間ごとのテレインに潜っている長さと、測ったときのテレインの数
            public KaidoTrafficSignals.Piece[] signals;   // 交差点ごとの信号機
            public DistanceToInterpolation[][][] curveTables;   // 区間ごとの、Splines の曲線の長さの表の写し（点ごと）
            public Vector3[][][] upTables;                       // 同じく上向きの表の写し
            public SplineUnit[] su;
            public Unit[] nu;
        }

        static readonly Dictionary<KaidoNetwork, GenCache> caches = new Dictionary<KaidoNetwork, GenCache>();

        /// <summary>覚えている部品を捨てる（次の生成は全部作り直し）。</summary>
        public static void InvalidateCache(KaidoNetwork net) { if (net != null) caches.Remove(net); }

        /// <summary>
        /// 点を動かした区間 dirty と、前回の生成から入力の変わった所だけを作り直す。部品を覚えていない・道路網全体の設定が変わったときは全体を作り直す。
        /// </summary>
        public static void RegeneratePartial(KaidoNetwork net, IEnumerable<int> dirty)
        {
            if (net == null || regenerating.Contains(net)) return;
            regenerating.Add(net);
            Suppress = true;
            try { RegenerateInternal(net, new HashSet<int>(dirty)); }
            finally { FlushBakes(); regenerating.Remove(net); Suppress = false; boxNet = null; boxes = null; }
        }

        /// <summary>道具の操作（描く・塗る・設定・Undo/Redo）の後: 前回の生成から入力の変わった所だけを作り直す（範囲は DecideScope）。</summary>
        public static void RegenerateChanged(KaidoNetwork net) => RegeneratePartial(net, System.Array.Empty<int>());

        /// <summary>作り直す範囲。full なら全部。</summary>
        class Scope
        {
            public bool full;
            public HashSet<int> spline = new HashSet<int>(), node = new HashSet<int>(), side = new HashSet<int>(), nodeSide = new HashSet<int>(), signal = new HashSet<int>(), signNode = new HashSet<int>(), signSpline = new HashSet<int>();
            public HashSet<int> goneSpline = new HashSet<int>(), goneNode = new HashSet<int>();   // 前回あって今は無い番号（標識・印を消す）
            public string global; public string[] splineSig, nodeSig; public int[][] knots; public Bounds[] box; public Vector3[] nodePos;
        }

        // 生成の間だけ: 区間の曲線の範囲（点と制御点を囲む箱）。ほかの区間との近さを調べる所が、遠い区間を飛ばす（結果は変わらない）
        static KaidoNetwork boxNet;
        static Bounds[] boxes;

        /// <summary>区間 i の曲線が p から水平に d 以上離れているのが確かか。生成の間だけ分かり、分からなければ false。</summary>
        internal static bool FarXZ(KaidoNetwork net, int i, Vector3 p, float d)
        {
            if (net != boxNet || boxes == null || i < 0 || i >= boxes.Length) return false;
            var b = boxes[i];
            float dx = Mathf.Max(Mathf.Max(b.min.x - p.x, p.x - b.max.x), 0f), dz = Mathf.Max(Mathf.Max(b.min.z - p.z, p.z - b.max.z), 0f);
            d += 0.01f;
            return dx * dx + dz * dz >= d * d;
        }

        const float SideReach = 40f;     // 沿道を作り直す近さ（変わった所の範囲からこれより近い区間・交差点の沿道も）
        const float SignReach = 100f;    // 標識を置き直す近さ（標識は区間の路肩・交差点から離れて立ち、位置は近くの車道・沿道・区間・標識で決まる）
        const float SignalReach = 80f;   // 信号機を作り直す近さ（柱は交差点の中心から離れて立ち、柱の位置は近くの車道・沿道・区間で決まる）

        /// <summary>
        /// 作り直す範囲を決める（範囲を決めるのはここだけ）。前回の生成で覚えた入力と今の入力を比べる:
        /// 区間 = 入力の変わった区間（＋dirty）。区間の入力には、端の切り詰めと区画線、端がつながる交差点の設定と枝も入っている
        /// （交差点が変われば枝の区間も入力が変わる。切り詰めが変わらない隣の枝は作り直さない）。
        /// 交差点 = 入力の変わった交差点と、作り直す区間につながる交差点（交差点の面は枝の帯から作る）。
        /// 沿道 = 作り直す区間と、作り直す区間・交差点の今と前の範囲から SideReach 以内の区間と交差点（近くの車道で歩道・柵が切れる）。
        /// 信号機 = 作り直す交差点と、同じ範囲から SignalReach 以内の交差点。標識 = 同じく SignReach 以内の交差点と区間（と消えた番号）。
        /// 覚えが無い・dirty が null・道路網全体の設定が変わったときは全部。
        /// </summary>
        static Scope DecideScope(KaidoNetwork net, GenCache cache, SplineInfo[] infos, HashSet<int> dirty)
        {
            var sps = net.splineContainer.Splines;
            int count = sps.Count, nodeCount = net.nodes.Count;
            var sc = new Scope { global = GlobalSig(net) + "|T" + TerrainSig(), splineSig = new string[count], knots = new int[count][], nodeSig = new string[nodeCount], box = new Bounds[count], nodePos = new Vector3[nodeCount] };
            for (int k = 0; k < nodeCount; k++) { sc.nodeSig[k] = NodeSig(net, k); sc.nodePos[k] = net.nodes[k].position; }
            var armOf = new List<int>[count];   // 区間ごとの、端がつながる交差点
            for (int k = 0; k < nodeCount; k++) foreach (var a in net.nodes[k].arms) if (a.spline >= 0 && a.spline < count) (armOf[a.spline] ?? (armOf[a.spline] = new List<int>())).Add(k);
            for (int i = 0; i < count; i++)
            {
                sc.splineSig[i] = SplineSig(net, i, sps[i], infos[i]) + KaidoClearance.Sig(net, i);   // 近すぎる相手の道が動けば縁も変わる
                if (armOf[i] != null) foreach (int k in armOf[i]) sc.splineSig[i] += "|" + sc.nodeSig[k];   // 交差点の手前だけの車線など、枝の設定を読む（継ぎ目の向こうの区間の番号も入る）
                sc.knots[i] = KnotBits(sps[i]); sc.box[i] = CurveBox(sps[i]);
            }
            sc.full = dirty == null || cache == null || cache.global != sc.global;
            if (sc.full)
            {
                for (int i = 0; i < count; i++) { sc.spline.Add(i); sc.side.Add(i); }
                for (int k = 0; k < nodeCount; k++) { sc.node.Add(k); sc.nodeSide.Add(k); sc.signal.Add(k); sc.signNode.Add(k); }
                for (int i = 0; i < count; i++) sc.signSpline.Add(i);
                return sc;
            }
            int oldCount = cache.splineSig.Length, oldNodes = cache.nodeSig.Length;
            for (int i = count; i < oldCount; i++) sc.goneSpline.Add(i);
            for (int k = nodeCount; k < oldNodes; k++) sc.goneNode.Add(k);
            foreach (int i in dirty) if (i >= 0 && i < count) sc.spline.Add(i);
            for (int i = 0; i < count; i++) if (i >= oldCount || sc.splineSig[i] != cache.splineSig[i] || !SameBits(sc.knots[i], cache.knots[i])) sc.spline.Add(i);
            // 枝 2 本の継ぎ目の向こうの区間も入力（切らずに通す継ぎ目では、向こうの区間の帯とつないで高さを均し、縁を切る。KaidoMeshBuilder.FlattenHalf）。
            // 継ぎ目の向こうの区間（入力が変わったもの）につながる区間も作り直す（1 段だけ: 向こうの区間は自分の点と設定だけで帯を作る）
            var direct = new List<int>(sc.spline);
            foreach (int o in direct)
                if (o < count && armOf[o] != null)
                    foreach (int k in armOf[o])
                    {
                        var arms = net.nodes[k].arms;
                        if (arms.Count != 2) continue;
                        foreach (var a in arms) if (a.spline >= 0 && a.spline < count) sc.spline.Add(a.spline);
                    }
            for (int k = 0; k < nodeCount; k++)
            {
                bool redo = k >= oldNodes || sc.nodeSig[k] != cache.nodeSig[k];
                if (!redo) foreach (var a in net.nodes[k].arms) if (sc.spline.Contains(a.spline)) { redo = true; break; }
                if (redo) sc.node.Add(k);
            }
            // 変わった所の範囲（今と前）
            var near = new List<Bounds>();
            void Near(Bounds b) => near.Add(b);
            foreach (int i in sc.spline) { if (sps[i].Count > 0) Near(sc.box[i]); if (i < oldCount) Near(cache.box[i]); }
            foreach (int i in sc.goneSpline) Near(cache.box[i]);
            foreach (int k in sc.node) { Near(new Bounds(sc.nodePos[k], Vector3.zero)); if (k < oldNodes) Near(new Bounds(cache.nodePos[k], Vector3.zero)); }
            foreach (int k in sc.goneNode) Near(new Bounds(cache.nodePos[k], Vector3.zero));
            bool IsNear(Bounds b, float reach)
            {
                b.Expand(new Vector3(reach * 2f, 2000f, reach * 2f));   // 水平に reach 以内（高さは問わない）
                foreach (var n in near) if (n.Intersects(b)) return true;
                return false;
            }
            sc.side.UnionWith(sc.spline);
            for (int i = 0; i < count; i++) if (!sc.side.Contains(i) && sps[i].Count > 0 && IsNear(sc.box[i], SideReach)) sc.side.Add(i);
            sc.nodeSide.UnionWith(sc.node);
            for (int k = 0; k < nodeCount; k++) if (!sc.nodeSide.Contains(k) && IsNear(new Bounds(sc.nodePos[k], Vector3.zero), SideReach)) sc.nodeSide.Add(k);
            sc.signal.UnionWith(sc.node);
            for (int k = 0; k < nodeCount; k++) if (!sc.signal.Contains(k) && IsNear(new Bounds(sc.nodePos[k], Vector3.zero), SignalReach)) sc.signal.Add(k);
            sc.signNode.UnionWith(sc.node); sc.signNode.UnionWith(sc.goneNode);
            for (int k = 0; k < nodeCount; k++) if (!sc.signNode.Contains(k) && IsNear(new Bounds(sc.nodePos[k], Vector3.zero), SignReach)) sc.signNode.Add(k);
            sc.signSpline.UnionWith(sc.spline); sc.signSpline.UnionWith(sc.goneSpline);
            for (int i = 0; i < count; i++) if (!sc.signSpline.Contains(i) && sps[i].Count > 0 && IsNear(sc.box[i], SignReach)) sc.signSpline.Add(i);
            return sc;
        }

        // 道路網全体の設定として比べない欄（区間・交差点・沿道・塗りは区間・交差点ごとに比べる。生成の結果・ブラシ・編集用の欄は形に関わらない）
        static readonly HashSet<string> NotGlobal = new HashSet<string> { "nodes", "segments", "sideLines", "roadPaints", "splineContainer", "netId", "autoRegenerate", "dataVersion",
            "generatedMesh", "generatedColliderMesh", "generatedMarkingsMesh", "lastVertexCount", "lastTriangleCount", "lastColliderVertexCount", "lastColliderTriangleCount", "lastMarkingVertexCount",
            "brushSides", "brushOneWay", "brushAutoWidth", "brushSpacing", "brushMaxGrade", "brushMinKnotGap",
            "width", "markings", "material" };   // ブラシ（これから引く道路）の値。区間・交差点の入力に、使う値を解いて入れる
        static System.Reflection.FieldInfo[] globalFields;

        // ---- テレイン ----
        // テレインの高さは、標識・信号の柱の根元（KaidoFoot）・橋脚・テレインに潜っている長さが読む。変わったら全体を作り直す（範囲を決める入力の 1 つ）。
        // 高さの表を毎回読むと大きいテレインで重いので、高さが変わったとき（TerrainCallbacks）・Undo/Redo・全体の作り直しのときだけ読み直す
        static int terrainVersion;
        static readonly Dictionary<TerrainData, (int version, long hash)> terrainHash = new Dictionary<TerrainData, (int, long)>();

        [InitializeOnLoadMethod]
        static void HookTerrain()
        {
            TerrainCallbacks.heightmapChanged += (t, r, s) => terrainVersion++;
            Undo.undoRedoPerformed += () => terrainVersion++;
        }

        static string TerrainSig()
        {
            var sb = new System.Text.StringBuilder();
            foreach (var t in Terrain.activeTerrains)
            {
                var td = t != null ? t.terrainData : null;
                if (td == null) continue;
                sb.Append(t.GetInstanceID()).Append(':'); Put(sb, t.transform.position); Put(sb, td.size);
                if (!terrainHash.TryGetValue(td, out var h) || h.version != terrainVersion)
                {
                    int r = td.heightmapResolution;
                    var hs = td.GetHeights(0, 0, r, r);
                    long x = r;
                    unchecked { foreach (float f in hs) x = x * 1000003 + Unity.Mathematics.math.asint(f); }
                    terrainHash[td] = h = (terrainVersion, x);
                }
                sb.Append(h.hash).Append(';');
            }
            return sb.ToString();
        }

        static string GlobalSig(KaidoNetwork net)
        {
            if (globalFields == null)
                globalFields = System.Array.FindAll(typeof(KaidoNetwork).GetFields(System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Instance), f => !NotGlobal.Contains(f.Name));
            var sb = new System.Text.StringBuilder();
            foreach (var f in globalFields) { sb.Append(f.Name).Append('='); Put(sb, f.GetValue(net)); }
            return sb.ToString();
        }

        /// <summary>値を比べるための文字にする（小数はビットのまま、オブジェクトは番号、入れ物は JSON）。</summary>
        static void Put(System.Text.StringBuilder sb, object v)
        {
            switch (v)
            {
                case null: sb.Append('~'); break;
                case UnityEngine.Object o: sb.Append(o != null ? o.GetInstanceID() : 0); break;
                case string s: sb.Append(s.Length).Append(':').Append(s); break;
                case float f: sb.Append(Unity.Mathematics.math.asint(f)); break;
                case Vector2 a: Put(sb, a.x); Put(sb, a.y); break;
                case Vector3 a: Put(sb, a.x); Put(sb, a.y); Put(sb, a.z); break;
                case Color a: Put(sb, a.r); Put(sb, a.g); Put(sb, a.b); Put(sb, a.a); break;
                case System.Collections.IList l:
                    sb.Append('[');
                    foreach (var e in l) Put(sb, e);
                    sb.Append(']');
                    break;
                default:
                    var t = v.GetType();
                    if (t.IsPrimitive || t.IsEnum) sb.Append(v); else sb.Append(JsonUtility.ToJson(v));
                    break;
            }
            sb.Append(';');
        }

        /// <summary>区間の点（位置・接線・回転・接線の種類）と閉じているかを、ビットのまま並べる。</summary>
        /// <summary>区間の曲線を囲む箱（SplineUtility.GetBounds と同じく点と制御点を囲む。速い版）。点が無ければ空。</summary>
        internal static Bounds CurveBox(Spline s)
        {
            int c = s.Count;
            if (c == 0) return new Bounds();
            Unity.Mathematics.float3 mn = new Unity.Mathematics.float3(float.MaxValue), mx = new Unity.Mathematics.float3(float.MinValue);
            bool closed = s.Closed;
            for (int k = 0; k < c; k++)
            {
                var kn = s[k];
                mn = Unity.Mathematics.math.min(mn, kn.Position); mx = Unity.Mathematics.math.max(mx, kn.Position);
                if (k > 0 || closed) { var p = kn.Position + Unity.Mathematics.math.rotate(kn.Rotation, kn.TangentIn); mn = Unity.Mathematics.math.min(mn, p); mx = Unity.Mathematics.math.max(mx, p); }
                if (k < c - 1 || closed) { var p = kn.Position + Unity.Mathematics.math.rotate(kn.Rotation, kn.TangentOut); mn = Unity.Mathematics.math.min(mn, p); mx = Unity.Mathematics.math.max(mx, p); }
            }
            var b = new Bounds(); b.SetMinMax(mn, mx);
            return b;
        }

        // 道具が何度も使う区間の箱の覚え。点が変わると Spline.Changed で捨てる（Undo/Redo は全部捨てる）。
        // 念のため点の数と両端の点も比べる
        static readonly Dictionary<Spline, (int count, Unity.Mathematics.float3 first, Unity.Mathematics.float3 last, Bounds box)> boxMemo = new Dictionary<Spline, (int, Unity.Mathematics.float3, Unity.Mathematics.float3, Bounds)>();
        static bool boxMemoHooked;

        /// <summary>CurveBox の覚えのある版（道具の探索用）。</summary>
        internal static Bounds CurveBoxMemo(Spline s)
        {
            if (!boxMemoHooked)
            {
                boxMemoHooked = true;
                Spline.Changed += (sp, k, m) => boxMemo.Remove(sp);
                Undo.undoRedoPerformed += () => boxMemo.Clear();
            }
            int c = s.Count;
            var first = c > 0 ? s[0].Position : default; var last = c > 0 ? s[c - 1].Position : default;
            if (boxMemo.TryGetValue(s, out var m) && m.count == c && Unity.Mathematics.math.all(m.first == first) && Unity.Mathematics.math.all(m.last == last)) return m.box;
            var b = CurveBox(s);
            if (boxMemo.Count > 8192) boxMemo.Clear();
            boxMemo[s] = (c, first, last, b);
            return b;
        }

        /// <summary>点を直接書いた（Spline.Changed の出ない）区間の箱の覚えを捨てる。</summary>
        internal static void ForgetBox(Spline s) => boxMemo.Remove(s);

        internal static int[] KnotBits(Spline s)
        {
            var r = new int[s.Count * 14 + 1];
            r[0] = s.Closed ? 1 : 0;
            for (int k = 0, o = 1; k < s.Count; k++, o += 14)
            {
                var kn = s[k];
                var a = Unity.Mathematics.math.asint(kn.Position); var b = Unity.Mathematics.math.asint(kn.TangentIn); var c = Unity.Mathematics.math.asint(kn.TangentOut); var q = Unity.Mathematics.math.asint(kn.Rotation.value);
                r[o] = a.x; r[o + 1] = a.y; r[o + 2] = a.z; r[o + 3] = b.x; r[o + 4] = b.y; r[o + 5] = b.z; r[o + 6] = c.x; r[o + 7] = c.y; r[o + 8] = c.z;
                r[o + 9] = q.x; r[o + 10] = q.y; r[o + 11] = q.z; r[o + 12] = q.w; r[o + 13] = (int)s.GetTangentMode(k);
            }
            return r;
        }

        internal static bool SameBits(int[] a, int[] b)
        {
            if (a == null || b == null || a.Length != b.Length) return false;
            for (int i = 0; i < a.Length; i++) if (a[i] != b[i]) return false;
            return true;
        }

        /// <summary>区間 i の部品の入力（点は KnotBits で別に比べる）: 番号、端の切り詰めと区画線、バスベイ、区間の設定、塗り、沿道。</summary>
        static string SplineSig(KaidoNetwork net, int i, Spline s, SplineInfo info)
        {
            var sb = new System.Text.StringBuilder();
            sb.Append(i).Append('|').Append(InfoSig(info)).Append('|').Append(KaidoBusBays.Sig(net, i)).Append('|');
            var seg = net.Segment(i);
            sb.Append(seg != null ? JsonUtility.ToJson(seg) : "~").Append('|');
            Put(sb, net.SegmentWidth(i)); Put(sb, net.SegmentEndWidth(i)); Put(sb, net.SegmentMaterial(i));
            if (seg == null || seg.markings == null) sb.Append(JsonUtility.ToJson(net.SegmentMarkings(i)));   // 区間の区画線は区間の JSON に入っている
            sb.Append('|');
            foreach (var p in net.roadPaints) if (p != null && p.spline == i && p.target != KaidoNetwork.PaintTarget.NoTerrain) sb.Append(JsonUtility.ToJson(p));   // 「テレインを合わせない」は形によらない
            sb.Append('|');
            foreach (var l in net.sideLines) if (l != null && l.spline == i) sb.Append(JsonUtility.ToJson(l));
            return sb.ToString();
        }

        /// <summary>交差点 k の部品の入力: 番号、交差点の設定と枝（枝の区間の入力は区間で比べる）、交差点の面のマテリアルが決まっていなければ道路網のマテリアル。</summary>
        static string NodeSig(KaidoNetwork net, int k)
        {
            var node = net.nodes[k];
            var sb = new System.Text.StringBuilder();
            sb.Append(k).Append('|').Append(JsonUtility.ToJson(node)).Append('|');
            if (node.material == null) Put(sb, net.material);
            return sb.ToString();
        }

        static readonly System.Reflection.FieldInfo[] marksFields = typeof(KaidoMarkings.EndMarks).GetFields();

        static string MarksSig(KaidoMarkings.EndMarks m)
        {
            var sb = new System.Text.StringBuilder();
            foreach (var f in marksFields) Put(sb, f.GetValue(m));
            return sb.ToString();
        }

        static string InfoSig(SplineInfo i)
        {
            var sb = new System.Text.StringBuilder();
            Put(sb, i.startTrim); Put(sb, i.endTrim); Put(sb, i.startMarkTrim); Put(sb, i.endMarkTrim); Put(sb, i.startSpeedText); Put(sb, i.endSpeedText);
            Put(sb, i.startBlend); Put(sb, i.endBlend); Put(sb, i.startBlendLen); Put(sb, i.endBlendLen);
            sb.Append(MarksSig(i.start)).Append('|').Append(MarksSig(i.end));
            return sb.ToString();
        }

        /// <summary>部品を全体の組み立て台へ足す。マテリアルは全体の並びに付け替える。三角形は見えるものだけ（vis。ToMesh が落とすのと同じ決まりを部品ごとに先に）。</summary>
        static void Append(Builder dst, List<Material> dstMats, Builder src, List<Material> srcMats, List<List<int>> vis)
        {
            if (src.v.Count == 0) return;
            int off = dst.v.Count;
            dst.v.AddRange(src.v); dst.n.AddRange(src.n); dst.uv.AddRange(src.uv);
            if (src.bw.Count > 0) { while (dst.bw.Count < off) dst.bw.Add(0f); dst.bw.AddRange(src.bw); }
            for (int s = 0; s < src.tri.Count; s++)
            {
                if (src.tri[s].Count == 0) continue;
                var t = vis[s];
                int ds = s;
                if (dstMats != null && srcMats != null && s < srcMats.Count)
                {
                    ds = dstMats.IndexOf(srcMats[s]);
                    if (ds < 0) { dstMats.Add(srcMats[s]); ds = dstMats.Count - 1; }
                }
                var dt = dst.Sub(ds);
                for (int k = 0; k < t.Count; k++) dt.Add(t[k] + off);
            }
        }

        static List<Material> DefaultMarkMats() => new List<Material> { KaidoPresets.LineMaterial(KaidoNetwork.LineColor.White), KaidoPresets.LineMaterial(KaidoNetwork.LineColor.Yellow),
            KaidoDecals.StopTextMaterial(), KaidoDecals.WarningTextMaterial() };

        /// <summary>交差点の区画線の浮かせ量（つながる区間のうち小さい方）。</summary>
        static float NodeMarkLift(KaidoNetwork net, KaidoNodes.Geometry g)
        {
            float lift = float.MaxValue;
            foreach (var a in g.approaches) lift = Mathf.Min(lift, net.SegmentMarkings(a.arm.spline).heightOffset);
            return lift < float.MaxValue ? lift : net.markings.heightOffset;
        }

        static void RegenerateInternal(KaidoNetwork net) => RegenerateInternal(net, null);

        // Splines の曲線の長さの表（保存されない覚え）。Undo/Redo で点の入れ物が読み直されると全部の区間で作り直しになる（大きい道路網で数百 ms）。
        // 前の生成のあと点が変わっていない区間は、前の表を写す（表は区間の点だけで決まる）
        static readonly System.Reflection.FieldInfo splineMeta = typeof(Spline).GetField("m_MetaData", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
        static readonly System.Type metaType = typeof(Spline).GetNestedType("MetaData", System.Reflection.BindingFlags.NonPublic);
        static readonly System.Reflection.FieldInfo metaLut = metaType?.GetField("m_DistanceToInterpolation", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
        static readonly System.Reflection.FieldInfo metaUp = metaType?.GetField("m_UpVectors", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);

        /// <summary>点が前の生成のあとと同じ区間 i（sp）の表を、前の写しから戻す（無い表だけ）。</summary>
        static void RestoreCurveTables(GenCache pre, int i, Spline sp)
        {
            if (pre.curveTables == null || i >= pre.curveTables.Length || splineMeta == null || metaLut == null || metaUp == null) return;
            {
                var old = pre.curveTables[i];
                var now = splineMeta.GetValue(sp) as System.Collections.IList;
                if (old == null || now == null || old.Length != now.Count) return;
                for (int k = 0; k < now.Count; k++)
                {
                    var lut = old[k];
                    if (lut == null) continue;   // 前も作っていない
                    var cur = metaLut.GetValue(now[k]) as DistanceToInterpolation[];
                    if (cur != null && cur.Length == lut.Length && cur[0].Distance >= 0f) continue;   // もうある
                    if (cur != null && cur.Length == lut.Length) System.Array.Copy(lut, cur, lut.Length); else metaLut.SetValue(now[k], lut.Clone());
                }
                var oldUp = pre.upTables?[i];
                if (oldUp != null && oldUp.Length == now.Count)
                    for (int k = 0; k < now.Count; k++)
                    {
                        var up = oldUp[k];
                        if (up == null || !(metaUp.GetValue(now[k]) is Vector3[] cur) || cur.Length != up.Length || cur[0] != Vector3.zero) continue;
                        System.Array.Copy(up, cur, up.Length);
                    }
            }
        }

        /// <summary>道路網に近すぎる道の帯の覚え（KaidoClearance）がある区間があるか。</summary>
        static bool AnyClearance(KaidoNetwork net)
        {
            for (int i = 0; i < net.splineContainer.Splines.Count; i++) if (KaidoClearance.Sig(net, i).Length > 0) return true;
            return false;
        }

        static void RegenerateInternal(KaidoNetwork net, HashSet<int> dirty)
        {
            KaidoMarkings.ChangeNet = net;   // 変わり目は道路網ごと
            EnsureHierarchy(net);
            caches.TryGetValue(net, out var pre);
            var preKnots = pre?.knots; var preTables = pre?.curveTables; var preUps = pre?.upTables;   // 前の生成の点と表（下で覚えを書き換える前に取っておく）
            KaidoNodes.SyncSegments(net);
            KaidoNodes.SyncNodes(net);    // 端点を交差点へ揃える（枝のずれなど）。点の柔らかさより前に（動いた端の接線を同じ生成で作り直す。後だと次の生成で形が変わる）
            // 前の生成のあと点が変わっていない区間: 曲線の表を前の写しから戻す（Undo/Redo で捨てられた表）。
            // 点の柔らかさ（tension）を接線の長さに当てる。「前に当てた直後の点」と同じなら当て直さない（当てた後で交差点に合わせて動いた点は、同じでないので当て直す）
            var softBits = new int[net.splineContainer.Splines.Count][];
            for (int i = 0; i < net.splineContainer.Splines.Count; i++)
            {
                var sp = net.splineContainer.Splines[i];
                var bits = KnotBits(sp);
                if (pre?.knots != null && i < pre.knots.Length && SameBits(bits, pre.knots[i])) RestoreCurveTables(pre, i, sp);
                if (pre?.softKnots == null || i >= pre.softKnots.Length || !SameBits(bits, pre.softKnots[i])) { KaidoSoftness.Apply(sp); ForgetBox(sp); bits = KnotBits(sp); }
                softBits[i] = bits;
            }
            // 平行な区間を親の形に合わせる（交差点につながった端は動かさない）。親の端を交差点へ揃え、柔らかさを当てた後の形から（前だと次の生成で形が変わる）
            KaidoParallel.Rebuild(net);
            for (int i = 0; i < net.splineContainer.Splines.Count; i++)
            {
                var sp = net.splineContainer.Splines[i];
                if (SameBits(KnotBits(sp), softBits[i])) continue;
                KaidoSoftness.Apply(sp); ForgetBox(sp); softBits[i] = KnotBits(sp);
            }
            KaidoMarkings.ClearCache();
            KaidoMeshBuilder.WorldUV = net.worldUV;
            KaidoRoadside.PlanarTop = net.worldUV;
            KaidoRoadside.CurrentStyle = net.style;
            var container = net.splineContainer;
            var scene = net.gameObject.scene;
            // 交差点の角の島（KaidoRoadside.IslandAt）は近すぎる道の帯の覚え（KaidoClearance）を読み、その覚えは交差点の切り詰めから作る。
            // 切り詰めは島によらないので、覚えを作った後に交差点を求め直す（前の生成の覚えで角を決めると、読み込んだ直後の 1 回目だけ形が違う）
            bool hadClear = AnyClearance(net);
            var geoms = ComputeNodes(net, out var infos);
            KaidoClearance.Set(net, geoms, infos);   // 近すぎて帯が重なる道の、縁を寄せる量
            if (hadClear || AnyClearance(net)) geoms = ComputeNodes(net, out infos);
            KaidoWalkBands.Set(net, geoms);   // 横断歩道の歩く帯（立てる物を置かない所）
            int count = container.Splines.Count;
            Matrix4x4 identity = Matrix4x4.identity;

            // ---- どこを作り直すか ----
            caches.TryGetValue(net, out var cache);
            var scope = DecideScope(net, cache, infos, dirty);
            bool full = scope.full;
            if (full)
            {
                cache = new GenCache { su = new SplineUnit[count], nu = new Unit[net.nodes.Count] };
                caches[net] = cache;
                KaidoWarnings.Clear(net);
            }
            else
            {
                System.Array.Resize(ref cache.su, count);
                System.Array.Resize(ref cache.nu, net.nodes.Count);
                foreach (int i in scope.goneSpline) { KaidoWarnings.ClearSpline(net, i); KaidoMarkings.ClearChangePoints(i); }
            }
            cache.softKnots = softBits;
            cache.global = scope.global; cache.splineSig = scope.splineSig; cache.knots = scope.knots; cache.nodeSig = scope.nodeSig; cache.box = scope.box; cache.nodePos = scope.nodePos;
            boxNet = net; boxes = scope.box;
            {
                // テレインに潜っている長さ: 作り直す区間だけ測り直す（テレインの数が変わったら全部）
                var old = cache.buried; bool same = !full && old != null && cache.terrains == Terrain.activeTerrains.Length;
                cache.buried = new float[count]; cache.terrains = Terrain.activeTerrains.Length;
                float total = 0f;
                for (int i = 0; i < count; i++) { cache.buried[i] = same && i < old.Length && !scope.spline.Contains(i) ? old[i] : BuriedLength(net, i); total += cache.buried[i]; }
                Buried[net] = total;
            }
            var redoSpline = scope.spline; var redoNode = scope.node; var redoSide = scope.side; var redoNodeSide = scope.nodeSide;

            // ---- 区間の部品 ----
            // 変わり目は作り直す区間の分だけ消して積み直す（部分的な作り直しで、作り直さない区間の吸い付き先が消えないように）
            foreach (int i in redoSpline)
            {
                var u = new SplineUnit();
                cache.su[i] = u;
                KaidoWarnings.ClearSpline(net, i);
                KaidoMarkings.ClearChangePoints(i);
                var spline = container.Splines[i];
                var info = infos[i];
                float minR = net.SegmentMinRadius(i);
                var tight = new List<Vector3>();
                var strip = KaidoMeshBuilder.SampleSpline(spline, identity, net.minSegmentLength, net.maxSegmentLength, net.angleThreshold, info.startTrim, info.endTrim, minR, tight, KaidoMeshBuilder.FlattenHalf(net, i));
                if (strip == null) continue;
                float free0 = info.startMarkTrim + EndReserve(info.start, net.intersection), free1 = spline.GetLength() - info.endMarkTrim - EndReserve(info.end, net.intersection);   // 両端の標示の手前の間
                KaidoTurnLanes.Apply(net, i, strip, spline.GetLength(), info.startTrim, info.endTrim, true, free0, free1);   // 交差点の手前だけの車線で広がる所（すりつけの始まりと終わりは変わり目）
                ApplyWidth(net, i, strip, spline.GetLength(), info.startTrim, info.endTrim, free0, free1, true);   // 始まりの幅 → 終わりの幅（すり付けの間だけ）
                KaidoClearance.Apply(net, i, strip);   // 近すぎて帯が重なる道とは重なりの中間で切る
                KaidoBusBays.Apply(net, i, strip, spline.GetLength(), info.startMarkTrim + KaidoBusBays.Reserve(info.start, net.intersection),
                    spline.GetLength() - info.endMarkTrim - KaidoBusBays.Reserve(info.end, net.intersection));   // バス停の所のバスベイ
                KaidoWarnings.Check(net, i, strip, minR, tight);   // 急カーブ・急な坂（印を出すだけ）
                float w = net.SegmentWidth(i);
                u.strip = strip; u.width = w;
                int SubOf(Material m) { if (m == null) m = net.material; int idx = u.roadMats.IndexOf(m); if (idx < 0) { u.roadMats.Add(m); idx = u.roadMats.Count - 1; } return idx; }
                u.markMats.AddRange(DefaultMarkMats());
                int MarkSub(Material m) { int idx = u.markMats.IndexOf(m); if (idx < 0) { u.markMats.Add(m); idx = u.markMats.Count - 1; } return idx; }
                {
                    // 両端の境目の帯（交差点の面のマテリアルへ混ぜる）。帯のマテリアルが作れなければ帯なし
                    var own = net.SegmentMaterial(i);
                    int ownSub = SubOf(own);
                    var mat0 = info.startBlend != null && info.startBlendLen >= KaidoMeshBuilder.MinBlend ? KaidoPresets.BlendMaterial(own, info.startBlend) : null;
                    var mat1 = info.endBlend != null && info.endBlendLen >= KaidoMeshBuilder.MinBlend ? KaidoPresets.BlendMaterial(own, info.endBlend) : null;
                    KaidoMeshBuilder.AddRoadStrip(u.road, strip, w, net.thickness, net.uvRepeatLength, ownSub,
                        mat0 != null ? info.startBlendLen : 0f, mat0 != null ? SubOf(mat0) : 0, info.startBlendLen / Mathf.Max(net.blendLength, 1e-3f),
                        mat1 != null ? info.endBlendLen : 0f, mat1 != null ? SubOf(mat1) : 0, info.endBlendLen / Mathf.Max(net.blendLength, 1e-3f));
                }
                // 区画線は交差点の手前で止める（道なりの本体は切らないが線は切る）
                var mstrip = (info.startMarkTrim > info.startTrim + 1e-3f || info.endMarkTrim > info.endTrim + 1e-3f)
                    ? KaidoMeshBuilder.SubStrip(strip, info.startMarkTrim, spline.GetLength() - info.endMarkTrim)   // 路面と同じ折れ線
                    : strip;
                u.mstrip = mstrip;
                if (mstrip != null && !net.SegmentMarkings(i).unpaved)   // 未舗装の区間には塗らない
                {
                    int ow = KaidoMarkings.OneWayDir(net.SegmentOneWay(i));
                    KaidoMarkings.LayoutSpeed = KaidoSpeed.Resolve(net, i);   // 右折車線のテーパ長
                    // 路面の塗り（この区間の分）を線に渡す。AddStrip の後は空に戻す
                    var paints = net.roadPaints.FindAll(p => p != null && p.spline == i);
                    KaidoMarkings.Paints = paints.Count > 0 ? paints : null;
                    KaidoMarkings.PaintLength = spline.GetLength();
                    KaidoMarkings.PaintSpline = i;
                    // 近すぎる道と縁を切り合った区間: 標示はこの区間の取り分（中間の線）の中にだけ
                    {
                        int si = i; float slen = spline.GetLength();
                        KaidoMarkings.Share = KaidoClearance.Share(net, si, slen, 0f, out _, out _)
                            ? (System.Func<float, Vector2>)(d => { KaidoClearance.Share(net, si, slen, d, out float lo, out float hi); return new Vector2(lo, hi); })
                            : null;
                    }
                    KaidoMarkings.AddStrip(u.marks, mstrip, net.SegmentMarkings(i), net.intersection, w, info.start, info.end, ow, net.SegmentEndWidth(i));
                    KaidoMarkings.Paints = null;
                    // 路面の速度数字: 交差点を出た所と、長い区間では一定間隔で繰り返す
                    KaidoMarkings.BeginLayout(net.SegmentMarkings(i), ow, w, net.SegmentEndWidth(i));   // 数字も車線の並びに合わせる
                    // 「速度落とせ」はカーブの手前の決まった所なので、速度の数字より先に置く（数字のほうがよける）
                    // 「速度落とせ」: 急カーブ（警戒標識を立てるカーブ）の手前、両方向。文字の先がカーブの入口の 15m 手前
                    if (net.slowDownText)
                    {
                        var x = net.intersection;
                        var mk = net.SegmentMarkings(i);
                        int sub = MarkSub(KaidoDecals.SlowDownTextMaterial());
                        float L = x.warningTextLength;
                        // 交差点の手前の標示（横断歩道・停止線・止まれ・◇）の範囲には置かない
                        float cwS2 = info.start.crosswalk ? x.crosswalkInset + x.crosswalkLength : 0f, cwE2 = info.end.crosswalk ? x.crosswalkInset + x.crosswalkLength : 0f;
                        float d0 = mstrip[0].distance + cwS2 + EndReserve(info.start, x), d1 = mstrip[mstrip.Count - 1].distance - cwE2 - EndReserve(info.end, x);
                        var feats = KaidoSpeed.Analyze(spline).features;
                        foreach (var f in feats)
                        {
                            if (!f.curve) continue;
                            // 文字はほかのカーブに掛けない（KaidoSpeed.Before: 前のカーブの出口まで寄せる。寄せる余地が無ければ書かない）。
                            // 続くカーブの手前の文字どうしが重なるなら、後の文字は書かない（手前の 1 つで足りる）
                            if (ow >= 0 && KaidoSpeed.Before(feats, f, true, 15f, L, out float lo, out float hi) && lo > d0 && hi < d1 && !KaidoMarkings.Taken(lo, lo + L, +1)) KaidoMarkings.TextFrom(u.marks, mstrip, lo, +1, w * 0.5f, mk.heightOffset, mk, L, x.warningTextWidth, sub, ow);
                            if (ow <= 0 && KaidoSpeed.Before(feats, f, false, 15f, L, out lo, out hi) && hi < d1 && lo > d0 && !KaidoMarkings.Taken(hi - L, hi, -1)) KaidoMarkings.TextFrom(u.marks, mstrip, hi, -1, w * 0.5f, mk.heightOffset, mk, L, x.warningTextWidth, sub, ow);
                        }
                    }
                    if (info.startSpeedText || info.endSpeedText)
                    {
                        var x = net.intersection;
                        int kmh = KaidoSpeed.Resolve(net, i);
                        int sub = MarkSub(KaidoDecals.SpeedTextMaterial(kmh));
                        var mk = net.SegmentMarkings(i);
                        float d0 = mstrip[0].distance, d1 = mstrip[mstrip.Count - 1].distance;
                        float textLen = x.speedTextLength, interval = x.speedTextInterval;
                        // 横断歩道があればその先から（数字が縞に重ならない）
                        float cwS = info.start.crosswalk ? x.crosswalkInset + x.crosswalkLength : 0f, cwE = info.end.crosswalk ? x.crosswalkInset + x.crosswalkLength : 0f;
                        d0 += cwS; d1 -= cwE;
                        // 向かう先の交差点の手前の標示（停止線・止まれ・◇・横断者注意）の範囲には数字を置かない
                        float resS = EndReserve(info.start, x), resE = EndReserve(info.end, x);
                        // 置いてある記号（矢印・◇・止まれ）と重なる所は、いちばん近い空いた所へ（無ければ置かない）
                        if (info.startSpeedText && ow >= 0)
                            for (float d = d0 + x.speedSignOffset + 3f; d + textLen < d1 - resE; d += interval)
                            {
                                float tip = KaidoMarkings.FreeTip(d + textLen, textLen, +1, d1 - resE, d0);
                                if (!float.IsNaN(tip)) { KaidoMarkings.TextFrom(u.marks, mstrip, tip - textLen, +1, w * 0.5f, mk.heightOffset, mk, textLen, x.speedTextWidth, sub, ow); }
                                if (interval <= 0f) break;
                            }
                        if (info.endSpeedText && ow <= 0)
                            for (float d = d1 - x.speedSignOffset - 3f; d - textLen > d0 + resS; d -= interval)
                            {
                                float tip = KaidoMarkings.FreeTip(d - textLen, textLen, -1, d0 + resS, d1);
                                if (!float.IsNaN(tip)) { KaidoMarkings.TextFrom(u.marks, mstrip, tip + textLen, -1, w * 0.5f, mk.heightOffset, mk, textLen, x.speedTextWidth, sub, ow); }
                                if (interval <= 0f) break;
                            }
                    }
                    KaidoMarkings.EndLayout();
                    KaidoMarkings.Share = null;
                    if (KaidoBusBays.Has(mstrip)) KaidoBusBays.Marks(u.marks, mstrip, w * 0.5f, net.SegmentMarkings(i).heightOffset, MarkSub(KaidoDecals.BusTextMaterial()), KaidoMarkings.OneWayDir(net.SegmentOneWay(i)));   // バスベイの「バス」
                    KaidoMeshBuilder.Drape(u.marks, u.road, 2, net.SegmentMarkings(i).heightOffset);   // 区画線（白・黄の線）は路面と同じ三角形の上に
                }
                // コライダーは見た目と同じ分割（粗くすると急カーブで路面がはみ出す）
                if (net.generateCollider) KaidoMeshBuilder.AddColliderStrip(u.col, strip, w);
            }

            // 全区間の帯（沿道・付属物・交差点が使う）
            var strips = new List<List<Sample>>();
            var stripWidths = new List<float>();
            var stripSplines = new List<int>();
            var stripBySpline = new List<Sample>[count];
            for (int i = 0; i < count; i++)
            {
                var u = cache.su[i];
                if (u == null || u.strip == null) continue;
                stripBySpline[i] = u.strip;
                if (u.mstrip != null) { strips.Add(u.mstrip); stripWidths.Add(u.width); stripSplines.Add(i); }   // 付属物・沿道も交差点の手前で止める
            }
            // 交差点の面の外形のうち車道の縁に沿う辺を、帯の実際の縁の折れ線に載せ直す（交差点は帯より先に求めてある。作り直す範囲によらず全部）
            foreach (var snapGeo in geoms) KaidoNodes.SnapEdgeRuns(net, snapGeo, stripBySpline);

            // ---- 交差点の部品 ----
            foreach (int k in redoNode)
            {
                var g = geoms[k];
                var u = new Unit();
                cache.nu[k] = u;
                int SubOf(Material m) { if (m == null) m = net.material; int idx = u.roadMats.IndexOf(m); if (idx < 0) { u.roadMats.Add(m); idx = u.roadMats.Count - 1; } return idx; }
                u.markMats.AddRange(DefaultMarkMats());
                BuildNodeUnit(net, g, infos, stripBySpline, u.road, u.col, u.marks, SubOf);
                KaidoMeshBuilder.Drape(u.marks, u.road, 2, NodeMarkLift(net, g));   // 区画線（白・黄の線）は路面と同じ三角形の上に
            }

            // 横断歩道の接続部（両側の歩道の縁石を下げる範囲）。区画線と同じ位置に置く
            var lowered = new Dictionary<int, List<(float a, float b, float top)>>();
            for (int si = 0; si < strips.Count; si++)
            {
                int sp = stripSplines[si]; var ms = strips[si]; var inf = infos[sp];
                var list = new List<(float a, float b, float top)>();
                float d0 = ms[0].distance, d1 = ms[ms.Count - 1].distance, L = net.intersection.crosswalkLength, inset = net.intersection.crosswalkInset;
                if (inf.start.crosswalk) { float a = inf.start.midNode ? d0 - L * 0.5f : d0 + inset; list.Add((a, a + L, KaidoRoadside.CrossingCurbTop)); }
                if (inf.end.crosswalk) { float a = inf.end.midNode ? d1 - L * 0.5f : d1 - inset - L; list.Add((a, a + L, KaidoRoadside.CrossingCurbTop)); }
                lowered[sp] = list;
            }
            KaidoRoadside.LoweredRanges = sp => lowered.TryGetValue(sp, out var l) ? l : new List<(float a, float b, float top)>();
            // 沿道を車道の上に出さない: 全部の車道（区間と交差点の面）を相手にする（道路が近い・重なる・ヘアピンなど）
            var cover = new KaidoRoadCover();
            KaidoRoadCover UnitCover(Unit u, int spline) { if (u.cover == null) { u.cover = new KaidoRoadCover(); u.cover.AddRoad(u.road, spline); } return u.cover; }
            for (int i = 0; i < cache.su.Length; i++) if (cache.su[i] != null) cover.AddPart(UnitCover(cache.su[i], i), i);
            foreach (var u in cache.nu) if (u != null) cover.AddPart(UnitCover(u, int.MinValue));
            KaidoRoadside.Cover = cover;
            KaidoRoadside.CenterStrips = stripBySpline;
            KaidoRoadside.WalkCuts = KaidoRoadside.ComputeWalkCuts(net, geoms);   // 歩道を交差点の手前のどこで切るか（街区の角まで）
            try
            {
                foreach (int i in redoSide) cache.su[i]?.ClearSide();
                // 沿道の線（区間に寄り添う線）。当たり判定は見た目と別の、箱の押し出し
                KaidoRoadside.Build(net, strips, stripSplines, stripWidths, redoSide,
                    sp => (cache.su[sp].side, cache.su[sp].sideMats, net.generateCollider ? cache.su[sp].sideCol : null));
                foreach (int k in redoNodeSide)
                {
                    var u = cache.nu[k];
                    if (!redoNode.Contains(k)) u.ClearSide();   // 交差点の面はそのまま、角の歩道だけ（近くの区間が変わった）
                    KaidoRoadside.ColliderOut = net.generateCollider ? u.sideCol : null;
                    var s0 = KaidoRoadside.Snap(u.side); var c0 = KaidoRoadside.Snap(u.sideCol);
                    KaidoRoadside.BuildNodes(net, new List<KaidoNodes.Geometry> { geoms[k] }, stripBySpline, u.side, u.sideMats);   // 交差点の角・脇道の口の歩道
                    cover.Apply(u.side, s0, true); if (net.generateCollider) cover.Apply(u.sideCol, c0, true);
                    KaidoRoadside.BridgeFace(net, geoms[k], u.side, u.sideMats);   // 面が橋の交差点の欄干・桁・橋脚（角の歩道の外縁を使う。路面で切らない）
                }
            }
            finally { KaidoRoadside.LoweredRanges = null; KaidoRoadside.ColliderOut = null; KaidoRoadside.Cover = null; KaidoRoadside.WalkCuts = null; KaidoRoadside.StandCuts = null; KaidoRoadside.CenterStrips = null; }

            // ---- 書き出す部品（区間 S<番号>・交差点 N<番号> の順）----
            var units = new List<Unit>();
            var parts = new List<(string name, Unit u)>();
            for (int i = 0; i < cache.su.Length; i++) if (cache.su[i] != null) { units.Add(cache.su[i]); parts.Add(("S" + i, cache.su[i])); }
            for (int k = 0; k < cache.nu.Length; k++) if (cache.nu[k] != null) { units.Add(cache.nu[k]); parts.Add(("N" + k, cache.nu[k])); }
            KaidoRoadside.PlaceLights(net, units.ConvertAll(u => u.side));   // 道路照明の焼き込みのライトと光の輪（区間ごとに覚えている分を全部）
            KaidoRoadside.PlaceMirrors(net, units.ConvertAll(u => u.side));   // カーブミラーの鏡（区間ごとに覚えている分を全部）
            WriteOutputs(net, scene, geoms, parts, strips, stripSplines, stripWidths,
                full ? null : scope.signNode, full ? null : scope.signSpline, full, cover, ref cache.signals, scope.signal, units);
            SyncStatic(net);
            // 表の写し（Undo は点の覚えを使い回したまま表を捨てるので、表そのものを写して持つ）。前の写しと同じ点の区間は前の写しのまま
            var tables = new DistanceToInterpolation[count][][]; var ups = new Vector3[count][][];
            if (splineMeta != null && metaLut != null)
                for (int i = 0; i < count; i++)
                {
                    if (preTables != null && i < preTables.Length && preTables[i] != null && preKnots != null && i < preKnots.Length && SameBits(cache.knots[i], preKnots[i]))
                    { tables[i] = preTables[i]; ups[i] = preUps?[i]; continue; }
                    if (!(splineMeta.GetValue(container.Splines[i]) is System.Collections.IList l)) continue;
                    var t = new DistanceToInterpolation[l.Count][]; var u = new Vector3[l.Count][];
                    for (int k = 0; k < l.Count; k++)
                    {
                        if (metaLut.GetValue(l[k]) is DistanceToInterpolation[] lut && lut.Length > 0 && lut[0].Distance >= 0f) t[k] = (DistanceToInterpolation[])lut.Clone();
                        if (metaUp.GetValue(l[k]) is Vector3[] up && up.Length > 0 && up[0] != Vector3.zero) u[k] = (Vector3[])up.Clone();   // 上向きの表（[0] が 0 なら作っていない）
                    }
                    tables[i] = t; ups[i] = u;
                }
            cache.curveTables = tables; cache.upTables = ups;
        }

        /// <summary>
        /// 切り離し方式の交差点の中の線。道なりの 2 本（上下線の対は除く）の間を、切り口から切り口へ面の上の曲線でつなぐ:
        /// 中央線（枝 2 本の継ぎ目、または「本線の中央線を続ける」の交差点）、外側線（脇道の無い側は実線、脇道の開口部は破線）、
        /// 枝 2 本の継ぎ目なら車線境界線も。線の高さは交差点の面の高さ＋区画線の浮かせ量（面に潜らない）。
        /// </summary>
        static void JunctionLines(KaidoNetwork net, KaidoNodes.Geometry g, Builder marks, Builder face = null)
        {
            int n = g.approaches.Count;
            KaidoNodes.Approach A = null, B = null;
            foreach (var a in g.approaches) if (a.through && a.partner == null) { if (A == null) A = a; else if (B == null) B = a; }
            if (A == null || B == null) return;
            var mkA = net.SegmentMarkings(A.arm.spline); var mkB = net.SegmentMarkings(B.arm.spline);
            int owA = KaidoMarkings.OneWayDir(net.SegmentOneWay(A.arm.spline)), owB = KaidoMarkings.OneWayDir(net.SegmentOneWay(B.arm.spline));
            float hA = net.SegmentWidthAtEnd(A.arm.spline, A.arm.end) * 0.5f, hB = net.SegmentWidthAtEnd(B.arm.spline, B.arm.end) * 0.5f;   // 切り口の幅（幅の変わる区間はその端の幅）
            var LA = KaidoMarkings.LayoutAtEnd(net, A.arm.spline, A.arm.end); var LB = KaidoMarkings.LayoutAtEnd(net, B.arm.spline, B.arm.end);
            // 進む向き A→B の右（λ が正）。帯の横位置 lat との変換: A は終点の枝なら同じ向き、B は始点の枝なら同じ向き
            Vector3 travel = B.dir - A.dir; travel.y = 0f; travel.Normalize();
            Vector3 tRight = Vector3.Cross(Vector3.up, travel);
            float LatA(float lam) => A.arm.end ? lam : -lam;
            float LatB(float lam) => B.arm.end ? -lam : lam;
            float LamA(float lat) => A.arm.end ? lat : -lat;
            float LamB(float lat) => B.arm.end ? -lat : lat;
            Vector3 StripRightA = A.arm.end ? -A.endRight : A.endRight, StripRightB = B.arm.end ? -B.endRight : B.endRight;
            Vector3 inA = -Vector3.Cross(A.endRight, Vector3.up), outB = Vector3.Cross(B.endRight, Vector3.up);
            // 右左折車線で広がった枝は、帯の横位置を広がった車線の並びに写してからつなぐ（edge = 縁に付く線）
            List<Sample> Conn(float lamA, float lamB, bool edge = false)
            {
                float la = KaidoTurnLanes.MapEnd(net, A, n, LatA(lamA), edge), lb = KaidoTurnLanes.MapEnd(net, B, n, LatB(lamB), edge);
                Vector3 pa = A.endPos + StripRightA * la, pb = B.endPos + StripRightB * lb;
                return Connector(net, g, pa, inA, pb, outB, face, true);   // 道なりの対の間の線は、面の縁（KaidoNodes の道なりの角の曲線）と同じ曲線
            }
            // 脇道のある側
            bool sideR = false, sideL = false, dashR = false, dashL = false;
            foreach (var S in g.approaches)
            {
                if (S == A || S == B) continue;
                bool right = Vector3.Dot(S.dir, tRight) > 0f;
                bool dash = S.arm.kind == KaidoNetwork.ArmKind.SideRoad && S.arm.mouthDashes;
                if (right) { sideR = true; dashR |= dash; } else { sideL = true; dashL |= dash; }
            }
            var x = net.intersection;
            // 中央線
            if (owA == 0 && owB == 0 && (n == 2 || g.node.centerLineThrough))
            {
                var s = Conn(LamA(LA.center), LamB(LB.center)); float len = s[s.Count - 1].distance;   // 中央線は端の並びの境（奇数の車線ならずれている）
                // どちらかの区間で右折車線の隣なら実線（区間の中央線と同じ規則）
                var cA = KaidoMarkings.CenterFor(net, A.arm.spline); var cB = KaidoMarkings.CenterFor(net, B.arm.spline);
                var cm = cA.centerLine != mkA.centerLine ? cA : cB.centerLine != mkB.centerLine ? cB : mkA;
                KaidoMarkings.AddCenterLine(marks, s, 0f, len, cm, len * 0.5f);
            }
            // 外側線
            if (mkA.edgeLines && mkB.edgeLines)
            {
                KaidoMarkings.Span(mkA, hA, owA, out float loA, out float hiA);
                KaidoMarkings.Span(mkB, hB, owB, out float loB, out float hiB);
                float hw = mkA.edgeLineWidth * 0.5f;
                float a1 = LamA(loA + hw), a2 = LamA(hiA - hw), b1 = LamB(loB + hw), b2 = LamB(hiB - hw);
                float aR = Mathf.Max(a1, a2), aL = Mathf.Min(a1, a2), bR = Mathf.Max(b1, b2), bL = Mathf.Min(b1, b2);
                foreach (var (lamA, lamB, side, dash) in new[] { (aR, bR, sideR, dashR), (aL, bL, sideL, dashL) })
                {
                    if (side && !dash) continue;
                    var s = Conn(lamA, lamB, true); float len = s[s.Count - 1].distance;
                    if (!side) KaidoMarkings.AddLine(marks, s, 0f, len, 0f, mkA.edgeLineWidth, mkA.heightOffset, 0, true, 0f, 0f);
                    else KaidoMarkings.AddEdgeDashes(marks, s, 0f, len, 0f, mkA, x);
                }
            }
            // 車線境界線（枝 2 本の継ぎ目だけ。数が同じなら順に）
            if (n == 2)
            {
                // 端の並びの車線境界線。どちらかの側で白の実線（専用車線との境・増える車線の境）なら実線でつなぐ
                var la = KaidoMarkings.EndLaneLines(net, A.arm.spline, A.arm.end); var lb = KaidoMarkings.EndLaneLines(net, B.arm.spline, B.arm.end);
                if (la.Count == lb.Count && la.Count > 0)
                {
                    var A2 = la.ConvertAll(q => (lam: LamA(q.lat), q.solid)); var B2 = lb.ConvertAll(q => (lam: LamB(q.lat), q.solid));
                    A2.Sort((p, q) => p.lam.CompareTo(q.lam)); B2.Sort((p, q) => p.lam.CompareTo(q.lam));
                    for (int k = 0; k < A2.Count; k++)
                    {
                        var s = Conn(A2[k].lam, B2[k].lam); float len = s[s.Count - 1].distance;
                        KaidoMarkings.AddLine(marks, s, 0f, len, 0f, 0.15f, mkA.heightOffset, 0, A2[k].solid || B2[k].solid, mkA.laneDashLength, mkA.laneDashGap);
                    }
                }
            }
        }

        /// <summary>
        /// 右折の誘導線: 右折車線のある進入路の、右折車線の中心から、右へ曲がった先（進む向きから右回りに 35〜145°、90° にいちばん近い枝）の
        /// いちばん中央側の出ていく車線の中心へ、交差点の面の上に白の破線（幅 0.15m、1.5m おき）の曲線を引く。
        /// 航空写真の実例（大きな交差点で右折車線ごとに引いてある）に合わせた。
        /// </summary>
        static void RightTurnGuides(KaidoNetwork net, KaidoNodes.Geometry g, Builder marks, Builder face)
        {
            int n = g.approaches.Count;
            if (n < 3) return;
            foreach (var A in g.approaches)
            {
                if (!KaidoMarkings.RightTurnLaneLat(net, A.arm, n, out float latA)) continue;
                Vector3 inA = -A.dir; inA.y = 0f; inA.Normalize();
                KaidoNodes.Approach R = null; float best = float.MaxValue;
                foreach (var X in g.approaches)
                {
                    if (X == A) continue;
                    Vector3 xd = X.dir; xd.y = 0f;
                    float ang = Vector3.SignedAngle(inA, xd, Vector3.up);   // 正 = 右回り（上から見て時計回り）
                    if (ang < 35f || ang > 145f) continue;
                    if (Mathf.Abs(ang - 90f) < best) { best = Mathf.Abs(ang - 90f); R = X; }
                }
                if (R == null || !KaidoMarkings.OutgoingInnerLaneLat(net, R.arm, out float latR, out _)) continue;
                Vector3 rightA = A.arm.end ? -A.endRight : A.endRight, rightR = R.arm.end ? -R.endRight : R.endRight;
                Vector3 pa = A.endPos + rightA * latA, pb = R.endPos + rightR * latR;
                var s = Connector(net, g, pa, inA, pb, R.dir, face);
                float len = s[s.Count - 1].distance;
                var mk = net.SegmentMarkings(A.arm.spline);
                KaidoMarkings.AddLine(marks, s, 0f, len, 0f, 0.15f, mk.heightOffset, 0, false, 1.5f, 1.5f);
            }
        }

        const float FaceCell = 2f;
        static Builder faceOf; static int faceTris, faceVerts;
        static readonly Dictionary<long, List<(int, int)>> faceGrid = new Dictionary<long, List<(int, int)>>();

        /// <summary>組み立て台 b の上向きの三角形のうち、XZ で p を含むものの高さ（いちばん高いもの）。無ければ false。</summary>
        static bool SurfaceY(Builder b, Vector3 p, out float y)
        {
            y = float.MinValue; bool hit = false;
            var v = b.v;
            // 三角形の XZ の範囲で升に分けた索引（同じ組み立て台・同じ三角形の数なら使い回す）。p の升に掛かる三角形だけを見る（いちばん高いものなので見る順によらない）
            int triCount = 0; foreach (var tl in b.tri) triCount += tl.Count;
            if (!ReferenceEquals(faceOf, b) || faceTris != triCount || faceVerts != v.Count)
            {
                faceOf = b; faceTris = triCount; faceVerts = v.Count; faceGrid.Clear();
                for (int s = 0; s < b.tri.Count; s++)
                {
                    var tl = b.tri[s];
                    for (int t = 0; t + 2 < tl.Count; t += 3)
                    {
                        Vector3 A = v[tl[t]], B = v[tl[t + 1]], C = v[tl[t + 2]];
                        int x0 = Mathf.FloorToInt(Mathf.Min(A.x, Mathf.Min(B.x, C.x)) / FaceCell), x1 = Mathf.FloorToInt(Mathf.Max(A.x, Mathf.Max(B.x, C.x)) / FaceCell);
                        int z0 = Mathf.FloorToInt(Mathf.Min(A.z, Mathf.Min(B.z, C.z)) / FaceCell), z1 = Mathf.FloorToInt(Mathf.Max(A.z, Mathf.Max(B.z, C.z)) / FaceCell);
                        for (int x = x0; x <= x1; x++)
                            for (int z = z0; z <= z1; z++)
                            {
                                long k = ((long)x << 32) ^ (uint)z;
                                if (!faceGrid.TryGetValue(k, out var l)) faceGrid[k] = l = new List<(int, int)>();
                                l.Add((s, t));
                            }
                    }
                }
            }
            if (!faceGrid.TryGetValue(((long)Mathf.FloorToInt(p.x / FaceCell) << 32) ^ (uint)Mathf.FloorToInt(p.z / FaceCell), out var cell)) return false;
            foreach (var (s, t) in cell)
                {
                    var tris = b.tri[s];
                    Vector3 A = v[tris[t]], B = v[tris[t + 1]], C = v[tris[t + 2]];
                    if (p.x < Mathf.Min(A.x, Mathf.Min(B.x, C.x)) || p.x > Mathf.Max(A.x, Mathf.Max(B.x, C.x)) ||
                        p.z < Mathf.Min(A.z, Mathf.Min(B.z, C.z)) || p.z > Mathf.Max(A.z, Mathf.Max(B.z, C.z))) continue;
                    float d = (B.z - C.z) * (A.x - C.x) + (C.x - B.x) * (A.z - C.z);
                    if (Mathf.Abs(d) < 1e-8f) continue;   // 縦の面（側面）
                    float l1 = ((B.z - C.z) * (p.x - C.x) + (C.x - B.x) * (p.z - C.z)) / d;
                    float l2 = ((C.z - A.z) * (p.x - C.x) + (A.x - C.x) * (p.z - C.z)) / d;
                    float l3 = 1f - l1 - l2;
                    if (l1 < -1e-4f || l2 < -1e-4f || l3 < -1e-4f) continue;
                    float h = l1 * A.y + l2 * B.y + l3 * C.y;
                    if (h > y) { y = h; hit = true; }
                }
            return hit;
        }

        /// <summary>pa から inA の向きで出て、pb へ outB の向きで入る曲線を、交差点の面の高さに乗せた帯（線を引くための中心線）にする。</summary>
        static List<Sample> Connector(KaidoNetwork net, KaidoNodes.Geometry g, Vector3 pa, Vector3 inA, Vector3 pb, Vector3 outB, Builder face = null, bool seam = false)
        {
            float dist = new Vector2(pb.x - pa.x, pb.z - pa.z).magnitude;
            float k = dist * KaidoNodes.CurveHandle(seam);   // 面の縁と同じ曲線（枝 2 本の道なりの継ぎ目 seam は円弧に近い形）
            Vector3 a = pa, b = pa + inA.normalized * k, c = pb - outB.normalized * k, d = pb;
            int steps = Mathf.Max(4, Mathf.CeilToInt(dist / 0.5f));
            var res = new List<Sample>(steps + 1);
            float acc = 0f; Vector3 prev = a;
            for (int i = 0; i <= steps; i++)
            {
                float t = (float)i / steps, mt = 1f - t;
                Vector3 p = mt * mt * mt * a + 3f * mt * mt * t * b + 3f * mt * t * t * c + t * t * t * d;
                Vector3 tan = 3f * mt * mt * (b - a) + 6f * mt * t * (c - b) + 3f * t * t * (d - c);
                tan.y = 0f; if (tan.sqrMagnitude < 1e-8f) tan = d - a; tan.y = 0f; tan.Normalize();
                // 端は帯の切り口の高さ、中は交差点の面と同じ高さの式（面の格子とずれない）
                // 中は、できた交差点の面の三角形の高さ（格子は輪を直線でつなぐので、曲面の式より上に来る所がある）。面の外なら式の高さ
                // 線は 0.5m ごとの点を直線でつなぐので、格子の折れ目をまたぐ所で沈まないよう 1.5cm 浮かせる（端から 1m で上げる）
                // 端も、線の幅の両脇も面より下にはしない（ねじれた隅では面が横に大きく傾き、線の上り側の縁が潜る）
                // 線の横の傾きも面に合わせる（面が線を横切って傾く所、坂の脇道の口などで、水平の線の低い側の縁が面から浮かないように）
                Vector3 rr = Vector3.Cross(Vector3.up, tan);
                float y = Mathf.Max(i == 0 ? pa.y : i == steps ? pb.y : float.MinValue, Top(p, rr, out float dy));
                float fromEnd = Mathf.Min(i, steps - i) * dist / steps;
                p.y = y + 0.015f * Mathf.Clamp01(fromEnd);
                if (i > 0) acc += Vector3.Distance(prev, p);
                prev = p;
                res.Add(Tilted(p, tan, rr, dy, acc));
            }
            // 点の間で面が折れて盛り上がっていれば、中点を足して面に沿わせる（2 回まで）
            for (int pass = 0; pass < 2; pass++)
                for (int i = res.Count - 2; i >= 0; i--)
                {
                    var s0 = res[i]; var s1 = res[i + 1];
                    Vector3 m = (s0.pos + s1.pos) * 0.5f;
                    Vector3 rr = Vector3.Cross(Vector3.up, s0.forward);
                    float top = Top(m, rr, out float dy);
                    if (top + 0.01f <= m.y) continue;
                    m.y = top + 0.01f;
                    res.Insert(i + 1, Tilted(m, s0.forward, rr, dy, 0f));
                }
            acc = 0f;
            for (int i = 0; i < res.Count; i++) { if (i > 0) acc += Vector3.Distance(res[i - 1].pos, res[i].pos); var s = res[i]; s.distance = acc; res[i] = s; }
            return res;

            float FaceY(Vector3 q)
            {
                // できた面（三角形）があればその高さ（線は実際の面に乗せる。面の格子は高さの式と点の間でずれ、式の高さに乗せると浮く）。面の外なら式の高さ
                if (face != null && SurfaceY(face, q, out float fy)) return fy;
                return KaidoNodes.FaceHeight(net, g, q);
            }
            // 線の中心の高さと横の傾き dy（横 1m あたり）。線の両縁（幅 0.15 の線の ±0.075m）の面の高さを通る傾きで、中心も面より下にならない高さ
            float Top(Vector3 q, Vector3 right, out float dy)
            {
                const float h = 0.075f;
                float yl = FaceY(q - right * h), yc = FaceY(q), yr = FaceY(q + right * h);
                dy = (yr - yl) / (2f * h);
                return Mathf.Max(yc, (yl + yr) * 0.5f);
            }
            Sample Tilted(Vector3 p, Vector3 fwd, Vector3 rr, float dy, float d)
            {
                Vector3 r = (rr + Vector3.up * dy).normalized;
                return new Sample { pos = p, forward = fwd, right = r, up = Vector3.Cross(fwd, r).normalized, distance = d };
            }
        }

        /// <summary>交差点 1 つ分の路面パッチ・道なりのつなぎ・分離帯の横断歩道・交差点の中の線。</summary>
        static void BuildNodeUnit(KaidoNetwork net, KaidoNodes.Geometry g, SplineInfo[] infos, List<Sample>[] stripBySpline,
            Builder road, Builder col, Builder marks, System.Func<Material, int> SubOf)
        {
                // 分離帯の切れ目を渡る横断歩道（上下線の横断歩道と一直線につなぐ）
                foreach (var md in g.medians)
                {
                    if (!md.crosswalk) continue;
                    var M = md.group.members[0];
                    float lift = net.SegmentMarkings(M.arm.spline).heightOffset;
                    KaidoMarkings.MedianCrosswalkQuad(marks, md.cwA0, md.cwB0, md.cwA1, md.cwB1, lift, net.intersection);
                }
                foreach (var patch in g.patches)
                {
                    if (patch.polygon.Count < 3) continue;
                    // マテリアル: 交差点の指定 > 脇道パッチならその脇道の区間 > ネットワーク
                    // 境目をなじませる枝: 脇道の口のパッチは本線の縁からの距離で 面 → 自分 へ混ぜる帯、そのほかのパッチは面のマテリアル（区間の端の帯で混ぜてある）
                    Material blendTo = patch.materialSpline >= 0 ? KaidoNodes.BlendTarget(net, g, patch.materialSpline) : null;
                    Material mouth = blendTo != null && patch.hasEdge ? KaidoPresets.BlendMaterial(net.SegmentMaterial(patch.materialSpline), blendTo) : null;
                    int nodeSub = SubOf(mouth != null ? mouth : g.node.material != null ? g.node.material
                        : patch.materialSpline >= 0 ? blendTo ?? net.SegmentMaterial(patch.materialSpline) : net.material);
                    int patchV0 = road.v.Count;
                    if (patch.fan)
                    {
                        // 交差点の面: 中心（交差点の点の高さ）からの扇。高さが中心から切り口へなめらかに変わる
                        // 交差点の面: 中心から外周へ 1m ごとの輪で区切った格子。中の高さは枝の縦断を混ぜた高さ
                        System.Func<Vector3, float> fh = q => KaidoNodes.FaceHeight(net, g, q);
                        KaidoMeshBuilder.AddRingFace(road, patch.center, patch.polygon, fh, 1f, net.uvRepeatLength, true, net.thickness, patch.cutEdge, nodeSub);
                        if (net.generateCollider) KaidoMeshBuilder.AddRingFace(col, patch.center, patch.polygon, fh, 1f, 1f, false, 0f, patch.cutEdge);   // 切り口の辺も同じに渡す（重なった点のまとめ方が見た目と同じになり、高さがずれない）
                    }
                    else if (patch.fanFromFirst)
                    {
                        KaidoMeshBuilder.AddPolygonFanFirst(road, patch.polygon, net.uvRepeatLength, true, net.thickness, patch.cutEdge, nodeSub);
                        if (net.generateCollider) KaidoMeshBuilder.AddPolygonFanFirst(col, patch.polygon, 1f, false, 0f, null);
                    }
                    else
                    {
                        KaidoMeshBuilder.AddPolygonEar(road, patch.polygon, net.uvRepeatLength, true, net.thickness, patch.cutEdge, nodeSub);
                        if (net.generateCollider) KaidoMeshBuilder.AddPolygonEar(col, patch.polygon, 1f, false, 0f, null);
                    }
                    if (mouth != null)
                        for (int k = patchV0; k < road.v.Count; k++)
                            road.SetBlend(k, Mathf.Clamp01(1f - KaidoNodes.EdgeDistance(road.v[k], patch.edgeA, patch.edgeB) / net.blendLength));
                }
                // 右折の誘導線（交差点の中の白の破線）: 右折車線のある進入路から、右へ曲がった先の出ていく車線へ。
                // 実際の交差点ではほとんど引かれていない（大きな交差点だけ）ので、交差点ごとに入れたときだけ
                if (g.node.turnGuides) RightTurnGuides(net, g, marks, road);
                // 切り離し方式: 交差点の中の線（道なりの中央線・外側線、継ぎ目の車線）を面の上でつなぐ。帯の継ぎ足しは無い
                if (g.cut) { JunctionLines(net, g, marks, road); return; }
                // 道なりの対: 2 本の端の断面がわずかにずれていれば埋める
                if (g.throughMode)
                {
                    KaidoNodes.Approach ta = null, tb = null;
                    foreach (var a in g.approaches) if (a.through) { if (ta == null) ta = a; else tb = a; }
                    // 端どうしが同じ位置でつながる道なりの 2 本（上下線の対なら 2 組）の断面のずれを埋める。
                    // スプラインの向きは問わない（終点どうし・始点どうしで向かい合っていてもつなぐ）
                    var bridged = new HashSet<KaidoNodes.Approach>();
                    foreach (var A in g.approaches)
                    {
                        if (!A.through || bridged.Contains(A) || stripBySpline[A.arm.spline] == null) continue;
                        KaidoNodes.Approach B = null; float bestD = 3f;   // 上下線の対の左右が交差点の前後で少しずれていても埋める
                        foreach (var s2 in g.approaches)
                        {
                            if (s2 == A || !s2.through || bridged.Contains(s2) || stripBySpline[s2.arm.spline] == null) continue;
                            if (Vector3.Dot(A.dir, s2.dir) > -0.5f && g.approaches.Count > 2) continue;   // 向かい合う 2 本だけ（枝 2 本の折れ点は角度によらずつなぐ）
                            float dd = Vector3.Distance(KaidoNodes.KnotPosition(net, A.arm.spline, A.arm.end), KaidoNodes.KnotPosition(net, s2.arm.spline, s2.arm.end));
                            if (dd < bestD) { bestD = dd; B = s2; }
                        }
                        if (B == null) continue;
                        bridged.Add(A); bridged.Add(B);
                        // A から交差点へ入り B へ抜ける向きで、それぞれの端の断面（右向きはその進む向きの右）
                        var sa = stripBySpline[A.arm.spline]; var sbb = stripBySpline[B.arm.spline];
                        var ea = A.arm.end ? sa[sa.Count - 1] : sa[0];
                        var eb = B.arm.end ? sbb[sbb.Count - 1] : sbb[0];
                        Vector3 ra = A.arm.end ? ea.right : -ea.right, rb = B.arm.end ? -eb.right : eb.right;
                        float w = Mathf.Max(net.SegmentWidthAtEnd(A.arm.spline, A.arm.end), net.SegmentWidthAtEnd(B.arm.spline, B.arm.end));
                        // 法線と UV の左右は、つながる帯の端と同じにする（違うと継ぎ目の三角形が筋に見える）
                        KaidoMeshBuilder.AddBridge(road, ea.pos, ra, ea.distance, ea.up, !A.arm.end, eb.pos, rb, eb.up, B.arm.end,
                            w, net.thickness, net.uvRepeatLength, SubOf(KaidoNodes.BlendTarget(net, g, A.arm.spline) ?? net.SegmentMaterial(A.arm.spline)));
                        if (net.generateCollider) KaidoMeshBuilder.AddBridge(col, ea.pos, ra, ea.distance, eb.pos, rb, w, 0f, 1f, 0);
                    }
                    if (ta != null && tb != null && g.groups.Count == 0)
                    {
                        // 本線の中央線を交差点内も続ける（区画線は markTrim で止まっているので、その区間を未切断ストリップ上に描く）
                        if (g.node.centerLineThrough && g.approaches.Count >= 3)
                        {
                            foreach (var T in new[] { ta, tb })
                            {
                                var strip = stripBySpline[T.arm.spline];
                                if (strip == null || T.markTrim <= 0.01f) continue;
                                if (net.SegmentOneWay(T.arm.spline) != KaidoNetwork.OneWay.None) continue;   // 一方通行には中央線が無い（区間側と同じ）
                                var mk = net.SegmentMarkings(T.arm.spline);
                                var inf = infos[T.arm.spline];
                                bool cw = T.arm.end ? inf.end.crosswalk : inf.start.crosswalk;
                                float gap = T.markTrim + (cw ? net.intersection.crosswalkInset : 0f); // 交差点の中心から横断歩道の縁まで（元の線はその先で始まる）
                                float len = strip[strip.Count - 1].distance;
                                // 破線の位相は交差点の中心に 1 本が来るように（区間側の線も同じ位相で描いてある）
                                if (T.arm.end) KaidoMarkings.AddCenterLine(marks, strip, len - gap, len, mk, len);
                                else KaidoMarkings.AddCenterLine(marks, strip, 0f, gap, mk, 0f);
                            }
                        }
                    }
                }

                // 本線の外側線は markTrim で止まっている。その先（交差点の中）は、脇道に面する縁なら開口部の破線、
                // 何も面していない縁（脇道の反対側など）なら外側線をそのまま続ける
                int n = g.approaches.Count;
                if (n < 3) return;
                var facesSide = new HashSet<(int spline, bool leftEdge)>();   // 脇道に面している縁
                var dashed = new HashSet<(int spline, bool leftEdge)>();      // 破線を引いた縁
                for (int i = 0; i < n; i++)
                {
                    var S = g.approaches[i];
                    if (S.through) continue;
                    var prev = g.approaches[(i - 1 + n) % n];
                    var next = g.approaches[(i + 1) % n];
                    // prev はその左縁、next はその右縁が脇道に面する
                    if (prev.through) facesSide.Add((prev.arm.spline, true));
                    if (next.through) facesSide.Add((next.arm.spline, false));
                    if (S.arm.kind != KaidoNetwork.ArmKind.SideRoad || !S.arm.mouthDashes) continue;
                    if (prev.through) dashed.Add((prev.arm.spline, true));
                    if (next.through) dashed.Add((next.arm.spline, false));
                }
                // 上下線の対が通り抜ける交差点: 分離帯側の縁は横切る車が通るので線を続けない
                foreach (var T in g.approaches)
                {
                    if (!T.through || T.partner == null) continue;
                    bool innerIsLeft = Vector3.Dot(T.partner.endPos - T.endPos, T.endRight) < 0f;
                    facesSide.Add((T.arm.spline, innerIsLeft));
                }
                foreach (var T in g.approaches)
                {
                    if (!T.through || stripBySpline[T.arm.spline] == null) continue;
                    var mk = net.SegmentMarkings(T.arm.spline);
                    if (!mk.edgeLines) continue;
                    // 新しい道（余りは路肩）は、その端の実際の幅で車線の端を出し、幅の広がりで写さずに引く（途中で幅が変わる道でも外側線と合う）
                    bool fixedLat = mk.extraToShoulder;
                    float half = (fixedLat ? net.SegmentWidthAtEnd(T.arm.spline, T.arm.end) : net.SegmentWidth(T.arm.spline)) * 0.5f;
                    // 縁の線の横位置は区間の区画線と同じ計算（一方通行で左右の路肩が違っても合う）。ストリップの右が正
                    KaidoMarkings.Span(mk, half, KaidoMarkings.OneWayDir(net.SegmentOneWay(T.arm.spline)), out float spanLo, out float spanHi);
                    float hwEdge = mk.edgeLineWidth * 0.5f;
                    var strip = stripBySpline[T.arm.spline];
                    float len = strip[strip.Count - 1].distance;
                    var inf = infos[T.arm.spline];
                    bool cw = T.arm.end ? inf.end.crosswalk : inf.start.crosswalk;
                    float gap = T.markTrim + (cw ? net.intersection.crosswalkInset : 0f); // 交差点の中心から横断歩道の縁（無ければ線の端）まで
                    foreach (bool leftEdge in new[] { true, false })
                    {
                        // ストリップの右 = 終点側へ進む向きの右。枝が終点なら進行方向は -T.dir なので符号が反転する
                        float sign = leftEdge ? -1f : 1f;           // 左縁 = -right（枝の向き基準）
                        if (T.arm.end) sign = -sign;
                        float lat = sign < 0f ? spanLo + hwEdge : spanHi - hwEdge;
                        var key = (T.arm.spline, leftEdge);
                        if (dashed.Contains(key))
                        {
                            if (T.arm.end) KaidoMarkings.AddEdgeDashes(marks, strip, len - T.markTrim, len, lat, mk, net.intersection, fixedLat);
                            else KaidoMarkings.AddEdgeDashes(marks, strip, T.markTrim, 0f, lat, mk, net.intersection, fixedLat);
                        }
                        else if (!facesSide.Contains(key))
                        {
                            if (T.arm.end) KaidoMarkings.AddLine(marks, strip, len - gap, len, lat, mk.edgeLineWidth, mk.heightOffset, 0, true, 0f, 0f);
                            else KaidoMarkings.AddLine(marks, strip, 0f, gap, lat, mk.edgeLineWidth, mk.heightOffset, 0, true, 0f, 0f);
                        }
                    }
                }
        }

        /// <summary>区間・交差点の部品を子に書き出し（作り直した部品の子だけ）、付属物・標識・信号を作る。partial なら標識は作り直した交差点・区間の分だけ置き直す。</summary>
        static void WriteOutputs(KaidoNetwork net, Scene scene, List<KaidoNodes.Geometry> geoms, List<(string name, Unit u)> parts,
            List<List<Sample>> strips, List<int> stripSplines, List<float> stripWidths,
            HashSet<int> signNodes, HashSet<int> signSplines, bool full, KaidoRoadCover cover, ref KaidoTrafficSignals.Piece[] signalPieces, HashSet<int> signalNodes, List<Unit> sideUnits)
        {
            outputStamp++;
            // 道路メッシュ
            int roadVerts = 0; foreach (var p in parts) roadVerts += p.u.road.v.Count;
            if (roadVerts == 0)
            {
                signalPieces = null;   // 信号機も消したので、次は全部作る
                ClearOutputs(net);
                EditorUtility.SetDirty(net);
                return;
            }
            bakeLater = new List<(MeshCollider mc, Mesh mesh, System.Threading.Tasks.Task bake)>();   // 当たり判定の焼きは裏で進め、最後に付ける
            net.generatedMesh = net.generatedColliderMesh = net.generatedMarkingsMesh = null;   // 1 枚のメッシュはもう無い（部品は Combined でつないで読む）
            (int verts, int tris) ro, co, mo, so, sco;
            AssetDatabase.StartAssetEditing();   // 新しい部品のメッシュの保存をまとめて取り込む（1 つずつだと 1 つ数 ms）
            try
            {
                ro = WriteParts(scene, net, 0, parts, full);
                co = WriteParts(scene, net, 1, parts, full);
                mo = WriteParts(scene, net, 2, parts, full);
                so = WriteParts(scene, net, 3, parts, full);
                sco = WriteParts(scene, net, 4, parts, full);
            }
            finally { AssetDatabase.StopAssetEditing(); }
            net.lastVertexCount = ro.verts + so.verts;
            net.lastTriangleCount = ro.tris + so.tris;
            net.lastColliderVertexCount = co.verts + sco.verts;
            net.lastColliderTriangleCount = co.tris + sco.tris;
            net.lastMarkingVertexCount = mo.verts;

            // 車道（区間と交差点の面）と、根元を合わせる面（車道＋沿道）は 1 回だけ作って使い回す
            var foot = new KaidoFoot(net, cover, () =>
            {
                var sc = new KaidoRoadCover();
                foreach (var u in sideUnits) { if (u.sideCover == null) { u.sideCover = new KaidoRoadCover(); u.sideCover.AddRoad(u.side); } sc.AddPart(u.sideCover); }
                return sc;
            });
            KaidoAttachments.Rebuild(net, strips, stripSplines, stripWidths, cover, foot);
            KaidoSigns.Rebuild(net, geoms, signNodes, signSplines, cover, foot);

            // 信号機（灯器・柱・灯火を 1 メッシュ。点灯はシェーダーが時刻から決める）
            // 前の信号機のメッシュ: どの交差点の部品も作り直さなければ、そのまま使う
            var sigT = net.transform.Find(KaidoNetwork.SignalsChildName);
            var prevSig = sigT != null && sigT.TryGetComponent(out MeshFilter sigMf) ? sigMf.sharedMesh : null;
            if (full || signalPieces == null || signalPieces.Length > geoms.Count) prevSig = null;
            if (full || signalPieces == null) signalPieces = new KaidoTrafficSignals.Piece[geoms.Count];
            else if (signalPieces.Length != geoms.Count) System.Array.Resize(ref signalPieces, geoms.Count);
            var sigMesh = KaidoTrafficSignals.Build(net, geoms, cover, foot, signalPieces, full ? null : (System.Func<int, bool>)(k => !signalNodes.Contains(k)), prevSig);
            string sigPath = AssetPath(scene, net.netId + "_signals");
            if (sigMesh != null && sigMesh == prevSig)
            {
                net.lastVertexCount += prevSig.vertexCount;
                net.lastTriangleCount += TriCount(prevSig);
            }
            else if (sigMesh != null)
            {
                var go2 = Output(scene, net, sigMesh, net.netId + "_signals", KaidoNetwork.SignalsChildName, KaidoTrafficSignals.Materials(), true, false, true);
                net.lastVertexCount += go2.verts;
                net.lastTriangleCount += go2.tris;
            }
            else
            {
                DestroyChild(net.transform, KaidoNetwork.SignalsChildName);
                DeleteIfExists(sigPath);
                DeleteStale(scene, net.netId + "_signals", new HashSet<string>());
            }

            FlushBakes();
            EditorUtility.SetDirty(net);
            CleanOrphans(scene);
            if (full)
            {
                CleanOrphans(scene);
                AssetDatabase.SaveAssets();
            }
        }

        static void ClearOutputs(KaidoNetwork net)
        {
            outputStamp++;
            foreach (var name in new[] { KaidoNetwork.MeshChildName, KaidoNetwork.ColliderChildName })
            {
                var t = net.transform.Find(name);
                if (t == null) continue;
                for (int i = t.childCount - 1; i >= 0; i--) UnityEngine.Object.DestroyImmediate(t.GetChild(i).gameObject);
                if (t.TryGetComponent(out MeshFilter mf0)) mf0.sharedMesh = null;
                if (t.TryGetComponent(out MeshCollider mc0)) mc0.sharedMesh = null;
            }
            net.generatedMesh = net.generatedColliderMesh = net.generatedMarkingsMesh = null;
            DestroyChild(net.transform, KaidoNetwork.MarkingsChildName);
            DestroyChild(net.transform, KaidoNetwork.AttachmentsChildName);
            DestroyChild(net.transform, KaidoNetwork.RoadsideChildName);
            DestroyChild(net.transform, KaidoRoadside.LightsChildName);
            DestroyChild(net.transform, KaidoRoadside.MirrorsChildName);
            DestroyChild(net.transform, KaidoNetwork.SignalsChildName);
            DestroyChild(net.transform, KaidoNetwork.RoadsideColliderChildName);
            DestroyChild(net.transform, KaidoNetwork.SignsChildName);   // 道が無くなったら標識も（Ctrl+Z で線を消したとき残っていた）
            net.lastVertexCount = net.lastTriangleCount = net.lastColliderVertexCount = net.lastColliderTriangleCount = net.lastMarkingVertexCount = 0;
        }

        public static int TriCount(Mesh m)
        {
            int t = 0;
            for (int i = 0; i < m.subMeshCount; i++) t += (int)(m.GetIndexCount(i) / 3);
            return t;
        }

        public static void ApplyStatic(GameObject go, bool batching)
        {
            var flags = GameObjectUtility.GetStaticEditorFlags(go);
            flags = batching ? flags | StaticEditorFlags.BatchingStatic : flags & ~StaticEditorFlags.BatchingStatic;
            GameObjectUtility.SetStaticEditorFlags(go, flags);
        }

        /// <summary>新しい道路網の Static の印（GI は 2 枚目の UV が無いので付けない）。</summary>
        public const StaticEditorFlags DefaultStatic = StaticEditorFlags.BatchingStatic | StaticEditorFlags.OccluderStatic | StaticEditorFlags.OccludeeStatic | StaticEditorFlags.ReflectionProbeStatic;

        /// <summary>道路網のオブジェクトの Static の印（Batching は batchingStatic の欄）を、作った子の全部（標識・信号・付属物も）に写す。</summary>
        public static void SyncStatic(KaidoNetwork net)
        {
            ApplyStatic(net.gameObject, net.batchingStatic);
            var flags = GameObjectUtility.GetStaticEditorFlags(net.gameObject);
            foreach (var t in net.GetComponentsInChildren<Transform>(true))
                if (t != net.transform && GameObjectUtility.GetStaticEditorFlags(t.gameObject) != flags) GameObjectUtility.SetStaticEditorFlags(t.gameObject, flags);
        }

        // ---- 区間ごと・交差点ごとの子 ----
        // まとめ役（路面・当たり判定・区画線・沿道・沿道の当たり判定の子）の下に、部品ごとの子「<まとめ役の名前> S3」（区間 3）・「… N2」（交差点 2）。
        // 子の名前の頭はまとめ役と同じ（名前の頭で種類を見る所がそのまま使える）。
        // メッシュは部品ごとに <netId><suffix>_S3 などの名前で、種類ごとのファイル <netId><suffix>.asset の中に入れる
        // （部品ごとにファイルを作ると、新しい部品 1 つに 10ms ほどかかる。ファイルの中に足すのはほぼ 0）

        /// <summary>部品の種類: まとめ役の子の名前・保存名の後ろ・描くか・当たり判定か・影を落とすか。番号は Unit.Of と outMesh の番号。</summary>
        static readonly (string child, string suffix, bool render, bool collider, bool shadows)[] PartKinds =
        {
            (KaidoNetwork.MeshChildName, "_road", true, false, true),
            (KaidoNetwork.ColliderChildName, "_collider", false, true, false),
            (KaidoNetwork.MarkingsChildName, "_markings", true, false, false),
            (KaidoNetwork.RoadsideChildName, "_roadside", true, false, true),
            (KaidoNetwork.RoadsideColliderChildName, "_roadsidecol", false, true, false),
        };

        /// <summary>部品の子を書き出した回数（つないだ写し Combined の作り直しの印）。</summary>
        static int outputStamp;

        /// <summary>
        /// 種類 kind の部品を、まとめ役の下の子に書き出す。子が部品の覚えているメッシュ（outMesh）を持っていれば触らない（作り直した部品だけ保存・焼き直す）。
        /// 部品の無い子とそのメッシュは消す。どの部品も無ければまとめ役とファイルごと消す。子は部品の順に並べる。返すのは頂点と三角形の合計。
        /// </summary>
        static (int verts, int tris) WriteParts(Scene scene, KaidoNetwork net, int kind, List<(string name, Unit u)> parts, bool full)
        {
            var K = PartKinds[kind];
            string file = net.netId + K.suffix, path = AssetPath(scene, file);
            int verts = 0, tris = 0;
            var order = new List<Transform>();
            GameObject root = null;
            var byName = new Dictionary<string, Transform>();
            Dictionary<string, Mesh> subs = null;   // ファイルの中のメッシュ（名前 → メッシュ）。要るときだけ読む
            Dictionary<string, Mesh> Subs()
            {
                if (subs != null) return subs;
                subs = new Dictionary<string, Mesh>();
                foreach (var o in AssetDatabase.LoadAllAssetsAtPath(path)) if (o is Mesh m && !AssetDatabase.IsMainAsset(m)) subs[m.name] = m;
                return subs;
            }
            UnityEngine.Object main = null;   // ファイルの入れ物（新しいメッシュを足すときだけ読む）
            var usedSubs = new HashSet<string>();
            bool removed = full;   // 部品が減ったら、ファイルの中の使っていないメッシュを消す
            foreach (var (name, u) in parts)
            {
                var b = u.Of(kind);
                if (b.v.Count == 0) continue;
                if (root == null)
                {
                    root = EnsureChild(net.transform, K.child);
                    Setup(root, null, null, false, false, K.shadows);   // まとめ役は入れ物だけ（前の 1 枚のメッシュは外す）
                    ApplyStatic(root, net.batchingStatic);
                    foreach (Transform c0 in root.transform) if (!byName.ContainsKey(c0.name)) byName[c0.name] = c0;
                }
                string goName = K.child + " " + name;
                byName.TryGetValue(goName, out var t);
                Mesh cur = t == null ? null : K.render ? (t.TryGetComponent(out MeshFilter f) ? f.sharedMesh : null) : (t.TryGetComponent(out MeshCollider c) ? c.sharedMesh : null);
                if (t == null) { t = new GameObject(goName).transform; t.SetParent(root.transform, false); }
                var go = t.gameObject;
                if (go.layer != root.layer) go.layer = root.layer;
                var flags = GameObjectUtility.GetStaticEditorFlags(root);
                if (GameObjectUtility.GetStaticEditorFlags(go) != flags) GameObjectUtility.SetStaticEditorFlags(go, flags);
                if (cur == null || cur != u.outMesh[kind])
                {
                    string sub = file + "_" + name;
                    var mesh = PartMesh(net, kind, u, sub, out var mats);
                    Mesh old = cur != null && cur.name == sub && AssetDatabase.GetAssetPath(cur) == path ? cur : Subs().TryGetValue(sub, out var sm) ? sm : null;
                    bool changed = true;
                    Mesh saved;
                    if (old != null)
                    {
                        if (SameMesh(old, mesh)) { changed = false; UnityEngine.Object.DestroyImmediate(mesh); }
                        else { old.Clear(); EditorUtility.CopySerialized(mesh, old); old.name = sub; EditorUtility.SetDirty(old); UnityEngine.Object.DestroyImmediate(mesh); }
                        saved = old;
                    }
                    else
                    {
                        if (main == null)
                        {
                            main = AssetDatabase.LoadMainAssetAtPath(path);
                            if (main == null)
                            {
                                EnsureFolder(Path.GetDirectoryName(path).Replace('\\', '/'));
                                main = new Mesh { name = file };
                                AssetDatabase.CreateAsset(main, path);   // 入れ物（中身の無いメッシュ）
                            }
                            else if (main is Mesh mm && mm.vertexCount > 0) { mm.Clear(); EditorUtility.SetDirty(mm); }   // 部品に分ける前の 1 枚のメッシュは空にして入れ物にする
                        }
                        AssetDatabase.AddObjectToAsset(mesh, main);
                        if (subs != null) subs[sub] = mesh;
                        saved = mesh;
                    }
                    if (changed || cur != saved || !K.collider) Setup(go, saved, mats, K.render, K.collider, K.shadows);   // 当たり判定は中身が同じで付いたままなら焼き直さない
                    u.outMesh[kind] = saved;
                }
                if (u.outMesh[kind] != null) usedSubs.Add(u.outMesh[kind].name);
                verts += b.v.Count;
                foreach (var l in u.Visible(b)) tris += l.Count / 3;
                order.Add(t);
            }
            if (root == null) { DestroyChild(net.transform, K.child); DeleteIfExists(path); return (0, 0); }
            var keep = new HashSet<Transform>(order);
            for (int i = root.transform.childCount - 1; i >= 0; i--)
            {
                var c = root.transform.GetChild(i);
                if (!keep.Contains(c)) { UnityEngine.Object.DestroyImmediate(c.gameObject); removed = true; }
            }
            for (int i = 0; i < order.Count; i++) if (order[i].GetSiblingIndex() != i) order[i].SetSiblingIndex(i);
            if (removed)
            {
                foreach (var kv in Subs())
                    if (!usedSubs.Contains(kv.Key) && kv.Value != null) { AssetDatabase.RemoveObjectFromAsset(kv.Value); UnityEngine.Object.DestroyImmediate(kv.Value, true); }
            }
            return (verts, tris);
        }

        /// <summary>部品 u の種類 kind のメッシュ（まだ保存していない）と材質。材質の並びは 1 枚だった頃と同じ決まり（路面は道路網のマテリアル、区画線は白・黄・文字から）。</summary>
        static Mesh PartMesh(KaidoNetwork net, int kind, Unit u, string assetName, out Material[] mats)
        {
            var src = u.Of(kind);
            List<Material> ml = kind == 0 ? new List<Material> { net.material } : kind == 2 ? DefaultMarkMats() : kind == 3 ? new List<Material>() : null;
            var srcMats = kind == 0 ? u.roadMats : kind == 2 ? u.markMats : kind == 3 ? u.sideMats : null;
            var b = new Builder();
            b.v.Capacity = b.n.Capacity = b.uv.Capacity = src.v.Count;
            Append(b, ml, src, srcMats, u.Visible(src));
            mats = null;
            Mesh m;
            switch (kind)
            {
                case 0:
                    m = b.ToMesh(assetName, true, net.generateUV, true);   // Kaido のシェーダーは UV を使わない
                    if (net.generateTangents) m.RecalculateTangents();
                    if (net.generateLightmapUV) Unwrapping.GenerateSecondaryUVSet(m);
                    mats = ml.ToArray();
                    if (mats.Length > m.subMeshCount) System.Array.Resize(ref mats, m.subMeshCount);
                    break;
                case 2:
                    m = b.ToMesh(assetName, true, true, true);
                    if (m.subMeshCount < 2) { m.subMeshCount = 2; m.SetTriangles(new int[0], 1); }
                    mats = ml.GetRange(0, Mathf.Min(ml.Count, m.subMeshCount)).ToArray();
                    break;
                case 3:
                    // UV を使うマテリアル（側溝のグレーチング・遮音壁のパネルなど、Kaido のシェーダー以外）があれば UV を残す
                    bool sideUV = net.generateUV || ml.Exists(x => x != null && x.shader != null && !x.shader.name.StartsWith("Kaido/"));
                    m = b.ToMesh(assetName, true, sideUV, true);
                    mats = ml.GetRange(0, Mathf.Min(ml.Count, m.subMeshCount)).ToArray();
                    break;
                default:
                    m = b.ToMesh(assetName, false, true, true);
                    break;
            }
            Finalize(m);
            return m;
        }

        // ---- 部品をつないだ写し（検査・試験・道具が 1 つのメッシュとして読む所）----
        class CombinedEntry { public Transform root; public int stamp; public long sig; public Mesh mesh; public Material[] mats; public GameObject proxy; }
        static readonly Dictionary<int, CombinedEntry> combined = new Dictionary<int, CombinedEntry>();
        public const string CombinedPrefix = "__KaidoCombined ";

        /// <summary>root の部品の子（名前が root の名前＋" " で始まる直下の子）。区間（S）→交差点（N）→ほか、番号の順。</summary>
        static List<Transform> PartChildren(Transform root)
        {
            var res = new List<(int group, int index, Transform t)>();
            string pre = root.name + " ";
            for (int i = 0; i < root.childCount; i++)
            {
                var c = root.GetChild(i);
                if (!c.name.StartsWith(pre)) continue;
                string s = c.name.Substring(pre.Length);
                int g = 2, idx = i;
                if (s.Length > 1 && (s[0] == 'S' || s[0] == 'N') && int.TryParse(s.Substring(1), out int n)) { g = s[0] == 'S' ? 0 : 1; idx = n; }
                res.Add((g, idx, c));
            }
            res.Sort((a, b) => a.group != b.group ? a.group.CompareTo(b.group) : a.index.CompareTo(b.index));
            return res.ConvertAll(x => x.t);
        }

        /// <summary>root に区間・交差点ごとの部品の子があるか。</summary>
        public static bool HasParts(Transform root) => root != null && PartChildren(root).Count > 0;

        static Mesh OwnMesh(Transform t, out Material[] mats)
        {
            mats = null;
            if (t.TryGetComponent(out MeshFilter mf) && mf.sharedMesh != null) { mats = t.TryGetComponent(out MeshRenderer mr) ? mr.sharedMaterials : new Material[0]; return mf.sharedMesh; }
            return t.TryGetComponent(out MeshCollider mc) ? mc.sharedMesh : null;
        }

        /// <summary>
        /// root の部品の子を部品の順に root の座標でつないだ 1 つのメッシュ（読むだけ。保存しない。部品が変わるまで使い回す）と材質（当たり判定だけなら null）。
        /// 同じ材質のサブメッシュはまとめ、材質の並びは出た順（1 枚だった頃と同じ頂点・三角形の並びになる）。部品の子が無ければ root 自身のメッシュ。
        /// </summary>
        public static Mesh Combined(Transform root, out Material[] mats)
        {
            mats = null;
            if (root == null) return null;
            var parts = PartChildren(root);
            if (parts.Count == 0) return OwnMesh(root, out mats);
            long sig = 17;
            var src = new List<(Mesh m, Material[] mats, Matrix4x4 M)>();
            var own = OwnMesh(root, out var ownMats);
            if (own != null) src.Add((own, ownMats, Matrix4x4.identity));
            foreach (var t in parts)
            {
                var m = OwnMesh(t, out var pm);
                if (m == null) continue;
                src.Add((m, pm, root.worldToLocalMatrix * t.localToWorldMatrix));
            }
            unchecked { foreach (var s in src) sig = sig * 31 + s.m.GetInstanceID() * 7919L + s.m.vertexCount; }
            int id = root.GetInstanceID();
            if (combined.TryGetValue(id, out var e) && e.mesh != null && e.stamp == outputStamp && e.sig == sig && e.root == root) { mats = e.mats; return e.mesh; }
            if (e == null)
            {
                // 消えたまとめ役の写しを捨てる
                foreach (var k in new List<int>(combined.Keys))
                {
                    var x = combined[k];
                    if (x.root != null) continue;
                    if (x.mesh != null) UnityEngine.Object.DestroyImmediate(x.mesh);
                    if (x.proxy != null) UnityEngine.Object.DestroyImmediate(x.proxy);
                    combined.Remove(k);
                }
                e = new CombinedEntry { root = root };
                combined[id] = e;
            }
            bool render = false; foreach (var s in src) if (s.mats != null) { render = true; break; }
            var v = new List<Vector3>(); var n = new List<Vector3>(); var uv = new List<Vector2>();
            bool anyN = false, anyUV = false;
            var ml = new List<Material>(); var tri = new List<List<int>>();
            var tv = new List<Vector3>(); var tn = new List<Vector3>(); var tu = new List<Vector2>();
            var col = new List<Color32>(); var tc = new List<Color32>(); bool anyC = false;   // 境目の帯の混ぜ量（頂点色）
            foreach (var (m, pm, M) in src)
            {
                int off = v.Count, cnt = m.vertexCount;
                bool id1 = M == Matrix4x4.identity;
                m.GetVertices(tv); m.GetNormals(tn); m.GetUVs(0, tu); m.GetColors(tc);
                if (tc.Count == cnt) { anyC = true; col.AddRange(tc); } else for (int i = 0; i < cnt; i++) col.Add(new Color32(0, 0, 0, 255));
                for (int i = 0; i < cnt; i++) v.Add(id1 ? tv[i] : M.MultiplyPoint3x4(tv[i]));
                if (tn.Count == cnt) { anyN = true; for (int i = 0; i < cnt; i++) n.Add(id1 ? tn[i] : M.MultiplyVector(tn[i]).normalized); } else for (int i = 0; i < cnt; i++) n.Add(Vector3.zero);
                if (tu.Count == cnt) { anyUV = true; uv.AddRange(tu); } else for (int i = 0; i < cnt; i++) uv.Add(new Vector2(float.NaN, float.NaN));   // UV の無い部品（沿道は UV を使う材質のある部品だけが持つ）は NaN
                for (int s = 0; s < m.subMeshCount; s++)
                {
                    int ds = s;
                    if (render)
                    {
                        var mat = pm != null && s < pm.Length ? pm[s] : null;
                        ds = ml.IndexOf(mat);
                        if (ds < 0) { ml.Add(mat); ds = ml.Count - 1; }
                    }
                    while (tri.Count <= ds) tri.Add(new List<int>());
                    var t = m.GetTriangles(s);
                    var dt = tri[ds];
                    for (int i = 0; i < t.Length; i++) dt.Add(t[i] + off);
                }
            }
            if (e.mesh == null) e.mesh = new Mesh { hideFlags = HideFlags.HideAndDontSave };
            var cm = e.mesh;
            cm.Clear();
            cm.name = CombinedPrefix + root.name;
            cm.indexFormat = UnityEngine.Rendering.IndexFormat.UInt32;
            cm.SetVertices(v);
            if (anyN) cm.SetNormals(n);
            if (anyUV) cm.SetUVs(0, uv);
            if (anyC) cm.SetColors(col);
            cm.subMeshCount = Mathf.Max(1, tri.Count);
            for (int s = 0; s < tri.Count; s++) cm.SetTriangles(tri[s], s, true);
            cm.RecalculateBounds();
            e.stamp = outputStamp; e.sig = sig; e.mats = render ? ml.ToArray() : null;
            if (e.proxy != null) { e.proxy.GetComponent<MeshFilter>().sharedMesh = cm; e.proxy.GetComponent<MeshRenderer>().sharedMaterials = e.mats ?? new Material[0]; }
            mats = e.mats;
            return cm;
        }

        /// <summary>路面の部品をつないだメッシュ（道路網の座標。1 枚だった頃の generatedMesh の代わり）。</summary>
        public static Mesh RoadMesh(KaidoNetwork net) => net == null ? null : Combined(net.transform.Find(KaidoNetwork.MeshChildName), out _);
        public static Mesh Combined(Component c) => c == null ? null : Combined(c.transform, out _);
        public static Mesh Combined(GameObject g) => g == null ? null : Combined(g.transform, out _);
        public static Material[] CombinedMaterials(Component c) { if (c == null) return null; Combined(c.transform, out var m); return m ?? new Material[0]; }
        public static Material[] CombinedMaterials(GameObject g) => g == null ? null : CombinedMaterials(g.transform);

        /// <summary>
        /// root の部品をつないだメッシュを持つ MeshFilter（見えない一時の物。root と同じ位置・名前、描かない MeshRenderer に材質）。部品の子が無ければ root 自身の MeshFilter。
        /// MeshFilter で受け取る検査がそのまま使う。
        /// </summary>
        public static MeshFilter CombinedFilter(Transform root)
        {
            if (root == null) return null;
            if (PartChildren(root).Count == 0) return root.GetComponent<MeshFilter>();
            var mesh = Combined(root, out var mats);
            var e = combined[root.GetInstanceID()];
            if (e.proxy == null)
            {
                e.proxy = new GameObject(root.name) { hideFlags = HideFlags.HideAndDontSave };
                e.proxy.AddComponent<MeshFilter>();
                e.proxy.AddComponent<MeshRenderer>().enabled = false;
            }
            e.proxy.name = root.name;
            e.proxy.transform.SetPositionAndRotation(root.position, root.rotation);
            e.proxy.transform.localScale = root.lossyScale;
            var f = e.proxy.GetComponent<MeshFilter>();
            if (f.sharedMesh != mesh) f.sharedMesh = mesh;
            e.proxy.GetComponent<MeshRenderer>().sharedMaterials = mats ?? new Material[0];
            return f;
        }

        /// <summary>root の自分と部品の子のメッシュ（見た目、無ければ当たり判定）。</summary>
        public static List<Mesh> PartMeshes(Transform root)
        {
            var res = new List<Mesh>();
            if (root == null) return res;
            var own = OwnMesh(root, out _); if (own != null) res.Add(own);
            foreach (var t in PartChildren(root)) { var m = OwnMesh(t, out _); if (m != null) res.Add(m); }
            return res;
        }

        // ---- 区画分け ----

        /// <summary>
        /// 生成したメッシュを保存して、childName の子に付ける（エディタでは 1 枚のまま）。
        /// mesh は Finalize 前のもの（読めるもの）を渡す。
        /// </summary>
        static (int verts, int tris, Mesh first) Output(Scene scene, KaidoNetwork net, Mesh mesh, string baseName, string childName,
            Material[] mats, bool render, bool collider, bool shadows)
        {
            var parent = EnsureChild(net.transform, childName);
            var b = mesh.bounds;
            float size = net.chunkSize;
            bool split = false;   // エディタでは分けない（編集しやすさ優先）。区画分けはビルド時に KaidoBuildProcessor が行う
            var keep = new HashSet<string>();
            int verts = 0, tris = 0; Mesh first = null;
            if (!split)
            {
                for (int i = parent.transform.childCount - 1; i >= 0; i--) UnityEngine.Object.DestroyImmediate(parent.transform.GetChild(i).gameObject);
                Finalize(mesh);
                var saved = SaveMesh(scene, mesh, baseName);
                keep.Add(baseName);
                Setup(parent, saved, mats, render, collider, shadows);
                verts = saved.vertexCount; tris = TriCount(saved); first = saved;
            }
            else
            {
                Setup(parent, null, null, false, false, shadows);   // 親は入れ物だけ
                var names = new HashSet<string>();
                foreach (var (cell, part) in SplitMesh(mesh, size))
                {
                    string nm = $"{baseName}_c{cell.x}_{cell.y}";
                    Finalize(part);
                    var saved = SaveMesh(scene, part, nm);
                    keep.Add(nm);
                    string goName = $"{childName} {cell.x},{cell.y}";
                    names.Add(goName);
                    var go = EnsureChild(parent.transform, goName);
                    Setup(go, saved, mats, render, collider, shadows);
                    ApplyStatic(go, net.batchingStatic);
                    verts += saved.vertexCount; tris += TriCount(saved);
                    if (first == null) first = saved;
                }
                UnityEngine.Object.DestroyImmediate(mesh);
                for (int i = parent.transform.childCount - 1; i >= 0; i--)
                    if (!names.Contains(parent.transform.GetChild(i).name)) UnityEngine.Object.DestroyImmediate(parent.transform.GetChild(i).gameObject);
            }
            DeleteStale(scene, baseName, keep);
            ApplyStatic(parent, net.batchingStatic);
            return (verts, tris, first);
        }

        // 生成の間だけ: 裏で焼いている当たり判定（焼き終わりを待って付ける。付ける前に同じ設定で焼いておけば付けるときに焼き直さない）
        static List<(MeshCollider mc, Mesh mesh, System.Threading.Tasks.Task bake)> bakeLater;

        static void FlushBakes()
        {
            if (bakeLater == null) return;
            var list = bakeLater; bakeLater = null;
            foreach (var (mc, mesh, bake) in list)
            {
                try { bake.Wait(); } catch (System.Exception e) { Debug.LogException(e); }
                if (mc != null) mc.sharedMesh = mesh;
            }
        }

        static void Setup(GameObject go, Mesh mesh, Material[] mats, bool render, bool collider, bool shadows)
        {
            if (render && mesh != null)
            {
                EnsureComponent<MeshFilter>(go).sharedMesh = mesh;
                var mr = EnsureComponent<MeshRenderer>(go);
                var m = mats ?? new Material[0];
                if (m.Length > mesh.subMeshCount) System.Array.Resize(ref m, mesh.subMeshCount);
                mr.sharedMaterials = m;
                mr.shadowCastingMode = shadows ? UnityEngine.Rendering.ShadowCastingMode.On : UnityEngine.Rendering.ShadowCastingMode.Off;
            }
            else
            {
                if (go.TryGetComponent(out MeshRenderer r)) UnityEngine.Object.DestroyImmediate(r);
                if (go.TryGetComponent(out MeshFilter f)) UnityEngine.Object.DestroyImmediate(f);
            }
            if (collider && mesh != null)
            {
                var mc = EnsureComponent<MeshCollider>(go);
                if (bakeLater != null)
                {
                    int id = mesh.GetInstanceID(); var opt = mc.cookingOptions;
                    bakeLater.Add((mc, mesh, System.Threading.Tasks.Task.Run(() => Physics.BakeMesh(id, false, opt))));
                }
                else mc.sharedMesh = mesh;
            }
            else if (go.TryGetComponent(out MeshCollider c)) UnityEngine.Object.DestroyImmediate(c);
        }

        /// <summary>三角形の重心の XZ で size 四方の区画に分ける（区画は原点基準なので作り直しても同じ区画になる）。頂点の全チャンネルとサブメッシュを保つ。</summary>
        internal static List<(Vector2Int cell, Mesh mesh)> SplitMesh(Mesh src, float size)
        {
            var v = src.vertices; var n = src.normals; var tg = src.tangents; var col = src.colors;
            var uvs = new List<Vector4>[8];
            for (int c = 0; c < 8; c++) { uvs[c] = new List<Vector4>(); src.GetUVs(c, uvs[c]); }
            int subs = src.subMeshCount;
            var parts = new Dictionary<Vector2Int, (Dictionary<int, int> map, List<int> order, List<int>[] tri)>();
            for (int s = 0; s < subs; s++)
            {
                var t = src.GetTriangles(s);
                for (int i = 0; i + 2 < t.Length; i += 3)
                {
                    Vector3 c = (v[t[i]] + v[t[i + 1]] + v[t[i + 2]]) / 3f;
                    var cell = new Vector2Int(Mathf.FloorToInt(c.x / size), Mathf.FloorToInt(c.z / size));
                    if (!parts.TryGetValue(cell, out var p))
                    {
                        p = (new Dictionary<int, int>(), new List<int>(), new List<int>[subs]);
                        for (int k = 0; k < subs; k++) p.tri[k] = new List<int>();
                        parts[cell] = p;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        int o = t[i + k];
                        if (!p.map.TryGetValue(o, out int ni)) { ni = p.order.Count; p.map[o] = ni; p.order.Add(o); }
                        p.tri[s].Add(ni);
                    }
                }
            }
            var res = new List<(Vector2Int, Mesh)>();
            foreach (var kv in parts)
            {
                var order = kv.Value.order;
                var m = new Mesh { name = src.name, indexFormat = order.Count > 65000 ? UnityEngine.Rendering.IndexFormat.UInt32 : UnityEngine.Rendering.IndexFormat.UInt16 };
                var pv = new List<Vector3>(order.Count); foreach (int o in order) pv.Add(v[o]); m.SetVertices(pv);
                if (n.Length == v.Length) { var pn = new List<Vector3>(order.Count); foreach (int o in order) pn.Add(n[o]); m.SetNormals(pn); }
                if (tg.Length == v.Length) { var pt = new List<Vector4>(order.Count); foreach (int o in order) pt.Add(tg[o]); m.SetTangents(pt); }
                if (col.Length == v.Length) { var pc = new List<Color>(order.Count); foreach (int o in order) pc.Add(col[o]); m.SetColors(pc); }
                for (int c = 0; c < 8; c++)
                {
                    if (uvs[c].Count != v.Length) continue;
                    var pu = new List<Vector4>(order.Count); foreach (int o in order) pu.Add(uvs[c][o]); m.SetUVs(c, pu);
                }
                m.subMeshCount = subs;
                for (int s = 0; s < subs; s++) m.SetTriangles(kv.Value.tri[s], s);
                m.RecalculateBounds();
                res.Add((kv.Key, m));
            }
            return res;
        }

        /// <summary>baseName と baseName_c… のメッシュのうち keep に無いものを消す（区画の数が変わったときの残り）。</summary>
        static void DeleteStale(Scene scene, string baseName, HashSet<string> keep)
        {
            string dir = GeneratedRoot + "/" + SceneFolderName(scene);
            if (!AssetDatabase.IsValidFolder(dir)) return;
            foreach (var guid in AssetDatabase.FindAssets("t:Mesh", new[] { dir }))
            {
                string path = AssetDatabase.GUIDToAssetPath(guid);
                string file = Path.GetFileNameWithoutExtension(path);
                if (file != baseName && !file.StartsWith(baseName + "_c")) continue;
                if (keep.Contains(file)) continue;
                AssetDatabase.DeleteAsset(path);
            }
        }

        /// <summary>頂点の並びの最適化（MeshUtility.Optimize）はしない。ビルド時に KaidoBuildProcessor が写しを最適化してから区画に分ける（エディタの作り直しを速く）。</summary>
        public static void Finalize(Mesh mesh)
        {
            mesh.RecalculateBounds();
            mesh.UploadMeshData(false);   // 読めるまま（ビルド時の区画分けで中身を読む。ビルドに入るメッシュは区画分けの後で読めなくする）
        }

        public static string SceneFolderName(Scene scene) => string.IsNullOrEmpty(scene.name) ? "Untitled" : scene.name;
        public static string AssetPath(Scene scene, string fileName) => GeneratedRoot + "/" + SceneFolderName(scene) + "/" + fileName + ".asset";

        /// <summary>区間の端の交差点の手前で、標示（停止線・止まれ・◇・横断者注意）が使う長さ。ほかの路面の文字・数字はここに置かない。</summary>
        static float EndReserve(KaidoMarkings.EndMarks e, KaidoNetwork.IntersectionSettings x)
        {
            float r = 2f;
            if (e.stopLine) r = Mathf.Max(r, x.stopLineGap + x.stopLineWidth + 2f);
            if (e.stopText) r = Mathf.Max(r, x.stopLineGap + x.stopTextGap + x.stopTextLength + 2f);
            if (e.crosswalk && e.warningText && !e.stopLine) r = Mathf.Max(r, x.warningTextGap + x.warningTextLength + 2f);
            if (e.crosswalk && e.diamond) r = Mathf.Max(r, Mathf.Max(x.diamondDistance1, x.diamondDistance2) + x.diamondLength + 2f);
            return r;
        }

        /// <summary>
        /// 区間の幅・車線の移り変わりをストリップの点に書き込む（frac: 始まりの並び 0 → 終わりの並び 1、taper: 片側の幅の増え）。
        /// 幅か車線数が変わる区間は、区間全体ではなく、すり付けの長さ Lt（速度から自動）の間だけ smoothstep で移る。
        /// Lt = max(速度の最小長, 速度 × 幅の差 / 6)。置き場所は laneChangeAt（終わり寄せ・始め寄せ・真ん中・距離・区間全体の直線）。
        /// lo / hi = すり付けを置いてよい範囲の端（交差点の印の予約の先 / 手前、ストリップ距離。負なら切り詰めの位置）。
        /// addChanges が true のとき、すり付けの始まりと終わりを路面の塗りの吸い付き先に積む（生成のときだけ）。
        /// 幅も車線数も変わらない区間は何もしない（点も頂点も変わらない）。
        /// </summary>
        internal static void ApplyWidth(KaidoNetwork net, int spline, List<Sample> strip, float len, float startTrim = 0f, float endTrim = 0f, float lo = -1f, float hi = -1f, bool addChanges = false)
        {
            if (strip == null) return;
            float w0 = net.SegmentWidth(spline), w1 = net.SegmentEndWidth(spline);
            float span = len - startTrim - endTrim;
            if (span < 1e-3f) return;
            bool taper = Mathf.Abs(w1 - w0) >= 1e-4f;
            var seg = net.Segment(spline);
            var mode = seg != null ? seg.laneChangeAt : KaidoNetwork.LaneChangeAt.Linear;
            float t0 = 0f, lt = 0f;
            bool ramp = mode != KaidoNetwork.LaneChangeAt.Linear && HasLaneChange(net, spline, w0, w1);
            if (ramp)
            {
                float dW = taper ? Mathf.Abs(w1 - w0) : (net.SegmentMarkings(spline).laneWidth > 0.5f ? net.SegmentMarkings(spline).laneWidth : 3f);
                int kmh = KaidoSpeed.Resolve(net, spline);
                lt = Mathf.Min(Mathf.Max(KaidoMarkings.TaperMin(kmh), kmh * dW / 6f), span * 0.8f);
                float a = Mathf.Max(startTrim, lo < 0f ? startTrim : lo), b = Mathf.Min(len - endTrim, hi < 0f ? len - endTrim : hi);
                // 交差点の手前の右折・左折車線で広がる所（KaidoTurnLanes が先に extra を入れている）とは重ねない: その手前・その先ですり付ける
                float mid = (startTrim + len - endTrim) * 0.5f;
                foreach (var s in strip)
                {
                    if (s.extra <= 0.01f) continue;
                    if (s.distance > mid) b = Mathf.Min(b, s.distance); else a = Mathf.Max(a, s.distance);
                }
                switch (mode)
                {
                    case KaidoNetwork.LaneChangeAt.Start: t0 = a; break;
                    case KaidoNetwork.LaneChangeAt.Middle: t0 = startTrim + (span - lt) * 0.5f; break;
                    case KaidoNetwork.LaneChangeAt.Manual: t0 = seg.laneChangeDistance; break;
                    default:   // End: 増える車線は、すり付けのあと車線が生まれる長さ（区画線の導流帯）も要るので、その分も手前で
                    {
                        var mk = net.SegmentMarkings(spline);
                        int ow = KaidoMarkings.OneWayDir(net.SegmentOneWay(spline));
                        KaidoMarkings.Counts(mk, ow, out int f0, out int b0);
                        KaidoMarkings.EndCounts(mk, ow, w0, w1, out int f1, out int b1);
                        bool added = f1 > f0 || b1 > b0;   // 幅だけが変わる区間は、車線が生まれる長さは要らない
                        float laneW = mk.laneWidth > 0.5f ? mk.laneWidth : 3f;
                        t0 = b - lt - (added ? Mathf.Max(KaidoMarkings.TaperMin(kmh), kmh * laneW / 6f) : 0f);
                        break;
                    }
                }
                t0 = Mathf.Clamp(t0, startTrim, len - endTrim - lt);
                if (lt < 0.5f) ramp = false;
            }
            if (ramp)
            {
                InsertRampPoints(strip, t0, lt);
                if (addChanges) { KaidoMarkings.AddChangePoint(spline, t0); KaidoMarkings.AddChangePoint(spline, t0 + lt); }
            }
            for (int k = 0; k < strip.Count; k++)
            {
                var s = strip[k];
                float f;
                if (ramp) { float u = Mathf.Clamp01((s.distance - t0) / lt); f = u * u * (3f - 2f * u); }
                else f = Mathf.Clamp01((s.distance - startTrim) / span);
                s.frac = f;   // 車線の並びの移り具合（幅が同じでも車線数が変わる区間で使う）
                if (taper) { s.half = w0 * 0.5f; s.taper = (w1 - w0) * 0.5f * f; }
                strip[k] = s;
            }
        }

        /// <summary>幅か車線数が始まりと終わりで違う区間か（すり付けが要る区間）。</summary>
        internal static bool HasLaneChange(KaidoNetwork net, int spline, float w0, float w1)
        {
            if (Mathf.Abs(w1 - w0) >= 1e-4f) return true;
            var m = net.SegmentMarkings(spline);
            int ow = KaidoMarkings.OneWayDir(net.SegmentOneWay(spline));
            KaidoMarkings.Counts(m, ow, out int f0, out int b0);
            KaidoMarkings.EndCounts(m, ow, w0, w1, out int f1, out int b1);
            return f0 != f1 || b0 != b1;
        }

        /// <summary>すり付けの曲線がなめらかに出るよう、t0 と t0+lt、その間の 2m 以下の間隔に点を足す（前後から補間。SubStrip の端と同じ方法）。</summary>
        static void InsertRampPoints(List<Sample> strip, float t0, float lt)
        {
            int n = Mathf.Max(1, Mathf.CeilToInt(lt / 2f));
            var res = new List<Sample>(strip.Count + n + 1);
            int j = 0;
            foreach (var s in strip)
            {
                while (j <= n && t0 + lt * j / n < s.distance - 0.05f) { res.Add(SampleAtDistance(strip, t0 + lt * j / n)); j++; }
                while (j <= n && Mathf.Abs(t0 + lt * j / n - s.distance) <= 0.05f) j++;   // 既にある点と同じ所は足さない
                res.Add(s);
            }
            while (j <= n) { res.Add(SampleAtDistance(strip, t0 + lt * j / n)); j++; }
            strip.Clear(); strip.AddRange(res);
        }

        static Sample SampleAtDistance(List<Sample> strip, float d)
        {
            int keep = KaidoMeshBuilder.ShiftSide; KaidoMeshBuilder.ShiftSide = 0;
            KaidoMeshBuilder.Interpolate(strip, d, out var p, out var f, out var r, out var u);
            KaidoMeshBuilder.ShiftSide = keep;
            KaidoMeshBuilder.WidenAt(strip, d, out float ex, out float sh, out int side);
            KaidoMeshBuilder.TaperAt(strip, d, out float tp, out float hf, out float fr);
            KaidoMeshBuilder.BayAt(strip, d, out float bl, out float br);
            return new Sample { pos = p, forward = f, right = r, up = u, distance = d, extra = ex, inShift = sh, inSide = side, taper = tp, half = hf, frac = fr, bayL = bl, bayR = br };
        }

        internal static void EnsureFolder(string path)
        {
            if (AssetDatabase.IsValidFolder(path)) return;
            string parent = Path.GetDirectoryName(path).Replace('\\', '/');
            EnsureFolder(parent);
            AssetDatabase.CreateFolder(parent, Path.GetFileName(path));
        }

        /// <summary>同じパスに既存アセットがあれば中身を上書きし、参照を保つ。</summary>
        public static Mesh SaveMesh(Scene scene, Mesh mesh, string fileName) => SaveMesh(scene, mesh, fileName, out _);

        /// <summary>SaveMesh。中身が前の保存と同じなら書き換えない（changed = false。保存するファイルを増やさない）。</summary>
        public static Mesh SaveMesh(Scene scene, Mesh mesh, string fileName, out bool changed)
        {
            changed = true;
            string path = AssetPath(scene, fileName);
            EnsureFolder(Path.GetDirectoryName(path).Replace('\\', '/'));
            var existing = AssetDatabase.LoadAssetAtPath<Mesh>(path);
            if (existing != null)
            {
                if (SameMesh(existing, mesh)) { changed = false; UnityEngine.Object.DestroyImmediate(mesh); return existing; }
                existing.Clear();
                EditorUtility.CopySerialized(mesh, existing);
                existing.name = fileName;
                EditorUtility.SetDirty(existing);
                UnityEngine.Object.DestroyImmediate(mesh);
                return existing;
            }
            AssetDatabase.CreateAsset(mesh, path);
            return mesh;
        }

        static readonly List<Vector3> cmpA = new List<Vector3>(), cmpB = new List<Vector3>();
        static readonly List<Vector4> cmpA4 = new List<Vector4>(), cmpB4 = new List<Vector4>();
        static readonly List<int> cmpIa = new List<int>(), cmpIb = new List<int>();

        /// <summary>2 つのメッシュの中身（頂点・法線・接線・色・UV・三角形）が同じか。</summary>
        static bool SameMesh(Mesh a, Mesh b)
        {
            if (!a.isReadable || !b.isReadable || a.vertexCount != b.vertexCount || a.subMeshCount != b.subMeshCount || a.indexFormat != b.indexFormat) return false;
            for (int s = 0; s < a.subMeshCount; s++) if (a.GetIndexCount(s) != b.GetIndexCount(s)) return false;
            bool Same3(List<Vector3> x, List<Vector3> y) { if (x.Count != y.Count) return false; for (int i = 0; i < x.Count; i++) if (x[i] != y[i]) return false; return true; }
            bool Same4(List<Vector4> x, List<Vector4> y) { if (x.Count != y.Count) return false; for (int i = 0; i < x.Count; i++) if (x[i] != y[i]) return false; return true; }
            a.GetVertices(cmpA); b.GetVertices(cmpB); if (!Same3(cmpA, cmpB)) return false;
            a.GetNormals(cmpA); b.GetNormals(cmpB); if (!Same3(cmpA, cmpB)) return false;
            a.GetTangents(cmpA4); b.GetTangents(cmpB4); if (!Same4(cmpA4, cmpB4)) return false;
            if (a.colors32.Length != b.colors32.Length) return false;
            for (int c = 0; c < 8; c++) { a.GetUVs(c, cmpA4); b.GetUVs(c, cmpB4); if (!Same4(cmpA4, cmpB4)) return false; }
            for (int s = 0; s < a.subMeshCount; s++)
            {
                if (a.GetTopology(s) != b.GetTopology(s)) return false;
                a.GetIndices(cmpIa, s); b.GetIndices(cmpIb, s);
                for (int i = 0; i < cmpIa.Count; i++) if (cmpIa[i] != cmpIb[i]) return false;
            }
            return true;
        }

        public static void DeleteIfExists(string path)
        {
            if (AssetDatabase.LoadMainAssetAtPath(path) != null) AssetDatabase.DeleteAsset(path);
        }

        /// <summary>シーン用フォルダの中で、どのネットワークも使っていない .asset を消す。</summary>
        public static int CleanOrphans(Scene scene)
        {
            string dir = GeneratedRoot + "/" + SceneFolderName(scene);
            if (!AssetDatabase.IsValidFolder(dir)) return 0;
            var used = new HashSet<string> { KaidoTerrainTool.BackupName };
            var keepPrefix = new List<string>();
            foreach (var net in FindNetworks(scene))
            {
                if (string.IsNullOrEmpty(net.netId)) continue;
                keepPrefix.Add(net.netId + "_mirror_"); keepPrefix.Add(net.netId + "_lightpools");
                used.Add(net.netId + "_signals");
                foreach (var k in PartKinds) used.Add(net.netId + k.suffix);   // 区間・交差点ごとのメッシュを入れたファイル（中の使っていないメッシュは WriteParts が消す）
            }
            var gone = new List<string>();
            foreach (var guid in AssetDatabase.FindAssets("t:Mesh t:KaidoTerrainBackup", new[] { dir }))
            {
                string path = AssetDatabase.GUIDToAssetPath(guid);
                if (Path.GetDirectoryName(path).Replace('\\', '/') != dir) continue;
                string file = Path.GetFileNameWithoutExtension(path);
                if (used.Contains(file)) continue;
                if (keepPrefix.Exists(p => file.StartsWith(p))) continue;   // 鏡・光の輪（道路網の子の LOD・ライト用、区画分けしない）
                var cm = ChunkName.Match(file);
                if (cm.Success && used.Contains(cm.Groups[1].Value)) continue;   // 区画に分けたメッシュ（u_c<x>_<z>）
                gone.Add(path);
            }
            if (gone.Count > 0) AssetDatabase.DeleteAssets(gone.ToArray(), new List<string>());   // まとめて消す（1 つずつだと 1 つ数 ms）
            return gone.Count;
        }

        static readonly System.Text.RegularExpressions.Regex ChunkName = new System.Text.RegularExpressions.Regex(@"^(.*)_c-?\d+_-?\d+$");

        public static List<KaidoNetwork> FindNetworks(Scene scene)
        {
            var list = new List<KaidoNetwork>();
            foreach (var n in UnityEngine.Object.FindObjectsOfType<KaidoNetwork>(true))
                if (n.gameObject.scene == scene) list.Add(n);
            return list;
        }
    }
}
