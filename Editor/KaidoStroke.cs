using System.Collections.Generic;
using Unity.Mathematics;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>
    /// ブラシ。シーンビューで地面をドラッグして道路を描く。
    /// 既存の道路の途中から描き始める／途中で描き終えると、そこで道路を分割して交差点を作る。
    /// 既存の交差点や道路の端の近くなら、そこに接続する。
    /// </summary>
    [InitializeOnLoad]
    public static class KaidoStroke
    {
        public static KaidoNetwork Active { get; private set; }
        // Draw = 手で描く、Line = 直線（Draw で Shift）、Over = 立体交差（Draw で Ctrl。横切る道を橋で越える）。MoveKnot / RemoveKnot の間だけ点を出す
        public enum Mode { Draw, Crosswalk, Line, Side, AddKnot, Split, Erase, Over, MoveKnot, RemoveKnot, Paint, Signal }

        // 沿道をなぞるモードで次に描く線の設定（Inspector から入れる）
        public static KaidoNetwork.RoadsideType SideType = KaidoNetwork.RoadsideType.Guardrail;
        public static float SideOffset = 0f, SideSize = 0f;
        public static Material SideMaterial;   // 歩道面のマテリアル（歩道だけ）
        public static Vector3 SideDims = Vector3.zero;   // 街路樹・バス停の寸法（0 なら既定）
        public static int SideGutter = 0;      // 側溝の種類（0 蓋 / 1 グレーチングだけ / 2 蓋なし）
        public static int SideCables = 0;      // ガードケーブルのケーブルの本数（0 / 1 / 2 = 3 / 4 / 5 本）
        public static int SideChevron = 0;     // 線形誘導標の色（0 黒地に黄緑 / 1 黄緑地に赤 / 2 黄色地に黒）
        public static int SideMirror = 0;      // カーブミラーの鏡の数（0 1 面 / 1 2 面）
        public static int SideLight = 0;       // 道路照明の光らせ方（0 光らせない / 1 焼き込み / 2 光の輪）
        public static int SideRailExtras = 1;  // ガードレールに付ける物（1 反射材）。実際のガードレールにはほぼ反射材があるので既定は反射材
        public static GameObject SidePrefab;   // プレハブの種類で並べる物
        // 描く・直線の道具: 地面からの高さ（m）と「上を通す」（横切った道と交差点を作らず、橋で越える）。Ctrl を押しながら描いても上を通す。
        // 高さが 4.5m 以上なら、横切った道は自動で上を通す（その高さで同じ高さの交差点にはしない）
        public static float BrushHeight = 0f;
        public static bool BrushOver = false;
        public static bool BrushViaduct = false;   // 高架: 描いた道を、地面につなぐ坂の所を除いて全部橋にする（欄干・桁・橋脚、テレイン合わせの対象外）
        static bool strokeOver;
        public const float OverHeight = 4.5f;

        public static bool EraseWhole;         // 道の消しゴム: クリックした区間を丸ごと消す（OFF ならなぞった範囲だけ）
        public static bool SideErase;          // 消しゴム: なぞった範囲から外す
        public static bool SideEraseAll;       //   種類を問わず全部外す（OFF なら上の種類だけ）
        // 路面をなぞるモードの設定（EditorPrefs に保存）
        public static KaidoNetwork.PaintTarget PaintTarget { get => (KaidoNetwork.PaintTarget)Mathf.Clamp(EditorPrefs.GetInt("Kaido.ui.paint.target", 0), 0, (int)KaidoNetwork.PaintTarget.NoTerrain); set => EditorPrefs.SetInt("Kaido.ui.paint.target", (int)value); }
        public static int PaintKind { get => EditorPrefs.GetInt("Kaido.ui.paint.kind", 3); set => EditorPrefs.SetInt("Kaido.ui.paint.kind", value); }
        public static float PaintSpacing { get => Mathf.Max(1f, EditorPrefs.GetFloat("Kaido.ui.paint.spacing", 3f)); set => EditorPrefs.SetFloat("Kaido.ui.paint.spacing", Mathf.Max(1f, value)); }
        public static bool PaintErase { get => EditorPrefs.GetBool("Kaido.ui.paint.erase", false); set => EditorPrefs.SetBool("Kaido.ui.paint.erase", value); }
        const float PaintSnapDist = 2.0f;           // 路面の範囲の端が変わり目に吸い付く距離 (m)
        static int sideLayer;                  // なぞり始めた所の層と、その基準（道路の縁からの距離）
        static float sideBase;

        // 沿道をなぞっている間の状態
        static int sideSpline = -1;
        // 交差点をまたいでなぞったとき、通り過ぎた区間の分（区間・左右・範囲）
        static readonly List<(int s, bool left, float a, float b)> sideDone = new List<(int, bool, float, float)>();
        static bool sideLeft;
        static float sideA, sideB;   // 区間の長さに対する割合
        static readonly List<Vector3> sideTrace = new List<Vector3>();   // なぞった点（ワールド）。消しゴムで、なぞった線の下の物を選ぶ
        public static Mode CurrentMode { get; private set; } = Mode.Draw;
        /// <summary>ストローク中（点が 1 つしか無い線がある）。この間は監視による自動再生成を止める。</summary>
        public static bool InProgress => current >= 0;

        // ストローク中の状態
        static int current = -1;      // 描いているスプライン
        static bool prepend;          // 既存スプラインの始点側へ伸ばしている
        static KaidoNetwork.Node startNode;
        static bool dragging;
        static bool extending;        // 既存の道の端から延ばしている（ブラシの沿道は付けない）
        static float extendFrom;      // 延ばす前の長さ（沿道の線・路面の塗り・橋の範囲を元の所に残す）
        static List<Vector3> strokeOld;  // 延ばし始め: 元の道の点（描き終わりに道をテレインに沿わせるとき、動かさない）
        /// <summary>延ばす前の端の点（ローカル。延ばしていなければ null）。橋の端から延ばしたら、延ばした所も地面に付くまで橋にする。</summary>
        static Vector3? strokeOldEnd;
        static List<Vector3> retrace;  // 延ばし始め: 元の道の中心線（1m おき、延ばす端が先頭）。元の道を離れるまで、その上を通る点は足さない
        static int strokeGroup = -1;  // 1 本のストロークを 1 つの Undo にまとめる
        static readonly List<Vector3> raw = new List<Vector3>();
        static bool strokeStraight;   // この 1 本は直線（直線の道具、または Shift を押して描き始めた）
        static bool boxing; static Vector2 boxA, boxB;   // 点を動かす: Shift を押して点の無い所から引いている囲み（シーンビューの GUI 座標）
        static Vector3 lineEnd;       // 直線: 今の終わりの位置（ワールド）

        static KaidoStroke()
        {
            SceneView.duringSceneGui += OnSceneGUI;
            Selection.selectionChanged += () => { if (Active != null && !Selection.Contains(Active.gameObject)) Stop(); };
            Undo.undoRedoPerformed += RefreshSplineCaches;
        }

        static readonly System.Reflection.FieldInfo readOnlySplines = typeof(SplineContainer).GetField("m_ReadOnlySplines", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);

        /// <summary>
        /// Undo/Redo の後、SplineContainer.Splines（読み取り用の包み）を作り直させる。Splines 2.5 は Undo で配列が入れ替わっても
        /// 古い配列の包みを返し続けるので、Ctrl+Z で戻したはずのスプラインが見え続け、次に描くと 2 本重なっていた。
        /// </summary>
        public static void RefreshSplineCaches()
        {
            if (readOnlySplines != null)
                foreach (var c in Object.FindObjectsOfType<SplineContainer>(true)) readOnlySplines.SetValue(c, null);
            // Undo は同じ Spline に点を上書きするだけで、長さの覚え（キャッシュ）は戻す前の形のまま残るので捨てる
            foreach (var c in Object.FindObjectsOfType<SplineContainer>(true)) foreach (var sp in c.Splines) KaidoSoftness.Invalidate(sp);
            // 描いている途中で戻したときは、描いている線の番号が無効になるので捨てる
            if (current >= 0) { current = -1; dragging = false; startNode = null; strokeGroup = -1; }
        }

        /// <summary>点（ノット）を出す道具か（点を動かす・点を消す）。ほかの道具では点を出さず、点の上からでも描き始められる。</summary>
        public static bool ShowsKnots(KaidoNetwork net) => Active == net && net != null && (CurrentMode == Mode.MoveKnot || CurrentMode == Mode.RemoveKnot);

        /// <summary>
        /// この道具の間はシーンビューのラベルがクリックを取らない（表示はする）。点の道具（点・矢印がラベルに重なる）と、
        /// 線を描く道具（道の真ん中から脇道を描き始める）。
        /// </summary>
        public static bool ToolOwnsLabelClicks(KaidoNetwork net)
        {
            if (Active != net || net == null) return false;
            switch (CurrentMode)
            {
                case Mode.MoveKnot: case Mode.RemoveKnot:
                case Mode.Draw: case Mode.Line: case Mode.Over: case Mode.Signal:
                    return true;
                default: return false;
            }
        }

        public static void Start(KaidoNetwork net, Mode mode = Mode.Draw)
        {
            KaidoGenerator.EnsureHierarchy(net);
            KaidoKnotHandles.Clear();
            Active = net;
            CurrentMode = mode;
            EraseWhole = false;   // 区間ごと消すは Inspector が Start のあとに入れる
            Selection.activeGameObject = net.gameObject;
            SceneView.RepaintAll();
        }

        public static void Stop()
        {
            if (Active != null && current >= 0) EndStroke(Active, Active.transform.TransformPoint(EndKnot(Active, current, !prepend)));
            KaidoKnotHandles.Clear();
            Active = null; dragging = false; current = -1; CurrentMode = Mode.Draw;
            SceneView.RepaintAll();
        }

        // ---- 検索 ----

        public static KaidoNetwork.Node NearestNode(KaidoNetwork net, Vector3 local, float radius)
        {
            KaidoNetwork.Node best = null; float bd = radius;
            foreach (var n in net.nodes)
            {
                float d = Vector2.Distance(new Vector2(n.position.x, n.position.z), new Vector2(local.x, local.z));
                if (d < bd) { bd = d; best = n; }
            }
            return best;
        }

        /// <summary>
        /// 端をつなぐ吸着の範囲: 相手の区間の縁から、その歩道など沿道の外側＋1m まで（描いている道の半幅＋1m より狭くはしない）。
        /// 相手の歩道の上で描き終えた・描き始めた端も、その道につなぐ（少し手前で止めた T 字が浮かないように）。
        /// </summary>
        public static float SnapDist(KaidoNetwork net, int s, float half) => s < 0 ? half + 1f : Mathf.Max(half + 1f, net.AutoMinRadius(s));

        /// <summary>吸着する交差点: 枝の区間の吸着の範囲のうち最大の内にあるもののうち、いちばん近いもの。</summary>
        public static KaidoNetwork.Node SnapNode(KaidoNetwork net, Vector3 local, float half)
        {
            KaidoNetwork.Node best = null; float bd = float.MaxValue;
            foreach (var n in net.nodes)
            {
                float r = half + 1f;
                foreach (var a in n.arms) r = Mathf.Max(r, SnapDist(net, a.spline, half));
                float d = Vector2.Distance(new Vector2(n.position.x, n.position.z), new Vector2(local.x, local.z));
                if (d < r && d < bd) { bd = d; best = n; }
            }
            return best;
        }

        /// <summary>最も近いスプラインと、その上の位置 t（0..1）。XZ 距離。</summary>
        /// <summary>延ばす区間の中心線（1m おき）。延ばす端（fromStart なら始点）が先頭。</summary>
        static List<Vector3> Centerline(Spline sp, bool fromStart)
        {
            var pts = new List<Vector3>();
            float len = sp.Count >= 2 ? sp.GetLength() : 0f; int n = Mathf.Max(1, Mathf.CeilToInt(len));
            for (int k = 0; k <= n; k++) { float d = fromStart ? len * k / n : len * (n - k) / n; pts.Add(sp.Count >= 2 ? (Vector3)sp.EvaluatePosition(sp.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Normalized)) : (Vector3)sp[0].Position); }
            return pts;
        }

        /// <summary>
        /// 点 local が元の道の上か: 中心線から半幅 half 以内で、いちばん近い所が延ばす端そのもの（端の先・横）でなく道の途中。
        /// 端から先へ・横へ延ばす点は道の上でない。元の道を引き返す点は道の上（延ばすと同じ所に 2 本重なる）。
        /// </summary>
        static bool OnRetrace(Vector3 local, float half)
        {
            float best = float.MaxValue, along = 0f, acc = 0f;
            for (int i = 0; i + 1 < retrace.Count; i++)
            {
                Vector2 a = new Vector2(retrace[i].x, retrace[i].z), b = new Vector2(retrace[i + 1].x, retrace[i + 1].z), p = new Vector2(local.x, local.z);
                float l = (b - a).magnitude; if (l < 1e-4f) continue;
                float u = Mathf.Clamp01(Vector2.Dot(p - a, b - a) / (l * l));
                float d = (a + (b - a) * u - p).magnitude;
                if (d < best) { best = d; along = acc + u * l; }
                acc += l;
            }
            return best < half && along > 1e-3f;
        }

        /// <summary>
        /// 描き終わりの点 local が、描いている線 sp 自身の途中（描き終わりの端から十分離れた所）に重なっているか。重なっていれば、その位置の t。
        /// </summary>
        static bool SelfLoopPoint(Spline sp, Vector3 local, bool endSide, float half, float spacing, out float t)
        {
            t = 0f;
            float len = sp.GetLength();
            float skip = Mathf.Max(spacing * 2f, half * 4f + 2f);   // 描き終わりの近く（今描いている所）は相手にしない
            float best = half + 1f; bool found = false;
            for (float d = 0f; d <= len; d += 0.5f)
            {
                float fromEnd = endSide ? len - d : d;
                if (fromEnd < skip) continue;
                float tt = sp.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Normalized);
                Vector3 q = (Vector3)sp.EvaluatePosition(tt);
                float dd = Vector2.Distance(new Vector2(q.x, q.z), new Vector2(local.x, local.z));
                if (dd < best) { best = dd; t = tt; found = true; }
            }
            // 始点・終点そのものに戻ったときは、途中ではない（閉じた輪）ので扱わない
            if (found && (t < 0.01f || t > 0.99f)) found = false;
            return found;
        }

        /// <summary>
        /// 描いた線（点を描いた順に並べ、最後に描き終わりの点 local）を始点に戻して閉じたとき、継ぎ目で折れる角が、ほかの点での曲がりと
        /// 同じくらいか（72° 以内、または途中の点の曲がりの平均の 1.5 倍以内で、曲がる向きが同じ）。点の間隔が粗い小さい輪でも、
        /// 1 周を同じように曲がって戻ってきた線は輪、端が並んだだけのヘアピン（継ぎ目で 180° 折り返す）は輪にしない。
        /// </summary>
        static bool RingSeamOk(Spline sp, bool endSide, Vector3 local)
        {
            var pts = new List<Vector2>();
            for (int i = 0; i < sp.Count; i++) { var q = (Vector3)sp[endSide ? i : sp.Count - 1 - i].Position; pts.Add(new Vector2(q.x, q.z)); }
            var l2 = new Vector2(local.x, local.z);
            if ((l2 - pts[pts.Count - 1]).magnitude > 0.5f) pts.Add(l2);
            var dirs = new List<Vector2>();
            for (int i = 1; i < pts.Count; i++) { var d = pts[i] - pts[i - 1]; if (d.magnitude > 0.5f) dirs.Add(d); }
            if (dirs.Count < 3) return false;
            float sum = 0f;
            for (int i = 1; i < dirs.Count; i++) sum += Vector2.SignedAngle(dirs[i - 1], dirs[i]);
            float mean = Mathf.Abs(sum) / (dirs.Count - 1);
            float seam = Vector2.SignedAngle(dirs[dirs.Count - 1], dirs[0]);
            if (Mathf.Abs(seam) <= 72f) return true;
            return Mathf.Sign(seam) == Mathf.Sign(sum) && Mathf.Abs(seam) <= mean * 1.5f;
        }

        public static int NearestSpline(KaidoNetwork net, Vector3 local, out float t, out float dist, int exclude = -1)
        {
            int best = -1; t = 0f; dist = float.MaxValue;
            var splines = net.splineContainer.Splines;
            for (int i = 0; i < splines.Count; i++)
            {
                if (i == exclude || splines[i].Count < 2) continue;
                if (dist < float.MaxValue)
                {
                    // 曲線の範囲（点と制御点の箱）が今の最短より遠い区間は、その中の点も遠い
                    var b = KaidoGenerator.CurveBoxMemo(splines[i]);
                    float dx = Mathf.Max(Mathf.Max(b.min.x - local.x, local.x - b.max.x), 0f), dz = Mathf.Max(Mathf.Max(b.min.z - local.z, local.z - b.max.z), 0f);
                    if (dx * dx + dz * dz >= (dist + 0.01f) * (dist + 0.01f)) continue;
                }
                SplineUtility.GetNearestPoint(splines[i], (float3)local, out float3 nearest, out float tt, 6, 3);
                float d = Vector2.Distance(new Vector2(nearest.x, nearest.z), new Vector2(local.x, local.z));
                if (d < dist) { dist = d; best = i; t = Mathf.Clamp01(tt); } // t は 0..1 の外も返ることがある
            }
            return best;
        }

        /// <summary>
        /// 水平の距離。点の間隔は水平で測る（最大勾配で点の高さを抑えた所では、高さの差まで数えると点が詰まって道が崩れる）。
        /// </summary>
        public static float Flat(Vector3 a, Vector3 b) => Vector2.Distance(new Vector2(a.x, a.z), new Vector2(b.x, b.z));

        static bool HasArm(KaidoNetwork net, int spline, bool end) => KaidoNodes.FindArm(net, spline, end, out _) != null;

        // ---- 編集 ----

        static void Record(KaidoNetwork net, string label)
        {
            if (InProgress) return;   // 描いている間は、描き始めの記録（道路網と点の全体）が描き終わりまでの変更をまとめて戻す
            Undo.RecordObject(net, label);
            Undo.RecordObject(net.splineContainer, label);
        }

        static void Dirty(KaidoNetwork net)
        {
            EditorUtility.SetDirty(net);
            EditorUtility.SetDirty(net.splineContainer);
        }

        static int AddSpline(KaidoNetwork net, Vector3 first)
        {
            // SplineContainer は作成時に空のスプラインを 1 本持つので、空があればそれを使う
            var splines = net.splineContainer.Splines;
            for (int i = 0; i < splines.Count; i++)
                if (splines[i].Count == 0)
                {
                    splines[i].Add(new BezierKnot((float3)first), TangentMode.AutoSmooth);
                    KaidoNodes.SyncSegments(net);
                    net.segments[i] = KaidoNodes.BrushSegment(net);   // 引いた時点のブラシの値を持つ
                    return i;
                }
            var s = new Spline();
            s.Add(new BezierKnot((float3)first), TangentMode.AutoSmooth);
            net.splineContainer.AddSpline(s);
            // Splines は取得時点のスナップショットなので、追加後に取り直す
            int idx = net.splineContainer.Splines.Count - 1;
            KaidoNodes.SyncSegments(net);
            net.segments[idx] = KaidoNodes.BrushSegment(net);
            return idx;
        }

        /// <summary>スプライン s を t の位置で 2 本に分け、その点に交差点を作る（2 本は道なり）。joint = 枝 2 本の継ぎ目のまま残す分け方（横断歩道・区間を分ける）。返り値はノード。</summary>
        public static KaidoNetwork.Node Split(KaidoNetwork net, int s, float t, bool joint = false)
        {
            var container = net.splineContainer;
            var spline = container.Splines[s];
            float oldLen = spline.GetLength();
            float tk = spline.ConvertIndexUnit(t, PathIndexUnit.Normalized, PathIndexUnit.Knot);
            int k = Mathf.FloorToInt(tk);
            float frac = tk - k;
            if (frac > 0.98f && k + 1 < spline.Count) { k++; frac = 0f; }
            // 分ける所が今ある点のすぐそば（3m か区間の 3 割まで）なら、その点で分ける（すぐ横に点を足すと短い区間ができて折れる）
            if (frac >= 0.02f && k + 1 < spline.Count)
            {
                float segLen = spline.GetCurveLength(k), snap = Mathf.Min(3f, segLen * 0.3f);
                if (frac * segLen < snap && k >= 1) frac = 0f;
                else if ((1f - frac) * segLen < snap && k + 1 <= spline.Count - 2) { k++; frac = 0f; }
            }
            if (frac >= 0.02f)
            {
                var pos = spline.EvaluatePosition(t);
                spline.Insert(k + 1, new BezierKnot(pos), TangentMode.AutoSmooth);
                k++;
            }
            k = Mathf.Clamp(k, 1, spline.Count - 2);
            bool autoJoint = joint && spline.GetTangentMode(k) == TangentMode.AutoSmooth;

            var second = new Spline();
            for (int j = k; j < spline.Count; j++) second.Add(spline[j], spline.GetTangentMode(j), spline.GetAutoSmoothTension(j));
            for (int j = spline.Count - 1; j > k; j--) spline.RemoveAt(j);
            // 枝 2 本の継ぎ目として分けるとき（joint）は、ほかの継ぎ目と同じく継ぎ目の点の向きを前後の点からそろえて固定する（SmoothJoint）。
            // 自動のままだと端になった点が隣の点へ向き直り、継ぎ目で道が折れる（内側で路面が重なり、横断歩道の縞が食い違う）
            if (autoJoint) SmoothJoint(spline, true, second, false);
            container.AddSpline(second);
            int s2 = container.Splines.Count - 1;
            KaidoNodes.SyncSegments(net);
            net.segments[s2] = KaidoNodes.CloneSegment(net.segments[s]); // 後半は前半と同じ設定
            // 幅の変わる区間は、分けた所の幅で前半の終わりと後半の始まりをつなぐ（形は変わらない）
            {
                var A = net.segments[s]; var B = net.segments[s2];
                // 車線の数が始点と終点で違う区間: 前半は始点の並びのまま、後半で移る（数を明示して、幅から自動で数え直されないように）
                int ow = KaidoMarkings.OneWayDir(A.oneWay);
                KaidoMarkings.Counts(A.markings, ow, out int f0, out int b0);
                KaidoMarkings.EndCounts(A.markings, ow, A.width, A.endWidth > 0f ? A.endWidth : A.width, out int f1, out int b1);
                if (f0 != f1 || b0 != b1)
                {
                    A.markings.endForwardLanes = f0; A.markings.endBackwardLanes = b0;
                    B.markings.endForwardLanes = f1; B.markings.endBackwardLanes = b1;
                }
                if (A.endWidth > 0f && Mathf.Abs(A.endWidth - A.width) > 1e-4f && oldLen > 1e-3f)
                {
                    float mid = Mathf.Lerp(A.width, A.endWidth, Mathf.Clamp01(spline.GetLength() / oldLen));
                    A.endWidth = mid; B.width = mid;
                }
            }
            KaidoParallel.OnSplit(net, s, s2, spline.GetLength(), oldLen);   // 沿道の線と平行の親子を付け替え

            // 元の終点につながっていた枝は 2 本目の終点へ
            foreach (var node in net.nodes)
                foreach (var a in node.arms)
                    if (a.spline == s && a.end) a.spline = s2;

            var nd = new KaidoNetwork.Node { position = (Vector3)spline[k].Position };
            // 分割された本線（道なり）は、脇道との交差点では横断歩道を引かないのが普通なので既定 OFF（枝ごとに ON にできる）
            var a1 = KaidoNetwork.Arm.Create(s, true, KaidoNetwork.ArmKind.Through); a1.crosswalk = false;
            var a2 = KaidoNetwork.Arm.Create(s2, false, KaidoNetwork.ArmKind.Through); a2.crosswalk = false;
            nd.arms.Add(a1); nd.arms.Add(a2);
            net.nodes.Add(nd);
            return nd;
        }

        /// <summary>
        /// 区間 index の点 k を消す（点を消す道具・点を選んで Delete）。Ctrl+Z で戻せる。
        /// - 途中の点・つながっていない端の点: その点を消す（点が 2 つしか無い区間は区間ごと消す）
        /// - 交差点の点（端が交差点につながる）: RemoveNodePoint でつながりを付け替えて、その点を無くす
        /// 平行な区間（親から作られる）の点は消さない（false を返す）。
        /// </summary>
        public static bool RemoveKnot(KaidoNetwork net, int index, int k)
        {
            var container = net.splineContainer;
            if (index < 0 || index >= container.Splines.Count) return false;
            KaidoNodes.SyncSegments(net);
            if (IsParallel(net, index)) return false;
            var sp = container.Splines[index];
            if (k < 0 || k >= sp.Count) return false;
            bool isEnd = k == sp.Count - 1;
            KaidoNetwork.Node node = null;
            if (k == 0 || isEnd) KaidoNodes.FindArm(net, index, isEnd, out node);
            if (node != null) foreach (var a in node.arms) if (IsParallel(net, a.spline)) return false;
            Record(net, "Remove road point");
            if (node != null) RemoveNodePoint(net, node);
            else if (sp.Count <= 2) RemoveSplineQuiet(net, index);
            else sp.RemoveAt(k);
            DropLooseNodes(net);
            Dirty(net);
            KaidoGenerator.RegenerateChanged(net);
            return true;
        }

        /// <summary>交差点を消す（Inspector の交差点の「削除」）: 交差点の点を消すのと同じ（RemoveNodePoint）。端を重ねたまま切り離さない。</summary>
        public static bool RemoveNode(KaidoNetwork net, KaidoNetwork.Node node)
        {
            if (node == null || !net.nodes.Contains(node)) return false;
            KaidoNodes.SyncSegments(net);
            foreach (var a in node.arms) if (IsParallel(net, a.spline)) return false;
            Record(net, "Delete intersection");
            RemoveNodePoint(net, node);   // 閉じた輪の継ぎ目は無くせないので隣の点へ移る
            DropLooseNodes(net);
            Dirty(net);
            KaidoGenerator.RegenerateChanged(net);
            return true;
        }

        /// <summary>
        /// 交差点の点を無くす（つながりを付け替える）。
        /// - 枝 2 本（道なりの継ぎ目）: 継ぎ目を無くして 2 本を 1 本につなぐ（JoinAt。隣の点が新しい継ぎ目にならない）。閉じた輪は継ぎ目を隣の点へ
        ///   （輪は 1 本なので、継ぎ目の点を消すと次の点が継ぎ目になる）
        /// - 枝 3 本以上: いちばんまっすぐ通る 2 本（120° より開いている組）を上のように 1 本につなぎ、ほかの枝は端の点を 1 つ戻して切り離す
        /// </summary>
        static void RemoveNodePoint(KaidoNetwork net, KaidoNetwork.Node node)
        {
            var sps = net.splineContainer.Splines;
            Vector3 Out(KaidoNetwork.Arm a) { var s = sps[a.spline]; var d = (Vector3)s[a.end ? s.Count - 2 : 1].Position - (Vector3)s[a.end ? s.Count - 1 : 0].Position; d.y = 0f; return d.normalized; }
            if (node.arms.Count >= 3)
            {
                int bi = -1, bj = -1; float best = -0.5f;
                for (int i = 0; i < node.arms.Count; i++)
                    for (int j = i + 1; j < node.arms.Count; j++)
                    {
                        if (sps[node.arms[i].spline].Count < 2 || sps[node.arms[j].spline].Count < 2) continue;
                        float d = Vector3.Dot(Out(node.arms[i]), Out(node.arms[j]));
                        if (d < best) { best = d; bi = i; bj = j; }
                    }
                // 残す 2 本のほかの枝は切り離し、端の点を 1 つ戻す（道の上に端が重ならないように）
                var cut = new List<KaidoNetwork.Arm>();
                for (int i = 0; i < node.arms.Count; i++) if (i != bi && i != bj) cut.Add(node.arms[i]);
                foreach (var a in cut)
                {
                    node.arms.Remove(a);
                    var s = sps[a.spline];
                    if (s.Count > 2) s.RemoveAt(a.end ? s.Count - 1 : 0);
                }
                if (node.arms.Count < 2) { DropLooseNodes(net); return; }
            }
            if (node.arms.Count != 2) return;
            var A = node.arms[0]; var B = node.arms[1];
            if (A.spline == B.spline)
            {
                // 閉じた輪: 継ぎ目を次の点へ
                var sp = sps[A.spline];
                if (sp.Count < 4) return;
                sp.RemoveAt(0);
                SetEnd(sp, true, (Vector3)sp[0].Position);
                node.position = (Vector3)sp[0].Position;
                SmoothSeam(sp);
                return;
            }
            if (sps[A.spline].Count < sps[B.spline].Count) { var t = A; A = B; B = t; }
            JoinAt(net, node, A, B);
        }

        /// <summary>
        /// 枝 2 本の継ぎ目 node を無くして、区間 B を区間 A の続きにつなぐ（継ぎ目の点は 1 つになり、別の点が継ぎ目にならない）。
        /// 区間の設定は A のまま。B の沿道の線・路面の塗り・橋の範囲は、つないだ区間の上の同じ所へ付け替える（向きが逆なら左右と始まり・終わりも入れ替える）。
        /// </summary>
        static void JoinAt(KaidoNetwork net, KaidoNetwork.Node node, KaidoNetwork.Arm A, KaidoNetwork.Arm B)
        {
            var sps = net.splineContainer.Splines;
            int ia = A.spline, ib = B.spline;
            var sa = sps[ia]; var sb = sps[ib];
            float La = Mathf.Max(1e-3f, sa.GetLength()), Lb = Mathf.Max(1e-3f, sb.GetLength());
            var farArm = KaidoNodes.FindArm(net, ib, !B.end, out _);
            // B の点を継ぎ目から外へ向かう順に（継ぎ目の点は A の端と同じなので入れない）。継ぎ目の点は自動に戻す（継ぎ目で固定した向きを外す）
            int ja = A.end ? sa.Count - 1 : 0;
            if (sa.GetTangentMode(ja) == TangentMode.Broken) sa.SetTangentMode(ja, TangentMode.AutoSmooth);
            for (int i = 1; i < sb.Count; i++)
            {
                int j = B.end ? sb.Count - 1 - i : i;
                var mode = sb.GetTangentMode(j) == TangentMode.Linear ? TangentMode.Linear : TangentMode.AutoSmooth;
                float ten = sb.GetAutoSmoothTension(j);
                if (A.end) { sa.Add(new BezierKnot(sb[j].Position), mode); sa.SetAutoSmoothTension(sa.Count - 1, ten); }
                else { sa.Insert(0, new BezierKnot(sb[j].Position), mode); sa.SetAutoSmoothTension(0, ten); }
            }
            // 長さの割合を付け替える。新しい区間の上の距離: A の分は A が先なら そのまま、B が先なら Lb を足す。
            // B の分は継ぎ目からの距離 g で、A が先なら La + g、B が先なら Lb - g
            float L = La + Lb;
            bool flipB = A.end ? B.end : !B.end;   // 新しい区間の向きと B の向きが逆か
            float NewA(float f) => (A.end ? f * La : Lb + f * La) / L;
            float NewB(float f) { float g = B.end ? Lb - f * Lb : f * Lb; return (A.end ? La + g : Lb - g) / L; }
            foreach (var r in net.sideLines)
            {
                if (r.spline == ia) { r.from = NewA(r.from); r.to = NewA(r.to); }
                else if (r.spline == ib)
                {
                    r.spline = ia; float a = NewB(r.from), b = NewB(r.to);
                    r.from = Mathf.Min(a, b); r.to = Mathf.Max(a, b);
                    if (flipB) r.left = !r.left;
                }
            }
            foreach (var r in net.roadPaints)
            {
                if (r.spline == ia) { r.from = NewA(r.from); r.to = NewA(r.to); }
                else if (r.spline == ib)
                {
                    r.spline = ia; float a = NewB(r.from), b = NewB(r.to);
                    r.from = Mathf.Min(a, b); r.to = Mathf.Max(a, b);
                    if (flipB) r.left = !r.left;
                }
            }
            if (ia < net.segments.Count && ib < net.segments.Count)
            {
                var ba = net.segments[ia].bridges ?? new List<Vector2>();
                var bb = net.segments[ib].bridges ?? new List<Vector2>();
                var res = new List<Vector2>();
                foreach (var r in ba) res.Add(new Vector2(NewA(r.x), NewA(r.y)));
                foreach (var r in bb) { float a = NewB(r.x), b = NewB(r.y); res.Add(new Vector2(Mathf.Min(a, b), Mathf.Max(a, b))); }
                res.Sort((x, y) => x.x.CompareTo(y.x));
                net.segments[ia].bridges = res;
            }
            net.nodes.Remove(node);
            if (farArm != null) { farArm.spline = ia; farArm.end = A.end; }
            RemoveSplineQuiet(net, ib);
            KaidoSideLines.Normalize(net);   // 継ぎ目で分かれていた同じ沿道の線を 1 本に（袖が道の途中に出ない）
        }

        /// <summary>
        /// 区間 cur の端（endSide）を、相手の区間 s の t の所へつなぐ。描き終わり（EndStroke）と、点を動かして端を道に落としたとき（ConnectEnd）の共通。
        /// 相手の自由な端のそばなら端同士を継ぐ（2 本の道なり）。それ以外は相手をそこで分けて、できた交差点の枝にする。
        /// </summary>
        static void JoinEndToRoad(KaidoNetwork net, int cur, bool endSide, int s, float t, float spacing)
        {
            var container = net.splineContainer;
            var sp = container.Splines[cur];
            float len = container.Splines[s].GetLength();
            float along = t * len;
            bool nearStart = along < spacing * 0.6f, nearEnd = len - along < spacing * 0.6f;
            bool freeS = nearStart && !HasArm(net, s, false), freeE = nearEnd && !HasArm(net, s, true);
            if (freeS || freeE)
            {
                // 相手の自由な端と継ぐ（2 本の道なり）。両端とも近い短い道なら、枝の無い端のうち近い方
                bool otherEnd = freeE && (!freeS || len - along < along);
                var p = EndKnot(net, s, otherEnd);
                SetEnd(sp, endSide, p);
                var nd = new KaidoNetwork.Node { position = p };
                nd.arms.Add(KaidoNetwork.Arm.Create(s, otherEnd, KaidoNetwork.ArmKind.Through));
                nd.arms.Add(KaidoNetwork.Arm.Create(cur, endSide, KaidoNetwork.ArmKind.Through));
                SmoothJoint(container.Splines[s], otherEnd, sp, endSide);   // 継ぎ目の接線をそろえる（カーブの途中で継いでも折れない）
                net.nodes.Add(nd);
            }
            else
            {
                var nd = Split(net, s, t);
                SetEnd(sp, endSide, nd.position);
                nd.arms.Add(KaidoNetwork.Arm.Create(cur, endSide));
            }
        }

        /// <summary>
        /// 区間 cur の自由な端（endSide）を local に置いたとき、つながる相手（描き終わりと同じ吸着の範囲）。無ければ false。
        /// node = 交差点、または s・t = 相手の区間とその上の位置。at = つながる位置（プレビュー用）。
        /// </summary>
        public static bool FindEndSnap(KaidoNetwork net, int cur, bool endSide, Vector3 local, out KaidoNetwork.Node node, out int s, out float t, out Vector3 at)
        {
            node = null; s = -1; t = 0f; at = local;
            var sps = net.splineContainer.Splines;
            if (cur < 0 || cur >= sps.Count || sps[cur].Count < 2 || IsParallel(net, cur) || HasArm(net, cur, endSide)) return false;
            float half = net.SegmentWidth(cur) * 0.5f;
            var nd = SnapNode(net, local, half);
            if (nd != null)
            {
                foreach (var a in nd.arms) if (a.spline == cur) return false;   // 自分のもう一方の端がいる交差点へは戻さない
                node = nd; at = nd.position; return true;
            }
            int o = NearestSpline(net, local, out float ot, out float dist, cur);
            if (o < 0 || dist > SnapDist(net, o, half) || IsParallel(net, o)) return false;
            s = o; t = ot; at = (Vector3)sps[o].EvaluatePosition(ot);
            // 相手の自由な端のそばなら、つながるのはその端（JoinEndToRoad と同じ決まり）
            float olen = sps[o].GetLength(), along = ot * olen, near = Mathf.Max(0.5f, net.brushSpacing) * 0.6f;
            bool fs = along < near && !HasArm(net, o, false), fe = olen - along < near && !HasArm(net, o, true);
            if (fs || fe) at = EndKnot(net, o, fe && (!fs || olen - along < along));
            return true;
        }

        /// <summary>
        /// 点を動かして端を落としたとき: 区間 cur の自由な端（endSide）が交差点・別の端・別の道の上にあれば、そこへつなぐ（描き終わりと同じ規則）。
        /// つないだら true。Undo の記録は呼ぶ側（ドラッグの始めに 1 回）。
        /// </summary>
        public static bool ConnectEnd(KaidoNetwork net, int cur, bool endSide)
        {
            var container = net.splineContainer;
            if (cur < 0 || cur >= container.Splines.Count) return false;
            Vector3 local = EndKnot(net, cur, endSide);
            if (!FindEndSnap(net, cur, endSide, local, out var node, out int s, out float t, out _)) return false;
            KaidoNodes.SyncSegments(net);
            var sp = container.Splines[cur];
            if (node != null)
            {
                SetEnd(sp, endSide, node.position);
                node.arms.Add(KaidoNetwork.Arm.Create(cur, endSide));
            }
            else JoinEndToRoad(net, cur, endSide, s, t, Mathf.Max(0.5f, net.brushSpacing));
            cur = JoinSameRoads(net, cur, endSide);
            TrimNearEnds(net, cur);
            SmoothJoints(net, cur);
            RampToNodes(net, cur);
            ContinueBridges(net, cur, null);   // 橋につないだ端は、描き終わりと同じく地面に付くまで橋
            DropLooseNodes(net);
            for (int j = 0; j < container.Splines.Count; j++) if (!IsParallel(net, j)) TrimNearEnds(net, j, false);
            Dirty(net);
            KaidoGenerator.RegenerateChanged(net);
            return true;
        }

        /// <summary>
        /// 区間 cur の端（endSide）が枝 2 本の継ぎ目にいて、相手が同じ設定の道なら、継ぎ目を無くして 1 本の道にする（JoinAt）。1 本になった区間の番号を返す（しなければ cur）。
        /// 1 本の道なら、急な曲がりを緩める・線を点の線に沿わせるなどの規則がそのまま効く（継ぎ目の点は動かせないので、継ぎ目のままだと折れる）。
        /// 設定の違う 2 本は 1 本にできないので継ぎ目のまま（面ですりつける）。
        /// </summary>
        static int JoinSameRoads(KaidoNetwork net, int cur, bool endSide)
        {
            var mine = KaidoNodes.FindArm(net, cur, endSide, out var nd);
            if (mine == null || nd == null || nd.arms.Count != 2 || nd.crosswalk) return cur;
            var other = nd.arms[0] == mine ? nd.arms[1] : nd.arms[0];
            if (other.spline == cur || !SameSettings(net, other.spline, cur, other.end == endSide)) return cur;
            int keep = other.spline;
            JoinAt(net, nd, other, mine);
            return keep > cur ? keep - 1 : keep;
        }

        /// <summary>区間 a と b の設定が同じか（名前と橋の範囲は見ない）。幅の変わる区間・平行な区間とその親は false。flip = b が a と逆向きにつながる（一方通行・左右で車線の数が違う道は false）。</summary>
        static bool SameSettings(KaidoNetwork net, int a, int b, bool flip)
        {
            var A = net.Segment(a); var B = net.Segment(b);
            if (A == null || B == null) return false;
            if (A.parallelOf >= 0 || B.parallelOf >= 0) return false;
            foreach (var sg in net.segments) if (sg != null && (sg.parallelOf == a || sg.parallelOf == b)) return false;
            if (A.endWidth > 0f && Mathf.Abs(A.endWidth - A.width) > 1e-4f) return false;
            if (flip)
            {
                if (A.oneWay != KaidoNetwork.OneWay.None) return false;
                KaidoMarkings.Counts(A.markings, 0, out int fw, out int bw);
                if (fw != bw) return false;
            }
            string Key(KaidoNetwork.SegmentSettings s) { var c = KaidoNodes.CloneSegment(s); c.name = ""; c.bridges = new List<Vector2>(); return JsonUtility.ToJson(c); }
            return Key(A) == Key(B);
        }

        /// <summary>
        /// 交差点 node から枝 arm を外すとき、端を手前へ下げる長さ: その交差点が端を吸い寄せる範囲（SnapNode）のすぐ外。
        /// これより近いと、外した端をその場で離したときにまた同じ交差点へつながる。区間の半分より長くはしない。
        /// </summary>
        public static float DetachPull(KaidoNetwork net, KaidoNetwork.Node node, KaidoNetwork.Arm arm)
        {
            float half = net.SegmentWidth(arm.spline) * 0.5f;
            float r = half + 1f;
            foreach (var a in node.arms) r = Mathf.Max(r, SnapDist(net, a.spline, half));
            var sps = net.splineContainer.Splines; var sp = sps[arm.spline];
            float len = sp.GetLength(), max = len * 0.5f, d = Mathf.Min(max, Mathf.Max(4f, r + 1f));
            // 斜めに入る枝は、ほかの枝の道（その場で離すとつながる範囲）の外まで下げる
            for (; d < max; d += 0.5f)
            {
                float3 p = sp.EvaluatePosition(sp.ConvertIndexUnit(arm.end ? len - d : d, PathIndexUnit.Distance, PathIndexUnit.Normalized));
                bool near = false;
                foreach (var a in node.arms)
                {
                    if (a.spline == arm.spline || a.spline < 0 || a.spline >= sps.Count) continue;
                    SplineUtility.GetNearestPoint(sps[a.spline], p, out var q, out _);
                    if (Flat((Vector3)p, (Vector3)q) <= SnapDist(net, a.spline, half)) { near = true; break; }
                }
                if (!near) break;
            }
            return Mathf.Min(max, d);
        }

        /// <summary>
        /// 交差点 node から枝 arm を外す（点を動かすで、交差点の枝の端をつかんで引いたとき）。外した端は自由な端になり、交差点から pullBack だけ手前へ下がる。
        /// 残りの枝が 2 本なら道なりの継ぎ目、1 本以下なら交差点が無くなる。平行な区間・点が 2 つ未満の区間は外さない（false）。Undo の記録は呼ぶ側。
        /// </summary>
        public static bool DetachArm(KaidoNetwork net, KaidoNetwork.Node node, KaidoNetwork.Arm arm, float pullBack)
        {
            var sps = net.splineContainer.Splines;
            if (node == null || arm == null || !node.arms.Contains(arm) || arm.spline < 0 || arm.spline >= sps.Count) return false;
            KaidoNodes.SyncSegments(net);
            if (IsParallel(net, arm.spline)) return false;
            var sp = sps[arm.spline];
            if (sp.Count < 2) return false;
            float len = sp.GetLength();
            pullBack = Mathf.Min(pullBack, len * 0.5f);
            float tt = arm.end ? 1f - pullBack / Mathf.Max(1e-3f, len) : pullBack / Mathf.Max(1e-3f, len);
            Vector3 to = (Vector3)sp.EvaluatePosition(tt);
            // 下がる先より交差点の側にある途中の点は消す（残すと道が折り返す）
            float tk = sp.ConvertIndexUnit(tt, PathIndexUnit.Normalized, PathIndexUnit.Knot);
            if (arm.end) { for (int k = sp.Count - 2; k >= 1 && k >= tk - 0.05f; k--) sp.RemoveAt(k); }
            else { int cut = 0; for (int k = 1; k <= sp.Count - 2 && k <= tk + 0.05f; k++) cut++; for (int c = 0; c < cut; c++) sp.RemoveAt(1); }
            SetEnd(sp, arm.end, to);
            int ei = arm.end ? sp.Count - 1 : 0;
            if (sp.GetTangentMode(ei) == TangentMode.Broken) sp.SetTangentMode(ei, TangentMode.AutoSmooth);   // 交差点で固定した向きを外す
            node.arms.Remove(arm);
            if (node.arms.Count == 2)
            {
                foreach (var a in node.arms) a.SetKind(KaidoNetwork.ArmKind.Through);
                foreach (var a in node.arms) SmoothJoints(net, a.spline);
            }
            DropLooseNodes(net);
            Dirty(net);
            KaidoGenerator.RegenerateChanged(net);
            return true;
        }

        /// <summary>
        /// 枝が 1 本以下になった交差点を無くす。残っていた枝の端は自由な端になるので、交差点・継ぎ目で固定した向き（Broken）を自動（AutoSmooth）に戻す。
        /// 固定した向きが残ると、その端を動かしたときに向きだけ古いままになり、端で道がねじれる。
        /// </summary>
        static void DropLooseNodes(KaidoNetwork net)
        {
            var sps = net.splineContainer.Splines;
            foreach (var n in net.nodes)
            {
                if (n.arms.Count >= 2) continue;
                foreach (var a in n.arms)
                {
                    if (a.spline < 0 || a.spline >= sps.Count || sps[a.spline].Count < 2) continue;
                    var sp = sps[a.spline]; int ei = a.end ? sp.Count - 1 : 0;
                    if (sp.GetTangentMode(ei) == TangentMode.Broken) sp.SetTangentMode(ei, TangentMode.AutoSmooth);
                }
            }
            net.nodes.RemoveAll(n => n.arms.Count < 2);
        }

        /// <summary>平行な区間（親から作られるので点を直接いじれない）か。</summary>
        public static bool IsParallel(KaidoNetwork net, int index) => index < net.segments.Count && net.segments[index].parallelOf >= 0;

        /// <summary>
        /// 区間 index の点 k と k+1 の間（曲線の t の位置）に点を足し、足した点の番号を返す。
        /// 両隣が直線（Linear）なら直線の点、それ以外は自動（AutoSmooth）。平行な区間には足さない（-1）。Ctrl+Z で戻せる。
        /// </summary>
        public static int InsertKnot(KaidoNetwork net, int index, int k, float t = 0.5f)
        {
            var container = net.splineContainer;
            if (index < 0 || index >= container.Splines.Count) return -1;
            KaidoNodes.SyncSegments(net);
            if (IsParallel(net, index)) return -1;
            var sp = container.Splines[index];
            if (k < 0 || k >= sp.Count - 1) return -1;
            var pos = sp.EvaluatePosition(sp.CurveToSplineT(k + Mathf.Clamp01(t)));
            bool linear = sp.GetTangentMode(k) == TangentMode.Linear && sp.GetTangentMode(k + 1) == TangentMode.Linear;
            Record(net, "Insert road point");
            sp.Insert(k + 1, new BezierKnot(pos), linear ? TangentMode.Linear : TangentMode.AutoSmooth);
            Dirty(net);
            KaidoGenerator.RegeneratePartial(net, new[] { index });   // 区間の数・つながりは変わらないので周りだけ
            return k + 1;
        }

        public static void RemoveSpline(KaidoNetwork net, int index)
        {
            Record(net, "Remove road segment");
            net.splineContainer.RemoveSplineAt(index);
            KaidoNodes.OnSplineRemoved(net, index);
            DropLooseNodes(net);   // 枝 1 本になった交差点は残さない（点を消す・道の消しゴムと同じ）
            Dirty(net);
            KaidoGenerator.RegenerateChanged(net);
        }

        static Vector3 EndKnot(KaidoNetwork net, int s, bool end)
        {
            var sp = net.splineContainer.Splines[s];
            return (Vector3)sp[end ? sp.Count - 1 : 0].Position;
        }

        // ---- ストローク ----

        public static void BeginStroke(KaidoNetwork net, Vector3 world) => BeginStroke(net, world, BrushOver);

        /// <summary>over: この 1 本は横切った道の上を通す（Ctrl を押して描き始めたとき、または「上を通す」が ON）。</summary>
        public static void BeginStroke(KaidoNetwork net, Vector3 world, bool over)
        {
            strokeOver = over || BrushHeight >= OverHeight;
            KaidoGenerator.EnsureHierarchy(net);
            Undo.IncrementCurrentGroup();
            strokeGroup = Undo.GetCurrentGroup();
            Undo.SetCurrentGroupName("Draw road");
            Undo.RegisterCompleteObjectUndo(new Object[] { net, net.splineContainer }, "Draw road");   // 1 回だけ。点ごとに記録しない
            Vector3 local = net.transform.InverseTransformPoint(world);
            float half = net.width * 0.5f;
            float spacing = Mathf.Max(0.5f, net.brushSpacing);
            startNode = null; prepend = false; raw.Clear(); extending = false;

            var node = SnapNode(net, local, half);
            if (node != null)
            {
                current = AddSpline(net, node.position);
                node.arms.Add(KaidoNetwork.Arm.Create(current, false));
                startNode = node;
            }
            else
            {
                int s = NearestSpline(net, local, out float t, out float dist);
                // 自由な端（枝の無い始点/終点）の近くから描き始めたら、その区間の延長にする
                int fe = -1; bool feStart = false; float feBest = spacing;
                var splinesAll = net.splineContainer.Splines;
                for (int i = 0; i < splinesAll.Count; i++)
                {
                    if (splinesAll[i].Count == 0) continue;
                    foreach (bool st in new[] { true, false })
                    {
                        if (HasArm(net, i, !st)) continue;
                        float d = Flat(EndKnot(net, i, !st), local);
                        if (d < feBest) { feBest = d; fe = i; feStart = st; }
                    }
                }
                if (fe >= 0) { current = fe; prepend = feStart; extending = true; }
                else if (s >= 0 && dist <= SnapDist(net, s, half))
                {
                    if (dist > half + 1f) KaidoDiag.Hit("stroke.wideSnap");
                    float len = net.splineContainer.Splines[s].GetLength();
                    float along = t * len;
                    if (along < spacing * 0.6f && !HasArm(net, s, false)) { current = s; prepend = true; extending = true; }
                    else if (len - along < spacing * 0.6f && !HasArm(net, s, true)) { current = s; prepend = false; extending = true; }
                    else
                    {
                        startNode = Split(net, s, t);
                        current = AddSpline(net, startNode.position);
                        startNode.arms.Add(KaidoNetwork.Arm.Create(current, false));
                    }
                }
                else current = AddSpline(net, Lift(net, local, out _));
            }
            if (extending) extendFrom = net.splineContainer.Splines[current].GetLength();
            retrace = extending ? Centerline(net.splineContainer.Splines[current], prepend) : null;
            strokeOld = null; strokeOldEnd = null;
            if (extending) { strokeOld = new List<Vector3>(); foreach (var k in net.splineContainer.Splines[current]) strokeOld.Add((Vector3)k.Position); strokeOldEnd = prepend ? strokeOld[0] : strokeOld[strokeOld.Count - 1]; }
            Dirty(net);
        }

        /// <summary>
        /// 道具と同じ処理で、ワールド座標の点の列に沿って 1 本描く（始め・続け・終え）。サンプルやスクリプトから道路を引くとき用。
        /// 点の間隔はブラシの点間隔で間引かれる。
        /// </summary>
        public static void DrawPath(KaidoNetwork net, IList<Vector3> world)
        {
            if (net == null || world == null || world.Count < 2) return;
            BeginStroke(net, world[0]);
            for (int i = 1; i < world.Count - 1; i++) ContinueStroke(net, world[i]);
            EndStroke(net, world[world.Count - 1]);
        }

        public static void ContinueStroke(KaidoNetwork net, Vector3 world)
        {
            if (current < 0) return;
            Vector3 local = net.transform.InverseTransformPoint(world);
            float spacing = Mathf.Max(0.5f, net.brushSpacing);
            if (Flat(EndKnot(net, current, !prepend), local) < spacing) return;
            AddPoint(net, local);
        }

        /// <summary>前の点から最大勾配を超えないよう高さを丸める。</summary>
        static Vector3 LimitGrade(KaidoNetwork net, Vector3 prev, Vector3 p)
        {
            if (net.brushMaxGrade <= 0f) return p;
            float run = Vector2.Distance(new Vector2(prev.x, prev.z), new Vector2(p.x, p.z));
            float maxRise = run * net.brushMaxGrade;
            p.y = Mathf.Clamp(p.y, prev.y - maxRise, prev.y + maxRise);
            return p;
        }

        /// <summary>
        /// 地面から BrushHeight 上の高さ。下にテレインがあれば常にテレインの表面から（onTerrain）。無ければ拾った位置から。
        /// </summary>
        static Vector3 Lift(KaidoNetwork net, Vector3 local, out bool onTerrain)
        {
            Vector3 w = net.transform.TransformPoint(local);
            float ground = KaidoTerrainTool.TerrainY(w);
            onTerrain = !float.IsNaN(ground);
            if (!onTerrain) { if (BrushHeight <= 0f) return local; ground = w.y; }
            w.y = ground + BrushHeight;
            return net.transform.InverseTransformPoint(w);
        }

        static void AddPoint(KaidoNetwork net, Vector3 local)
        {
            local = Lift(net, local, out bool onTerrain);
            if (retrace != null) { if (OnRetrace(local, net.SegmentWidth(current) * 0.5f)) return; retrace = null; }
            Record(net, "Draw road");
            var sp = net.splineContainer.Splines[current];
            // テレインの上の点は表面に置いたまま（坂のなだらかさは路面を作るときの均しに任せる）。勾配を丸めるのはテレインの無い所だけ
            if (sp.Count > 0 && !onTerrain) local = LimitGrade(net, (Vector3)sp[prepend ? 0 : sp.Count - 1].Position, local);
            var mode = TangentMode.AutoSmooth;   // 直線モードも自動（折れ線にすると端と角で路面がねじれる）
            if (prepend) sp.Insert(0, new BezierKnot((float3)local), mode);
            else sp.Add(new BezierKnot((float3)local), mode);
            Dirty(net);
        }

        /// <summary>
        /// 直線（直線の道具・Shift を押して描く）: 描き始めの点から world まで、ブラシの点間隔以下の等間隔に点を置いて終える。
        /// 間の点の高さはテレイン（無ければ両端の間）。
        /// </summary>
        static void EndStraight(KaidoNetwork net, Vector3 world)
        {
            if (current < 0) return;
            float spacing = Mathf.Max(0.5f, net.brushSpacing);
            Vector3 a = net.transform.TransformPoint(EndKnot(net, current, !prepend));
            int n = Mathf.CeilToInt(Flat(a, world) / spacing);
            for (int i = 1; i < n; i++)
            {
                Vector3 p = Vector3.Lerp(a, world, i / (float)n);
                float g = KaidoTerrainTool.TerrainY(p);
                if (!float.IsNaN(g)) p.y = g;
                AddPoint(net, net.transform.InverseTransformPoint(p));
            }
            EndStroke(net, world);
        }

        /// <summary>道具と同じ処理で、ワールド座標の a から b へ直線を 1 本引く（over: 横切る道の上を通す）。スクリプトや試験用。</summary>
        public static void DrawStraight(KaidoNetwork net, Vector3 a, Vector3 b, bool over = false)
        {
            if (net == null) return;
            BeginStroke(net, a, over);
            EndStraight(net, b);
        }

        public static void EndStroke(KaidoNetwork net, Vector3 world)
        {
            if (current < 0) return;
            Vector3 local = net.transform.InverseTransformPoint(world);
            float half = net.width * 0.5f;
            float spacing = Mathf.Max(0.5f, net.brushSpacing);
            var container = net.splineContainer;
            Record(net, "Draw road");

            if (Flat(EndKnot(net, current, !prepend), local) >= spacing * 0.5f) AddPoint(net, local);
            if (retrace != null)
            {
                // 元の道の上をなぞっただけ（一度も離れなかった）: 何も描かない（同じ所に 2 本・端が自分の道の上に乗る道を作らない）
                retrace = null; current = -1; startNode = null;
                if (strokeGroup >= 0) { Undo.CollapseUndoOperations(strokeGroup); strokeGroup = -1; }
                KaidoDiag.Hit("stroke.retrace");
                return;
            }
            if (extending) KeepRanges(net, current, extendFrom, prepend);
            var sp = container.Splines[current];
            bool endSide = !prepend;

            if (sp.Count >= 2)
            {
                var node = SnapNode(net, local, half);
                // 輪にできる長さ（短い線で始点に戻るのは輪ではなく手ぶれ）。小さすぎる輪は閉じたあと WidenRing で広げるので、短めでも輪にする
                bool loopLong = sp.GetLength() > half * 4f + 4f;
                Vector3 ownStart = EndKnot(net, current, !endSide);
                // 輪として閉じるのは、戻ってきた向きが描き始めの向きと揃っているときだけ（ヘアピンで両端が並んだだけなら閉じない）
                if (loopLong && !RingSeamOk(sp, endSide, local)) loopLong = false;
                if (node != null && (node != startNode || loopLong))
                {
                    // 交差点で終える。描き始めた交差点へ戻ってきたときは、そこから出て戻る輪
                    SetEnd(sp, endSide, node.position);
                    node.arms.Add(KaidoNetwork.Arm.Create(current, endSide));
                }
                else if (node == null && loopLong && !HasArm(net, current, !endSide) && Flat(ownStart, local) <= SnapDist(net, current, half))
                {
                    // 自分の描き始め（自由な端）へ戻ってきた: 始点と終点を継いで閉じた輪にする（2 本の道なりの継ぎ目）
                    SetEnd(sp, endSide, ownStart);
                    var nd = new KaidoNetwork.Node { position = ownStart };
                    nd.arms.Add(KaidoNetwork.Arm.Create(current, !endSide, KaidoNetwork.ArmKind.Through));
                    nd.arms.Add(KaidoNetwork.Arm.Create(current, endSide, KaidoNetwork.ArmKind.Through));
                    net.nodes.Add(nd);
                    SmoothSeam(sp);
                    KaidoDiag.Hit("stroke.closeRing");
                }
                else if (node == null)
                {
                    int s = NearestSpline(net, local, out float t, out float dist, current);
                    if (!(s >= 0 && dist <= SnapDist(net, s, half)) && SelfLoopPoint(sp, local, endSide, half, spacing, out float tSelf))
                    {
                        // 自分の途中へ戻ってきた（P の字形）: 描いている線をそこで分け、描き終わりの端をその点につなぐ
                        var nd = Split(net, current, tSelf);
                        int tail = container.Splines.Count - 1;   // 分けた後ろ側
                        int ownSpline = endSide ? tail : current;  // 描き終わりの端を持つ方
                        var own = container.Splines[ownSpline];
                        SetEnd(own, endSide, nd.position);
                        nd.arms.Add(KaidoNetwork.Arm.Create(ownSpline, endSide));
                        sp = own; current = ownSpline;
                    }
                    else if (s >= 0 && dist <= SnapDist(net, s, half))
                    {
                        if (dist > half + 1f) KaidoDiag.Hit("stroke.wideSnap");
                        JoinEndToRoad(net, current, endSide, s, t, spacing);
                    }
                }
            }

            if (sp.Count >= 2)
            {
                // 手ぶれをならす（両隣を結ぶ線から 1.5m 以内のずれだけ。それより大きい曲がりはわざと引いた形として残す）
                var ringA = KaidoNodes.FindArm(net, current, false, out var ringNode); var ringB = KaidoNodes.FindArm(net, current, true, out var ringNode2);
                bool closedRing = ringA != null && ringB != null && ringNode == ringNode2 && ringNode.arms.Count == 2;
                SmoothJitter(sp, closedRing);
                if (closedRing) { Respace(sp); WidenRing(net, sp); ringNode.position = (Vector3)sp[0].Position; }   // 閉じた輪: 点を 1 周の長さで等間隔に並べ直す（描き終わりの間隔の不揃いで継ぎ目だけ膨らまない）。小さすぎれば広げる
                // 端を交差点や道につないで動かした所で、すぐ隣に残った点を消す（短い区間で急に折れる）
                TrimNearEnds(net, current);
                SmoothJoints(net, current);   // 道なりに継いだ端（枝 2 本の継ぎ目・閉じた輪）: 点を消した後で接線をそろえる
                // 同じ高さで横切った道とは、そこで交差点にする（高さが離れていれば立体交差なのでつながない）
                // つないだ端の高さに、描いた道をなだらかに寄せる（既存の道は動かさない）。寄せると別の道との高さの差が縮まって
                // 新しく横切りになることがあるので、増えなくなるまで繰り返す
                var pieces = new List<int> { current };
                // 点の最低間隔より近い点をまとめる（立体交差は持ち上げる前に。持ち上げた所は KaidoGradeSep が坂の形の点を残してまとめる）
                // 上を通す線: つないだ端へ寄せてから横切る道の上へ持ち上げる（後で寄せると、端の近くで持ち上げた所が下の道の高さへ戻る）
                // 描いた区間を道をテレインに沿わせる（点の間の起伏に沿い、幅いっぱいで埋まらない）。上を通す線は持ち上げる前に（持ち上げた所・橋の範囲は沿わせない）
                if (strokeOver) { MergeCloseKnots(net, sp); RampToNodes(net, current); FollowDrawn(net, new List<int> { current }); pieces = OverCrossings(net, current); }
                else
                for (int round = 0; round < 4; round++)
                {
                    int before = pieces.Count;
                    var next = new List<int>();
                    foreach (int pc in pieces) next.AddRange(ConnectCrossings(net, pc));
                    pieces = new List<int>(new HashSet<int>(next));
                    foreach (int pc in pieces) RampToNodes(net, pc);
                    if (pieces.Count == before && round > 0) break;
                }
                if (!strokeOver) { foreach (int pc in pieces) MergeCloseKnots(net, container.Splines[pc]); FollowDrawn(net, pieces); }
                foreach (int pc in pieces) { EvenSpans(net, pc, StrokeKeep(net)); SmoothJoints(net, pc); }   // 点の間隔をそろえる（自動の接線が行き過ぎない）
                foreach (int pc in pieces) ContinueBridges(net, pc, extending ? strokeOldEnd : null);   // 橋に続けて引いた所は、地面に付くまで橋
                if (BrushViaduct && BrushHeight > 0f) foreach (int pc in pieces) Viaduct(net, pc);
                // ブラシの沿道（道路タイプで入る歩道・ガードレールなど）を、新しく引いた区間に付ける
                if (!extending) foreach (int pc in pieces) KaidoRoadTypes.PaintBrushSides(net, pc);
                sp = container.Splines[current];
            }

            if (sp.Count < 2)
            {
                // 点が 1 つしか無い線は捨てる
                int idx = current;
                current = -1;
                container.RemoveSplineAt(idx);
                KaidoNodes.OnSplineRemoved(net, idx);
            }
            // 横切った所で分けた残りが、交差点から道幅の半分にも届かない切れ端（片方の端がつながっていない）なら捨てる。
            // 残すと交差点の上に長さ 0 に近い区間とつながっていない端が重なる
            for (int j = container.Splines.Count - 1; j >= 0; j--)
            {
                var q = container.Splines[j];
                if (q.Count < 2 || IsParallel(net, j) || q.GetLength() >= net.SegmentWidth(j) * 0.5f) continue;
                if (HasArm(net, j, false) && HasArm(net, j, true)) continue;
                RemoveSplineQuiet(net, j);
            }
            DropLooseNodes(net);
            // 横切った所で分けた区間（描いた線も、横切られた道も）の端で、道が折り返す隣の点を消す
            for (int j = 0; j < container.Splines.Count; j++) if (!IsParallel(net, j)) TrimNearEnds(net, j, false);
            current = -1; startNode = null;
            Dirty(net);
            KaidoGenerator.RegenerateChanged(net);
            if (strokeGroup >= 0) { Undo.CollapseUndoOperations(strokeGroup); strokeGroup = -1; }
        }

        /// <summary>
        /// 描き終わり: 描いた区間 pieces を KaidoTerrainTool.FollowTerrain でテレインに沿わせる（下にテレインがあるときだけ。Undo は描いた操作と 1 つ）。
        /// 地面から上げて描く（BrushHeight）ときは沿わせない。延ばしたときは元の道の点とその間を動かさない。作り直しは描き終わりでまとめて。
        /// </summary>
        static void FollowDrawn(KaidoNetwork net, List<int> pieces)
        {
            if (BrushHeight > 0f || Terrain.activeTerrains.Length == 0) return;
            KaidoTerrainTool.FollowTerrain(net, pieces, out _, StrokeKeep(net), false, net.brushMaxGrade);
        }

        /// <summary>延ばしたときの元の道の点（描き終わりで動かさない・間に点を足さない）。延ばしていなければ null。</summary>
        static System.Func<int, int, bool> StrokeKeep(KaidoNetwork net)
        {
            var old = strokeOld;
            if (old == null || old.Count == 0) return null;
            return (si, k) => { var p = (Vector3)net.splineContainer.Splines[si][k].Position; foreach (var q in old) if (Flat(p, q) < 0.05f) return true; return false; };
        }

        /// <summary>
        /// 区間 s を延ばした後（延ばす前の長さ oldLen、atStart なら始点の側へ）:沿道の線・路面の塗り・橋の範囲（長さの割合）を元の所に残す。
        /// 割合のままだと、延ばした分まで伸びて新しく描いた所にかかる。延ばした端まであった沿道の線・路面の塗りは、延ばした所まで続ける（歩道が途切れない）。
        /// </summary>
        static void KeepRanges(KaidoNetwork net, int s, float oldLen, bool atStart)
        {
            float L = net.splineContainer.Splines[s].GetLength();
            if (oldLen <= 1e-3f || L <= oldLen + 1e-3f) return;
            float Map(float f) => atStart ? (f * oldLen + (L - oldLen)) / L : f * oldLen / L;
            const float AtEnd = 1e-3f;
            float From(float f) => atStart && f <= AtEnd ? 0f : Map(f);
            float To(float f) => !atStart && f >= 1f - AtEnd ? 1f : Map(f);
            foreach (var r in net.sideLines) if (r.spline == s) { r.from = From(r.from); r.to = To(r.to); }
            if (net.roadPaints != null) foreach (var r in net.roadPaints) if (r != null && r.spline == s) { r.from = From(r.from); r.to = To(r.to); }
            KaidoNodes.SyncSegments(net);
            var br = s < net.segments.Count ? net.segments[s].bridges : null;
            if (br != null) for (int i = 0; i < br.Count; i++) br[i] = new Vector2(Map(br[i].x), Map(br[i].y));
        }

        /// <summary>
        /// 描いた線の手ぶれをならす。中の点ごとに、両隣を結ぶ線からのずれ（水平）が 1.5m 以内なら、その中点の方へ寄せる。
        /// 寄せる（0.5）と押し戻す（-0.53）を交互に 2 回ずつ（Taubin のならし）: 寄せるだけだと曲線が内側へ縮み、動かさない端の所だけ膨らんで見える。
        /// 端の点（交差点につながる）は動かさない。閉じた輪（closed: 始点と終点が同じ交差点）は継ぎ目の点も輪の両隣でならす。高さは変えない。
        /// </summary>
        static void SmoothJitter(Spline sp, bool closed = false)
        {
            int n = sp.Count;
            if (n < 3) return;
            int m = closed ? n - 1 : n;   // 閉じた輪は最後の点が最初の点と同じなので除いて輪として扱う
            if (closed && m < 3) return;
            var pos = new Vector3[n];
            for (int k = 0; k < n; k++) pos[k] = (Vector3)sp[k].Position;
            var move = new bool[m];
            foreach (float f in new[] { 0.5f, -0.53f, 0.5f, -0.53f })
            {
                var cur = (Vector3[])pos.Clone();
                for (int k = 0; k < m; k++)
                {
                    if (!closed && (k == 0 || k == m - 1)) continue;
                    Vector3 prev = cur[(k - 1 + m) % m], next = cur[(k + 1) % m];
                    Vector3 off = cur[k] - (prev + next) * 0.5f; off.y = 0f;
                    if (f > 0f) move[k] = off.magnitude <= 1.5f;   // 寄せる回で決めた点だけを動かす（大きい曲がりはわざと引いた形）
                    if (!move[k]) continue;
                    pos[k] = new Vector3(cur[k].x - off.x * f, cur[k].y, cur[k].z - off.z * f);
                }
            }
            if (closed) pos[n - 1] = pos[0];
            for (int k = 0; k < n; k++)
            {
                if (!closed && (k == 0 || k == n - 1)) continue;
                var kn = sp[k]; kn.Position = (float3)pos[k]; sp.SetKnot(k, kn);
            }
        }

        /// <summary>
        /// 閉じた輪の点を、今の形の上で 1 周の長さを等分した位置に並べ直す（点の数は同じ。始点＝終点＝継ぎ目は動かさない）。
        /// 描き終わりの点は始点に合わせるので、その前の 1 区間だけ間隔が違い、継ぎ目のまわりだけ曲線がずれるのを防ぐ。
        /// </summary>
        static void Respace(Spline sp)
        {
            int n = sp.Count;
            if (n < 4) return;
            float len = sp.GetLength();
            if (len < 1f) return;
            var pts = new Vector3[n];
            for (int k = 0; k < n; k++)
                pts[k] = (Vector3)sp.EvaluatePosition(k == n - 1 ? 1f : sp.ConvertIndexUnit(len * k / (n - 1), PathIndexUnit.Distance, PathIndexUnit.Normalized));
            pts[n - 1] = pts[0];
            for (int k = 0; k < n; k++)
            {
                sp.SetTangentMode(k, TangentMode.AutoSmooth);
                var kn = sp[k]; kn.Position = (float3)pts[k]; sp.SetKnot(k, kn);
            }
        }

        /// <summary>
        /// 閉じた輪そのものが小さく（1 周の長さを円にした半径が、内側の縁がつぶれない最小半径 need の 2 倍未満）、曲がりの半径が need より
        /// 小さい所があるとき: 描いた輪に合う楕円（重心・向き・縦横比はそのまま）に点を置き直し、いちばん急な所（長い軸の端、半径 b²/a）が
        /// need になるまで広げる（最大 4 倍）。点の粗さで角ばった小さい輪も、なめらかに閉じた輪になる。継ぎ目は描き始めの向きの所、回る向きも描いたまま。
        /// 大きい輪の一部の急カーブ（8 の字の先など）では何もしない。
        /// </summary>
        static void WidenRing(KaidoNetwork net, Spline sp)
        {
            if (sp.Count < 4) return;
            float need = BrushMinRadius(net);
            float len = sp.GetLength();
            if (len / (2f * Mathf.PI) >= need * 2f) return;
            SmoothSeam(sp);   // 継ぎ目の折れを曲がりとして測らない
            if (MinCurveRadius(sp, true) >= need) return;
            // 輪の上の点（1 周を 64 等分）の重心と、広がりの向き（共分散の主軸）
            const int S = 64;
            var q = new Vector3[S];
            Vector2 c = Vector2.zero;
            for (int k = 0; k < S; k++) { q[k] = (Vector3)sp.EvaluatePosition(sp.ConvertIndexUnit(len * k / S, PathIndexUnit.Distance, PathIndexUnit.Normalized)); c += new Vector2(q[k].x, q[k].z); }
            c /= S;
            float sxx = 0f, szz = 0f, sxz = 0f, area = 0f;
            for (int k = 0; k < S; k++)
            {
                Vector2 d = new Vector2(q[k].x, q[k].z) - c, e = new Vector2(q[(k + 1) % S].x, q[(k + 1) % S].z) - c;
                sxx += d.x * d.x; szz += d.y * d.y; sxz += d.x * d.y; area += d.x * e.y - d.y * e.x;
            }
            sxx /= S; szz /= S; sxz /= S;
            float th = 0.5f * Mathf.Atan2(2f * sxz, sxx - szz);
            float tr = (sxx + szz) * 0.5f, df = Mathf.Sqrt(Mathf.Max(0f, (sxx - szz) * (sxx - szz) * 0.25f + sxz * sxz));
            float a = Mathf.Sqrt(2f * (tr + df)), b = Mathf.Sqrt(2f * Mathf.Max(1e-4f, tr - df));   // 楕円の上の点の分散は 半径²/2
            a = Mathf.Max(a, 0.5f); b = Mathf.Clamp(b, 0.5f, a);
            float f = Mathf.Clamp(need / (b * b / a), 1f, 4f);
            a *= f; b *= f;
            Vector2 u = new Vector2(Mathf.Cos(th), Mathf.Sin(th)), v = new Vector2(-u.y, u.x);
            // 継ぎ目（描き始め）の角度から、描いた向きに回る
            Vector2 s0 = new Vector2(q[0].x, q[0].z) - c;
            float ang0 = Mathf.Atan2(Vector2.Dot(s0, v) / b, Vector2.Dot(s0, u) / a), dir = area >= 0f ? 1f : -1f;
            int m = Mathf.Clamp(Mathf.CeilToInt(Mathf.PI * (a + b) / Mathf.Max(0.5f, net.brushSpacing)), 8, 24);
            float y = q[0].y;
            sp.Clear();
            for (int k = 0; k <= m; k++)
            {
                float t = ang0 + dir * 2f * Mathf.PI * (k % m) / m;
                Vector2 p = c + u * (Mathf.Cos(t) * a) + v * (Mathf.Sin(t) * b);
                sp.Add(new BezierKnot(new float3(p.x, y, p.y)), TangentMode.AutoSmooth);
            }
            SmoothSeam(sp);
            // 点を通る曲線は点の間で少し急になるので、測り直して足りない分だけもう一度広げる（広げた割合で曲がりの半径も広がる）
            float r2 = MinCurveRadius(sp, true);
            if (r2 < need && f * need / r2 <= 4.5f)
            {
                float g = need / r2;
                for (int k = 0; k < sp.Count; k++)
                {
                    var kn = sp[k]; Vector3 p0 = kn.Position;
                    kn.Position = new float3(c.x + (p0.x - c.x) * g, p0.y, c.y + (p0.z - c.y) * g);
                    sp.SetKnot(k, kn);
                }
                SmoothSeam(sp);
            }
            KaidoDiag.Hit("stroke.widenRing");
        }

        /// <summary>これから描く道の、内側の縁がつぶれない最小の曲がりの半径: 半幅＋ブラシの沿道（歩道など）の幅＋1m（KaidoNetwork.AutoMinRadius と同じ数え方）。</summary>
        static float BrushMinRadius(KaidoNetwork net)
        {
            float side = 0f;
            if (net.brushSides != null)
                foreach (var l in net.brushSides)
                {
                    if (l == null || l.type == KaidoNetwork.RoadsideType.Driveway) continue;
                    float w = l.type == KaidoNetwork.RoadsideType.Sidewalk ? (l.size > 0f ? l.size : 2.5f) + 0.2f
                        : l.type == KaidoNetwork.RoadsideType.ConcreteWall || l.type == KaidoNetwork.RoadsideType.SoundWall ? 0.5f : 0.3f;
                    side = Mathf.Max(side, Mathf.Max(0f, l.offset) + w);
                }
            return net.width * 0.5f + side + 1f;
        }

        /// <summary>曲線の曲がりの半径の最小（水平、1m おきの 3 点の外接円）。closed なら始点と終点をまたいでも測る。</summary>
        public static float MinCurveRadius(Spline sp, bool closed)
        {
            float len = sp.GetLength();
            if (len < 2f) return float.MaxValue;
            int n = Mathf.Max(12, Mathf.CeilToInt(len));
            var p = new Vector2[n + 1];
            for (int k = 0; k <= n; k++) { var q = (Vector3)sp.EvaluatePosition(sp.ConvertIndexUnit(len * k / n, PathIndexUnit.Distance, PathIndexUnit.Normalized)); p[k] = new Vector2(q.x, q.z); }
            float best = float.MaxValue;
            for (int k = closed ? 0 : 1; k < n; k++)
            {
                Vector2 a = p[k == 0 ? n - 1 : k - 1], b = p[k], c = p[k + 1];
                best = Mathf.Min(best, Circumradius(a, b, c));
            }
            return best;
        }

        public static float Circumradius(Vector2 a, Vector2 b, Vector2 c)
        {
            float cr = Mathf.Abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
            if (cr < 1e-6f) return float.MaxValue;
            return (b - a).magnitude * (c - b).magnitude * (a - c).magnitude / (2f * cr);
        }

        /// <summary>
        /// 点の最低間隔（ブラシの値）より近い隣どうしの点をまとめる（点が密集すると自動の接線で S 字に折れる）。
        /// 両端の点（交差点・端）と keep の位置の点（立体交差の坂の形を決める点）は残し、その相手の方を消す。どちらも残す点でなければ中点の 1 つにする。
        /// from..to（区間の始点からの距離 m）の外の点は触らない。
        /// </summary>
        public static void MergeCloseKnots(KaidoNetwork net, Spline sp, IList<Vector3> keep = null, float from = float.MinValue, float to = float.MaxValue)
        {
            float gap = net.brushMinKnotGap;
            if (gap <= 0f || sp.Count < 3) return;
            bool Kept(int i)
            {
                if (i == 0 || i == sp.Count - 1) return true;
                if (keep != null) foreach (var q in keep) if (Vector3.Distance((Vector3)sp[i].Position, q) < 0.05f) return true;
                return false;
            }
            for (int k = 1; k < sp.Count && sp.Count > 2;)
            {
                Vector3 a = sp[k - 1].Position, b = sp[k].Position;
                if (Flat(a, b) >= gap) { k++; continue; }
                float d0 = sp.ConvertIndexUnit(k - 1, PathIndexUnit.Knot, PathIndexUnit.Distance), d1 = sp.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance);
                bool ka = Kept(k - 1) || d0 < from || d0 > to, kb = Kept(k) || d1 < from || d1 > to;
                if (ka && kb) { k++; continue; }
                if (!ka && !kb) { var kn = sp[k - 1]; kn.Position = (float3)((a + b) * 0.5f); sp.SetKnot(k - 1, kn); sp.RemoveAt(k); }
                else sp.RemoveAt(kb ? k - 1 : k);
                k = Mathf.Max(1, k - 1);
            }
        }

        /// <summary>
        /// 交差点につながる端のすぐ隣の点を消す（点が 3 つ以上あるとき）: 2m 未満の点、または（枝 3 本以上の交差点で）8m 未満で道がそこで折り返す（120° より急）点。
        /// 交差点で分けて端を交差点へ寄せると、隣の点が交差点の向こうに残って道が折り返し、路面が潰れる。
        /// </summary>
        static void TrimNearEnds(KaidoNetwork net, int s, bool near = true)
        {
            var sp = net.splineContainer.Splines[s];
            foreach (bool end in new[] { true, false })
            {
                if (sp.Count < 3 || !HasArm(net, s, end)) continue;
                int e = end ? sp.Count - 1 : 0, nb = end ? sp.Count - 2 : 1;
                if (near && Flat((Vector3)sp[e].Position, (Vector3)sp[nb].Position) < 2f) { sp.RemoveAt(nb); continue; }
                // 折り返しを消すのは枝 3 本以上の交差点だけ（枝 2 本の継ぎ目・閉じた輪は継ぎ目の向きを固定しているので、点を消すと継ぎ目で折れる）
                KaidoNodes.FindArm(net, s, end, out var nd);
                if (nd == null || nd.arms.Count < 3) continue;
                while (sp.Count >= 3)
                {
                    e = end ? sp.Count - 1 : 0; nb = end ? sp.Count - 2 : 1; int nb2 = end ? sp.Count - 3 : 2;
                    Vector3 v1 = (Vector3)sp[nb].Position - (Vector3)sp[e].Position, v2 = (Vector3)sp[nb2].Position - (Vector3)sp[nb].Position;
                    v1.y = 0f; v2.y = 0f;
                    if (v1.magnitude >= 8f || v1.sqrMagnitude < 1e-6f || v2.sqrMagnitude < 1e-6f || Vector3.Angle(v1, v2) <= 120f) break;
                    sp.RemoveAt(nb);
                }
            }
        }

        /// <summary>
        /// 描いた線 s が、既にある交差点の舗装の中（枝の半幅＋1m 以内）を通り抜けていたら、そこで分けてその交差点に入れる
        /// （交差点を突っ切って引いた線が、交差点のそばの横切りとして素通りしないように）。同じ高さ（±8m）のものだけ。
        /// </summary>
        static List<int> JoinNodes(KaidoNetwork net, int s)
        {
            var container = net.splineContainer;
            var pieces = new List<int> { s };
            for (int guard = 0; guard < 16; guard++)
            {
                var sp = container.Splines[s];
                if (sp.Count < 2) break;
                float len = sp.GetLength();
                var P = Poly(sp);
                KaidoNetwork.Node best = null; float bestT = 2f;
                foreach (var n in net.nodes)
                {
                    bool mine = false; float r = 0f;
                    // 自分の端がつながっている交差点も相手にする（輪の継ぎ目を 8 の字で通り抜けるなど）。端の近くは下で除く
                    foreach (var a in n.arms) { if (a.spline == s) mine = true; r = Mathf.Max(r, net.SegmentWidth(a.spline) * 0.5f + 1f); }
                    if (n.arms.Count == 0) continue;
                    if (mine) r = Mathf.Max(r, net.SegmentWidth(s) * 0.5f + 1f);
                    float bd = r, bt = -1f;
                    foreach (var (p, t) in P)
                    {
                        float d = Flat(p, n.position);
                        if (d < bd && Mathf.Abs(p.y - n.position.y) <= 8f) { bd = d; bt = t; }
                    }
                    if (bt < 0f || bt * len < r || (1f - bt) * len < r) continue;   // 端の近くは描き終わり・描き始めの処理でつなぐ
                    if (bt < bestT) { bestT = bt; best = n; }
                }
                if (best == null) break;
                KaidoDiag.Hit("stroke.joinThroughNode");
                var nd2 = Split(net, s, bestT);
                int tail = container.Splines.Count - 1;
                foreach (var a in nd2.arms) best.arms.Add(a);
                net.nodes.Remove(nd2);
                foreach (var a in best.arms) SetEnd(container.Splines[a.spline], a.end, best.position);
                s = tail;
                pieces.Add(s);
            }
            return pieces;
        }

        /// <summary>
        /// 描いた線 s が自分自身と同じ高さ（±8m）で交わる所（8 の字など）を交差点にする: 2 か所で分けて、真ん中の輪と前後を 1 つの交差点（枝 4 本）に。
        /// 交わる 2 か所は線の上で半幅の 4 倍以上離れていること（急なカーブの内側の重なりは交わりとしない）。
        /// </summary>
        static List<int> SelfCrossings(KaidoNetwork net, int s)
        {
            var container = net.splineContainer;
            var pieces = new List<int> { s };
            for (int guard = 0; guard < 8; guard++)
            {
                var sp = container.Splines[s];
                if (sp.Count < 3) break;
                float len = sp.GetLength(), half = net.SegmentWidth(s) * 0.5f;
                var A = Poly(sp);
                float ta = -1f, tb = -1f;
                int atEnd = -1;   // 0 / 1: 始点 / 終点の所を線の途中が通る（交わりの片方が端）
                float endR = half * 2f + 2f;
                for (int i = 0; i + 1 < A.Count && ta < 0f; i++)
                    for (int j = i + 2; j + 1 < A.Count; j++)
                    {
                        if (!SegX(A[i].p, A[i + 1].p, A[j].p, A[j + 1].p, out float ua, out float ub)) continue;
                        float t1 = Mathf.Lerp(A[i].t, A[i + 1].t, ua), t2 = Mathf.Lerp(A[j].t, A[j + 1].t, ub);
                        if ((t2 - t1) * len < half * 4f + 4f) continue;
                        Vector3 p1 = Vector3.Lerp(A[i].p, A[i + 1].p, ua), p2 = Vector3.Lerp(A[j].p, A[j + 1].p, ub);
                        // 端の近くの交わり: 始点の近くと終点の近くどうし（輪の継ぎ目）は交わりではない。片方だけが端なら、線の途中がその端を通る
                        bool s1 = t1 * len < endR, e2 = (1f - t2) * len < endR;
                        if (s1 && e2) continue;
                        int endHit = s1 ? 0 : e2 ? 1 : -1;
                        if (endHit < 0 && (Flat(p1, A[0].p) < endR || Flat(p1, A[A.Count - 1].p) < endR)) continue;
                        if (Mathf.Abs(p1.y - p2.y) > 8f) continue;
                        if (KaidoGradeSep.OnBridge(net, s, t1 * len, len, 3f) || KaidoGradeSep.OnBridge(net, s, t2 * len, len, 3f)) continue;
                        ta = t1; tb = t2; atEnd = endHit; break;
                    }
                if (ta < 0f) break;
                if (atEnd >= 0)
                {
                    // 線の途中（端でない方）で分け、その点を端の交差点にまとめる（端が交差点に無ければ、端をその点へつなぐ）
                    KaidoDiag.Hit("stroke.selfCrossingEnd");
                    float tm = atEnd == 0 ? tb : ta;
                    var ndM = Split(net, s, tm);                 // s = [0, tm]、後ろ = [tm, 1]
                    int tail = container.Splines.Count - 1;
                    int es = atEnd == 0 ? s : tail; bool ee = atEnd == 1;
                    var endArm = KaidoNodes.FindArm(net, es, ee, out var ndE);
                    if (endArm != null && ndE != null && ndE != ndM)
                    {
                        foreach (var a in ndM.arms) ndE.arms.Add(a);
                        net.nodes.Remove(ndM);
                        ndM = ndE;
                    }
                    else if (endArm == null) ndM.arms.Add(KaidoNetwork.Arm.Create(es, ee));
                    foreach (var a in ndM.arms) SetEnd(container.Splines[a.spline], a.end, ndM.position);
                    pieces.Add(tail);
                    s = tail;
                    continue;
                }
                KaidoDiag.Hit("stroke.selfCrossing");
                float da = ta * len;
                var ndB = Split(net, s, tb);                 // s = [0, tb]、後ろ = [tb, 1]
                int after = container.Splines.Count - 1;
                var spA = container.Splines[s];
                float tA = spA.ConvertIndexUnit(Mathf.Min(da, spA.GetLength() - 0.5f), PathIndexUnit.Distance, PathIndexUnit.Normalized);
                var ndA = Split(net, s, tA);                 // s = [0, ta]、輪 = [ta, tb]（ndB の s の終点の枝は輪へ移る）
                int loop = container.Splines.Count - 1;
                foreach (var a in ndB.arms) ndA.arms.Add(a);
                net.nodes.Remove(ndB);
                foreach (var a in ndA.arms) SetEnd(container.Splines[a.spline], a.end, ndA.position);
                pieces.Add(loop); pieces.Add(after);
                s = after;
            }
            return pieces;
        }

        /// <summary>
        /// 閉じた輪の継ぎ目を滑らかにする: 始点と終点の接線を、継ぎ目をはさむ隣の点どうしを結ぶ向きにそろえる
        /// （自動の接線は端ごとに片側だけで決まるので、継ぎ目が尖る）。
        /// </summary>
        /// <summary>区間 s の両端のうち、枝 2 本だけの交差点（道なりの継ぎ目・閉じた輪）につながる端の接線を、相手とそろえる。</summary>
        static void SmoothJoints(KaidoNetwork net, int s)
        {
            var sps = net.splineContainer.Splines;
            foreach (bool end in new[] { false, true })
            {
                var arm = KaidoNodes.FindArm(net, s, end, out var nd);
                if (arm == null || nd == null || nd.arms.Count != 2) continue;
                var other = nd.arms[0] == arm ? nd.arms[1] : nd.arms[0];
                if (other.spline == s && other.end == end) continue;
                // 継ぎ目を通って向きがほぼ逆にならない（ヘアピンのように折り返さない）ときだけ
                var a = sps[s]; var b = sps[other.spline];
                Vector3 da = (Vector3)a[end ? a.Count - 1 : 0].Position - (Vector3)a[end ? a.Count - 2 : 1].Position;
                Vector3 db = (Vector3)b[other.end ? b.Count - 2 : 1].Position - (Vector3)b[other.end ? b.Count - 1 : 0].Position;
                da.y = db.y = 0f;
                // 60° より大きく折れる継ぎ目は角として残す。閉じた輪（自分どうしの継ぎ目）は角にしない（点の少ない小さい輪は継ぎ目で 60° より曲がる）
                if (other.spline != s && Vector3.Dot(da.normalized, db.normalized) < 0.5f) continue;
                SmoothJoint(a, end, b, other.end);
            }
        }

        static void SmoothSeam(Spline sp) => SmoothJoint(sp, true, sp, false);

        const float SpanRatio = 2.5f;   // 隣り合う点の間（区間）の長さの比の上限

        /// <summary>
        /// 隣り合う点の間の長さの比を SpanRatio 以内に保つ: 長い方の間に、自動（AutoSmooth）のまま点を足して等分する（両隣が直線なら直線の点）。
        /// 間隔が極端に違うと、自動の接線が長い側に合わせて長くなり、短い側で点の線が縦・横に行き過ぎる（急な坂の下で両隣の点より低くなる）。
        /// 点は今の線の上に置くので形はほとんど変わらず、接線は Splines が作り直す（手で動かしても自動のまま）。
        /// 短い方は点の最低間隔（brushMinKnotGap）より短く数えない。keep(区間, 点) が両端とも true の間（前からある所）と平行な区間には足さない。足した点の数を返す。
        /// </summary>
        public static int EvenSpans(KaidoNetwork net, int si, System.Func<int, int, bool> keep = null)
        {
            if (net == null || si < 0 || si >= net.splineContainer.Splines.Count || IsParallel(net, si)) return 0;
            var sp = net.splineContainer.Splines[si];
            float gap = Mathf.Max(0.5f, net.brushMinKnotGap);
            int added = 0;
            for (int guard = 0; guard < 200 && sp.Count >= 3; guard++)
            {
                int n = sp.Count, split = -1;
                var kd = new float[n];
                for (int k = 0; k < n; k++) kd[k] = sp.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance);
                for (int k = 0; k + 2 < n && split < 0; k++)
                {
                    float a = kd[k + 1] - kd[k], b = kd[k + 2] - kd[k + 1];
                    int lng = a > b ? k : k + 1;
                    float L = Mathf.Max(a, b), S = Mathf.Max(Mathf.Min(a, b), gap);
                    if (L <= S * SpanRatio || L * 0.5f < gap) continue;
                    if (keep != null && keep(si, lng) && keep(si, lng + 1)) continue;
                    split = lng;
                }
                if (split < 0) break;
                var pos = sp.EvaluatePosition(sp.CurveToSplineT(split + 0.5f));
                bool linear = sp.GetTangentMode(split) == TangentMode.Linear && sp.GetTangentMode(split + 1) == TangentMode.Linear;
                sp.Insert(split + 1, new BezierKnot(pos), linear ? TangentMode.Linear : TangentMode.AutoSmooth);
                added++;
            }
            return added;
        }

        /// <summary>
        /// 継いだ 2 本の端（a の aEnd 側と b の bEnd 側が同じ点）の接線を、継ぎ目をはさむ隣の点どうしを結ぶ向きにそろえる
        /// （自動の接線は端ごとに片側だけで決まるので、カーブの途中で継ぐと継ぎ目が折れる）。a と b が同じなら閉じた輪の継ぎ目。
        /// </summary>
        static void SmoothJoint(Spline a, bool aEnd, Spline b, bool bEnd)
        {
            if (a.Count < 2 || b.Count < 2) return;
            int ia = aEnd ? a.Count - 1 : 0, na = aEnd ? a.Count - 2 : 1;
            int ib = bEnd ? b.Count - 1 : 0, nb = bEnd ? b.Count - 2 : 1;
            if (ReferenceEquals(a, b) && a.Count < 3) return;
            float3 pa = a[na].Position, pb = b[nb].Position;   // 継ぎ目をはさむ隣の点（a 側・b 側）
            if (math.lengthsq(pb - pa) < 1e-6f) return;
            // 継ぎ目の点を、ほかの点の自動の接線（AutoSmooth）と同じ式で、継ぎ目が無い 1 本の曲線として前後の点から作る
            // （接線の長さが前後の点と食い違うと、継ぎ目の所だけ曲線が膨らむ）。前後は各区間の点の並びの向きで取る
            void Set(Spline s, int i, int nbr, float3 prev, float3 next)
            {
                var k = SplineUtility.GetAutoSmoothKnot(s[i].Position, prev, next, math.up(), KaidoSoftness.Standard);
                float f = s.GetAutoSmoothTension(i) / KaidoSoftness.Standard;   // 点の柔らかさ（KaidoSoftness と同じ規則）
                k.TangentIn *= f; k.TangentOut *= f;
                s.SetTangentMode(i, TangentMode.Broken);
                s.SetKnot(i, k);
            }
            if (aEnd) Set(a, ia, na, pa, pb); else Set(a, ia, na, pb, pa);
            if (bEnd) Set(b, ib, nb, pb, pa); else Set(b, ib, nb, pa, pb);
        }

        /// <summary>自分との交わり → 交差点の通り抜け → ほかの道との横切り の順に、分けた区間ごとに交差点にする。</summary>
        static List<int> ConnectCrossings(KaidoNetwork net, int s)
        {
            var res = new List<int>();
            foreach (int p in SelfCrossings(net, s))
                foreach (int q in JoinNodes(net, p)) res.AddRange(CrossOthers(net, q));
            JoinPassing(net, res);
            return res;
        }

        /// <summary>
        /// 描いた線（pieces）がつながる交差点の舗装の中（枝の半幅＋1.5m、FindCrossing が横切りに数えない所）で描いた線を横切るほかの道を、その交差点に入れる
        /// （JoinNodes の逆向き。入れないと、交差点の面を枝でない道が突き抜ける）。
        /// </summary>
        static void JoinPassing(KaidoNetwork net, List<int> pieces)
        {
            var container = net.splineContainer;
            for (int guard = 0; guard < 16; guard++)
            {
                bool done = false;
                var sps = container.Splines;   // 分けると区間が増える（Splines は取った時点の写し）
                foreach (var n in net.nodes)
                {
                    if (!n.arms.Exists(a => pieces.Contains(a.spline))) continue;
                    float r = 0f; foreach (var a in n.arms) r = Mathf.Max(r, net.SegmentWidth(a.spline) * 0.5f);
                    r += 1.5f;
                    for (int o = 0; o < sps.Count && !done; o++)
                    {
                        if (pieces.Contains(o) || sps[o].Count < 2 || n.arms.Exists(a => a.spline == o)) continue;
                        var B = PolyOf(sps[o]); float len = sps[o].GetLength();
                        bool crosses = false;
                        foreach (int pc in pieces)
                        {
                            if (pc < 0 || pc >= sps.Count || sps[pc].Count < 2 || crosses) continue;
                            var A = PolyOf(sps[pc]); float lenA = sps[pc].GetLength();
                            for (int i = 0; i + 1 < A.Count && !crosses; i++)
                                for (int j = 0; j + 1 < B.Count && !crosses; j++)
                                {
                                    if (!SegX(A[i].p, A[i + 1].p, B[j].p, B[j + 1].p, out float ua, out float ub)) continue;
                                    Vector3 pa = Vector3.Lerp(A[i].p, A[i + 1].p, ua), pb = Vector3.Lerp(B[j].p, B[j + 1].p, ub);
                                    float dy = Mathf.Abs(pa.y - pb.y);
                                    if (dy > 8f || Flat(n.position, pa) >= r) continue;
                                    // 立体交差は FindCrossing と同じ（橋の範囲で 2.5m 以上離れていれば横切りでない）
                                    if (dy >= 2.5f && (KaidoGradeSep.OnBridge(net, pc, Mathf.Lerp(A[i].t, A[i + 1].t, ua) * lenA, lenA, 3f) || KaidoGradeSep.OnBridge(net, o, Mathf.Lerp(B[j].t, B[j + 1].t, ub) * len, len, 3f))) continue;
                                    crosses = true;
                                }
                        }
                        if (!crosses) continue;
                        float bd = r, bt = -1f;
                        foreach (var (p, t) in B)
                        {
                            float d = Flat(p, n.position);
                            if (d < bd && Mathf.Abs(p.y - n.position.y) <= 8f) { bd = d; bt = t; }
                        }
                        if (bt < 0f || bt * len < r || (1f - bt) * len < r) continue;   // 端の近くは描き終わり・描き始めの処理でつなぐ
                        var nd2 = Split(net, o, bt);
                        foreach (var a in nd2.arms) n.arms.Add(a);
                        net.nodes.Remove(nd2);
                        foreach (var a in n.arms) SetEnd(container.Splines[a.spline], a.end, n.position);
                        done = true;
                    }
                    if (done) break;
                }
                if (!done) break;
            }
        }

        /// <summary>
        /// 描いた線 s が、ほかの道を同じ高さ（±2.5m）で横切っている所を交差点にする（両方をそこで分けて、4 本の枝の交差点）。
        /// 交差点のそば（10m）や、線の端どうしのつなぎ（描き終わりの処理）は除く。横切るたびに s の後ろの部分で続ける。
        /// </summary>
        static List<int> CrossOthers(KaidoNetwork net, int s)
        {
            var container = net.splineContainer;
            var pieces = new List<int> { s };
            for (int guard = 0; guard < 32; guard++)
            {
                var sp = container.Splines[s];
                if (sp.Count < 2) break;
                if (!FindCrossing(net, s, out int o, out float ts, out float to, out Vector3 at)) break;
                var nd = Split(net, o, to);                 // 横切られた道を分ける
                var nd2 = Split(net, s, ts);                // 描いた線を分ける（後ろの部分が新しい区間）
                int tail = container.Splines.Count - 1;
                // 2 つの交差点を 1 つに。位置と高さは横切られた道のもの（既存の道は動かさず、描いた道を寄せる）
                foreach (var a in nd2.arms) nd.arms.Add(a);
                net.nodes.Remove(nd2);
                foreach (var a in nd.arms) SetEnd(container.Splines[a.spline], a.end, nd.position);
                s = tail;
                pieces.Add(s);
            }
            return pieces;
        }

        /// <summary>
        /// 区間 s の、交差点につながる端の高さから、最大勾配（ブラシの値）の円すいに収まるように点の高さを寄せる。0 なら上限なしで寄せない（テレインの上では描き終わりの FollowTerrain が端から JoinBlend の長さでなめらかに寄せる）。
        /// 端から離れるほど許す差が広がるので、遠くの点は動かない。
        /// 高さは描く点と同じ地面（テレインの表面＋BrushHeight）からの高さで比べる（端と点の両方の下にテレインがあるとき）。
        /// 地面に沿った端なら、地面に置いた点は急な坂でも動かない。
        /// </summary>
        // ---- 交差点の手前の緩和区間（道路構造令: 交差点の前後は縦断勾配を緩くする） ----
        // 枝 3 本以上の交差点につながる区間の端から「枝のいちばん広い幅の半分 + LandLength」は、端の高さから LandGrade 以内の踊り場。
        // 踊り場で足りなくなった高さは区間の残りへ配り直す（上限 g があって収まらないときは踊り場を短くする）。
        // 踊り場の端の勾配の変わり目は、高さの変え分を ±LandCurve でならしてなめらかにする（縦断曲線）。
        // 描く処理（RampToNodes）とテレインに沿わせる縦の形（KaidoTerrainTool.ProfileOf）は、どちらも LandLengthAt と LandProfile を使う
        internal const float LandLength = 6f, LandGrade = 0.025f, LandCurve = 4f;

        /// <summary>区間 s の端（end）の踊り場の長さ。交差点が枝 3 本以上でなければ 0。上限 g があって反対の端まで（高さの差 rise、長さ total）収まらないときは短くする（上限を守る）。</summary>
        internal static float LandLengthAt(KaidoNetwork net, int s, bool end, float total, float rise, float g)
        {
            if (KaidoNodes.FindArm(net, s, end, out var node) == null || node == null || node.arms.Count < 3) return 0f;
            float w = 0f; foreach (var a in node.arms) w = Mathf.Max(w, net.SegmentWidthAtEnd(a.spline, a.end) * 0.5f);
            float L = Mathf.Min(w + LandLength, total * 0.5f);
            if (g > LandGrade) L = Mathf.Clamp((g * total - rise) / (g - LandGrade), 0f, L);
            return L;
        }

        /// <summary>
        /// 縦断 y（d は端からの距離、昇順でなくてよい。端の高さ y0、区間の長さ D）に踊り場（長さ L）を入れる。
        /// 踊り場の中は端の高さから LandGrade 以内に収め、踊り場の端で足りない高さ（元の高さとの差）は、その先の区間の残りへ smoothstep で減らしながら配る
        /// （元の勾配に、残りの長さで割った分が足される）。最後に高さの変え分を ±LandCurve でならす（踊り場の端の勾配の変わり目が縦断曲線になる）。端の点は動かさない。
        /// 描く処理（RampToNodes）とテレインに沿わせる縦の形（KaidoTerrainTool.ProfileOf）の両方がこれを使う。
        /// </summary>
        internal static void LandProfile(float[] d, float[] y, float y0, float L, float D)
        {
            int n = d.Length;
            if (L <= 0f || n < 2) return;
            // 踊り場の端の元の高さ（距離で補間）
            float yL = float.NaN, best = float.MaxValue;
            for (int i = 0; i < n; i++) for (int j = 0; j < n; j++)
            {
                if (float.IsNaN(y[i]) || float.IsNaN(y[j]) || d[i] > L || d[j] < L) continue;
                float span = d[j] - d[i];
                if (span < best) { best = span; yL = span < 1e-4f ? y[i] : Mathf.Lerp(y[i], y[j], (L - d[i]) / span); }
            }
            if (float.IsNaN(yL)) return;
            float lack = yL - Mathf.Clamp(yL, y0 - LandGrade * L, y0 + LandGrade * L);
            var dy = new float[n];
            for (int i = 0; i < n; i++)
            {
                if (float.IsNaN(y[i])) continue;
                float t = d[i] <= L ? Mathf.Clamp(y[i], y0 - LandGrade * d[i], y0 + LandGrade * d[i])
                    : y[i] - lack * (1f - Mathf.SmoothStep(0f, 1f, (d[i] - L) / Mathf.Max(1e-3f, D - L)));
                dy[i] = y[i] - t;
            }
            for (int i = 0; i < n; i++)
            {
                if (float.IsNaN(y[i]) || d[i] < 1e-4f) continue;
                float sum = 0f, ws = 0f;
                for (int j = 0; j < n; j++)
                {
                    if (float.IsNaN(y[j])) continue;
                    float w = 1f - Mathf.Abs(d[j] - d[i]) / LandCurve;
                    if (w <= 0f) continue;
                    sum += w * dy[j]; ws += w;
                }
                float m = ws > 0f ? sum / ws : dy[i];
                y[i] -= Mathf.Lerp(dy[i], m, Mathf.Clamp01(d[i] / LandCurve));   // 端のそばはならさない（端の点の高さを保つ）
            }
        }

        static void RampToNodes(KaidoNetwork net, int s)
        {
            var sp = net.splineContainer.Splines[s];
            if (sp.Count < 2) return;
            float g = net.brushMaxGrade;   // 0 なら上限なし
            var dist = new float[sp.Count];
            var ground = new float[sp.Count];   // 点の下の地面（テレインが無ければ NaN）
            for (int k = 1; k < sp.Count; k++) dist[k] = dist[k - 1] + Flat((Vector3)sp[k - 1].Position, (Vector3)sp[k].Position);
            for (int k = 0; k < sp.Count; k++)
            {
                Vector3 w = net.transform.TransformPoint((Vector3)sp[k].Position);
                float t = KaidoTerrainTool.TerrainY(w);
                ground[k] = float.IsNaN(t) ? float.NaN : net.transform.InverseTransformPoint(new Vector3(w.x, t + BrushHeight, w.z)).y;   // Lift と同じ高さ
            }
            float total = dist[sp.Count - 1];
            foreach (bool end in new[] { false, true })
            {
                if (!HasArm(net, s, end)) continue;
                int e = end ? sp.Count - 1 : 0, o = end ? 0 : sp.Count - 1;
                // 交差点の手前の踊り場（描いた点の高さそのもの）
                float L = LandLengthAt(net, s, end, total, Mathf.Abs(sp[o].Position.y - sp[e].Position.y), g);
                if (L > 0f)
                {
                    var ds = new float[sp.Count]; var ys = new float[sp.Count];
                    for (int k = 0; k < sp.Count; k++) { ds[k] = Mathf.Abs(dist[k] - dist[e]); ys[k] = sp[k].Position.y; }
                    LandProfile(ds, ys, sp[e].Position.y, L, total);
                    for (int k = 0; k < sp.Count; k++) { if (k == e || Mathf.Abs(ys[k] - sp[k].Position.y) < 1e-4f) continue; var kn = sp[k]; kn.Position = new float3(kn.Position.x, ys[k], kn.Position.z); sp.SetKnot(k, kn); }
                }
                if (g <= 0f) continue;
                for (int k = 0; k < sp.Count; k++)
                {
                    if (k == e) continue;
                    float d = Mathf.Abs(dist[k] - dist[e]);
                    var kn = sp[k];
                    bool onGround = !float.IsNaN(ground[k]) && !float.IsNaN(ground[e]);
                    float y0 = sp[e].Position.y - (onGround ? ground[e] - ground[k] : 0f);   // 端の地面からの高さを、点の地面の上に移す
                    float y = Mathf.Clamp(kn.Position.y, y0 - g * d, y0 + g * d);
                    if (Mathf.Abs(y - kn.Position.y) < 1e-4f) continue;
                    kn.Position = new float3(kn.Position.x, y, kn.Position.z);
                    sp.SetKnot(k, kn);
                }
            }
        }

        /// <summary>
        /// 上を通す: 描いた線 s が横切るほかの道（高さを問わない。s がつながる交差点のそば 10m は除く）の上を、橋で越える。
        /// 低ければ KaidoGradeSep.Separate で持ち上げ（下の道から 6m、坂は最大勾配）、もう十分高ければ交わる所の前後を橋の範囲にする。
        /// s がつながる交差点に近すぎて上がりきれない交わりは、同じ高さの交差点にする（CrossOthers）。返り値は分けた区間（s を含む）。
        /// </summary>
        static List<int> OverCrossings(KaidoNetwork net, int s)
        {
            var sps = net.splineContainer.Splines;
            var A = Poly(sps[s]);
            float ax0 = float.MaxValue, ax1 = float.MinValue, az0 = float.MaxValue, az1 = float.MinValue;
            foreach (var (p, _) in A) { ax0 = Mathf.Min(ax0, p.x); ax1 = Mathf.Max(ax1, p.x); az0 = Mathf.Min(az0, p.z); az1 = Mathf.Max(az1, p.z); }
            var found = new List<(int o, Vector3 at)>();
            for (int o = 0; o < sps.Count; o++)
            {
                if (o == s || sps[o].Count < 2) continue;
                var ob = KaidoGenerator.CurveBoxMemo(sps[o]);   // 範囲の重ならない区間とは交わらない
                if (ob.max.x < ax0 - 0.01f || ob.min.x > ax1 + 0.01f || ob.max.z < az0 - 0.01f || ob.min.z > az1 + 0.01f) continue;
                var B = PolyOf(sps[o]);
                for (int i = 0; i + 1 < A.Count; i++)
                    for (int j = 0; j + 1 < B.Count; j++)
                    {
                        if (!SegX(A[i].p, A[i + 1].p, B[j].p, B[j + 1].p, out float ua, out _)) continue;
                        Vector3 pa = Vector3.Lerp(A[i].p, A[i + 1].p, ua);
                        // 描いた線がつながる交差点のそばは、そこでつながっているので越えない（ほかの道の交差点のそばは越える）
                        bool nearNode = false;
                        foreach (var n in net.nodes) if (Flat(n.position, pa) < 10f && n.arms.Exists(a => a.spline == s)) { nearNode = true; break; }
                        if (!nearNode) found.Add((o, pa));
                    }
            }
            KaidoNodes.SyncSegments(net);
            bool join = false;
            foreach (var (o, at) in found)
            {
                if (KaidoGradeSep.Separate(net, s, o, at, out bool tooClose)) continue;
                if (tooClose) { join = true; continue; }
                // もう十分高い: 交わる所の前後（下の道の半幅＋6m）を橋の範囲に
                var sp = sps[s]; float len = sp.GetLength();
                if (len < 1e-3f) continue;
                SplineUtility.GetNearestPoint(sp, (float3)at, out _, out float t);
                float flat = net.SegmentMaxWidth(o) * 0.5f + 6f;
                if (!KaidoGradeSep.OnBridge(net, s, t * len, len)) KaidoGradeSep.AddBridge(net.segments[s], t - flat / len, t + flat / len);
            }
            // 持ち上げた所・橋の所は高さが離れているので CrossOthers はつながない（橋の範囲で 2.5m 以上）。残った低い交わりだけ交差点になる
            return join ? CrossOthers(net, s) : new List<int> { s };
        }

        /// <summary>高架: 区間 s のうち、地面から 2m 以上浮いている所を橋の範囲にする（つないだ端の坂の低い所は地面の道のまま）。</summary>
        /// <summary>
        /// world の真下の地面の高さ: テレイン。無ければ真下のコライダー（道路網の物を除く）。それも無ければ道路網の高さ（何も無い所の地面）。
        /// </summary>
        static float GroundY(KaidoNetwork net, Vector3 world)
        {
            float g = KaidoTerrainTool.TerrainY(world);
            if (!float.IsNaN(g)) return g;
            float best = float.NegativeInfinity;
            foreach (var h in Physics.RaycastAll(world + Vector3.up * 0.01f, Vector3.down, 10000f))
                if (h.collider != null && h.collider.GetComponentInParent<KaidoNetwork>() == null && h.point.y > best) best = h.point.y;
            return float.IsNegativeInfinity(best) ? net.transform.position.y : best;
        }

        static void Viaduct(KaidoNetwork net, int s)
        {
            KaidoNodes.SyncSegments(net);
            var sp = net.splineContainer.Splines[s];
            float len = sp.GetLength();
            if (len < 1f) return;
            int n = Mathf.CeilToInt(len / 2f);
            float runStart = -1f;
            for (int k = 0; k <= n; k++)
            {
                float t = k / (float)n;   // 橋の範囲は長さの割合（点の番号の割合ではない）
                Vector3 w = net.transform.TransformPoint((Vector3)sp.EvaluatePosition(sp.ConvertIndexUnit(t * len, PathIndexUnit.Distance, PathIndexUnit.Normalized)));
                bool high = w.y - GroundY(net, w) >= 2f;
                if (high && runStart < 0f) runStart = t;
                if ((!high || k == n) && runStart >= 0f)
                {
                    float e = high ? 1f : t;
                    if ((e - runStart) * len >= 4f) KaidoGradeSep.AddBridge(net.segments[s], runStart, e);
                    runStart = -1f;
                }
            }
        }

        /// <summary>
        /// 橋に続けて引いた道: 橋につないだ端（その交差点・継ぎ目の向こうの区間が端まで橋）と、橋の端から延ばした所（oldEnd: 延ばす前の端の点。ローカル）から、
        /// 地面（GroundY）より KaidoGradeSep.BridgeAbove 以上高い間は橋の範囲を続ける（地面に付くまで欄干・桁・橋脚が付き、路面だけが宙に浮かない）。
        /// </summary>
        static void ContinueBridges(KaidoNetwork net, int s, Vector3? oldEnd)
        {
            KaidoNodes.SyncSegments(net);
            var sps = net.splineContainer.Splines;
            if (s < 0 || s >= sps.Count || s >= net.segments.Count) return;
            var sp = sps[s];
            float len = sp.GetLength();
            if (len < 1f) return;
            var starts = new List<(float d, int dir)>();   // 始める所と進む向き（区間の距離が増える +1 / 減る -1）
            foreach (bool end in new[] { false, true })
            {
                if (KaidoNodes.FindArm(net, s, end, out var node) == null || node == null) continue;
                foreach (var a in node.arms)
                {
                    if ((a.spline == s && a.end == end) || a.spline < 0 || a.spline >= sps.Count) continue;
                    float la = sps[a.spline].GetLength();
                    float reach = node.arms.Count >= 3 ? Mathf.Max(3f, net.SegmentMaxWidth(a.spline)) : 1.5f;   // 交差点は口から先が面
                    if (!KaidoGradeSep.OnBridge(net, a.spline, a.end ? la : 0f, la, reach)) continue;
                    starts.Add((end ? len : 0f, end ? -1 : 1));
                    break;
                }
            }
            if (oldEnd.HasValue)
            {
                SplineUtility.GetNearestPoint(sp, (float3)oldEnd.Value, out var np, out float t);
                float d = t * len;
                // 延ばす前の端の片側だけが橋（橋の端まで延ばす前の道）なら、橋でない側（延ばした所）へ
                bool back = KaidoGradeSep.OnBridge(net, s, d - 2f, len, 1.5f), fwd = KaidoGradeSep.OnBridge(net, s, d + 2f, len, 1.5f);
                if (Flat((Vector3)np, oldEnd.Value) < 0.5f && back != fwd)
                {
                    // 始めるのは今の橋の範囲の端から（近い点で測った d から始めると、範囲との間に細い隙間が残って 2 つの橋になる）
                    int dir = back ? 1 : -1;
                    foreach (var r in net.segments[s].bridges ?? new List<Vector2>())
                    {
                        float edge = (dir > 0 ? r.y : r.x) * len;
                        if (Mathf.Abs(edge - d) < 2f) { d = edge; break; }
                    }
                    starts.Add((d, dir));
                }
            }
            // 地面から上げて引いた道（高架にしない）は、上げた高さまで下りた所で橋を終える（そこから先は上げた道）
            float above = Mathf.Max(KaidoGradeSep.BridgeAbove, !BrushViaduct && BrushHeight > 0f ? BrushHeight + 0.5f : 0f);
            foreach (var (d0, dir) in starts)
            {
                float last = float.NaN;
                for (float x = d0; x >= -1e-3f && x <= len + 1e-3f; x += dir)
                {
                    float xc = Mathf.Clamp(x, 0f, len);
                    Vector3 w = net.transform.TransformPoint((Vector3)sp.EvaluatePosition(sp.ConvertIndexUnit(xc, PathIndexUnit.Distance, PathIndexUnit.Normalized)));
                    if (w.y - GroundY(net, w) < above) break;
                    last = xc;
                }
                if (float.IsNaN(last) || Mathf.Abs(last - d0) < 1f) continue;
                KaidoGradeSep.AddBridge(net.segments[s], Mathf.Min(d0, last) / len, Mathf.Max(d0, last) / len);
                KaidoDiag.Hit("stroke.bridgeOn");
            }
        }

        static bool FindCrossing(KaidoNetwork net, int s, out int other, out float ts, out float to, out Vector3 at)
        {
            other = -1; ts = to = 0f; at = default;
            var sps = net.splineContainer.Splines;
            var A = Poly(sps[s]);
            // 描いた線の折れ線の範囲（XZ）。曲線の範囲（点と制御点の箱）が重ならない区間とは交わらないので見ない
            float ax0 = float.MaxValue, ax1 = float.MinValue, az0 = float.MaxValue, az1 = float.MinValue;
            foreach (var (p, _) in A) { ax0 = Mathf.Min(ax0, p.x); ax1 = Mathf.Max(ax1, p.x); az0 = Mathf.Min(az0, p.z); az1 = Mathf.Max(az1, p.z); }
            float best = float.MaxValue;
            for (int o = 0; o < sps.Count; o++)
            {
                if (o == s || sps[o].Count < 2) continue;
                var ob = KaidoGenerator.CurveBoxMemo(sps[o]);
                if (ob.max.x < ax0 - 0.01f || ob.min.x > ax1 + 0.01f || ob.max.z < az0 - 0.01f || ob.min.z > az1 + 0.01f) continue;
                var B = PolyOf(sps[o]);
                // 描いた線の範囲に掛かる辺だけ（掛からない辺は描いた線のどの辺とも交わらない。見る順は前と同じ）
                var near = new List<int>();
                for (int j = 0; j + 1 < B.Count; j++)
                {
                    Vector3 b0 = B[j].p, b1 = B[j + 1].p;
                    if (Mathf.Max(b0.x, b1.x) < ax0 - 0.01f || Mathf.Min(b0.x, b1.x) > ax1 + 0.01f || Mathf.Max(b0.z, b1.z) < az0 - 0.01f || Mathf.Min(b0.z, b1.z) > az1 + 0.01f) continue;
                    near.Add(j);
                }
                if (near.Count == 0) continue;
                for (int i = 0; i + 1 < A.Count; i++)
                    foreach (int j in near)
                    {
                        if (!SegX(A[i].p, A[i + 1].p, B[j].p, B[j + 1].p, out float ua, out float ub)) continue;
                        Vector3 pa = Vector3.Lerp(A[i].p, A[i + 1].p, ua), pb = Vector3.Lerp(B[j].p, B[j + 1].p, ub);
                        // 立体交差: 高さが 8m 以上離れている（ブラシは自分から橋を作らないので、最大勾配で高さを抑えた分のずれ（数 m）は
                        // 同じ高さの道とみなす）、またはどちらかが橋の範囲で高さが 2.5m 以上離れている（橋の上を同じ高さで横切ったら交差点にする。
                        // つながないと路面どうしが突き抜ける）
                        if (Mathf.Abs(pa.y - pb.y) > 8f) continue;
                        float tAa = Mathf.Lerp(A[i].t, A[i + 1].t, ua), tBb = Mathf.Lerp(B[j].t, B[j + 1].t, ub);
                        if (Mathf.Abs(pa.y - pb.y) >= 2.5f && (KaidoGradeSep.OnBridge(net, s, tAa * sps[s].GetLength(), sps[s].GetLength(), 3f) || KaidoGradeSep.OnBridge(net, o, tBb * sps[o].GetLength(), sps[o].GetLength(), 3f))) continue;
                        bool nearNode = false;
                        // 交差点の舗装の中（枝の半幅＋1.5m）の交わりは数えない（そこを通る線は JoinNodes でその交差点に入れる。分けた端どうしもそこで出会う）。舗装の外なら近くても別の交差点にする
                        foreach (var n in net.nodes) { float r = 0f; foreach (var a in n.arms) r = Mathf.Max(r, net.SegmentWidth(a.spline) * 0.5f); if (Flat(n.position, pa) < r + 1.5f) { nearNode = true; break; } }
                        if (nearNode) continue;
                        float tA = Mathf.Lerp(A[i].t, A[i + 1].t, ua);
                        if (tA < best) { best = tA; other = o; ts = tA; to = Mathf.Lerp(B[j].t, B[j + 1].t, ub); at = pa; }
                    }
            }
            return other >= 0;
        }

        // ほかの区間の折れ線の覚え（点が同じなら同じ折れ線。描き終わりの横切りの探索で同じ区間を何度も測らない）
        static readonly Dictionary<Spline, (int[] bits, List<(Vector3 p, float t)> poly)> polyMemo = new Dictionary<Spline, (int[] bits, List<(Vector3 p, float t)> poly)>();

        /// <summary>Poly と同じ折れ線（覚えがあればそれ。返した一覧は変えないこと）。</summary>
        static List<(Vector3 p, float t)> PolyOf(Spline sp)
        {
            var bits = KaidoGenerator.KnotBits(sp);
            if (polyMemo.TryGetValue(sp, out var m) && KaidoGenerator.SameBits(m.bits, bits)) return m.poly;
            var poly = Poly(sp);
            if (polyMemo.Count > 4096) polyMemo.Clear();
            polyMemo[sp] = (bits, poly);
            return poly;
        }

        static List<(Vector3 p, float t)> Poly(Spline sp)
        {
            float len = sp.GetLength();
            int n = Mathf.Max(2, Mathf.CeilToInt(len / 1f) + 1);
            var res = new List<(Vector3, float)>(n);
            for (int k = 0; k < n; k++) { float t = k / (float)(n - 1); res.Add(((Vector3)sp.EvaluatePosition(t), t)); }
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
            return t >= 0f && t <= 1f && u >= 0f && u <= 1f;
        }

        static void SetEnd(Spline sp, bool end, Vector3 pos)
        {
            int i = end ? sp.Count - 1 : 0;
            var k = sp[i]; k.Position = pos; sp.SetKnot(i, k);
        }

        // ---- シーンビュー ----

        static bool Pick(KaidoNetwork net, Vector2 mouse, out Vector3 world)
        {
            if (HandleUtility.PlaceObject(mouse, out world, out _)) return true;
            float y = net.transform.position.y;
            if (current >= 0) y = net.transform.TransformPoint(EndKnot(net, current, !prepend)).y;
            var ray = HandleUtility.GUIPointToWorldRay(mouse);
            var plane = new Plane(Vector3.up, new Vector3(0, y, 0));
            if (plane.Raycast(ray, out float enter)) { world = ray.GetPoint(enter); return true; }
            return false;
        }

        /// <summary>クリックした位置に最も近い区間の、その位置へ横断歩道を追加する。</summary>
        public static bool AddCrosswalkAt(KaidoNetwork net, Vector3 world)
        {
            Vector3 local = net.transform.InverseTransformPoint(world);
            int s = NearestSpline(net, local, out float t, out float dist);
            if (s < 0 || dist > net.SegmentWidth(s) * 0.5f + 1f) return false;
            float len = net.splineContainer.Splines[s].GetLength();
            float d = t * len;
            float need = net.intersection.crosswalkLength + 2f;
            if (d < need || len - d < need) return false; // 端に近すぎる
            Record(net, "Add crosswalk");
            // クリック位置でスプラインを割り、継ぎ目のノードに横断歩道を持たせる（2 本とも道なり）
            var node = Split(net, s, t, true);
            node.crosswalk = true;
            node.stopLines = node.diamond = node.warningText = true;
            foreach (var a in node.arms) { a.SetKind(KaidoNetwork.ArmKind.Through); a.crosswalk = false; }
            Dirty(net);
            KaidoGenerator.RegenerateChanged(net);
            return true;
        }

        /// <summary>信号を置ける交差点（枝 3 本以上）のうち world に最も近い物。中心からつながる道の幅より離れていたら -1。</summary>
        public static int SignalNodeAt(KaidoNetwork net, Vector3 world)
        {
            Vector3 local = net.transform.InverseTransformPoint(world);
            int best = -1; float bd = float.MaxValue;
            for (int i = 0; i < net.nodes.Count; i++)
            {
                var n = net.nodes[i];
                if (n.arms.Count < 3) continue;
                float reach = 2f;
                foreach (var a in n.arms) reach = Mathf.Max(reach, net.SegmentWidth(a.spline));
                float d = Flat(local, n.position);
                if (d <= reach && d < bd) { bd = d; best = i; }
            }
            return best;
        }

        /// <summary>
        /// クリックした位置の交差点に信号（固定周期）を置き、その交差点を選ぶ（Inspector の道具の列の下に信号の設定が出る）。
        /// もう信号がある交差点は選ぶだけ。外すときは出てきた「信号」を「なし」にする（横断歩道を置く道具と同じ）。
        /// </summary>
        public static bool AddSignalAt(KaidoNetwork net, Vector3 world)
        {
            int i = SignalNodeAt(net, world);
            if (i < 0) return false;
            var node = net.nodes[i];
            if (node.signal == null || node.signal.mode == KaidoNetwork.SignalMode.None)
            {
                Record(net, "Add signal");
                if (node.signal == null) node.signal = new KaidoNetwork.NodeSignal();
                node.signal.mode = KaidoNetwork.SignalMode.Fixed;
                Dirty(net);
                KaidoGenerator.RegenerateChanged(net);
            }
            KaidoSceneLabels.Pick(net, i, -1);
            return true;
        }

        /// <summary>信号を置く道具: 交差点にカーソルを乗せると輪が出る（置けない所は赤）。クリックで置く。Esc で終了。</summary>
        static void SignalGUI(KaidoNetwork net, SceneView view, Event e, int id)
        {
            bool h = Pick(net, e.mousePosition, out Vector3 w);
            int ni = h ? SignalNodeAt(net, w) : -1;
            if (e.type == EventType.Repaint && h)
            {
                if (ni >= 0)
                {
                    var n = net.nodes[ni];
                    float r = 2f;
                    foreach (var a in n.arms) r = Mathf.Max(r, net.SegmentWidth(a.spline) * 0.5f);
                    Handles.color = new Color(0.2f, 1f, 0.4f, 0.9f);
                    Handles.DrawWireDisc(net.transform.TransformPoint(n.position) + Vector3.up * 0.3f, Vector3.up, r + 1f, 4f);
                }
                else
                {
                    Handles.color = new Color(1f, 0.3f, 0.3f, 0.6f);
                    Handles.DrawWireDisc(w, Vector3.up, 1f);
                }
            }
            if (e.type == EventType.MouseMove) view.Repaint();
            if (e.GetTypeForControl(id) == EventType.MouseDown && e.button == 0 && !e.alt && ni >= 0)
            {
                GUIUtility.hotControl = id;
                AddSignalAt(net, w);
                e.Use();
            }
            if (e.GetTypeForControl(id) == EventType.MouseUp && GUIUtility.hotControl == id) { GUIUtility.hotControl = 0; e.Use(); }
        }

        /// <summary>
        /// 区間を world の位置で 2 本に分ける（枝 2 本のつなぎ目ができる）。分けたあとは区間ごとに幅・車線数などを変えられる。
        /// 端に近すぎる（2m 未満）・道路から外れている・平行な区間（親に従う）なら false。
        /// </summary>
        public static bool SplitAt(KaidoNetwork net, Vector3 world)
        {
            Vector3 local = net.transform.InverseTransformPoint(world);
            int s = NearestSpline(net, local, out float t, out float dist);
            if (s < 0 || dist > net.SegmentMaxWidth(s) * 0.5f + 1f || IsParallel(net, s)) return false;
            float len = net.splineContainer.Splines[s].GetLength();
            float d = t * len;
            if (d < 2f || len - d < 2f) return false;
            Record(net, "Split road");
            Split(net, s, t, true);
            Dirty(net);
            KaidoGenerator.RegenerateChanged(net);
            return true;
        }

        // ---- 道の消しゴム ----

        static int eraseSpline = -1;
        static float eraseA, eraseB;
        static readonly List<(int s, float a, float b)> eraseDone = new List<(int, float, float)>();

        /// <summary>
        /// 区間 s の割合 a..b を消す。全部なら区間ごと消し、途中なら両端で分けて間の区間を消す。消したあとに枝が 1 本以下になった交差点は消す
        /// （枝 2 本になった交差点は継ぎ目、3 本は T 字のまま）。沿道・橋の範囲は分けたときに残る側へ付け替わり、消した範囲の分は消える。
        /// 平行な区間（上下線の片側など）が付いていれば、同じ割合の範囲を一緒に消す。
        /// </summary>
        public static void EraseRange(KaidoNetwork net, int s, float a, float b)
        {
            var container = net.splineContainer;
            if (s < 0 || s >= container.Splines.Count) return;
            KaidoNodes.SyncSegments(net);
            a = Mathf.Clamp01(Mathf.Min(a, b)); b = Mathf.Clamp01(Mathf.Max(a, b));
            float len = container.Splines[s].GetLength();
            if ((b - a) * len < 0.5f) return;
            // 平行な子は、親の点（ワールド）で範囲を覚えておき、親を消したあとに消す
            var kids = new List<(Vector3 pa, Vector3 pb, Vector3 mid)>();
            for (int i = 0; i < net.segments.Count; i++)
                if (net.segments[i] != null && net.segments[i].parallelOf == s && i < container.Splines.Count)
                {
                    var ks = container.Splines[i];
                    kids.Add(((Vector3)ks.EvaluatePosition(a), (Vector3)ks.EvaluatePosition(b), (Vector3)ks.EvaluatePosition((a + b) * 0.5f)));
                }
            int target = s;
            const float eps = 0.02f;
            float cutA = a * len, cutB = b * len;
            bool startCut = cutA > 2f, endCut = len - cutB > 2f;   // 端から 2m 以内は端まで消す
            if (endCut)
            {
                Split(net, target, b);                                  // target = [0, b]、新しい区間 = [b, 1]
            }
            if (startCut)
            {
                float lenNow = container.Splines[target].GetLength();
                float tA = Mathf.Clamp01(cutA / Mathf.Max(1e-3f, lenNow));
                Split(net, target, tA);                                 // target = [0, a]、新しい区間 = [a, b]（末尾）
                target = container.Splines.Count - 1;
            }
            RemoveSplineQuiet(net, target);
            net.nodes.RemoveAll(n => n.arms.Count <= 1);
            foreach (var k in kids)
            {
                int ks = NearestSpline(net, k.mid, out _, out float dist);
                if (ks < 0 || dist > 2f) continue;
                var sp = container.Splines[ks];
                SplineUtility.GetNearestPoint(sp, (float3)k.pa, out _, out float ta);
                SplineUtility.GetNearestPoint(sp, (float3)k.pb, out _, out float tb);
                EraseRange(net, ks, ta, tb);
            }
            _ = eps;
        }

        static void RemoveSplineQuiet(KaidoNetwork net, int index)
        {
            net.splineContainer.RemoveSplineAt(index);
            KaidoNodes.OnSplineRemoved(net, index);
        }

        /// <summary>道の消しゴム: 道路の上をドラッグでなぞった範囲を消す（交差点を越えたらつながる区間でも続ける）。Esc で終了。</summary>
        static void EraseGUI(KaidoNetwork net, SceneView view, Event e, int id)
        {
            bool h = Pick(net, e.mousePosition, out Vector3 w);
            Vector3 local = net.transform.InverseTransformPoint(w);
            float nt = 0f, nd = float.MaxValue;
            int ns = h ? NearestSpline(net, local, out nt, out nd) : -1;
            bool onRoad = ns >= 0 && nd <= net.SegmentMaxWidth(ns) * 0.5f + 1f;
            float FracOf(int s, float t) { var sp = net.splineContainer.Splines[s]; float L = sp.GetLength(); return L > 1e-3f ? sp.ConvertIndexUnit(t, PathIndexUnit.Normalized, PathIndexUnit.Distance) / L : 0f; }
            if (EraseWhole)
            {
                // 区間ごと消す: クリックした区間の全体を、なぞって消すと同じ処理（EraseRange の 0..1）で消す
                bool can = onRoad && !IsParallel(net, ns);
                if (e.type == EventType.Repaint && can)
                {
                    Handles.color = new Color(1f, 0.25f, 0.2f, 0.95f);
                    var pts = CenterPolyline(net, ns, 0f, 1f);
                    if (pts.Length > 1) Handles.DrawAAPolyLine(10f, pts);
                }
                if (e.type == EventType.MouseMove) view.Repaint();
                var et = e.GetTypeForControl(id);
                if (et == EventType.MouseDown && e.button == 0 && !e.alt && can)
                {
                    GUIUtility.hotControl = id;
                    Record(net, "Erase road");
                    EraseRange(net, ns, 0f, 1f);
                    Dirty(net);
                    KaidoGenerator.RegenerateChanged(net);
                    e.Use(); view.Repaint();
                }
                else if (et == EventType.MouseUp && GUIUtility.hotControl == id) { GUIUtility.hotControl = 0; e.Use(); }
                return;
            }
            if (e.type == EventType.Repaint)
            {
                Handles.color = new Color(1f, 0.25f, 0.2f, 0.95f);
                void Draw(int s, float a, float b) { var pts = CenterPolyline(net, s, a, b); if (pts.Length > 1) Handles.DrawAAPolyLine(10f, pts); }
                if (eraseSpline >= 0) { Draw(eraseSpline, eraseA, eraseB); foreach (var d in eraseDone) Draw(d.s, d.a, d.b); }
                else if (onRoad) Handles.DrawWireDisc(w, Vector3.up, net.SegmentMaxWidth(ns) * 0.5f);
            }
            if (e.type == EventType.MouseMove) view.Repaint();
            switch (e.GetTypeForControl(id))
            {
                case EventType.MouseDown:
                    if (e.button == 0 && !e.alt && onRoad && !IsParallel(net, ns))
                    {
                        GUIUtility.hotControl = id;
                        eraseSpline = ns; eraseA = eraseB = FracOf(ns, nt); eraseDone.Clear();
                        e.Use();
                    }
                    break;
                case EventType.MouseDrag:
                    if (eraseSpline >= 0 && h)
                    {
                        if (onRoad && ns != eraseSpline && !IsParallel(net, ns))
                        {
                            foreach (var node in net.nodes)
                            {
                                var me = node.arms.Find(a => a.spline == eraseSpline && (a.end ? eraseB > 0.5f : eraseB < 0.5f));
                                var other = node.arms.Find(a => a.spline == ns);
                                if (me == null || other == null) continue;
                                eraseDone.Add((eraseSpline, Mathf.Min(eraseA, me.end ? 1f : 0f), Mathf.Max(eraseA, me.end ? 1f : 0f)));
                                eraseSpline = ns; eraseA = other.end ? 1f : 0f;
                                break;
                            }
                        }
                        var sp = net.splineContainer.Splines[eraseSpline];
                        SplineUtility.GetNearestPoint(sp, (float3)local, out _, out float tt, 6, 3);
                        eraseB = FracOf(eraseSpline, Mathf.Clamp01(tt));
                        e.Use(); view.Repaint();
                    }
                    break;
                case EventType.MouseUp:
                    if (eraseSpline >= 0)
                    {
                        GUIUtility.hotControl = 0;
                        eraseDone.Add((eraseSpline, Mathf.Min(eraseA, eraseB), Mathf.Max(eraseA, eraseB)));
                        // 消すと区間の番号が変わるので、範囲を点（ローカル）で覚えてから 1 つずつ消す
                        var spans = new List<(Vector3 pa, Vector3 pb, Vector3 mid)>();
                        foreach (var d in eraseDone)
                        {
                            var sp = net.splineContainer.Splines[d.s]; float L = sp.GetLength();
                            if ((d.b - d.a) * L < 1f) continue;
                            float T(float f) => sp.ConvertIndexUnit(f * L, PathIndexUnit.Distance, PathIndexUnit.Normalized);
                            spans.Add(((Vector3)sp.EvaluatePosition(T(d.a)), (Vector3)sp.EvaluatePosition(T(d.b)), (Vector3)sp.EvaluatePosition(T((d.a + d.b) * 0.5f))));
                        }
                        eraseDone.Clear(); eraseSpline = -1;
                        if (spans.Count > 0)
                        {
                            Record(net, "Erase road");
                            foreach (var sp2 in spans)
                            {
                                int s = NearestSpline(net, sp2.mid, out _, out float dd);
                                if (s < 0 || dd > 1f) continue;
                                var sp = net.splineContainer.Splines[s]; float L = sp.GetLength();
                                SplineUtility.GetNearestPoint(sp, (float3)sp2.pa, out _, out float ta);
                                SplineUtility.GetNearestPoint(sp, (float3)sp2.pb, out _, out float tb);
                                EraseRange(net, s, sp.ConvertIndexUnit(ta, PathIndexUnit.Normalized, PathIndexUnit.Distance) / L, sp.ConvertIndexUnit(tb, PathIndexUnit.Normalized, PathIndexUnit.Distance) / L);
                            }
                            Dirty(net);
                            KaidoGenerator.RegenerateChanged(net);
                        }
                        e.Use(); view.Repaint();
                    }
                    break;
            }
        }

        /// <summary>区間 s の割合 a..b の中心線（ワールド、少し浮かせる）。</summary>
        static Vector3[] CenterPolyline(KaidoNetwork net, int s, float a, float b)
        {
            var sp = net.splineContainer.Splines[s]; float L = sp.GetLength();
            float lo = Mathf.Min(a, b), hi = Mathf.Max(a, b);
            int n = Mathf.Max(2, Mathf.CeilToInt((hi - lo) * L / 1f) + 1);
            var pts = new Vector3[n];
            for (int k = 0; k < n; k++)
            {
                float t = sp.ConvertIndexUnit(Mathf.Lerp(lo, hi, k / (float)(n - 1)) * L, PathIndexUnit.Distance, PathIndexUnit.Normalized);
                pts[k] = net.transform.TransformPoint((Vector3)sp.EvaluatePosition(t) + Vector3.up * 0.3f);
            }
            return pts;
        }

        /// <summary>分けるモード: 道路の上にカーソルを乗せると切る位置に線が出る。クリックでそこで分ける（続けて分けられる）。Esc で終了。</summary>
        static void SplitGUI(KaidoNetwork net, SceneView view, Event e, int id)
        {
            bool h = Pick(net, e.mousePosition, out Vector3 w);
            if (e.type == EventType.Repaint && h)
            {
                Vector3 lp = net.transform.InverseTransformPoint(w);
                int ns = NearestSpline(net, lp, out float nt, out float nd);
                bool onRoad = ns >= 0 && nd <= net.SegmentMaxWidth(ns) * 0.5f + 1f && !IsParallel(net, ns);
                Handles.color = onRoad ? new Color(1f, 0.6f, 0.1f, 0.9f) : new Color(1f, 0.3f, 0.3f, 0.6f);
                if (onRoad)
                {
                    var sp = net.splineContainer.Splines[ns];
                    Vector3 p = net.transform.TransformPoint((Vector3)sp.EvaluatePosition(nt));
                    Vector3 tan = net.transform.TransformDirection((Vector3)sp.EvaluateTangent(nt)).normalized;
                    Vector3 right = Vector3.Cross(Vector3.up, tan);
                    float hw = net.SegmentWidthAt(ns, nt) * 0.5f + 0.5f;
                    Handles.DrawAAPolyLine(6f, p - right * hw + Vector3.up * 0.3f, p + right * hw + Vector3.up * 0.3f);
                }
                else Handles.DrawWireDisc(w, Vector3.up, 1f);
            }
            if (e.type == EventType.MouseMove) view.Repaint();
            if (e.GetTypeForControl(id) == EventType.MouseDown && e.button == 0 && !e.alt && h)
            {
                GUIUtility.hotControl = id;
                SplitAt(net, w);
                e.Use();
            }
            if (e.GetTypeForControl(id) == EventType.MouseUp && GUIUtility.hotControl == id) { GUIUtility.hotControl = 0; e.Use(); }
        }

        /// <summary>
        /// 道路の上の位置 world に一番近い区間とその上の位置（曲線の番号 k と、その中の t）。道路から外れている・平行な区間なら -1。
        /// </summary>
        static int PickKnotPlace(KaidoNetwork net, Vector3 world, out int k, out float tc, out Vector3 onSpline, out bool parallel)
        {
            k = 0; tc = 0f; onSpline = world; parallel = false;
            Vector3 local = net.transform.InverseTransformPoint(world);
            int s = NearestSpline(net, local, out float t, out float dist);
            if (s < 0 || dist > net.SegmentWidth(s) * 0.5f + 1f) return -1;
            var sp = net.splineContainer.Splines[s];
            onSpline = net.transform.TransformPoint((Vector3)sp.EvaluatePosition(t));
            if (IsParallel(net, s)) { parallel = true; return -1; }
            float tk = sp.ConvertIndexUnit(t, PathIndexUnit.Normalized, PathIndexUnit.Knot);
            k = Mathf.Clamp(Mathf.FloorToInt(tk), 0, Mathf.Max(0, sp.Count - 2));
            tc = Mathf.Clamp01(tk - k);
            // 今ある点のすぐそばには足さない
            if (tc < 0.02f || tc > 0.98f) return -1;
            return s;
        }

        /// <summary>
        /// 点を足すモード（横断歩道を置くと同じ操作）: 道路の上にカーソルを乗せると、線上の一番近い位置に半透明の点が付いてくる（外れると赤）。
        /// クリックでそこに点を入れ、モードを抜けてその点を選ぶ（そのまま移動ツールで動かせる）。Shift+クリックはモードのまま続けて足す。Esc で終了。
        /// </summary>
        static void AddKnotGUI(KaidoNetwork net, SceneView view, Event e, int id)
        {
            bool h = Pick(net, e.mousePosition, out Vector3 w);
            int k = 0; float tc = 0f; Vector3 p = w; bool parallel = false;
            int s = h ? PickKnotPlace(net, w, out k, out tc, out p, out parallel) : -1;
            if (e.type == EventType.Repaint && h)
            {
                float size = HandleUtility.GetHandleSize(p) * 0.08f;
                Handles.color = s >= 0 ? new Color(1f, 0.6f, 0.1f, 0.6f) : new Color(1f, 0.25f, 0.25f, 0.6f);
                Handles.SphereHandleCap(0, s >= 0 ? p : w, Quaternion.identity, size * 2f, EventType.Repaint);
            }
            if (e.type == EventType.MouseMove) view.Repaint();
            if (e.GetTypeForControl(id) == EventType.MouseDown && e.button == 0 && !e.alt && s >= 0)
            {
                GUIUtility.hotControl = id;
                int nk = InsertKnot(net, s, k, tc);
                bool keep = e.shift;
                e.Use();
                if (nk >= 0)
                {
                    // 足した点を選んで「点を動かす」へ（そのまま引いて動かせる）。Shift なら点を足すのまま
                    if (!keep) Start(net, Mode.MoveKnot);
                    KaidoKnotHandles.Select(net, s, nk);
                }
                SceneView.RepaintAll();
                return;
            }
            if (e.GetTypeForControl(id) == EventType.MouseUp && GUIUtility.hotControl == id) { GUIUtility.hotControl = 0; e.Use(); }
        }

        static void OnSceneGUI(SceneView view)
        {
            var net = Active;
            if (net == null) return;
            if (net.splineContainer == null) { Stop(); return; }

            var e = Event.current;
            int id = GUIUtility.GetControlID(FocusType.Passive);
            HandleUtility.AddDefaultControl(id);
            // Esc: 点を選んでいるときはまず選択を外す（KaidoKnotHandles）。それ以外は道具を抜ける
            if (e.type == EventType.KeyDown && e.keyCode == KeyCode.Escape && !KaidoKnotHandles.HasSelection) { Stop(); e.Use(); return; }

            if (CurrentMode == Mode.Crosswalk)
            {
                bool h = Pick(net, e.mousePosition, out Vector3 w);
                if (e.type == EventType.Repaint && h)
                {
                    Vector3 lp = net.transform.InverseTransformPoint(w);
                    int ns = NearestSpline(net, lp, out float nt, out float nd);
                    bool onRoad = ns >= 0 && nd <= net.SegmentWidth(ns) * 0.5f + 1f;
                    Handles.color = onRoad ? new Color(0.2f, 1f, 0.4f, 0.9f) : new Color(1f, 0.3f, 0.3f, 0.6f);
                    if (onRoad)
                    {
                        var sp = net.splineContainer.Splines[ns];
                        Vector3 p = net.transform.TransformPoint((Vector3)sp.EvaluatePosition(nt));
                        Vector3 tan = net.transform.TransformDirection((Vector3)sp.EvaluateTangent(nt)).normalized;
                        Vector3 right = Vector3.Cross(Vector3.up, tan);
                        float hw = net.SegmentWidth(ns) * 0.5f;
                        Handles.DrawAAPolyLine(6f, p - right * hw + Vector3.up * 0.3f, p + right * hw + Vector3.up * 0.3f);
                    }
                    else Handles.DrawWireDisc(w, Vector3.up, 1f);
                }
                if (e.type == EventType.MouseMove) view.Repaint();
                if (e.GetTypeForControl(id) == EventType.MouseDown && e.button == 0 && !e.alt && h)
                {
                    GUIUtility.hotControl = id;
                    AddCrosswalkAt(net, w);
                    e.Use();
                }
                if (e.GetTypeForControl(id) == EventType.MouseUp && GUIUtility.hotControl == id) { GUIUtility.hotControl = 0; e.Use(); }
                return;
            }

            if (CurrentMode == Mode.Signal) { SignalGUI(net, view, e, id); return; }
            if (CurrentMode == Mode.AddKnot) { AddKnotGUI(net, view, e, id); return; }
            if (CurrentMode == Mode.Split) { SplitGUI(net, view, e, id); return; }
            if (CurrentMode == Mode.Erase) { EraseGUI(net, view, e, id); return; }

            bool hit = Pick(net, e.mousePosition, out Vector3 world);
            float spacing = Mathf.Max(0.5f, net.brushSpacing);
            float half = net.width * 0.5f;

            if (CurrentMode == Mode.Side || CurrentMode == Mode.Paint)
            {
                SideGUI(net, view, e, id, hit, world);
                return;
            }

            if (CurrentMode == Mode.MoveKnot || CurrentMode == Mode.RemoveKnot)
            {
                // 点は KaidoKnotHandles が出す。点の無い所をクリックしても選択を変えない（点を動かすなら選んだ点を外す）。
                // 点を動かす: 点の無い所から Shift を押して引くと、囲んだ点を選びに足す（Shift なしでは囲まない）
                var et = e.GetTypeForControl(id);
                if (et == EventType.MouseDown && e.button == 0 && !e.alt && HandleUtility.nearestControl == id)
                {
                    GUIUtility.hotControl = id;
                    boxing = CurrentMode == Mode.MoveKnot && e.shift; boxA = boxB = e.mousePosition;
                    if (CurrentMode == Mode.MoveKnot && !e.shift) KaidoKnotHandles.Clear();
                    e.Use(); SceneView.RepaintAll();
                }
                if (et == EventType.MouseDrag && GUIUtility.hotControl == id && boxing) { boxB = e.mousePosition; e.Use(); view.Repaint(); }
                if (et == EventType.MouseUp && GUIUtility.hotControl == id)
                {
                    GUIUtility.hotControl = 0;
                    if (boxing && (boxB - boxA).magnitude > 4f) KaidoKnotHandles.AddInRect(net, view, Rect.MinMaxRect(Mathf.Min(boxA.x, boxB.x), Mathf.Min(boxA.y, boxB.y), Mathf.Max(boxA.x, boxB.x), Mathf.Max(boxA.y, boxB.y)));
                    boxing = false;
                    e.Use(); SceneView.RepaintAll();
                }
                if (e.type == EventType.Repaint && boxing && GUIUtility.hotControl == id)
                {
                    var r = Rect.MinMaxRect(Mathf.Min(boxA.x, boxB.x), Mathf.Min(boxA.y, boxB.y), Mathf.Max(boxA.x, boxB.x), Mathf.Max(boxA.y, boxB.y));
                    Handles.BeginGUI();
                    EditorGUI.DrawRect(r, new Color(0.3f, 0.7f, 1f, 0.15f));
                    var line = new Color(0.3f, 0.7f, 1f, 0.9f);
                    EditorGUI.DrawRect(new Rect(r.xMin, r.yMin, r.width, 1f), line); EditorGUI.DrawRect(new Rect(r.xMin, r.yMax - 1f, r.width, 1f), line);
                    EditorGUI.DrawRect(new Rect(r.xMin, r.yMin, 1f, r.height), line); EditorGUI.DrawRect(new Rect(r.xMax - 1f, r.yMin, 1f, r.height), line);
                    Handles.EndGUI();
                }
                return;
            }

            // 描く・直線・立体交差: 同じ描き方。直線の道具か Shift で直線、立体交差の道具か Ctrl で横切る道の上を通す
            if (e.type == EventType.Repaint && hit)
            {
                Vector3 local = net.transform.InverseTransformPoint(world);
                bool onNode = SnapNode(net, local, half) != null;
                int s = NearestSpline(net, local, out _, out float dist, current);
                bool onRoad = s >= 0 && dist <= SnapDist(net, s, half);
                Handles.color = onNode ? new Color(0.2f, 0.8f, 1f, 0.9f) : onRoad ? new Color(1f, 0.3f, 0.3f, 0.9f) : new Color(1f, 0.6f, 0.1f, 0.9f);
                Handles.DrawWireDisc(world, Vector3.up, half);
                if (current >= 0)
                {
                    Vector3 from = net.transform.TransformPoint(EndKnot(net, current, !prepend));
                    Color c = Handles.color;
                    // 置いた点（この 1 本で足した点）のまわりに、点の最低間隔の円（これより近い点は描き終わりにまとめる）
                    float gap = net.brushMinKnotGap;
                    var sp = net.splineContainer.Splines[current];
                    int old = strokeOld != null ? strokeOld.Count : 0, n0 = prepend ? 0 : old, n1 = prepend ? sp.Count - old : sp.Count;
                    if (gap > 0f)
                    {
                        Handles.color = new Color(1f, 1f, 1f, 0.5f);
                        for (int k = Mathf.Max(0, n0); k < Mathf.Min(sp.Count, n1); k++)
                            Handles.DrawWireDisc(net.transform.TransformPoint((Vector3)sp[k].Position) + Vector3.up * 0.2f, Vector3.up, gap);
                    }
                    // 最後の点からカーソルまで: 道幅の半透明の帯
                    Vector3 dir = world - from; dir.y = 0f;
                    if (dir.sqrMagnitude > 1e-4f)
                    {
                        Vector3 rt = Vector3.Cross(Vector3.up, dir.normalized) * (net.SegmentWidth(current) * 0.5f), up = Vector3.up * 0.2f;
                        Handles.color = new Color(c.r, c.g, c.b, 0.25f);
                        Handles.DrawAAConvexPolygon(from - rt + up, from + rt + up, world + rt + up, world - rt + up);
                        Handles.color = new Color(c.r, c.g, c.b, 0.7f);
                        Handles.DrawAAPolyLine(2f, from - rt + up, world - rt + up);
                        Handles.DrawAAPolyLine(2f, from + rt + up, world + rt + up);
                    }
                    Handles.color = c;
                }
                foreach (var nd in net.nodes)
                {
                    Handles.color = new Color(0.2f, 0.8f, 1f, 0.6f);
                    Handles.DrawWireDisc(net.transform.TransformPoint(nd.position), Vector3.up, half * 0.5f);
                }
            }

            switch (e.GetTypeForControl(id))
            {
                case EventType.MouseMove:
                    view.Repaint();
                    break;
                case EventType.MouseDown:
                    if (e.button == 0 && !e.alt && hit)
                    {
                        GUIUtility.hotControl = id;
                        dragging = true;
                        strokeStraight = CurrentMode == Mode.Line || e.shift;
                        lineEnd = world;
                        BeginStroke(net, world, CurrentMode == Mode.Over || BrushOver || e.control);
                        e.Use();
                    }
                    break;
                case EventType.MouseDrag:
                    if (dragging)
                    {
                        if (hit && strokeStraight) lineEnd = world;
                        else if (hit)
                        {
                            raw.Add(world);
                            Vector3 last = net.transform.TransformPoint(EndKnot(net, current, !prepend));
                            if (Flat(last, world) >= spacing)
                            {
                                // 軌跡の後半を平均して手ぶれを均す
                                Vector3 sum = Vector3.zero; int n = 0;
                                foreach (var p in raw) if (Flat(p, last) >= spacing * 0.6f) { sum += p; n++; }
                                ContinueStroke(net, n >= 3 ? sum / n : world);
                                raw.Clear();
                            }
                        }
                        e.Use();
                        view.Repaint();
                    }
                    break;
                case EventType.MouseUp:
                    if (dragging)
                    {
                        dragging = false;
                        GUIUtility.hotControl = 0;
                        if (current >= 0 && strokeStraight) EndStraight(net, hit ? world : lineEnd);
                        else if (current >= 0) EndStroke(net, hit ? world : net.transform.TransformPoint(EndKnot(net, current, !prepend)));
                        strokeStraight = false;
                        e.Use();
                    }
                    break;
            }
        }
    
        // ---- 沿道をなぞる ----

        /// <summary>world に最も近い区間と、その上の割合（距離基準）・左右。道路から離れすぎていれば -1。</summary>
        static int PickSide(KaidoNetwork net, Vector3 world, out float frac, out bool left) => PickSide(net, world, out frac, out left, out _, out _);

        /// <summary>layer / baseLat: なぞる位置が歩道などの外縁より外なら、その外の層と基準（道路の縁からの距離）。</summary>
        static int PickSide(KaidoNetwork net, Vector3 world, out float frac, out bool left, out int layer, out float baseLat)
        {
            frac = 0f; left = false; layer = 0; baseLat = 0f;
            Vector3 local = net.transform.InverseTransformPoint(world);
            int s = NearestSpline(net, local, out float t, out float dist);
            if (s < 0 || dist > net.SegmentWidth(s) * 0.5f + 12f) return -1;
            var sp = net.splineContainer.Splines[s];
            float len = sp.GetLength();
            frac = len > 1e-3f ? sp.ConvertIndexUnit(t, PathIndexUnit.Normalized, PathIndexUnit.Distance) / len : 0f;
            Vector3 p = (Vector3)sp.EvaluatePosition(t), tan = (Vector3)sp.EvaluateTangent(t); tan.y = 0f;
            Vector3 right = Vector3.Cross(Vector3.up, tan.normalized);
            Vector3 v = local - p; v.y = 0f;
            float lat = Vector3.Dot(v, right);
            left = lat < 0f;
            layer = KaidoSideLines.LayerAt(net, s, left, frac, Mathf.Abs(lat) - net.SegmentWidth(s) * 0.5f, out baseLat);
            return s;
        }

        /// <summary>区間の割合 frac の位置が、交差点 node の枝 arm の区画線の切れ目（角の始まり）より交差点側か。</summary>
        static bool InsideNode(KaidoNetwork net, KaidoNetwork.Node node, KaidoNetwork.Arm arm, float frac)
        {
            var g = KaidoNodes.ComputeGeometry(net, node);
            float len = net.splineContainer.Splines[arm.spline].GetLength();
            float d = (arm.end ? 1f - frac : frac) * len;   // 交差点からの距離
            foreach (var ap in g.approaches)
            {
                if (ap.arm == arm) return d < ap.markTrim;
                if (ap.members != null) foreach (var m in ap.members) if (m.arm == arm) return d < m.markTrim;
            }
            return false;
        }

        /// <summary>区間 s の割合 a..b、左右、オフセットの線（プレビュー用、ワールド座標）。</summary>
        static Vector3[] SidePolyline(KaidoNetwork net, int s, float a, float b, bool left, float offset)
        {
            // 実際の路面と同じ帯（角の丸め・幅の変化・右左折車線の広がり込み）の縁から描く。スプラインから直接ずらすと、
            // 角や幅の変わる所で縁から外れてガタつく
            var strip = PreviewStrip(net, s);
            float len = net.splineContainer.Splines[s].GetLength();
            if (strip == null || strip.Count < 2 || len < 1e-3f) return new Vector3[0];
            float lo = Mathf.Max(Mathf.Min(a, b) * len, strip[0].distance), hi = Mathf.Min(Mathf.Max(a, b) * len, strip[strip.Count - 1].distance);
            if (hi - lo < 0.05f) return new Vector3[0];
            int sgn = left ? -1 : 1;
            float half = net.SegmentWidth(s) * 0.5f;
            // 0.5m おき ＋ 帯の分割点（角の所で折れ目が丸まらない）
            var ds = new List<float>();
            int n = Mathf.Max(2, Mathf.CeilToInt((hi - lo) / 0.5f) + 1);
            for (int k = 0; k < n; k++) ds.Add(Mathf.Lerp(lo, hi, k / (float)(n - 1)));
            foreach (var smp in strip) if (smp.distance > lo && smp.distance < hi) ds.Add(smp.distance);
            ds.Sort();
            var pts = new Vector3[ds.Count]; var fw = new Vector3[ds.Count];
            KaidoMeshBuilder.ShiftSide = sgn;
            try
            {
                for (int k = 0; k < ds.Count; k++)
                {
                    KaidoMeshBuilder.Interpolate(strip, ds[k], out var pos, out var f, out var right, out _);
                    pts[k] = pos + right * (sgn * (half + offset)) + Vector3.up * 0.15f;
                    fw[k] = f;
                }
            }
            finally { KaidoMeshBuilder.ShiftSide = 0; }
            KaidoMeshBuilder.Unfold(pts, fw);   // 急カーブの内側の折り返しを潰す（路面の縁と同じ）
            for (int k = 0; k < pts.Length; k++) pts[k] = net.transform.TransformPoint(pts[k]);
            return pts;
        }

        // プレビュー用の帯。区間の形・幅が変わらない間は使い回す（毎フレーム作ると重い）
        static readonly Dictionary<int, (string key, List<KaidoMeshBuilder.Sample> strip)> previewStrips = new Dictionary<int, (string, List<KaidoMeshBuilder.Sample>)>();

        static List<KaidoMeshBuilder.Sample> PreviewStrip(KaidoNetwork net, int s)
        {
            var sp = net.splineContainer.Splines[s];
            var sb = new System.Text.StringBuilder();
            sb.Append(net.GetInstanceID()).Append('|').Append(sp.Count).Append('|').Append(net.SegmentWidth(s)).Append('|').Append(net.SegmentEndWidth(s)).Append('|').Append(net.SegmentMinRadius(s));
            for (int k = 0; k < sp.Count; k++) { var kn = sp[k]; sb.Append('|').Append(kn.Position.x).Append(',').Append(kn.Position.y).Append(',').Append(kn.Position.z).Append(',').Append(kn.TangentOut.x).Append(',').Append(kn.TangentOut.z); }
            string key = sb.ToString();
            if (previewStrips.TryGetValue(s, out var c) && c.key == key) return c.strip;
            var strip = KaidoMeshBuilder.SampleSpline(sp, Matrix4x4.identity, net.minSegmentLength, net.maxSegmentLength, net.angleThreshold, 0f, 0f, net.SegmentMinRadius(s), null, KaidoMeshBuilder.FlattenHalf(net, s));
            if (strip != null)
            {
                float len = sp.GetLength();
                KaidoTurnLanes.Apply(net, s, strip, len, 0f, 0f);
                KaidoGenerator.ApplyWidth(net, s, strip, len);
            }
            previewStrips[s] = (key, strip);
            return strip;
        }

        /// <summary>区間 s の範囲の端が吸い付く所（道に沿った距離）: 区間の端、交差点の口（路面の切れ目）、点（ノット）、変わり目。路面の塗りと橋で共通。</summary>
        internal static List<float> SnapPoints(KaidoNetwork net, int s)
        {
            var sp = net.splineContainer.Splines[s];
            float len = sp.GetLength();
            var pts = new List<float> { 0f, len };
            foreach (var node in net.nodes)
            {
                if (!node.arms.Exists(a => a.spline == s)) continue;
                foreach (var ap in KaidoNodes.ComputeGeometry(net, node).approaches)
                    if (ap.arm.spline == s && ap.trim > 1e-3f) pts.Add(ap.arm.end ? len - ap.trim : ap.trim);
            }
            for (int k = 1; k < sp.Count - 1; k++) pts.Add(sp.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance));
            pts.AddRange(KaidoMarkings.ChangePoints(net, s));
            return pts;
        }

        /// <summary>区間 s の割合 frac を、2m 以内で最も近い吸い付く所（SnapPoints）に合わせる。吸い付いたら snapped。</summary>
        internal static float SnapEnd(KaidoNetwork net, int s, float frac, out bool snapped) => SnapEnd(net, s, SnapPoints(net, s), frac, out snapped);

        static float SnapEnd(KaidoNetwork net, int s, List<float> pts, float frac, out bool snapped)
        {
            snapped = false; bool hit = false;
            float len = net.splineContainer.Splines[s].GetLength();
            if (len < 1e-3f) return frac;
            float d = frac * len, best = PaintSnapDist, res = d;
            foreach (var c in pts) { float k = Mathf.Abs(c - d); if (k <= best) { best = k; res = c; hit = true; } }
            snapped = hit;
            return Mathf.Clamp01(res / len);
        }

        /// <summary>なぞっている区間の吸い付く所すべてに小さな印（白）。範囲の端が吸い付いている所は黄。</summary>
        static void DrawChangePoints(KaidoNetwork net)
        {
            var done = new HashSet<int>();
            void One(int s, float a, float b)
            {
                var strip = PreviewStrip(net, s);
                float len = net.splineContainer.Splines[s].GetLength();
                if (strip == null || strip.Count < 2 || len < 1e-3f) return;
                var pts = SnapPoints(net, s);
                float fa = SnapEnd(net, s, pts, Mathf.Min(a, b), out bool sa);
                float fb = SnapEnd(net, s, pts, Mathf.Max(a, b), out bool sb);
                if (done.Add(s))
                {
                    foreach (var d in pts)
                    {
                        bool hot = (sa && Mathf.Abs(d - fa * len) < 0.01f) || (sb && Mathf.Abs(d - fb * len) < 0.01f);
                        KaidoMeshBuilder.Interpolate(strip, Mathf.Clamp(d, strip[0].distance, strip[strip.Count - 1].distance), out var pos, out _, out _, out _);
                        Handles.color = hot ? new Color(1f, 0.9f, 0.1f, 1f) : Color.white;
                        Handles.DrawSolidDisc(net.transform.TransformPoint(pos) + Vector3.up * 0.2f, Vector3.up, 0.3f);
                    }
                }
            }
            if (sideSpline >= 0) One(sideSpline, sideA, sideB);
            foreach (var d in sideDone) One(d.s, d.a, d.b);
        }

        static void SideGUI(KaidoNetwork net, SceneView view, Event e, int id, bool hit, Vector3 world)
        {
            // 黄色 = 塗る、赤 = 消す。塗るときは層の基準（歩道の外縁など）＋オフセットの位置に出す
            bool paintMode = CurrentMode == Mode.Paint;
            bool erase = SideErasing;
            Color brush = erase ? new Color(1f, 0.25f, 0.2f, 1f) : paintMode ? new Color(0.3f, 0.8f, 1f, 1f) : new Color(1f, 0.85f, 0.1f, 1f);
            // 路面は中央線の位置（外側線だけ縁の少し内側）に出す
            float PreviewOffset(int ps, float baseLat) => paintMode ? (PaintTarget == KaidoNetwork.PaintTarget.EdgeLine ? -0.4f : -net.SegmentWidth(ps) * 0.5f) : erase ? baseLat : baseLat + SideOffset;
            if (e.type == EventType.Repaint)
            {
                // 「テレインを合わせない」を選んでいる間は、塗ってある範囲を道幅いっぱいの土の色の帯で出す（ほかの種類は路面の線や橋で見える）
                if (paintMode && PaintTarget == KaidoNetwork.PaintTarget.NoTerrain && net.roadPaints != null)
                {
                    foreach (var r in net.roadPaints)
                    {
                        if (r == null || r.target != KaidoNetwork.PaintTarget.NoTerrain || r.spline < 0 || r.spline >= net.splineContainer.Splines.Count) continue;
                        float lo = Mathf.Min(r.from, r.to), hi = Mathf.Max(r.from, r.to);
                        var ra = SidePolyline(net, r.spline, lo, hi, false, 0f); var la = SidePolyline(net, r.spline, lo, hi, true, 0f);
                        if (ra.Length < 2 || la.Length != ra.Length) continue;
                        Handles.color = new Color(0.6f, 0.35f, 0.1f, 0.4f);
                        for (int k = 0; k + 1 < ra.Length; k++) Handles.DrawAAConvexPolygon(la[k], ra[k], ra[k + 1], la[k + 1]);
                        Handles.color = new Color(0.6f, 0.35f, 0.1f, 1f);
                        Handles.DrawAAPolyLine(4f, ra); Handles.DrawAAPolyLine(4f, la);
                        Handles.DrawAAPolyLine(4f, la[0], ra[0]); Handles.DrawAAPolyLine(4f, la[la.Length - 1], ra[ra.Length - 1]);
                    }
                }
                if (sideSpline >= 0)
                {
                    Handles.color = brush;
                    Handles.DrawAAPolyLine(6f, SidePolyline(net, sideSpline, sideA, sideB, sideLeft, PreviewOffset(sideSpline, sideBase)));
                    foreach (var d in sideDone) Handles.DrawAAPolyLine(6f, SidePolyline(net, d.s, d.a, d.b, d.left, PreviewOffset(d.s, sideBase)));
                    if (paintMode) DrawChangePoints(net);
                }
                else if (hit)
                {
                    int s = PickSide(net, world, out float f, out bool l, out int ly, out float bl);
                    if (s >= 0)
                    {
                        float len = net.splineContainer.Splines[s].GetLength();
                        float w = 2f / Mathf.Max(1f, len);
                        Handles.color = new Color(brush.r, brush.g, brush.b, 0.7f);
                        Handles.DrawAAPolyLine(4f, SidePolyline(net, s, Mathf.Max(0f, f - w), Mathf.Min(1f, f + w), l, PreviewOffset(s, bl)));
                        if (ly > 0 && !erase && !paintMode)
                        {
                            Handles.BeginGUI();
                            Vector2 gp = HandleUtility.WorldToGUIPoint(world);
                            GUI.Label(new Rect(gp.x + 14, gp.y - 8, 220, 20), L10n.Japanese ? $"外の層 {ly}（歩道などの外縁から）" : $"Outer layer {ly}", EditorStyles.whiteBoldLabel);
                            Handles.EndGUI();
                        }
                    }
                }
            }
            if (e.type == EventType.MouseMove) view.Repaint();
            switch (e.GetTypeForControl(id))
            {
                case EventType.MouseDown:
                    if (e.button == 0 && !e.alt && hit && TraceBegin(net, world))
                    {
                        GUIUtility.hotControl = id;
                        e.Use();
                    }
                    break;
                case EventType.MouseDrag:
                    if (sideSpline >= 0 && hit)
                    {
                        TraceMove(net, world);
                        e.Use(); view.Repaint();
                    }
                    break;
                case EventType.MouseUp:
                    if (sideSpline >= 0)
                    {
                        GUIUtility.hotControl = 0;
                        TraceEnd(net);
                        e.Use(); view.Repaint();
                    }
                    break;
            }
        }

        /// <summary>沿道・路面の道具の消しゴムか。</summary>
        static bool SideErasing => CurrentMode == Mode.Paint ? PaintErase : SideErase;

        /// <summary>沿道・路面のなぞり始め（world の所）。道路の脇でなければ false。</summary>
        internal static bool TraceBegin(KaidoNetwork net, Vector3 world)
        {
            bool erase = SideErasing;
            int s = PickSide(net, world, out float f, out bool l, out int ly, out float bl);
            if (s < 0) return false;
            sideSpline = s; sideLeft = l; sideA = sideB = f; sideDone.Clear();
            sideTrace.Clear(); sideTrace.Add(world);
            sideLayer = erase ? 0 : ly; sideBase = erase ? 0f : bl;
            return true;
        }

        /// <summary>なぞりを world まで伸ばす。</summary>
        internal static void TraceMove(KaidoNetwork net, Vector3 world)
        {
            if (sideSpline < 0) return;
            // 交差点を越えて、その交差点につながる別の区間の脇に移ったら、今の区間はその端まで塗り、隣の区間で続ける
            int s2 = PickSide(net, world, out float f2, out bool l2, out _, out _);
            if (s2 >= 0 && s2 != sideSpline)
            {
                foreach (var node in net.nodes)
                {
                    var me = node.arms.Find(a => a.spline == sideSpline && (a.end ? sideB > 0.5f : sideB < 0.5f));
                    var other = node.arms.Find(a => a.spline == s2);
                    if (me == null || other == null) continue;
                    // 交差点の中（移る先の枝の区画線の切れ目より交差点側）にいる間は区間を替えない。本線の脇をなぞって脇道の口をかすめても脇道は塗らない
                    if (InsideNode(net, node, other, f2)) break;
                    sideDone.Add((sideSpline, sideLeft, Mathf.Min(sideA, me.end ? 1f : 0f), Mathf.Max(sideA, me.end ? 1f : 0f)));
                    sideSpline = s2; sideLeft = l2; sideA = other.end ? 1f : 0f; sideB = f2;
                    break;
                }
            }
            // 同じ区間の上だけ範囲を伸ばす（つながっていない別の区間に移ったら端で止める）
            Vector3 local = net.transform.InverseTransformPoint(world);
            var sp = net.splineContainer.Splines[sideSpline];
            SplineUtility.GetNearestPoint(sp, (float3)local, out float3 _, out float tt, 6, 3);
            float len = sp.GetLength();
            float f = len > 1e-3f ? sp.ConvertIndexUnit(Mathf.Clamp01(tt), PathIndexUnit.Normalized, PathIndexUnit.Distance) / len : 0f;
            sideB = f;
            sideTrace.Add(world);
        }

        /// <summary>なぞり終わり: なぞった区間ごとの範囲を塗る（消す）。何か変えたら作り直す。</summary>
        internal static void TraceEnd(KaidoNetwork net)
        {
            if (sideSpline < 0) return;
            bool paintMode = CurrentMode == Mode.Paint, erase = SideErasing;
            sideDone.Add((sideSpline, sideLeft, Mathf.Min(sideA, sideB), Mathf.Max(sideA, sideB)));
            bool any = false;
            foreach (var piece in sideDone)
            {
                float lo = piece.a, hi = piece.b;
                float len = net.splineContainer.Splines[piece.s].GetLength();
                // クリックやごく短いなぞりは何もしない
                if ((hi - lo) * len < 1f) continue;
                any = true;
                if (paintMode)
                {
                    // 範囲の端は近くの吸い付く所に合わせる
                    lo = SnapEnd(net, piece.s, lo, out _); hi = SnapEnd(net, piece.s, hi, out _);
                    if (erase)
                    {
                        Undo.RecordObject(net, "Erase road paint");
                        KaidoRoadPaints.Erase(net, piece.s, piece.left, lo, hi, PaintTarget);
                    }
                    else
                    {
                        Undo.RecordObject(net, "Paint road");
                        KaidoRoadPaints.Paint(net, new KaidoNetwork.RoadPaint { target = PaintTarget, spline = piece.s, left = KaidoRoadPaints.UsesSide(PaintTarget) && piece.left, from = lo, to = hi, kind = PaintKind, size = PaintSpacing });
                    }
                }
                else if (erase)
                {
                    Undo.RecordObject(net, "Erase roadside");
                    if (SideEraseAll) KaidoSideLines.Erase(net, piece.s, piece.left, lo, hi, null);
                    else KaidoSideLines.EraseUnder(net, piece.s, piece.left, lo, hi, SideType, sideTrace);
                }
                else
                {
                    Undo.RecordObject(net, "Paint roadside");
                    // 中央線のポールは区間の左右によらない（どちら側をなぞっても同じ 1 本にまとめる）
                    var line = KaidoNetwork.SideLine.Create(SideType, piece.s, SideType == KaidoNetwork.RoadsideType.CenterPole ? false : piece.left, lo, hi);
                    line.offset = SideOffset; line.size = SideSize; line.layer = sideLayer;
                    if (SideType == KaidoNetwork.RoadsideType.Sidewalk) line.material = SideMaterial;
                    if (SideType == KaidoNetwork.RoadsideType.Prefab || SideType == KaidoNetwork.RoadsideType.StreetTree || SideType == KaidoNetwork.RoadsideType.BusStop) line.prefab = SidePrefab;
                    if (SideType == KaidoNetwork.RoadsideType.StreetTree) line.dims = SideDims;
                    if (SideType == KaidoNetwork.RoadsideType.Gutter) line.variant = SideGutter;
                    if (SideType == KaidoNetwork.RoadsideType.Guardrail) line.variant = SideRailExtras;
                    if (SideType == KaidoNetwork.RoadsideType.GuardCable) line.variant = SideCables;
                    if (SideType == KaidoNetwork.RoadsideType.Chevron) line.variant = SideChevron;
                    if (SideType == KaidoNetwork.RoadsideType.CurveMirror) line.variant = SideMirror;
                    if (SideType == KaidoNetwork.RoadsideType.StreetLight) line.variant = SideLight;
                    if (SideType != KaidoNetwork.RoadsideType.Prefab || SidePrefab != null) KaidoSideLines.Paint(net, line);
                }
            }
            sideDone.Clear();
            if (any)
            {
                EditorUtility.SetDirty(net);
                KaidoGenerator.Regenerate(net);
            }
            sideSpline = -1;
        }
    }
}
