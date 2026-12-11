using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 「点を動かす」「点を消す」の道具の間だけ、シーンビューに各スプラインの点（ノット）を表示する（ほかの道具では出さないので、点の上からでも描ける）。
    /// 点を動かす: 点をつかんで引くと地面に沿って動く。クリックすると選択され、上向きの矢印で高さを変えられる（横は出さない。つかんで引くのと役目が重なる）。Esc で選択解除、Delete で消す。
    /// 複数選ぶ: Shift+クリックで足す（選んである点なら外す）、点の無い所から Shift を押して引くと囲んだ点を足す（KaidoStroke）。
    /// 選んだ点の 1 つをつかんで引く・矢印で高さを変えると、選んだ点が全部同じだけ動く（下にテレインがあれば地面からの高さを保つ）。
    /// 自由な端を交差点・別の端・別の道の上で離すとつながる（描き終わりと同じ規則、KaidoStroke.ConnectEnd）。
    /// 交差点の点を選ぶと枝ごとに端の球が出る。それをつかんで引くと、その枝が交差点から外れる（KaidoStroke.DetachArm）。
    /// 点を消す: 点をクリックで消す。
    /// 動かすと Spline.Changed → KaidoSplineWatcher が再生成する。
    /// </summary>
    [InitializeOnLoad]
    public static class KaidoKnotHandles
    {
        static KaidoNetwork selNet;
        static int selSpline = -1, selKnot = -1;   // 主の点（矢印・名前を出す点）。複数選んだときは selMore にほかの点
        static readonly List<(int s, int k)> selMore = new List<(int s, int k)>();
        static bool toolsHidden;
        static int dragRecorded;   // Undo を記録したドラッグ（ハンドルの番号）
        // つかんで引く: 押した物（点 pressS・pressK、または交差点 pressNode の枝 pressArm）と、押した位置。4px 動いたら引き始め
        static readonly int grabHash = "KaidoKnotGrab".GetHashCode();
        static int pressS = -1, pressK = -1;
        static KaidoNetwork.Node pressNode; static KaidoNetwork.Arm pressArm; static float pressPull;
        static Vector2 pressMouse; static bool dragging, pressShift;
        // 点の球を描く距離と上限。大きい道路網（点が数千）で全部ボタンにするとシーンビューが重いので、画面に映る近くの点だけ
        const float KnotViewDistance = 250f;
        const int MaxKnots = 1500;

        static KaidoKnotHandles()
        {
            SceneView.duringSceneGui += OnSceneGUI;
            Selection.selectionChanged += () => Deselect();
        }

        /// <summary>テストや他のツールから点を選ぶ。</summary>
        public static void Select(KaidoNetwork net, int spline, int knot) { selNet = net; selSpline = spline; selKnot = knot; selMore.Clear(); }

        /// <summary>選んでいる点の数。</summary>
        public static int SelectionCount => selKnot >= 0 ? 1 + selMore.Count : 0;

        // 交差点の枝の端は、どの枝の端でも同じ 1 つの点として選ぶ
        static KaidoNetwork.Node NodeAt(KaidoNetwork net, int s, int k)
        {
            var sps = net != null ? net.splineContainer.Splines : null;
            if (sps == null || s < 0 || s >= sps.Count || sps[s].Count < 2 || (k != 0 && k != sps[s].Count - 1)) return null;
            KaidoNodes.FindArm(net, s, k == sps[s].Count - 1, out var nd); return nd;
        }
        static bool Same(int s, int k, (int s, int k) q)
        {
            if (q.s == s && q.k == k) return true;
            var nd = NodeAt(selNet, s, k); return nd != null && nd == NodeAt(selNet, q.s, q.k);
        }
        /// <summary>選んである点のうち (s,k) と同じ点（無ければ (-1,-1)）。</summary>
        static (int s, int k) Stored(int s, int k)
        {
            if (selKnot >= 0 && Same(s, k, (selSpline, selKnot))) return (selSpline, selKnot);
            foreach (var q in selMore) if (Same(s, k, q)) return q;
            return (-1, -1);
        }
        static bool IsSel(int s, int k) => Stored(s, k).k >= 0;

        /// <summary>Shift+クリック: 点を選びに足す（選んである点なら外す）。足した点が主の点になる。</summary>
        static void Toggle(KaidoNetwork net, int s, int k)
        {
            if (selNet != net) { Deselect(); selNet = net; }
            var st = Stored(s, k);
            if (st.k >= 0)
            {
                if (st.s == selSpline && st.k == selKnot)
                {
                    if (selMore.Count > 0) { (selSpline, selKnot) = selMore[selMore.Count - 1]; selMore.RemoveAt(selMore.Count - 1); }
                    else Deselect();
                }
                else selMore.Remove(st);
                return;
            }
            if (selKnot >= 0) selMore.Add((selSpline, selKnot));
            selSpline = s; selKnot = k;
        }

        /// <summary>点を動かす: シーンビューの GUI の四角 r に映る点（球を出す点と同じ範囲）を選びに足す。</summary>
        public static void AddInRect(KaidoNetwork net, SceneView view, Rect r)
        {
            var splines = net.splineContainer.Splines; var m = net.transform.localToWorldMatrix; var cam = view.camera;
            if (selNet != net) { Deselect(); selNet = net; }
            for (int i = 0; i < splines.Count; i++)
                for (int k = 0; k < splines[i].Count; k++)
                {
                    Vector3 p = m.MultiplyPoint3x4((Vector3)splines[i][k].Position);
                    if (!KaidoSceneLabels.InView(cam, p, KnotViewDistance) || !r.Contains(HandleUtility.WorldToGUIPoint(p)) || IsSel(i, k)) continue;
                    if (selKnot < 0) { selSpline = i; selKnot = k; } else selMore.Add((i, k));
                }
        }

        /// <summary>
        /// 選んだ点のうち skip 以外を、水平に d だけ動かす（ground なら下にテレインがあれば地面からの高さを保ち、無ければ d.y。ground でなければ d.y だけ上下）。
        /// 交差点の端の点は交差点ごと 1 回だけ（skip の交差点は動かしてある）。
        /// </summary>
        static void MoveOthers(KaidoNetwork net, Vector3 d, bool ground, int skipS, int skipK)
        {
            var splines = net.splineContainer.Splines; var m = net.transform.localToWorldMatrix;
            var done = new HashSet<KaidoNetwork.Node>();
            KaidoNetwork.Node NodeOf(int s, int k) { var sp = splines[s]; if (sp.Count < 2 || (k != 0 && k != sp.Count - 1)) return null; KaidoNodes.FindArm(net, s, k == sp.Count - 1, out var nd); return nd; }
            if (skipS >= 0) { var sn = NodeOf(skipS, skipK); if (sn != null) done.Add(sn); }
            var all = new List<(int s, int k)>(selMore); if (selKnot >= 0) all.Add((selSpline, selKnot));
            // 動かす前の位置で決める（交差点ごと動かすと同じ交差点のほかの端も動くので）
            var moves = new List<(int s, int k, Vector3 to)>();
            foreach (var (s, k) in all)
            {
                if ((s == skipS && k == skipK) || s < 0 || s >= splines.Count || k < 0 || k >= splines[s].Count) continue;
                var nd = NodeOf(s, k);
                if (nd != null && !done.Add(nd)) continue;
                Vector3 from = m.MultiplyPoint3x4((Vector3)splines[s][k].Position), to = from + new Vector3(d.x, 0f, d.z);
                float g0 = ground ? KaidoTerrainTool.TerrainY(from) : float.NaN, g1 = ground ? KaidoTerrainTool.TerrainY(to) : float.NaN;
                to.y = !float.IsNaN(g0) && !float.IsNaN(g1) ? from.y + (g1 - g0) : from.y + d.y;
                moves.Add((s, k, to));
            }
            foreach (var (s, k, to) in moves) MoveKnot(net, s, k, net.transform.InverseTransformPoint(to));
        }

        public static bool HasSelection => selKnot >= 0;

        /// <summary>点の選択を外す（道具を替えたとき）。</summary>
        public static void Clear() => Deselect();

        static void Deselect()
        {
            selNet = null; selSpline = selKnot = -1; selMore.Clear();
            if (toolsHidden) { Tools.hidden = false; toolsHidden = false; }
        }

        static KaidoNetwork SelectedNetwork()
        {
            var go = Selection.activeGameObject;
            if (go == null) return null;
            return go.GetComponent<KaidoNetwork>();
        }

        static void OnSceneGUI(SceneView view)
        {
            var net = SelectedNetwork();
            if (net == null || net.splineContainer == null || KaidoStroke.InProgress || !KaidoStroke.ShowsKnots(net))
            {
                if (toolsHidden) { Tools.hidden = false; toolsHidden = false; }
                return;
            }
            var e = Event.current;
            bool remove = KaidoStroke.CurrentMode == KaidoStroke.Mode.RemoveKnot;
            if (e.type == EventType.KeyDown && e.keyCode == KeyCode.Escape && selKnot >= 0) { Deselect(); e.Use(); return; }
            // 点を選んでいる間の Delete: 点を消す（道路網のオブジェクトは消さない）
            if (selNet == net && selKnot >= 0)
            {
                bool del = (e.type == EventType.ValidateCommand || e.type == EventType.ExecuteCommand) && (e.commandName == "SoftDelete" || e.commandName == "Delete");
                bool key = e.type == EventType.KeyDown && (e.keyCode == KeyCode.Delete || e.keyCode == KeyCode.Backspace);
                if (del && e.type == EventType.ValidateCommand) { e.Use(); return; }
                if ((del && e.type == EventType.ExecuteCommand) || key)
                {
                    // 選んだ点を全部消す。1 つ消すと番号が変わる（交差点の付け替え・区間の継ぎ）ので、消す前の位置で探して 1 つずつ
                    var sps = net.splineContainer.Splines;
                    var at = new List<Vector3>();
                    foreach (var (s1, k1) in new List<(int s, int k)>(selMore) { (selSpline, selKnot) })
                        if (s1 >= 0 && s1 < sps.Count && k1 >= 0 && k1 < sps[s1].Count) at.Add((Vector3)sps[s1][k1].Position);
                    e.Use();
                    Deselect();
                    foreach (var q in at)
                    {
                        sps = net.splineContainer.Splines;   // 消すと区間を作り直して別のリストになる
                        int fs = -1, fk = -1;
                        for (int i = 0; i < sps.Count && fs < 0; i++) for (int k = 0; k < sps[i].Count; k++) if (Vector3.Distance((Vector3)sps[i][k].Position, q) < 1e-3f) { fs = i; fk = k; break; }
                        if (fs >= 0 && !KaidoStroke.RemoveKnot(net, fs, fk))
                            Debug.LogWarning("Kaido: this point belongs to a parallel segment (rebuilt from its parent) and cannot be removed");
                    }
                    SceneView.RepaintAll();
                    return;
                }
            }

            var container = net.splineContainer;
            var splines = container.Splines;
            var m = net.transform.localToWorldMatrix;
            if (selNet == net && (selSpline >= splines.Count || (selSpline >= 0 && selKnot >= splines[selSpline].Count))) Deselect();
            if (selNet == net) selMore.RemoveAll(q => q.s < 0 || q.s >= splines.Count || q.k < 0 || q.k >= splines[q.s].Count);   // 点を消した・区間を継いだ後の古い番号

            // 点の球（画面に映っていてカメラから KnotViewDistance 以内の点だけ）。点を消すはクリックのボタン、点を動かすはつかんで引ける
            var cam = view.camera;
            int drawn = 0;
            int hovS = -1, hovK = -1; float hovD = float.MaxValue;   // マウスの下の点（ホイールで柔らかさを変える・つかむ）
            int grabId = GUIUtility.GetControlID(grabHash, FocusType.Passive);
            float nearest = float.MaxValue;   // つかめる物までの距離（0 = 上にいる）
            for (int i = 0; i < splines.Count; i++)
            {
                var s = splines[i];
                for (int k = 0; k < s.Count; k++)
                {
                    Vector3 p = m.MultiplyPoint3x4((Vector3)s[k].Position);
                    bool sel = selNet == net && IsSel(i, k);
                    if (!sel && (!KaidoSceneLabels.InView(cam, p, KnotViewDistance) || ++drawn > MaxKnots)) continue;
                    float size = HandleUtility.GetHandleSize(p) * (sel ? 0.1f : 0.07f);
                    Handles.color = sel ? new Color(1f, 0.6f, 0.1f) : (k == 0 || k == s.Count - 1 ? new Color(0.3f, 0.9f, 1f) : Color.white);
                    if (remove)
                    {
                        if (Handles.Button(p, Quaternion.identity, size, size * 1.5f, Handles.SphereHandleCap))
                        {
                            // 点を消す: その点を消す（交差点の点はつながりを付け替える）。消すと番号が変わるので、このフレームはここで終える
                            if (!KaidoStroke.RemoveKnot(net, i, k))
                                Debug.LogWarning("Kaido: this point belongs to a parallel segment (rebuilt from its parent) and cannot be removed");
                            GUIUtility.hotControl = 0;
                            SceneView.RepaintAll();
                            return;
                        }
                        continue;
                    }
                    if (e.type == EventType.Repaint) Handles.SphereHandleCap(0, p, Quaternion.identity, size, EventType.Repaint);
                    float dc = HandleUtility.DistanceToCircle(p, size * 1.5f);
                    nearest = Mathf.Min(nearest, dc);
                    if (dc <= 0f)
                    {
                        float d = Vector2.Distance(HandleUtility.WorldToGUIPoint(p), e.mousePosition);
                        if (d < hovD) { hovD = d; hovS = i; hovK = k; }
                    }
                }
            }

            // 選んだ点が交差点の端なら、枝ごとに端の球を少し手前に出す（つかんで引くとその枝が外れる）
            KaidoNetwork.Node hovNode = null; KaidoNetwork.Arm hovArm = null; float hovPull = 0f;
            if (!remove && !dragging && selNet == net && selSpline >= 0 && selKnot >= 0 && splines[selSpline].Count >= 2 && (selKnot == 0 || selKnot == splines[selSpline].Count - 1))
            {
                KaidoNodes.FindArm(net, selSpline, selKnot != 0, out var selNode);
                if (selNode != null)
                {
                    float armD = float.MaxValue;
                    foreach (var a in selNode.arms)
                    {
                        if (a.spline < 0 || a.spline >= splines.Count || splines[a.spline].Count < 2 || KaidoStroke.IsParallel(net, a.spline)) continue;
                        var sp = splines[a.spline];
                        float len = sp.GetLength();
                        float pull = KaidoStroke.DetachPull(net, selNode, a);
                        float tt = a.end ? 1f - pull / Mathf.Max(1e-3f, len) : pull / Mathf.Max(1e-3f, len);
                        Vector3 p = m.MultiplyPoint3x4((Vector3)sp.EvaluatePosition(tt));
                        float size = HandleUtility.GetHandleSize(p) * 0.085f;
                        if (e.type == EventType.Repaint)
                        {
                            Handles.color = new Color(0.3f, 0.9f, 1f);
                            Handles.SphereHandleCap(0, p, Quaternion.identity, size, EventType.Repaint);
                        }
                        float dc = HandleUtility.DistanceToCircle(p, size * 1.5f);
                        nearest = Mathf.Min(nearest, dc);
                        if (dc <= 0f)
                        {
                            float d = Vector2.Distance(HandleUtility.WorldToGUIPoint(p), e.mousePosition);
                            if (d < armD && d <= hovD) { armD = d; hovNode = selNode; hovArm = a; hovPull = pull; }
                        }
                    }
                }
            }

            if (!remove)
            {
                if ((e.type == EventType.Layout || e.type == EventType.MouseMove) && nearest < float.MaxValue) HandleUtility.AddControl(grabId, nearest);
                var et = e.GetTypeForControl(grabId);
                if (et == EventType.MouseDown && e.button == 0 && !e.alt && (hovK >= 0 || hovArm != null))   // 球の上なら、重なっている高さの矢印より先につかむ
                {
                    GUIUtility.hotControl = grabId;
                    pressNode = hovNode; pressArm = hovArm; pressPull = hovPull;
                    pressS = hovArm != null ? -1 : hovS; pressK = hovArm != null ? -1 : hovK;
                    pressMouse = e.mousePosition; dragging = false; pressShift = e.shift;
                    e.Use();
                }
                else if (et == EventType.MouseDrag && GUIUtility.hotControl == grabId)
                {
                    if (!dragging && (e.mousePosition - pressMouse).magnitude > 4f)
                    {
                        // 1 回のドラッグで 1 回だけ、点の全体を記録する（戻すとドラッグの前の形に戻る）
                        Undo.RegisterCompleteObjectUndo(new Object[] { container, net }, "Move road point");
                        if (pressArm != null)
                        {
                            int as0 = pressArm.spline; bool aend = pressArm.end;
                            if (KaidoStroke.DetachArm(net, pressNode, pressArm, pressPull)) { pressS = as0; pressK = aend ? splines[as0].Count - 1 : 0; }
                            pressNode = null; pressArm = null;
                        }
                        if (pressS >= 0 && pressS < splines.Count && pressK >= 0 && pressK < splines[pressS].Count)
                        {
                            dragging = true;
                            // 選んである点（か Shift を押して）つかんだら、選んだ点を全部いっしょに動かす。そうでなければその点だけを選んで動かす
                            bool keep = selNet == net && (pressShift || IsSel(pressS, pressK));
                            if (!keep) Select(net, pressS, pressK);
                            else if (!IsSel(pressS, pressK)) Toggle(net, pressS, pressK);
                            else if (Stored(pressS, pressK) is var st && (st.s != selSpline || st.k != selKnot)) { selMore.Remove(st); selMore.Add((selSpline, selKnot)); selSpline = pressS; selKnot = pressK; }
                        }
                        else GUIUtility.hotControl = 0;
                    }
                    if (dragging)
                    {
                        // 点の高さの水平な面の上でカーソルを追う。下にテレインがあれば、地面の高さの差だけ上下する（地面からの高さを保つ）
                        Vector3 from = m.MultiplyPoint3x4((Vector3)splines[pressS][pressK].Position);
                        var ray = HandleUtility.GUIPointToWorldRay(e.mousePosition);
                        if (new Plane(Vector3.up, from).Raycast(ray, out float enter))
                        {
                            Vector3 to = ray.GetPoint(enter);
                            float g0 = KaidoTerrainTool.TerrainY(from), g1 = KaidoTerrainTool.TerrainY(to);
                            if (!float.IsNaN(g0) && !float.IsNaN(g1)) to.y = from.y + (g1 - g0);
                            MoveKnot(net, pressS, pressK, net.transform.InverseTransformPoint(to));   // Spline.Changed → 自動再生成
                            if (selMore.Count > 0) MoveOthers(net, to - from, true, pressS, pressK);
                            EditorUtility.SetDirty(container);
                            EditorUtility.SetDirty(net);
                        }
                    }
                    e.Use();
                }
                else if (et == EventType.MouseUp && GUIUtility.hotControl == grabId)
                {
                    GUIUtility.hotControl = 0;
                    if (dragging)
                    {
                        // 自由な端を交差点・別の端・別の道の上で離したら、そこへつなぐ（1 つだけ動かしたとき）
                        var sp = splines[pressS];
                        if (selMore.Count == 0 && sp.Count >= 2 && (pressK == 0 || pressK == sp.Count - 1) && KaidoStroke.ConnectEnd(net, pressS, pressK != 0)) Deselect();
                    }
                    else if (pressK >= 0)
                    {
                        // 引かずに離した: Shift なら選びに足す・外す。Shift なしは選ぶ（その点だけを選んでいたら外す）
                        if (pressShift) Toggle(net, pressS, pressK);
                        else if (selNet == net && selSpline == pressS && selKnot == pressK && selMore.Count == 0) Deselect();
                        else Select(net, pressS, pressK);
                    }
                    dragging = false; pressS = pressK = -1; pressNode = null; pressArm = null;
                    e.Use();
                    SceneView.RepaintAll();
                    return;
                }
                // 引いている自由な端がつながる相手に輪を出す
                if (dragging && e.type == EventType.Repaint && pressS >= 0 && pressS < splines.Count && pressK >= 0 && pressK < splines[pressS].Count)
                {
                    var sp = splines[pressS];
                    if (selMore.Count == 0 && sp.Count >= 2 && (pressK == 0 || pressK == sp.Count - 1)   // 離してつなぐのと同じ条件（1 つだけ動かすとき）
                        && KaidoStroke.FindEndSnap(net, pressS, pressK != 0, (Vector3)sp[pressK].Position, out _, out _, out _, out Vector3 at))
                    {
                        Handles.color = new Color(0.2f, 1f, 0.4f, 0.9f);
                        Handles.DrawWireDisc(m.MultiplyPoint3x4(at) + Vector3.up * 0.3f, Vector3.up, net.SegmentWidth(pressS) * 0.5f, 4f);
                    }
                }
            }

            // 点の柔らかさ: マウスの下の点でホイール（上で丸く、下で角ばる）。値はマウスの下の点、無ければ選んだ点の横に出す
            if (!remove)
            {
                if (e.type == EventType.MouseMove) view.Repaint();
                if (e.type == EventType.ScrollWheel && !e.alt && e.delta.y != 0f && KaidoSoftness.Can(net, hovS, hovK))
                {
                    KaidoSoftness.Set(net, hovS, hovK, splines[hovS].GetAutoSmoothTension(hovK) - Mathf.Sign(e.delta.y) * KaidoSoftness.Step);
                    e.Use();
                    SceneView.RepaintAll();
                }
                int ls = hovK >= 0 ? hovS : selNet == net ? selSpline : -1, lk = hovK >= 0 ? hovK : selNet == net ? selKnot : -1;
                if (e.type == EventType.Repaint && KaidoSoftness.Can(net, ls, lk))
                {
                    Vector3 lp = m.MultiplyPoint3x4((Vector3)splines[ls][lk].Position);
                    Handles.Label(lp - Vector3.up * HandleUtility.GetHandleSize(lp) * 0.15f, $"{(L10n.Japanese ? "柔らかさ" : "Softness")} {splines[ls].GetAutoSmoothTension(lk):F2}", EditorStyles.miniLabel);
                }
            }

            // 点を足すのは Inspector の「点を足す」モード（KaidoStroke.Mode.AddKnot）。点と点の間の「＋」は出さない（1）

            // 選択中の点: 標準の移動ツールの代わりに、高さを変える上向きの矢印だけを出す（横はつかんで引く）
            bool active = !remove && selNet == net && selSpline >= 0 && selKnot >= 0;
            if (active != toolsHidden) { Tools.hidden = active; toolsHidden = active; }
            if (!active) return;

            var spline = splines[selSpline];
            var knot = spline[selKnot];
            Vector3 world = m.MultiplyPoint3x4((Vector3)knot.Position);
            if (GUIUtility.hotControl != dragRecorded) dragRecorded = 0;   // ドラッグが終わった
            EditorGUI.BeginChangeCheck();
            Handles.color = Handles.yAxisColor;
            Vector3 moved = world;
            moved.y = Handles.Slider(world, Vector3.up).y;
            Handles.color = Color.white;
            if (EditorGUI.EndChangeCheck())
            {
                // 1 回のドラッグで 1 回だけ、点の全体を記録する（フレームごとに記録しない。戻すとドラッグの前の形に戻る）
                if (dragRecorded == 0 || dragRecorded != GUIUtility.hotControl) { Undo.RegisterCompleteObjectUndo(new Object[] { container, net }, "Move road point"); dragRecorded = GUIUtility.hotControl; }
                MoveKnot(net, selSpline, selKnot, net.transform.InverseTransformPoint(moved));   // Spline.Changed → 自動再生成
                float dy = m.MultiplyPoint3x4((Vector3)net.splineContainer.Splines[selSpline][selKnot].Position).y - world.y;   // 実際に動いた高さ（テレインの底で止まったら 0）
                if (selMore.Count > 0 && dy != 0f) MoveOthers(net, new Vector3(0f, dy, 0f), false, selSpline, selKnot);   // 選んだ点を全部同じ高さだけ
                EditorUtility.SetDirty(container);
                EditorUtility.SetDirty(net);
            }
            Handles.Label(world + Vector3.up * 0.6f, $"{KaidoNodes.SplineLabel(net, selSpline)}  #{selKnot}", EditorStyles.whiteBoldLabel);
        }

        /// <summary>
        /// 点を local（道路網のローカル）へ動かす。交差点につながる端の点なら交差点ごと動かす（つながる全部の端と交差点の位置を同じだけ）。
        /// 1 本の端だけ動かすと、交差点は枝の端の平均（KaidoNodes.SyncNodes）なので動かした分の 1/枝の数しか動かず、ほかの枝との間が段になる。
        /// </summary>
        public static void MoveKnot(KaidoNetwork net, int s, int k, Vector3 local)
        {
            var splines = net.splineContainer.Splines;
            var sp = splines[s];
            // テレインは底より下へ掘れないので、点をテレインの底 + 地面からの余裕より下へは動かさない（それより下げると地面が路面の上に出る）
            Vector3 w = net.transform.TransformPoint(local); float floor = KaidoTerrainTool.TerrainFloorY(w);
            if (!float.IsNaN(floor) && w.y < floor + net.liftClearance) { w.y = floor + net.liftClearance; local = net.transform.InverseTransformPoint(w); }
            Vector3 d = local - (Vector3)sp[k].Position;
            KaidoNetwork.Node node = null;
            if (sp.Count >= 2 && (k == 0 || k == sp.Count - 1)) KaidoNodes.FindArm(net, s, k == sp.Count - 1, out node);
            if (node == null)
            {
                var kn = sp[k]; kn.Position = local; sp.SetKnot(k, kn);
                // 自由な端に、前に交差点・継ぎ目で固定した向き（Broken）が残っていたら自動に戻す（古い向きのまま動かすと端で道がねじれる。前に作ったデータの分）
                if ((k == 0 || k == sp.Count - 1) && sp.GetTangentMode(k) == UnityEngine.Splines.TangentMode.Broken) sp.SetTangentMode(k, UnityEngine.Splines.TangentMode.AutoSmooth);
                return;
            }
            node.position += d;
            foreach (var a in node.arms)
            {
                if (a.spline < 0 || a.spline >= splines.Count || splines[a.spline].Count == 0) continue;
                var s2 = splines[a.spline]; int i = a.end ? s2.Count - 1 : 0;
                var kn = s2[i]; kn.Position += (Unity.Mathematics.float3)d; s2.SetKnot(i, kn);
            }
        }
    }
}
