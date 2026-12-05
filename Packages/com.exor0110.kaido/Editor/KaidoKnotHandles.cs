using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 「点を動かす」「点を消す」の道具の間だけ、シーンビューに各スプラインの点（ノット）を表示する（ほかの道具では出さないので、点の上からでも描ける）。
    /// 点を動かす: 点をクリックすると選択され、XYZ の矢印で動かせる。Esc で選択解除、Delete で消す。点を消す: 点をクリックで消す。
    /// 動かすと Spline.Changed → KaidoSplineWatcher が再生成する。
    /// </summary>
    [InitializeOnLoad]
    public static class KaidoKnotHandles
    {
        static KaidoNetwork selNet;
        static int selSpline = -1, selKnot = -1;
        static bool toolsHidden;
        static int dragRecorded;   // Undo を記録したドラッグ（ハンドルの番号）
        // 点の球を描く距離と上限。大きい道路網（点が数千）で全部ボタンにするとシーンビューが重いので、画面に映る近くの点だけ
        const float KnotViewDistance = 250f;
        const int MaxKnots = 1500;

        static KaidoKnotHandles()
        {
            SceneView.duringSceneGui += OnSceneGUI;
            Selection.selectionChanged += () => Deselect();
        }

        /// <summary>テストや他のツールから点を選ぶ。</summary>
        public static void Select(KaidoNetwork net, int spline, int knot) { selNet = net; selSpline = spline; selKnot = knot; }

        public static bool HasSelection => selKnot >= 0;

        /// <summary>点の選択を外す（道具を替えたとき）。</summary>
        public static void Clear() => Deselect();

        static void Deselect()
        {
            selNet = null; selSpline = selKnot = -1;
            if (toolsHidden) { Tools.hidden = false; toolsHidden = false; }
        }

        static KaidoNetwork SelectedNetwork()
        {
            var go = Selection.activeGameObject;
            if (go == null) return null;
            return go.GetComponent<KaidoNetwork>();
        }

        /// <summary>
        /// Local のときのハンドルの向き: その点での道路の向き（青 = 道路の進む向き（水平）、赤 = 道路の横、緑 = 上）。
        /// 端の点は道路の外へ向かう向きにするので、青の矢印を引けば道路が延びる（3）。
        /// </summary>
        static Quaternion RoadRotation(KaidoNetwork net, Spline spline, int knot)
        {
            if (spline.Count < 2) return net.transform.rotation;
            float t = spline.ConvertIndexUnit(knot, PathIndexUnit.Knot, PathIndexUnit.Normalized);
            Vector3 f = net.transform.TransformDirection((Vector3)spline.EvaluateTangent(Mathf.Clamp01(t)));
            f.y = 0f;
            if (f.sqrMagnitude < 1e-8f) return net.transform.rotation;
            if (knot == 0) f = -f;   // 始点は外（始点より前）へ
            return Quaternion.LookRotation(f.normalized, Vector3.up);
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
                    int s0 = selSpline, k0 = selKnot;
                    e.Use();
                    Deselect();
                    if (!KaidoStroke.RemoveKnot(net, s0, k0))
                        Debug.LogWarning("Kaido: this point belongs to a parallel segment (rebuilt from its parent) and cannot be removed");
                    SceneView.RepaintAll();
                    return;
                }
            }

            var container = net.splineContainer;
            var splines = container.Splines;
            var m = net.transform.localToWorldMatrix;
            if (selNet == net && (selSpline >= splines.Count || (selSpline >= 0 && selKnot >= splines[selSpline].Count))) Deselect();

            // 点のボタン（画面に映っていてカメラから KnotViewDistance 以内の点だけ）
            var cam = view.camera;
            int drawn = 0;
            int hovS = -1, hovK = -1; float hovD = float.MaxValue;   // マウスの下の点（ホイールで柔らかさを変える）
            for (int i = 0; i < splines.Count; i++)
            {
                var s = splines[i];
                for (int k = 0; k < s.Count; k++)
                {
                    Vector3 p = m.MultiplyPoint3x4((Vector3)s[k].Position);
                    bool sel = selNet == net && selSpline == i && selKnot == k;
                    if (!sel && (!KaidoSceneLabels.InView(cam, p, KnotViewDistance) || ++drawn > MaxKnots)) continue;
                    float size = HandleUtility.GetHandleSize(p) * (sel ? 0.1f : 0.07f);
                    if (!remove && HandleUtility.DistanceToCircle(p, size * 1.5f) <= 0f)
                    {
                        float d = Vector2.Distance(HandleUtility.WorldToGUIPoint(p), e.mousePosition);
                        if (d < hovD) { hovD = d; hovS = i; hovK = k; }
                    }
                    Handles.color = sel ? new Color(1f, 0.6f, 0.1f) : (k == 0 || k == s.Count - 1 ? new Color(0.3f, 0.9f, 1f) : Color.white);
                    if (Handles.Button(p, Quaternion.identity, size, size * 1.5f, Handles.SphereHandleCap))
                    {
                        if (remove)
                        {
                            // 点を消す: その点を消す（交差点の点はつながりを付け替える）。消すと番号が変わるので、このフレームはここで終える
                            if (!KaidoStroke.RemoveKnot(net, i, k))
                                Debug.LogWarning("Kaido: this point belongs to a parallel segment (rebuilt from its parent) and cannot be removed");
                            GUIUtility.hotControl = 0;
                            SceneView.RepaintAll();
                            return;
                        }
                        if (sel) Deselect();
                        else { selNet = net; selSpline = i; selKnot = k; }
                        SceneView.RepaintAll();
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

            // 選択中の点: 標準の移動ツールの代わりに XYZ ハンドルを出す
            bool active = !remove && selNet == net && selSpline >= 0 && selKnot >= 0;
            if (active != toolsHidden) { Tools.hidden = active; toolsHidden = active; }
            if (!active) return;

            var spline = splines[selSpline];
            var knot = spline[selKnot];
            Vector3 world = m.MultiplyPoint3x4((Vector3)knot.Position);
            if (GUIUtility.hotControl != dragRecorded) dragRecorded = 0;   // ドラッグが終わった
            EditorGUI.BeginChangeCheck();
            Vector3 moved = Handles.PositionHandle(world, Tools.pivotRotation == PivotRotation.Local ? RoadRotation(net, spline, selKnot) : Quaternion.identity);
            if (EditorGUI.EndChangeCheck())
            {
                // 1 回のドラッグで 1 回だけ、点の全体を記録する（フレームごとに記録しない。戻すとドラッグの前の形に戻る）
                if (dragRecorded == 0 || dragRecorded != GUIUtility.hotControl) { Undo.RegisterCompleteObjectUndo(new Object[] { container, net }, "Move road point"); dragRecorded = GUIUtility.hotControl; }
                MoveKnot(net, selSpline, selKnot, net.transform.InverseTransformPoint(moved));   // Spline.Changed → 自動再生成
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
            Vector3 d = local - (Vector3)sp[k].Position;
            KaidoNetwork.Node node = null;
            if (sp.Count >= 2 && (k == 0 || k == sp.Count - 1)) KaidoNodes.FindArm(net, s, k == sp.Count - 1, out node);
            if (node == null)
            {
                var kn = sp[k]; kn.Position = local; sp.SetKnot(k, kn);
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
