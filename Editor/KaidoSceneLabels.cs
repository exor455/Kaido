using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>
    /// ネットワーク（または Spline 子）を選んでいる間、シーンビューに各区間の番号と交差点の番号を表示する。
    /// Inspector の区間リストにマウスを乗せた区間は黄色く強調する。
    /// </summary>
    [InitializeOnLoad]
    public static class KaidoSceneLabels
    {
        public static int HighlightSpline = -1;
        public static KaidoNetwork HighlightNet;
        static GUIStyle label, warn, pickedLabel;

        // ラベルをクリックして選んだ交差点・区間（どちらか一方。保存しない）。Inspector の道具の列の下に中身を出す
        public static KaidoNetwork PickedNet;
        public static int PickedNode = -1, PickedSpline = -1;
        public static int PickSerial;   // 選ぶたびに増える（Inspector が一覧の折りたたみを開く合図）

        /// <summary>net で選んでいる交差点・区間があるか。番号が無くなっていたら選択を外す。</summary>
        public static bool ValidatePick(KaidoNetwork net)
        {
            if (net == null || PickedNet != net) return false;
            bool ok = PickedNode >= 0 ? PickedNode < net.nodes.Count
                : PickedSpline >= 0 && net.splineContainer != null && PickedSpline < net.splineContainer.Splines.Count;
            if (!ok) ClearPick();
            return ok;
        }

        /// <summary>交差点か区間を選ぶ（ラベルをクリックしたのと同じ）。使わない方は -1。</summary>
        public static void Pick(KaidoNetwork net, int node, int spline)
        {
            PickedNet = net; PickedNode = node; PickedSpline = spline; PickSerial++;
            SceneView.RepaintAll();
            UnityEditorInternal.InternalEditorUtility.RepaintAllViews();
        }

        public static void ClearPick()
        {
            if (PickedNet == null && PickedNode < 0 && PickedSpline < 0) return;
            PickedNet = null; PickedNode = -1; PickedSpline = -1;
            SceneView.RepaintAll();
            UnityEditorInternal.InternalEditorUtility.RepaintAllViews();
        }

        static void EnsureStyles()
        {
            if (label == null)
            {
                label = new GUIStyle(EditorStyles.whiteBoldLabel) { alignment = TextAnchor.MiddleCenter, fontSize = 12 };
                label.normal.background = Texture2D.grayTexture;
                label.padding = new RectOffset(4, 4, 2, 2);
            }
            if (pickedLabel == null)
            {
                pickedLabel = new GUIStyle(label);
                pickedLabel.normal.background = MakeTex(new Color(0.95f, 0.55f, 0.1f, 0.95f));
            }
        }

        struct Lbl { public Vector3 pos; public string text; public int node, spline; }
        static readonly List<Lbl> labels = new List<Lbl>();

        /// <summary>区間 i の線を黄色く強調するか（Inspector の行にマウスを乗せている、またはラベルで選んでいる）。</summary>
        static bool SplineHighlighted(KaidoNetwork net, int i) => (HighlightNet == net && HighlightSpline == i) || (PickedNet == net && PickedSpline == i);

        /// <summary>シーンビューに出す区間・交差点のラベル（描く順。後ろほど上）。描くのもクリックの当たりもこれを使う。</summary>
        static List<Lbl> CollectLabels(KaidoNetwork net, Camera cam)
        {
            labels.Clear();
            var splines = net.splineContainer.Splines;
            var m = net.transform.localToWorldMatrix;
            for (int i = 0; i < splines.Count; i++)
            {
                var s = splines[i];
                if (s.Count < 2) continue;
                bool hi = SplineHighlighted(net, i);
                if (!hi && !InView(cam, m.MultiplyPoint3x4((Vector3)s[s.Count / 2].Position), LabelViewDistance)) continue;   // 真ん中の点で大まかに
                Vector3 mid = m.MultiplyPoint3x4((Vector3)s.EvaluatePosition(0.5f)) + Vector3.up * 1f;
                labels.Add(new Lbl { pos = mid, text = KaidoNodes.SplineLabel(net, i) + (hi ? "  ◀" : ""), node = -1, spline = i });
            }
            for (int i = 0; i < net.nodes.Count; i++)
            {
                Vector3 p = m.MultiplyPoint3x4(net.nodes[i].position) + Vector3.up * 1.5f;
                if (!InView(cam, p, LabelViewDistance)) continue;
                labels.Add(new Lbl { pos = p, text = "Node " + i + (string.IsNullOrEmpty(net.nodes[i].name) ? "" : "  " + net.nodes[i].name), node = i, spline = -1 });
            }
            return labels;
        }

        static bool IsPicked(KaidoNetwork net, Lbl l) => PickedNet == net && (l.node >= 0 ? PickedNode == l.node : PickedSpline == l.spline);

        /// <summary>ラベルは位置の点の上に出す（下の縁を点から LabelLift px 上）。点そのもの（交差点の点・道の途中）を覆わないので、点を消す・道の途中から描くがラベルに取られない。</summary>
        static Rect LabelRect(Lbl l, GUIStyle style)
        {
            var r = HandleUtility.WorldPointToSizedRect(l.pos, new GUIContent(l.text), style);
            r.y -= r.height * 0.5f + LabelLift;
            return r;
        }
        const float LabelLift = 8f;

        static readonly int PickHash = "KaidoLabelPick".GetHashCode();

        /// <summary>
        /// ラベルの上で左ボタンを押したら、その交差点・区間を選ぶ。道具（描く・点など）や Unity の選択より先に受けるため beforeSceneGui で処理し、
        /// 押した時点でイベントを使うので、ラベルの上では道具の操作は始まらない。
        /// </summary>
        static void OnBeforeSceneGUI(SceneView view)
        {
            var e = Event.current;
            int id = GUIUtility.GetControlID(PickHash, FocusType.Passive);
            if (e.GetTypeForControl(id) == EventType.MouseUp && GUIUtility.hotControl == id) { GUIUtility.hotControl = 0; e.Use(); return; }
            if (e.type != EventType.MouseDown || e.button != 0 || e.alt) return;
            var net = SelectedNetwork();
            if (net == null || net.splineContainer == null) return;
            // 点の道具・線を描く道具の間は道具が先（ラベルは表示だけ）
            if (KaidoStroke.ToolOwnsLabelClicks(net)) return;
            EnsureStyles();
            var list = CollectLabels(net, view.camera);
            for (int k = list.Count - 1; k >= 0; k--)
            {
                var l = list[k];
                if (!LabelRect(l, IsPicked(net, l) ? pickedLabel : label).Contains(e.mousePosition)) continue;
                PickedNet = net; PickedNode = l.node; PickedSpline = l.spline; PickSerial++;
                if (Selection.activeGameObject != net.gameObject) Selection.activeGameObject = net.gameObject;   // Inspector にネットワークを出す
                GUIUtility.hotControl = id;
                e.Use();
                SceneView.RepaintAll();
                UnityEditorInternal.InternalEditorUtility.RepaintAllViews();
                return;
            }
        }

        static Texture2D MakeTex(Color c)
        {
            var t = new Texture2D(1, 1) { hideFlags = HideFlags.HideAndDontSave };
            t.SetPixel(0, 0, c); t.Apply();
            return t;
        }

        public const string ShowSlopeKey = "Kaido.ui.warnSlope", ShowCurveKey = "Kaido.ui.warnCurve";
        public static bool ShowSlope { get => EditorPrefs.GetBool(ShowSlopeKey, true); set => EditorPrefs.SetBool(ShowSlopeKey, value); }
        public static bool ShowCurve { get => EditorPrefs.GetBool(ShowCurveKey, true); set => EditorPrefs.SetBool(ShowCurveKey, value); }

        /// <summary>
        /// 急カーブ・急な坂の赤い印。ギズモとして描くので、シーンビューの Gizmos メニューで「Kaido Network」を外すと消える
        /// （全体のギズモ表示を切っても消える）。種類ごとの表示は Inspector の警告の欄で切り替える。
        /// </summary>
        [DrawGizmo(GizmoType.Selected | GizmoType.InSelectionHierarchy)]
        static void DrawWarnings(KaidoNetwork net, GizmoType type)
        {
            if (net == null || net.splineContainer == null) return;
            var cam = SceneView.currentDrawingSceneView != null ? SceneView.currentDrawingSceneView.camera : null;
            if (label == null)
            {
                label = new GUIStyle(EditorStyles.whiteBoldLabel) { alignment = TextAnchor.MiddleCenter, fontSize = 12 };
                label.normal.background = Texture2D.grayTexture;
                label.padding = new RectOffset(4, 4, 2, 2);
            }
            if (warn == null)
            {
                warn = new GUIStyle(label);
                warn.normal.background = MakeTex(new Color(0.75f, 0.1f, 0.1f, 0.9f));
            }
            bool slope = ShowSlope, curve = ShowCurve;
            var m = net.transform.localToWorldMatrix;
            foreach (var w in KaidoWarnings.Get(net))
            {
                if (w.kind == KaidoWarnings.Kind.Slope ? !slope : !curve) continue;
                Vector3 p = m.MultiplyPoint3x4(w.pos);
                if (!InView(cam, p, LabelViewDistance)) continue;
                Handles.color = new Color(1f, 0.15f, 0.15f, 1f);
                float size = HandleUtility.GetHandleSize(p) * 0.25f;
                Handles.DrawWireDisc(p + Vector3.up * 0.2f, Vector3.up, Mathf.Max(1.5f, size));
                Handles.DrawLine(p, p + Vector3.up * 2.5f);
                Handles.Label(p + Vector3.up * 3f, KaidoWarnings.Label(w), warn);
            }
        }

        static KaidoSceneLabels()
        {
            SceneView.duringSceneGui += OnSceneGUI;
            SceneView.beforeSceneGui += OnBeforeSceneGUI;
        }

        /// <summary>ラベルと印を描く距離 (m)。大きい道路網で全部描くとシーンビューが重いので、画面に映る近くのものだけ。</summary>
        public const float LabelViewDistance = 800f;

        /// <summary>p がカメラの前方 maxDist 以内で、画面（少し外まで）に映っているか。</summary>
        public static bool InView(Camera cam, Vector3 p, float maxDist)
        {
            if (cam == null) return true;
            Vector3 v = cam.WorldToViewportPoint(p);
            return v.z > 0f && v.z < maxDist && v.x > -0.1f && v.x < 1.1f && v.y > -0.1f && v.y < 1.1f;
        }

        static KaidoNetwork SelectedNetwork()
        {
            var go = Selection.activeGameObject;
            if (go == null) return null;
            var net = go.GetComponent<KaidoNetwork>();
            if (net != null) return net;
            if (go.transform.parent != null) net = go.transform.parent.GetComponent<KaidoNetwork>();
            if (net == null && go.transform.parent != null && go.transform.parent.parent != null) net = go.transform.parent.parent.GetComponent<KaidoNetwork>();   // 区間・交差点ごとの部品の子
            return net;
        }

        /// <summary>一方通行の区間に、進む向きの矢印（シアン）を 15m ごとに路面の少し上へ描く。</summary>
        static void OneWayArrows(KaidoNetwork net, Spline s, Matrix4x4 m, bool forward, Camera cam)
        {
            float len = s.GetLength();
            if (len < 1f) return;
            Handles.color = new Color(0.2f, 0.9f, 1f, 1f);
            int n = Mathf.Max(1, Mathf.FloorToInt(len / 15f));
            for (int k = 0; k < n; k++)
            {
                float d = len * (k + 0.5f) / n;
                float t = s.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Normalized);
                Vector3 p = m.MultiplyPoint3x4((Vector3)s.EvaluatePosition(t)) + Vector3.up * 0.4f;
                if (!InView(cam, p, LabelViewDistance)) continue;
                Vector3 f = m.MultiplyVector((Vector3)s.EvaluateTangent(t)); f.y = 0f;
                if (f.sqrMagnitude < 1e-6f) continue;
                f = f.normalized * (forward ? 1f : -1f);
                Vector3 r = Vector3.Cross(Vector3.up, f);
                const float L = 2.2f, W = 0.9f;
                Handles.DrawAAPolyLine(6f, p - f * L, p + f * L);
                Handles.DrawAAPolyLine(6f, p + f * L - f * W + r * W, p + f * L, p + f * L - f * W - r * W);
            }
        }

        static void OnSceneGUI(SceneView view)
        {
            var net = SelectedNetwork();
            if (net == null || net.splineContainer == null) return;
            if (Event.current.type != EventType.Repaint) return;
            EnsureStyles();
            ValidatePick(net);

            var splines = net.splineContainer.Splines;
            var m = net.transform.localToWorldMatrix;
            var cam = view.camera;
            for (int i = 0; i < splines.Count; i++)
            {
                var s = splines[i];
                if (s.Count < 2) continue;
                bool hi = SplineHighlighted(net, i);
                if (!hi && !InView(cam, m.MultiplyPoint3x4((Vector3)s[s.Count / 2].Position), LabelViewDistance)) continue;   // 真ん中の点で大まかに
                if (hi)
                {
                    // 線を太く黄色で描く
                    Handles.color = new Color(1f, 0.9f, 0.1f, 1f);
                    const int n = 48;
                    var pts = new Vector3[n + 1];
                    for (int k = 0; k <= n; k++) pts[k] = m.MultiplyPoint3x4((Vector3)s.EvaluatePosition(k / (float)n)) + Vector3.up * 0.3f;
                    Handles.DrawAAPolyLine(8f, pts);
                }
                // 一方通行: 進む向きの矢印（17）。「向きを反転」でこの向きが変わる
                var ow = net.SegmentOneWay(i);
                if (ow != KaidoNetwork.OneWay.None) OneWayArrows(net, s, m, ow == KaidoNetwork.OneWay.Forward, cam);
            }
            // 区間と交差点のラベル（クリックで選べる。選んだものはオレンジ）
            Handles.BeginGUI();
            foreach (var l in CollectLabels(net, cam))
            {
                var st = IsPicked(net, l) ? pickedLabel : label;
                var r = LabelRect(l, st);
                GUI.Label(r, l.text, st);
                EditorGUIUtility.AddCursorRect(r, MouseCursor.Link);
            }
            Handles.EndGUI();
            // 急カーブ・急な坂の印は DrawWarnings（ギズモ）で描く。シーンビューの Gizmos メニューの「Kaido Network」で消せる
            // 検査の結果（紫の輪と番号。Inspector の「検査」の一覧と同じ番号）
            KaidoAudit.DrawMarkers(net, cam);
        }
    }
}
