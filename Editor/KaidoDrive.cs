using System.Collections.Generic;
using System.IO;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 走って見る（36）: シーンビューのカメラが運転席の目線（左車線、目の高さ 1.2m）で区間を走る。
    /// 交差点では道なりの枝（無ければいちばんまっすぐな枝）へ続ける。再生・一時停止・速さ・逆走、気になった所で「その場の点を選ぶ」。
    /// コマを撮る: 区間ごとに一定距離ごとの運転席の目線の画像を撮って 1 枚に並べる（貫通・段差の見落とし確認用）。
    /// </summary>
    [InitializeOnLoad]
    public static class KaidoDrive
    {
        static KaidoNetwork net;
        static int spline = -1;
        static bool forwardDir = true;   // スプラインの向きに走るか
        static float dist;               // スプライン上の距離
        static bool playing;
        static float speedKmh = 40f;
        static double lastTime;
        public static bool Active => net != null;
        const float Eye = 1.2f;

        static KaidoDrive()
        {
            EditorApplication.update += Update;
            SceneView.duringSceneGui += OnSceneGUI;
        }

        public static void Start(KaidoNetwork n, int s, bool reverse = false)
        {
            if (n == null || n.splineContainer == null || s < 0 || s >= n.splineContainer.Splines.Count) return;
            net = n; spline = s; forwardDir = !reverse;
            float len = n.splineContainer.Splines[s].GetLength();
            dist = forwardDir ? 0f : len;
            playing = true;
            lastTime = EditorApplication.timeSinceStartup;
            Apply();
        }

        public static void Stop() { net = null; spline = -1; playing = false; SceneView.RepaintAll(); }

        /// <summary>今の位置の運転席の目（ワールド座標）と前向き。</summary>
        static bool Pose(KaidoNetwork n, int s, float d, bool fwd, out Vector3 eye, out Vector3 dir)
        {
            eye = dir = Vector3.zero;
            var sp = n.splineContainer.Splines[s];
            float len = sp.GetLength();
            if (len < 0.1f) return false;
            float t = sp.ConvertIndexUnit(Mathf.Clamp(d, 0f, len), PathIndexUnit.Distance, PathIndexUnit.Normalized);
            sp.Evaluate(t, out var p, out var tan, out _);
            Vector3 f = ((Vector3)tan).normalized; if (!fwd) f = -f;
            Vector3 flat = f; flat.y = 0f;
            if (flat.sqrMagnitude < 1e-6f) return false;
            Vector3 right = Vector3.Cross(Vector3.up, flat.normalized);
            // 左側通行: 進行方向の左の車線の中ほど。一方通行なら道の真ん中
            float half = n.SegmentWidth(s) * 0.5f;
            bool oneWay = n.SegmentOneWay(s) != KaidoNetwork.OneWay.None;
            float lat = oneWay ? 0f : -half * 0.5f;
            Vector3 local = (Vector3)p + right * lat + Vector3.up * Eye;
            // 先を見る（3m 先の路面の高さに合わせて少し下を向く）
            // 区間の端から 8m 以内では、先の点が端で止まって目だけが近づき、真下を向いてしまう。足りない分は端の向きにそのまま延ばす
            float want = Mathf.Clamp(d, 0f, len) + (fwd ? 8f : -8f), inside = Mathf.Clamp(want, 0f, len);
            float t2 = sp.ConvertIndexUnit(inside, PathIndexUnit.Distance, PathIndexUnit.Normalized);
            sp.Evaluate(t2, out var p2, out var tan2, out _);
            Vector3 ahead = (Vector3)p2 + ((Vector3)tan2).normalized * (want - inside) + right * lat + Vector3.up * (Eye * 0.6f);
            Vector3 look = ahead - local;
            if (look.sqrMagnitude < 0.01f) look = f;
            eye = n.transform.TransformPoint(local);
            dir = n.transform.TransformDirection(look.normalized);
            return true;
        }

        static void Apply()
        {
            var sv = SceneView.lastActiveSceneView;
            if (sv == null || net == null) return;
            if (!Pose(net, spline, dist, forwardDir, out var eye, out var dir)) return;
            var rot = Quaternion.LookRotation(dir, Vector3.up);
            // シーンビューのカメラは pivot から size に応じた距離だけ後ろにいる。size を小さくしてカメラを目の位置に置く
            sv.LookAt(eye + dir * 0.05f, rot, 0.05f, false, true);
            sv.Repaint();
        }

        /// <summary>区間の端に着いたら、交差点の道なり（無ければいちばんまっすぐな枝）の区間へ。無ければ止まる。</summary>
        static bool Next()
        {
            bool atEnd = forwardDir;   // スプラインの終点に着いた
            Pose(net, spline, dist, forwardDir, out _, out var dirNow);
            foreach (var node in net.nodes)
            {
                KaidoNetwork.Arm me = null;
                foreach (var a in node.arms) if (a.spline == spline && a.end == atEnd) me = a;
                if (me == null) continue;
                KaidoNetwork.Arm best = null; float score = float.MinValue;
                foreach (var a in node.arms)
                {
                    if (a == me) continue;
                    var sp = net.splineContainer.Splines[a.spline];
                    float len = sp.GetLength();
                    // その枝へ入って交差点から離れる向き
                    bool fwd = !a.end;
                    if (!Pose(net, a.spline, fwd ? 0f : len, fwd, out _, out var d2)) continue;
                    // 一方通行の逆走はしない
                    var ow = net.SegmentOneWay(a.spline);
                    if (ow != KaidoNetwork.OneWay.None && (ow == KaidoNetwork.OneWay.Forward) != fwd) continue;
                    float s = Vector3.Dot(new Vector3(dirNow.x, 0, dirNow.z).normalized, new Vector3(d2.x, 0, d2.z).normalized);
                    if (me.kind == KaidoNetwork.ArmKind.Through && a.kind == KaidoNetwork.ArmKind.Through) s += 2f;   // 道なりを優先
                    if (s > score) { score = s; best = a; }
                }
                if (best == null) return false;
                spline = best.spline; forwardDir = !best.end;
                dist = forwardDir ? 0f : net.splineContainer.Splines[spline].GetLength();
                return true;
            }
            return false;
        }

        static void Update()
        {
            if (net == null) return;
            double now = EditorApplication.timeSinceStartup;
            float dt = Mathf.Min(0.1f, (float)(now - lastTime));
            lastTime = now;
            if (!playing) return;
            if (net.splineContainer == null || spline >= net.splineContainer.Splines.Count) { Stop(); return; }
            float len = net.splineContainer.Splines[spline].GetLength();
            dist += (forwardDir ? 1f : -1f) * speedKmh / 3.6f * dt;
            if (dist > len || dist < 0f)
            {
                float over = dist > len ? dist - len : -dist;
                if (!Next()) { dist = Mathf.Clamp(dist, 0f, len); playing = false; }
                else dist += (forwardDir ? 1f : -1f) * over;
            }
            Apply();
        }

        static void OnSceneGUI(SceneView view)
        {
            if (net == null) return;
            var e = Event.current;
            if (e.type == EventType.KeyDown && e.keyCode == KeyCode.Escape) { Stop(); e.Use(); return; }
            if (e.type == EventType.KeyDown && e.keyCode == KeyCode.Space) { playing = !playing; lastTime = EditorApplication.timeSinceStartup; e.Use(); }
            bool ja = L10n.Japanese;
            Handles.BeginGUI();
            var r = new Rect(10, view.position.height - 92, 560, 64);
            GUI.Box(r, GUIContent.none);
            GUILayout.BeginArea(new Rect(r.x + 6, r.y + 6, r.width - 12, r.height - 12));
            GUILayout.Label($"{(ja ? "走って見る" : "Drive")}  {KaidoNodes.SplineLabel(net, spline)}  {dist:F0} m  /  {net.splineContainer.Splines[spline].GetLength():F0} m", EditorStyles.whiteBoldLabel);
            using (new GUILayout.HorizontalScope())
            {
                if (GUILayout.Button(playing ? (ja ? "一時停止" : "Pause") : (ja ? "再生" : "Play"), GUILayout.Width(70))) { playing = !playing; lastTime = EditorApplication.timeSinceStartup; }
                if (GUILayout.Button(ja ? "逆向き" : "Reverse", GUILayout.Width(60))) forwardDir = !forwardDir;
                GUILayout.Label(ja ? "速さ" : "Speed", GUILayout.Width(32));
                speedKmh = GUILayout.HorizontalSlider(speedKmh, 5f, 120f, GUILayout.Width(110));
                GUILayout.Label($"{speedKmh:F0} km/h", GUILayout.Width(62));
                if (GUILayout.Button(ja ? "その場の点を選ぶ" : "Select point here", GUILayout.Width(110)))
                {
                    // いちばん近い点を選んで止まる（そのまま移動ツールで動かせる）
                    var sp = net.splineContainer.Splines[spline];
                    float t = sp.ConvertIndexUnit(dist, PathIndexUnit.Distance, PathIndexUnit.Knot);
                    int k = Mathf.Clamp(Mathf.RoundToInt(t), 0, sp.Count - 1);
                    var n = net; int s = spline;
                    Stop();
                    Selection.activeGameObject = n.gameObject;
                    KaidoKnotHandles.Select(n, s, k);
                    Tools.current = Tool.Move;
                    var v = SceneView.lastActiveSceneView;
                    if (v != null) v.LookAt(n.transform.TransformPoint((Vector3)sp[k].Position), Quaternion.Euler(35f, v.rotation.eulerAngles.y, 0f), 20f);
                }
                if (GUILayout.Button(ja ? "終了 (Esc)" : "Stop (Esc)", GUILayout.Width(70))) Stop();
            }
            GUILayout.EndArea();
            Handles.EndGUI();
        }

        // ---- コマを撮る ----

        /// <summary>
        /// 区間ごとに every m ごとの運転席の目線の画像を撮り、1 区間 1 行（往路）で並べた 1 枚の画像にする。
        /// Assets/KaidoData/Checks に保存して Project で示す。返り値は保存したパス。
        /// </summary>
        public static string ContactSheet(KaidoNetwork n, IList<int> splines, float every = 20f, int maxPerRow = 10)
        {
            if (n == null || splines == null || splines.Count == 0) return null;
            const int W = 256, H = 144;
            var rows = new List<List<(Vector3 eye, Vector3 dir)>>();
            foreach (int s in splines)
            {
                var row = new List<(Vector3, Vector3)>();
                float len = n.splineContainer.Splines[s].GetLength();
                int cnt = Mathf.Clamp(Mathf.FloorToInt(len / every) + 1, 1, maxPerRow);
                for (int k = 0; k < cnt; k++)
                {
                    float d = cnt == 1 ? len * 0.5f : Mathf.Lerp(2f, len - 2f, k / (float)(cnt - 1));
                    if (Pose(n, s, d, true, out var eye, out var dir)) row.Add((eye, dir));
                }
                rows.Add(row);
            }
            int cols = 1; foreach (var r in rows) cols = Mathf.Max(cols, r.Count);
            var sheet = new Texture2D(cols * W, rows.Count * H, TextureFormat.RGB24, false);
            var fill = new Color[sheet.width * sheet.height]; for (int i = 0; i < fill.Length; i++) fill[i] = new Color(0.15f, 0.15f, 0.15f);
            sheet.SetPixels(fill);
            var camGo = new GameObject("__KaidoDriveCam") { hideFlags = HideFlags.HideAndDontSave };
            var cam = camGo.AddComponent<Camera>();
            cam.fieldOfView = 60f; cam.nearClipPlane = 0.1f; cam.farClipPlane = 2000f;
            var sv = SceneView.lastActiveSceneView;
            if (sv != null) { cam.clearFlags = CameraClearFlags.Skybox; } else { cam.clearFlags = CameraClearFlags.SolidColor; cam.backgroundColor = new Color(0.62f, 0.72f, 0.86f); }
            var rt = new RenderTexture(W, H, 24) { antiAliasing = 2 };
            cam.targetTexture = rt;
            var tex = new Texture2D(W, H, TextureFormat.RGB24, false);
            try
            {
                for (int y = 0; y < rows.Count; y++)
                {
                    EditorUtility.DisplayProgressBar("Kaido", L10n.Japanese ? "コマを撮っています…" : "Capturing frames...", (float)y / rows.Count);
                    for (int x = 0; x < rows[y].Count; x++)
                    {
                        cam.transform.SetPositionAndRotation(rows[y][x].eye, Quaternion.LookRotation(rows[y][x].dir, Vector3.up));
                        cam.Render();
                        RenderTexture.active = rt;
                        tex.ReadPixels(new Rect(0, 0, W, H), 0, 0); tex.Apply();
                        RenderTexture.active = null;
                        sheet.SetPixels(x * W, (rows.Count - 1 - y) * H, W, H, tex.GetPixels());
                    }
                }
            }
            finally
            {
                EditorUtility.ClearProgressBar();
                cam.targetTexture = null;
                Object.DestroyImmediate(rt); Object.DestroyImmediate(tex); Object.DestroyImmediate(camGo);
            }
            sheet.Apply();
            string dir2 = KaidoPaths.Data + "/Checks";
            Directory.CreateDirectory(dir2);
            string path = $"{dir2}/drive_{n.name.Replace(' ', '_')}_{System.DateTime.Now:yyyyMMdd_HHmmss}.png";
            File.WriteAllBytes(path, sheet.EncodeToPNG());
            Object.DestroyImmediate(sheet);
            // 何行目がどの区間かの対応
            var txt = new System.Text.StringBuilder();
            for (int y = 0; y < splines.Count; y++) txt.AppendLine($"{y + 1}: {KaidoNodes.SplineLabel(n, splines[y])}");
            File.WriteAllText(Path.ChangeExtension(path, ".txt"), txt.ToString());
            AssetDatabase.Refresh();
            var asset = AssetDatabase.LoadAssetAtPath<Texture2D>(path);
            if (asset != null) EditorGUIUtility.PingObject(asset);
            return path;
        }
    }
}
