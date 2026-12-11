using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    [CustomEditor(typeof(KaidoNetwork))]
    public class KaidoInspector : UnityEditor.Editor
    {
        // 折りたたみの開閉は EditorPrefs に保存（既定は全て閉）
        static readonly Dictionary<string, bool> foldCache = new Dictionary<string, bool>();

        static bool Fold(string key, string label)
        {
            string k = "Kaido.ui." + key;
            if (!foldCache.TryGetValue(k, out bool v)) { v = EditorPrefs.GetBool(k, false); foldCache[k] = v; }
            bool nv = EditorGUILayout.Foldout(v, label, true, EditorStyles.foldoutHeader);
            if (nv != v) { foldCache[k] = nv; EditorPrefs.SetBool(k, nv); }
            return nv;
        }

        void P(string prop, string key = null, string en = null)
        {
            var sp = serializedObject.FindProperty(prop);
            if (sp != null) EditorGUILayout.PropertyField(sp, L10n.C(key ?? prop, en), true);
        }

        void H(string key, string en) => EditorGUILayout.LabelField(L10n.S(key, en), EditorStyles.boldLabel);

        static void Sub(string key, string en) => EditorGUILayout.LabelField(L10n.S(key, en), EditorStyles.miniBoldLabel);

        /// <summary>テレインを変える段（合わせる・戻す）と、道を変える段（沿わせる）。net を渡せばその道路網だけ、無ければシーン内の全道路網を沿わせる。押したら true。</summary>
        public static bool DrawTerrainButtons(UnityEngine.SceneManagement.Scene scene, KaidoNetwork net = null)
        {
            bool has = KaidoTerrainTool.HasBackup(scene), pressed = false;
            using (new EditorGUILayout.HorizontalScope())
            {
                if (GUILayout.Button(L10n.C("b.flatten", "Fit terrain to roads"))) { KaidoTerrainTool.FlattenAll(scene); pressed = true; }
                using (new EditorGUI.DisabledScope(!has))
                    if (GUILayout.Button(L10n.C("b.restore", "Restore terrain"))) { KaidoTerrainTool.RestoreAll(scene); pressed = true; }
            }
            if (GUILayout.Button(L10n.C("b.follow", "Fit roads to terrain")))
            {
                int moved = 0, added = 0;
                foreach (var n in net != null ? new List<KaidoNetwork> { net } : KaidoGenerator.FindNetworks(scene))
                {
                    if (n.splineContainer == null || !n.isActiveAndEnabled) continue;
                    moved += KaidoTerrainTool.FollowTerrain(n, null, out int a); added += a;
                }
                Debug.Log($"Kaido: moved {moved} point(s), added {added} point(s) to follow the terrain");
                pressed = true;
            }
            return pressed;
        }

        /// <summary>プリセットのドロップダウン。選んだら true を返し、material に入れる。allowNone で「(既定)」を先頭に出す。</summary>
        static KaidoNetwork.Style popupStyle;   // 今描いているネットワークの見た目（ドロップダウンを絞る）

        static bool PresetPopup(GUIContent label, ref Material material, bool allowNone)
        {
            var mats = KaidoPresets.FindMaterials(popupStyle);
            var labels = new string[mats.Count + 1];
            labels[0] = allowNone ? (L10n.Japanese ? "(既定)" : "(default)") : "(custom)";
            for (int i = 0; i < mats.Count; i++) labels[i + 1] = mats[i].name;
            int current = Mathf.Max(0, mats.IndexOf(material) + 1);
            if (allowNone && material != null && current == 0) current = 0; // 独自マテリアルは「(既定)」扱いで表示
            int chosen = EditorGUILayout.Popup(label, current, labels);
            if (chosen == current) return false;
            if (chosen == 0) { if (!allowNone) return false; material = null; return true; }
            material = mats[chosen - 1];
            return true;
        }

        bool DrawMaterialPreset(KaidoNetwork net)
        {
            var mats = KaidoPresets.FindMaterials(net.style);
            var labels = new string[mats.Count + 1];
            labels[0] = "(custom)";
            for (int i = 0; i < mats.Count; i++) labels[i + 1] = mats[i].name;
            int current = Mathf.Max(0, mats.IndexOf(net.material) + 1);
            int chosen = EditorGUILayout.Popup(L10n.C("materialPreset", "Material Preset"), current, labels);
            if (chosen == current) return false;
            if (chosen == 0) return false;
            Undo.RecordObject(net, "Change road material");
            net.material = mats[chosen - 1];
            EditorUtility.SetDirty(net);
            return true;
        }

        static readonly string[] RoadsideNamesJa = { "ガードレール", "ガードパイプ", "ガードケーブル", "コンクリート壁", "縁石", "歩道", "歩行者柵", "視線誘導標", "遮音壁", "乗入れ部", "ボックスビーム", "木製防護柵", "橋梁用防護柵", "道路照明", "電柱", "側溝", "プレハブ", "街路樹", "バス停", "ラバーポール", "サーキットの縁石", "植え込み", "金網フェンス", "線形誘導標", "カーブミラー" };
        static readonly string[] RoadsideNamesEn = { "Guardrail", "Guard pipe", "Guard cable", "Concrete wall", "Curb", "Sidewalk", "Pedestrian fence", "Delineator", "Sound wall", "Driveway", "Box beam", "Wooden guardrail", "Bridge railing", "Street light", "Utility pole", "Gutter", "Prefab", "Street tree", "Bus stop", "Center poles", "Circuit kerb", "Hedge", "Mesh fence", "Chevron signs", "Curve mirror" };

        /// <summary>RoadsideType の表示名（現在の言語、enum の並び順）。</summary>
        public static string[] RoadsideTypeNames() => L10n.Japanese ? RoadsideNamesJa : RoadsideNamesEn;

        /// <summary>「道路タイプ」のドロップダウン。今の値に一致するタイプ（無ければ None）を表示し、別のタイプを選んだらその値、それ以外は -1。</summary>
        static int RoadTypePopup(KaidoNetwork net, int segment)
        {
            // 「一般道＋歩道」は候補に出さない（歩道は沿道で塗る）。今の値がそれに一致している道でだけ、名前を出すために残す
            var types = KaidoRoadTypes.Labels;
            int match = KaidoRoadTypes.Match(net, segment);
            var labels = new List<string> { "None" }; var values = new List<int> { -1 };
            for (int k = 0; k < types.Length; k++)
                if (k != (int)KaidoRoadTypes.RoadType.LocalSidewalk || k == match) { labels.Add(types[k]); values.Add(k); }
            int current = Mathf.Max(0, values.IndexOf(match));
            int idx = EditorGUILayout.Popup(L10n.C("b.roadType", "Road type", "Sets width, markings and material at once. Shows the type that matches the current values, or None"), current, labels.ToArray());
            return idx != current && idx > 0 ? values[idx] : -1;
        }

        // ---- 道具 ----

        enum ToolTab { Draw, Line, Side, Crosswalk, AddKnot, EditPoints, Split, Erase, Over, RemoveKnot, Paint, EraseWhole, Signal }   // 数は EditorPrefs に保存するので末尾に足す（EditPoints = 点を動かす、EraseWhole = 区間ごと消す）
        const string ToolKey = "Kaido.ui.tool";
        static ToolTab Tab { get => (ToolTab)Mathf.Clamp(EditorPrefs.GetInt(ToolKey, 0), 0, (int)ToolTab.Signal); set => EditorPrefs.SetInt(ToolKey, (int)value); }

        static KaidoStroke.Mode? ModeOf(ToolTab t)
        {
            switch (t)
            {
                case ToolTab.Draw: return KaidoStroke.Mode.Draw;
                case ToolTab.Line: return KaidoStroke.Mode.Line;
                case ToolTab.Side: return KaidoStroke.Mode.Side;
                case ToolTab.Paint: return KaidoStroke.Mode.Paint;
                case ToolTab.Crosswalk: return KaidoStroke.Mode.Crosswalk;
                case ToolTab.Signal: return KaidoStroke.Mode.Signal;
                case ToolTab.AddKnot: return KaidoStroke.Mode.AddKnot;
                case ToolTab.Split: return KaidoStroke.Mode.Split;
                case ToolTab.Erase: case ToolTab.EraseWhole: return KaidoStroke.Mode.Erase;
                case ToolTab.Over: return KaidoStroke.Mode.Over;
                case ToolTab.EditPoints: return KaidoStroke.Mode.MoveKnot;
                case ToolTab.RemoveKnot: return KaidoStroke.Mode.RemoveKnot;
                default: return null;
            }
        }

        /// <summary>今入っている道具（KaidoStroke の道具）に当たる ToolTab。</summary>
        static ToolTab TabOf(KaidoStroke.Mode m)
        {
            switch (m)
            {
                case KaidoStroke.Mode.Line: return ToolTab.Line;
                case KaidoStroke.Mode.Over: return ToolTab.Over;
                case KaidoStroke.Mode.Crosswalk: return ToolTab.Crosswalk;
                case KaidoStroke.Mode.Signal: return ToolTab.Signal;
                case KaidoStroke.Mode.Side: return ToolTab.Side;
                case KaidoStroke.Mode.Paint: return ToolTab.Paint;
                case KaidoStroke.Mode.AddKnot: return ToolTab.AddKnot;
                case KaidoStroke.Mode.Split: return ToolTab.Split;
                case KaidoStroke.Mode.Erase: return KaidoStroke.EraseWhole ? ToolTab.EraseWhole : ToolTab.Erase;
                case KaidoStroke.Mode.MoveKnot: return ToolTab.EditPoints;
                case KaidoStroke.Mode.RemoveKnot: return ToolTab.RemoveKnot;
                default: return ToolTab.Draw;
            }
        }

        // 道路の下の段: 塗る（何も選ばない = 描く）・操作・消す
        static ToolTab[] RoadItems(int sub)
        {
            switch (sub)
            {
                case 1: return KaidoFeatures.ShowDetails ? new[] { ToolTab.AddKnot, ToolTab.EditPoints, ToolTab.RemoveKnot, ToolTab.Split } : new[] { ToolTab.AddKnot, ToolTab.EditPoints, ToolTab.RemoveKnot };   // 分けるは詳細を表示のときだけ
                case 2: return new[] { ToolTab.Erase, ToolTab.EraseWhole };
                default: return new[] { ToolTab.Line, ToolTab.Over, ToolTab.Crosswalk, ToolTab.Signal };
            }
        }
        static int TopOf(ToolTab t) => t == ToolTab.Paint ? 1 : t == ToolTab.Side ? 2 : 0;
        static int RoadSubOf(ToolTab t) => System.Array.IndexOf(RoadItems(1), t) >= 0 || t == ToolTab.Split ? 1 : System.Array.IndexOf(RoadItems(2), t) >= 0 ? 2 : 0;

        static void Select(KaidoNetwork net, ToolTab t)
        {
            Tab = t;
            KaidoStroke.Start(net, ModeOf(t).Value);
            KaidoStroke.EraseWhole = t == ToolTab.EraseWhole;
        }

        /// <summary>1 つ選ぶボタンの列。道具に入っている間（シーンで使える間）だけ、選んでいる物を押した見た目（Unity 標準の薄い青、色は足さない）にする。抜けている間は普段の色。押されたボタンの番号（選んでいる物をもう一度押しても返す）、無ければ -1。</summary>
        static int ToolRow(GUIContent[] labels, int selected, bool active, float height)
        {
            int hit = -1;
            var bold = new GUIStyle("Button") { fontStyle = FontStyle.Bold };
            using (new EditorGUILayout.HorizontalScope())
            {
                for (int i = 0; i < labels.Length; i++)
                {
                    bool on = i == selected;
                    var prev = GUI.backgroundColor;
                    bool lit = on && active;
                    bool want = GUILayout.Toggle(lit, labels[i], lit ? bold : (GUIStyle)"Button", GUILayout.Height(height), GUILayout.MinWidth(40));
                    GUI.backgroundColor = prev;
                    if (want != lit) hit = i;
                }
            }
            return hit;
        }

        /// <summary>
        /// 道具の列: 上の段 [道路, 路面, 沿道]。道路の下に [塗る, 操作, 消す] とそれぞれの道具の列。
        /// 塗るは何も選んでいなければ描く（交差点・道の端から描き始めればつながる）。選んでいる物をもう一度押すと外れて描くに戻る。
        /// ほかの段は選んでいる物をもう一度押すと道具を抜ける（抜けているときは入る）。下には選んだ道具の設定が出る。
        /// 描くで Shift を押しながら描くと直線、Ctrl を押しながら描くと立体交差（直線・立体交差の道具でも同じ。両方押せば直線の立体交差）。
        /// </summary>
        void DrawTools(KaidoNetwork net)
        {
            if (!KaidoFeatures.ShowDetails && Tab == ToolTab.Split) Tab = ToolTab.AddKnot;
            bool active = KaidoStroke.Active == net;
            if (active && TabOf(KaidoStroke.CurrentMode) != Tab) Tab = TabOf(KaidoStroke.CurrentMode);   // ほかから入った道具（メニュー・Esc で抜けた後など）に合わせる
            var cur = Tab;
            GUIContent Label(ToolTab t)
            {
                switch (t)
                {
                    case ToolTab.Line: return L10n.C("t.line", "Line");
                    case ToolTab.Over: return L10n.C("t.over", "Overpass");
                    case ToolTab.Crosswalk: return L10n.C("t.crosswalk", "Crosswalk");
                    case ToolTab.Signal: return L10n.C("t.signal", "Signal");
                    case ToolTab.Split: return L10n.C("t.split", "Split");
                    case ToolTab.AddKnot: return L10n.C("t.addKnot", "Add point");
                    case ToolTab.EditPoints: return L10n.C("t.editPoints", "Move points");
                    case ToolTab.Erase: return L10n.C("t.eraseTrace", "Trace erase");
                    case ToolTab.EraseWhole: return L10n.C("t.eraseWhole", "Erase segment");
                    default: return L10n.C("t.removeKnot", "Remove points");
                }
            }
            // 上の段
            int top = TopOf(cur);
            // 押されたら、今の段を描き終えてから切り替える（同じイベントの中で段の数を変えない）
            ToolTab? next = null; bool stop = false;
            void Pressed(int hitIndex, int selected, ToolTab other, bool clearToDraw)
            {
                if (hitIndex != selected) next = other;
                else if (clearToDraw) next = ToolTab.Draw;
                else if (active) stop = true;
                else next = cur;
            }
            int hitTop = ToolRow(new[] { L10n.C("tab.road", "Road"), L10n.C("tab.paint", "Road paint"), L10n.C("tab.side", "Roadside") }, top, active, 50);
            if (hitTop >= 0) Pressed(hitTop, top, hitTop == 1 ? ToolTab.Paint : hitTop == 2 ? ToolTab.Side : ToolTab.Draw, false);
            if (top == 0)
            {
                // 道路: 塗る / 操作 / 消す
                int sub = RoadSubOf(cur);
                int hitSub = ToolRow(new[] { L10n.C("tab.draw", "Paint"), L10n.C("tab.edit", "Edit"), L10n.C("tab.erase", "Erase") }, sub, active, 40);
                if (hitSub >= 0) Pressed(hitSub, sub, hitSub == 1 ? ToolTab.AddKnot : hitSub == 2 ? ToolTab.Erase : ToolTab.Draw, false);
                var items = RoadItems(sub);
                int sel = System.Array.IndexOf(items, cur);
                int hit = ToolRow(System.Array.ConvertAll(items, Label), sel, active, 30);
                if (hit >= 0) Pressed(hit, sel, items[hit], sub == 0);   // 塗る: 選んでいる物を押すと外れて描くに戻る
            }
            if (stop) KaidoStroke.Stop();
            else if (next.HasValue) Select(net, next.Value);
        }

        bool settingsBox = true;
        /// <summary>DrawToolSettings が何か描く道具か（描かない道具では設定の枠を出さない）。</summary>
        static bool HasToolSettings(ToolTab tab)
        {
            switch (tab)
            {
                case ToolTab.Draw: case ToolTab.Line: case ToolTab.Over: case ToolTab.Side: case ToolTab.Paint: case ToolTab.EditPoints: return true;
                default: return false;
            }
        }
        /// <summary>選んだ道具の設定。引いてある道路を変えたら true（作り直す）。ブラシの値（これから引く道路）は作り直さない。</summary>
        bool DrawToolSettings(KaidoNetwork net)
        {
            bool changed = false;
            switch (Tab)
            {
                case ToolTab.Draw:
                case ToolTab.Line:
                case ToolTab.Over:
                {
                    H("h.brush", "Roads you draw next");
                    DrawWidthFields("", "brushAutoWidth", "width", "markings.laneWidth");
                    P("material");
                    DrawMaterialPreset(net);
                    int rt = RoadTypePopup(net, -1);
                    if (rt >= 0)
                    {
                        // Apply は target を直接編集するので、前後でシリアライズ状態を合わせる
                        serializedObject.ApplyModifiedProperties();
                        KaidoRoadTypes.Apply(net, -1, (KaidoRoadTypes.RoadType)rt);
                        serializedObject.Update();
                    }
                    {
                        // 高さと上を通す（道具の設定。保存はしない）。詳細を表示のときだけ
                        if (KaidoFeatures.ShowDetails)
                        {
                            KaidoStroke.BrushHeight = Mathf.Max(0f, EditorGUILayout.FloatField(L10n.C("brushHeight", "Height above ground (m)"), KaidoStroke.BrushHeight));
                            using (new EditorGUI.DisabledScope(KaidoStroke.BrushHeight <= 0f))
                                KaidoStroke.BrushViaduct = EditorGUILayout.Toggle(L10n.C("brushViaduct", "Viaduct (make it a bridge)"), KaidoStroke.BrushViaduct);
                        }
                        P("brushMinKnotGap", null, "Min point spacing (m)");
                    }
                    {
                        // 一方通行（引いた向きが進む向き）
                        bool ow = net.brushOneWay != KaidoNetwork.OneWay.None;
                        bool nw = EditorGUILayout.Toggle(L10n.C("brushOneWay", "One-way (drawing direction)"), ow);
                        if (nw != ow) { Undo.RecordObject(net, "Brush one-way"); net.brushOneWay = nw ? KaidoNetwork.OneWay.Forward : KaidoNetwork.OneWay.None; EditorUtility.SetDirty(net); }
                    }
                    if (net.brushSides != null && net.brushSides.Count > 0)
                    {
                        // 引いた道に付く沿道（道路タイプで入る）
                        var names = RoadsideTypeNames();
                        var parts = new List<string>();
                        foreach (var l in net.brushSides) if (l != null) parts.Add(names[(int)l.type] + (l.left ? L10n.S("i.leftShort", "(L)") : L10n.S("i.rightShort", "(R)")));
                        using (new EditorGUILayout.HorizontalScope())
                        {
                            EditorGUILayout.LabelField(L10n.C("brushSides", "Roadside added"), new GUIContent(string.Join("、", parts)), EditorStyles.wordWrappedLabel);
                            if (GUILayout.Button(L10n.C("b.clearBrushSides", "Clear"), GUILayout.Width(60))) { Undo.RecordObject(net, "Clear brush roadside"); net.brushSides.Clear(); EditorUtility.SetDirty(net); }
                        }
                    }
                    EditorGUI.indentLevel++;   // 見出しの三角が枠の左にはみ出さないように 1 段下げる
                    if (Fold("markings", L10n.S("h.markings", "Markings")))
                    {
                        EditorGUI.indentLevel++;
                        DrawMarkingFields("markings.");
                        EditorGUI.indentLevel--;
                    }
                    EditorGUI.indentLevel--;
                    if (net.brushAutoWidth)
                    {
                        // 道幅が自動: 車線の数・幅・路肩・一方通行が変わったらブラシの幅を決め直す
                        serializedObject.ApplyModifiedProperties();
                        KaidoMarkings.AutoWidths(net.markings, KaidoMarkings.OneWayDir(net.brushOneWay), out float aw, out _);
                        if (net.markings.laneWidth <= 0f || !Mathf.Approximately(net.width, aw))
                        {
                            Undo.RecordObject(net, "Brush width");
                            KaidoMarkings.SyncBrushWidth(net);
                            EditorUtility.SetDirty(net);
                        }
                        serializedObject.Update();
                    }
                    using (new EditorGUILayout.HorizontalScope())
                    {
                        GUILayout.FlexibleSpace();
                        if (GUILayout.Button(L10n.C("b.applyAll", "Apply to all segments", "Copies this width, material and markings to every drawn segment (undoable)"), GUILayout.Width(140)))
                        {
                            serializedObject.ApplyModifiedProperties();
                            Undo.RecordObject(net, "Apply to all segments");
                            KaidoNodes.SyncSegments(net);
                            foreach (var seg in net.segments) KaidoNodes.CopyBrush(net, seg);
                            EditorUtility.SetDirty(net);
                            serializedObject.Update();
                            changed = true;
                        }
                    }
                    break;
                }
                case ToolTab.Side:
                    serializedObject.ApplyModifiedProperties();
                    changed = DrawSideLines(net, true, false);
                    serializedObject.Update();
                    break;
                case ToolTab.Paint:
                    DrawPaintSettings();
                    break;
                case ToolTab.Crosswalk:
                    break;
                case ToolTab.Erase:
                    break;
                case ToolTab.Split:
                    break;
                case ToolTab.AddKnot:
                    break;
                case ToolTab.EditPoints:
                    using (new EditorGUILayout.HorizontalScope())
                    {
                        GUILayout.FlexibleSpace();
                        if (GUILayout.Button(L10n.C("b.editSpline", "Splines tool"), GUILayout.Width(180)))
                        {
                            KaidoGenerator.EnsureHierarchy(net);
                            Selection.activeGameObject = net.splineContainer.gameObject;
                        }
                    }
                    break;
            }
            return changed;
        }

        /// <summary>全部を作り直す前に確かめる（押し間違えで長い作り直しが始まらないように）。作り直すなら true。</summary>
        public static bool ConfirmRegenerate(bool allNetworks)
        {
            string msg = L10n.Japanese
                ? (allNetworks ? "シーンの道路網を全部作り直します。" : "この道路網を全部作り直します。") + "\n道の数が多いと時間がかかります。"
                : (allNetworks ? "Rebuild every road network in the scene." : "Rebuild this whole road network.") + "\nThis can take a while with many roads.";
            return EditorUtility.DisplayDialog(L10n.Japanese ? "再生成" : "Regenerate", msg, L10n.Japanese ? "作り直す" : "Regenerate", L10n.Japanese ? "やめる" : "Cancel");
        }

        void OnDisable()
        {
            KaidoSceneLabels.HighlightSpline = -1;
            SceneView.RepaintAll();
        }

        public override void OnInspectorGUI()
        {
            var net = (KaidoNetwork)target;
            popupStyle = net.style;
            serializedObject.Update();
            if (Event.current.type == EventType.MouseMove) Repaint();
            // ---- 道具の列（Unity のテレインの Inspector と同じ形: 上に道具、選んだ道具の設定がその下）----
            bool presetChanged = false;
            // 道がまだ 1 本も無いときは、始め方を出す
            bool empty = true;
            if (net.splineContainer != null) foreach (var sp0 in net.splineContainer.Splines) if (sp0.Count >= 2) { empty = false; break; }
            if (empty && GUILayout.Button(L10n.C("b.readme", "Open README"), GUILayout.Height(24))) KaidoWindow.OpenReadme();
            DrawTools(net);
            if (DrawPicked(net)) presetChanged = true;
            EditorGUILayout.Space(2);
            // 設定の無い道具（点を足す・消す・分ける・横断歩道など）では枠を出さない。枠の有無は Layout の時点の道具で決める（同じ描画の途中で変えない）
            if (Event.current.type == EventType.Layout) settingsBox = HasToolSettings(Tab);
            using (settingsBox ? new EditorGUILayout.VerticalScope(EditorStyles.helpBox) : new EditorGUILayout.VerticalScope())
            {
                // 選んだ道具の設定。ブラシ（これから引く道路）の値は引いてある道路を変えないので、変えても作り直さない
                if (DrawToolSettings(net)) presetChanged = true;
                serializedObject.ApplyModifiedProperties();
                serializedObject.Update();
            }

            // ここから下は道具のタブに関係なく、いつも出す（テレイン・再生成・道路網全体・一覧・検査・詳細設定）
            EditorGUILayout.Space(4);
            EditorGUI.DrawRect(EditorGUILayout.GetControlRect(false, 1f), new Color(0.5f, 0.5f, 0.5f, 0.5f));
            // テレインのボタン（よく使うので、いつも見える段に）
            Sub("h.terrainButtons", "Terrain");
            // 道がテレインに潜っていたら知らせる（ブラシは最大勾配で高さを抑えるので、丘では切り通しのように突っ切る）
            if (KaidoGenerator.Buried.TryGetValue(net, out float buried) && buried >= 10f)
                EditorGUILayout.HelpBox(string.Format(L10n.S("i.buried", "Road under the terrain: about {0:F0} m"), buried), MessageType.Info);
            serializedObject.ApplyModifiedProperties();
            if (DrawTerrainButtons(net.gameObject.scene, net)) serializedObject.Update();
            // 「再生成」はいつも上に出す（自動で再生成の切り替えは詳細設定の中）
            EditorGUILayout.Space(2);
            if (GUILayout.Button(L10n.C("b.regenerate", "Regenerate"), GUILayout.Height(24)) && ConfirmRegenerate(false)) KaidoGenerator.Regenerate(net);

            EditorGUI.BeginChangeCheck();
            bool nodesChanged = false;

            // 道路網全体（引いてある道路も変わる設定）
            EditorGUILayout.Space(6);
            H("h.shape", "Whole network");
            P("thickness");
            P("blendLength");
            {
                var st = (KaidoNetwork.Style)EditorGUILayout.Popup(L10n.C("style", "Look"), (int)net.style,
                    L10n.Japanese ? new[] { "リアル調", "トゥーン調" } : new[] { "Realistic", "Toon" });
                if (st != net.style)
                {
                    serializedObject.ApplyModifiedProperties();
                    KaidoPresets.ApplyStyle(net, st);
                    serializedObject.Update();
                    GUI.changed = true;
                }
            }
            serializedObject.ApplyModifiedProperties();
            bool changedTop = EditorGUI.EndChangeCheck();

            // 区間（区画線 → 区間 → 交差点 の順で主役を続けて並べる）
            EditorGUILayout.Space(4);
            segChanged = false;
            if (Fold("segments", $"{L10n.S("h.segments", "Segments")} ({(net.splineContainer != null ? net.splineContainer.Splines.Count : 0)})"))
            {
                using (new EditorGUILayout.HorizontalScope())
                {
                    GUILayout.FlexibleSpace();
                    if (KaidoFeatures.ShowDetails && GUILayout.Button(L10n.C("b.sheet", "Capture frames (all segments)"), GUILayout.Width(220)) && net.splineContainer != null)
                    {
                        var all = new List<int>();
                        for (int i = 0; i < net.splineContainer.Splines.Count; i++) if (net.splineContainer.Splines[i].Count >= 2) all.Add(i);
                        string p = KaidoDrive.ContactSheet(net, all);
                        if (p != null) Debug.Log("Kaido: saved " + p);
                    }
                }
                DrawSegments(net);
            }
            if (!segChanged && KaidoSceneLabels.HighlightSpline >= 0 && KaidoSceneLabels.HighlightNet == net) { KaidoSceneLabels.HighlightSpline = -1; SceneView.RepaintAll(); }

            serializedObject.Update();
            EditorGUI.BeginChangeCheck();
            // 交差点（共通設定 → 寸法 → 交差点ごと）
            EditorGUILayout.Space(4);
            if (Fold("node", $"{L10n.S("h.node", "Intersections")} ({net.nodes.Count})"))
            {
                EditorGUI.indentLevel++;
                P("cornerRadius"); P("trimMargin"); P("stopSigns"); P("warningSigns"); P("slowDownText");
                if (KaidoFeatures.ShowDetails && Fold("node.dims", L10n.S("h.dims", "Dimensions")))
                {
                    EditorGUI.indentLevel++;
                    DrawIntersectionDims("intersection.");
                    EditorGUI.indentLevel--;
                }
                EditorGUILayout.Space(2);
                // DrawNodes は target を直接編集するので、前後でシリアライズ状態を合わせる
                serializedObject.ApplyModifiedProperties();
                if (DrawNodes(net)) nodesChanged = true;
                serializedObject.Update();
                EditorGUI.indentLevel--;
            }

            // 沿道の一覧（塗る道具は上の「沿道」）
            EditorGUILayout.Space(4);
            if (Fold("roadside", $"{L10n.S("h.roadside", "Roadside")} ({net.sideLines.Count})"))
            {
                EditorGUI.indentLevel++;
                serializedObject.ApplyModifiedProperties();
                if (DrawSideLines(net, false, true)) presetChanged = true;
                serializedObject.Update();
                EditorGUI.indentLevel--;
            }

            // テレインの細かい設定
            EditorGUILayout.Space(4);
            if (Fold("terrain", L10n.S("h.terrain", "Terrain details")))
            {
                EditorGUI.indentLevel++;
                P("terrainShoulder"); P("terrainFalloff"); P("terrainSlope", null, "Cut/fill slope (rise/run)"); P("terrainSlopeWidth", null, "Max slope width (m)"); P("terrainHeightOffset"); P("removeTrees"); P("removeDetails"); P("paintSplat");
                if (serializedObject.FindProperty("paintSplat").boolValue) P("splatLayerIndex");
                P("liftClearance");
                EditorGUI.indentLevel--;
            }

            // 不具合の報告: この道路網を 1 ファイルに書き出す（作者へ送ると同じ道路網を再現できる）
            if (KaidoFeatures.ShowDetails)
            using (new EditorGUILayout.HorizontalScope())
            {
                GUILayout.FlexibleSpace();
                if (GUILayout.Button(L10n.C("b.report", "Export bug report..."), GUILayout.Width(220))) KaidoReport.Export(net);
            }
            // 詳細を表示: 核だけの初期表示から、詳細の種類と項目を出す（隠す種類は出ない）
            EditorGUILayout.Space(4);
            bool keepChanged = GUI.changed;   // 表示の切り替えなので、作り直しの合図にしない
            bool showDetails = EditorGUILayout.Toggle(L10n.C("i.showDetails", "Show details"), KaidoFeatures.ShowDetails);
            if (showDetails != KaidoFeatures.ShowDetails) KaidoFeatures.ShowDetails = showDetails;
            GUI.changed = keepChanged;
            // 詳細設定（一番下。目的ごとの小見出し）
            if (Fold("advanced", L10n.S("h.advanced", "Advanced")))
            {
                EditorGUI.indentLevel++;
                void Group(string key, string en)
                {
                    EditorGUILayout.Space(2);
                    H(key, en);
                }
                Group("h.subdiv", "Shape detail");
                P("minSegmentLength"); P("maxSegmentLength"); P("angleThreshold");
                Group("h.collider", "Collision");
                P("generateCollider");
                Group("h.vertex", "Mesh data");
                P("generateUV");
                if (net.generateUV) { P("uvRepeatLength"); P("worldUV"); }
                P("generateTangents"); P("generateLightmapUV");
                Group("h.load", "Rendering cost");
                P("batchingStatic"); P("chunkSize");
                Group("h.misc", "Editing");
                P("autoRegenerate");
                P("brushSpacing"); P("brushMaxGrade");
                Group("h.other", "Other");
                {
                    // 区画線の浮かせ量: 全区間とブラシをまとめて変える（区間ごとに変える場面はほぼ無い）
                    float cur = net.markings.heightOffset;
                    float nv = Mathf.Max(0.001f, EditorGUILayout.FloatField(L10n.C("m.heightOffset", "Markings lift (m)"), cur));
                    if (!Mathf.Approximately(nv, cur))
                    {
                        Undo.RecordObject(net, "Change markings lift");
                        net.markings.heightOffset = nv;
                        foreach (var sg in net.segments) if (sg != null && sg.markings != null) sg.markings.heightOffset = nv;
                        EditorUtility.SetDirty(net);
                        presetChanged = true;
                        serializedObject.Update();
                    }
                }
                EditorGUI.indentLevel--;
            }

            serializedObject.ApplyModifiedProperties();
            bool changed = changedTop || EditorGUI.EndChangeCheck() || presetChanged || nodesChanged || segChanged;

            {
                int curves = 0, slopes = 0;
                foreach (var w in KaidoWarnings.Get(net)) { if (w.kind == KaidoWarnings.Kind.Curve) curves++; else slopes++; }
                if (curves + slopes > 0)
                {
                    EditorGUILayout.HelpBox(string.Format(L10n.S("i.warnings", "Tight curves: {0}  Steep slopes: {1}"), curves, slopes), MessageType.Warning);
                    using (new EditorGUILayout.HorizontalScope())
                    {
                        // シーンビューの印の表示（全部消すときは Gizmos メニューの「Kaido Network」）
                        bool c2 = EditorGUILayout.ToggleLeft(L10n.C("i.showCurveWarn", "Show tight-curve marks"), KaidoSceneLabels.ShowCurve);
                        bool s2 = EditorGUILayout.ToggleLeft(L10n.C("i.showSlopeWarn", "Show steep-slope marks"), KaidoSceneLabels.ShowSlope);
                        if (c2 != KaidoSceneLabels.ShowCurve || s2 != KaidoSceneLabels.ShowSlope)
                        {
                            KaidoSceneLabels.ShowCurve = c2; KaidoSceneLabels.ShowSlope = s2;
                            SceneView.RepaintAll();
                        }
                    }
                }
            }
            DrawAudit(net);
            EditorGUILayout.LabelField(L10n.S("i.statsLabel", "Stats"),
                string.Format(L10n.S("i.stats", "verts {0}  tris {1}  |  collider verts {2}  tris {3}  |  markings verts {4}"),
                    net.lastVertexCount, net.lastTriangleCount, net.lastColliderVertexCount, net.lastColliderTriangleCount, net.lastMarkingVertexCount));

            if (changed && net.autoRegenerate) KaidoGenerator.RegenerateChanged(net);
        }

        /// <summary>検査: 押すと生成した道路の壊れ方を探し、シーンビューに紫の印、ここに一覧（押すとそこへ飛ぶ）。</summary>
        static void DrawAudit(KaidoNetwork net)
        {
            EditorGUILayout.Space(4);
            using (new EditorGUILayout.HorizontalScope())
            {
                if (GUILayout.Button(L10n.C("b.audit", "Check roads", "Find holes, flipped faces, floating or buried markings, signs in the roadway, roads under the terrain and roads crossing without an intersection"), GUILayout.Height(24)))
                    KaidoAudit.Run(net);
                var res0 = KaidoAudit.Get(net);
                using (new EditorGUI.DisabledScope(res0 == null))
                    if (GUILayout.Button(L10n.C("b.auditClear", "Clear marks"), GUILayout.Width(110), GUILayout.Height(24))) { KaidoAudit.Clear(net); SceneView.RepaintAll(); }
            }
            var res = KaidoAudit.Get(net);
            if (res == null) return;
            if (res.Count == 0) { EditorGUILayout.HelpBox(L10n.S("i.auditOk", "No problems found."), MessageType.Info); return; }
            EditorGUILayout.HelpBox(string.Format(L10n.S("i.auditFound", "{0} problem(s)"), res.Count), MessageType.Warning);
            int shown = Mathf.Min(res.Count, 60);
            for (int i = 0; i < shown; i++)
            {
                var f = res[i];
                using (new EditorGUILayout.HorizontalScope())
                {
                    if (GUILayout.Button($"#{i + 1}  {f.Label()}", EditorStyles.miniButton)) KaidoAudit.Frame(f);
                    if (f.kind == KaidoAudit.Kind.Crossing && f.spline2 >= 0)
                    {
                        // 立体交差にする: どちらを上に通すか
                        foreach (var (u, l) in new[] { (f.spline, f.spline2), (f.spline2, f.spline) })
                            if (GUILayout.Button(new GUIContent(string.Format(L10n.S("b.overpass", "S{0} over"), u), L10n.S("i.overpass", "Raise this segment over the other one as a bridge")), EditorStyles.miniButton, GUILayout.Width(80)))
                            {
                                if (KaidoGradeSep.Separate(net, u, l, f.local)) { KaidoGenerator.RegenerateChanged(net); KaidoAudit.Run(net); }
                                GUIUtility.ExitGUI();
                            }
                    }
                }
            }
            if (res.Count > shown) EditorGUILayout.LabelField($"… +{res.Count - shown}");
        }

        static readonly HashSet<int> nodeOpenSet = new HashSet<int>();
        static readonly HashSet<(int node, int arm)> armOpenSet = new HashSet<(int node, int arm)>();

        /// <summary>target を直接編集するトグル。変わったら Undo を積んで true。</summary>
        static bool NodeToggle(KaidoNetwork net, GUIContent label, ref bool value)
        {
            bool nv = EditorGUILayout.Toggle(label, value);
            if (nv == value) return false;
            Undo.RecordObject(net, "Edit intersection");
            value = nv;
            EditorUtility.SetDirty(net);
            return true;
        }

        /// <summary>交差点の信号。なし / 固定周期 / 一灯点滅。固定周期なら周期・黄・全赤などと、1 周期の帯グラフ。</summary>
        static bool DrawSignal(KaidoNetwork net, KaidoNetwork.Node node)
        {
            bool changed = false;
            var sg = node.signal ?? (node.signal = new KaidoNetwork.NodeSignal());
            int mode = EditorGUILayout.Popup(L10n.C("n.signal", "Traffic signal"), (int)sg.mode,
                L10n.Japanese ? new[] { "なし", "固定周期", "一灯点滅" } : new[] { "None", "Fixed cycle", "Flashing" });
            if (mode != (int)sg.mode)
            {
                Undo.RecordObject(net, "Edit signal");
                sg.mode = (KaidoNetwork.SignalMode)mode;
                EditorUtility.SetDirty(net); changed = true;
            }
            if (sg.mode != KaidoNetwork.SignalMode.Fixed) return changed;
            EditorGUI.indentLevel++;
            EditorGUI.BeginChangeCheck();
            float cycle = EditorGUILayout.FloatField(L10n.C("n.sigCycle", "Cycle (s)"), sg.cycle);
            float offset = EditorGUILayout.FloatField(L10n.C("n.sigOffset", "Offset (s)"), sg.offset);
            float yellow = EditorGUILayout.FloatField(L10n.C("n.sigYellow", "Yellow (s)"), sg.yellow);
            float allRed = EditorGUILayout.FloatField(L10n.C("n.sigAllRed", "All red (s)"), sg.allRed);
            float pedFlash = EditorGUILayout.FloatField(L10n.C("n.sigPedFlash", "Pedestrian flashing (s)"), sg.pedFlash);
            bool auto = EditorGUILayout.Toggle(L10n.C("n.sigAuto", "Automatic phases"), sg.autoPlan);
            float share = sg.mainShare, lead = sg.pedLead;
            if (auto)
            {
                share = EditorGUILayout.Slider(L10n.C("n.sigShare", "Through-road green share"), sg.mainShare, 0.2f, 0.8f);
                lead = EditorGUILayout.FloatField(L10n.C("n.sigPedLead", "Pedestrian red lead (s)"), sg.pedLead);
            }
            if (EditorGUI.EndChangeCheck())
            {
                Undo.RecordObject(net, "Edit signal");
                sg.cycle = Mathf.Max(10f, cycle); sg.offset = offset; sg.yellow = Mathf.Max(0f, yellow); sg.allRed = Mathf.Max(0f, allRed);
                sg.pedFlash = Mathf.Max(0f, pedFlash); sg.autoPlan = auto; sg.mainShare = share; sg.pedLead = Mathf.Max(0f, lead);
                EditorUtility.SetDirty(net); changed = true;
            }
            DrawSignalTimeline(net, node);
            EditorGUI.indentLevel--;
            return changed;
        }

        /// <summary>1 周期の帯グラフ（枝ごとに車用の青・黄・赤と、歩行者用の青・点滅・赤）。読み取りだけ。</summary>
        static void DrawSignalTimeline(KaidoNetwork net, KaidoNetwork.Node node)
        {
            var sg = node.signal;
            float C = Mathf.Max(1f, sg.cycle);
            Color green = new Color(0.1f, 0.8f, 0.55f), yellow = new Color(0.95f, 0.65f, 0.1f), red = new Color(0.8f, 0.15f, 0.12f), dark = new Color(0.25f, 0.25f, 0.25f);
            void Seg(Rect r, float a, float len, Color c)
            {
                // 周期をまたぐ区間は 2 つに分ける
                a = ((a % C) + C) % C;
                float b = a + len;
                void Draw(float s, float e) { if (e > s) EditorGUI.DrawRect(new Rect(r.x + r.width * s / C, r.y, r.width * (e - s) / C, r.height), c); }
                Draw(a, Mathf.Min(b, C));
                if (b > C) Draw(0f, b - C);
            }
            foreach (var a in node.arms)
            {
                var row = EditorGUILayout.GetControlRect(false, 14f);
                row = EditorGUI.IndentedRect(row);
                var label = new Rect(row.x, row.y, 70f, row.height);
                var bar = new Rect(row.x + 72f, row.y + 1f, row.width - 72f, 7f);
                var pbar = new Rect(bar.x, bar.y + 8f, bar.width, 4f);
                EditorGUI.LabelField(label, new GUIContent($"Spline {a.spline}", L10n.S("i.sigLegend", "Upper: vehicles  Lower: pedestrians (dim = flashing)")), EditorStyles.miniLabel);
                EditorGUI.DrawRect(bar, red);
                Seg(bar, a.greenStart, a.greenLength, green);
                Seg(bar, a.greenStart + a.greenLength, sg.yellow, yellow);
                if (a.crosswalk)
                {
                    EditorGUI.DrawRect(pbar, red * 0.8f);
                    Seg(pbar, a.pedStart, Mathf.Max(0f, a.pedLength - sg.pedFlash), green);
                    Seg(pbar, a.pedStart + Mathf.Max(0f, a.pedLength - sg.pedFlash), Mathf.Min(sg.pedFlash, a.pedLength), green * 0.55f + dark * 0.45f);
                }
            }
        }

        bool DrawNodes(KaidoNetwork net)
        {
            bool changed = false;
            for (int ni = 0; ni < net.nodes.Count; ni++)
            {
                var node = net.nodes[ni];
                bool nodeOpen = nodeOpenSet.Contains(ni);
                using (new EditorGUILayout.HorizontalScope())
                {
                    bool wantOpen = EditorGUILayout.Foldout(nodeOpen, $"Node {ni}", true, EditorStyles.foldoutHeader);
                    if (wantOpen != nodeOpen) { if (wantOpen) nodeOpenSet.Add(ni); else nodeOpenSet.Remove(ni); nodeOpen = wantOpen; }
                    string nn = EditorGUILayout.TextField(node.name ?? "", GUILayout.MinWidth(60));
                    if (nn != (node.name ?? "")) { Undo.RecordObject(net, "Rename intersection"); node.name = nn; EditorUtility.SetDirty(net); SceneView.RepaintAll(); }
                    EditorGUILayout.LabelField($"{L10n.S("i.arms", "arms")} {node.arms.Count}", GUILayout.Width(50));
                    if (GUILayout.Button(L10n.S("b.frame", "Frame"), GUILayout.Width(60)))
                    {
                        var v = SceneView.lastActiveSceneView;
                        if (v != null) v.LookAt(net.transform.TransformPoint(node.position), v.rotation, Mathf.Max(net.width * 4f, 30f));
                    }
                    if (GUILayout.Button(L10n.S("b.deleteNode", "Delete"), GUILayout.Width(60)))
                    {
                        // 交差点の点を消すのと同じ（道なりの 2 本はつなぎ、ほかの枝は切り離して端を戻す）。端を重ねたまま残さない
                        if (!KaidoStroke.RemoveNode(net, node))
                            Debug.LogWarning("Kaido: this intersection joins a parallel segment (rebuilt from its parent) and cannot be removed");
                        return true;
                    }
                }
                if (!nodeOpen) continue;
                if (DrawNodeBody(net, ni)) changed = true;
            }
            return changed;
        }

        /// <summary>交差点 1 つの中身。一覧の折りたたみと、シーンのラベルで選んだ交差点の欄が同じものを描く。</summary>
        bool DrawNodeBody(KaidoNetwork net, int ni, bool quick = false)
        {
            var node = net.nodes[ni];
            bool changed = false;
            {
                EditorGUI.indentLevel++;
                // 信号はいちばん上（交差点でまず探す物）
                if (node.arms.Count >= 3 && DrawSignal(net, node)) changed = true;

                // 隅切り半径: 交差点ごとの値が無ければ全体の値を見せる（変えたらこの交差点の値になる）
                // quick（道具の列の下の枠）では出さない: 隅切り半径・マテリアルの直接指定・交差点の中の線
                float crNow = node.cornerRadius >= 0f ? node.cornerRadius : net.cornerRadius;
                float cr = quick ? crNow : Mathf.Max(0f, EditorGUILayout.FloatField(L10n.C("nodeCornerRadius", "Corner radius (m)"), crNow));
                if (!Mathf.Approximately(cr, crNow))
                {
                    Undo.RecordObject(net, "Edit intersection");
                    node.cornerRadius = cr;
                    EditorUtility.SetDirty(net);
                    changed = true;
                }
                var nmat = quick ? node.material : (Material)EditorGUILayout.ObjectField(L10n.C("nodeMaterial", "Material"), node.material, typeof(Material), false);
                if (nmat != node.material) { Undo.RecordObject(net, "Edit intersection"); node.material = nmat; EditorUtility.SetDirty(net); changed = true; }
                var pm = node.material;
                if (PresetPopup(L10n.C("materialPreset", "Material Preset"), ref pm, true)) { Undo.RecordObject(net, "Edit intersection"); node.material = pm; EditorUtility.SetDirty(net); changed = true; }

                int arms = node.arms.Count;
                if (arms == 2)
                {
                    // 継ぎ目の横断歩道（区間途中の横断歩道）
                    if (NodeToggle(net, L10n.C("nodeCrosswalk", "Crosswalk (mid-road)"), ref node.crosswalk)) changed = true;
                    if (node.crosswalk)
                    {
                        EditorGUI.indentLevel++;
                        if (NodeToggle(net, L10n.C("nodeStopLines", "Stop lines (both sides)"), ref node.stopLines)) changed = true;
                        if (NodeToggle(net, L10n.C("nodeDiamond", "Diamonds (both sides)"), ref node.diamond)) changed = true;
                        if (NodeToggle(net, L10n.C("nodeWarningText", "'Pedestrians' text (both sides)"), ref node.warningText)) changed = true;
                        EditorGUI.indentLevel--;
                    }
                }
                else if (arms >= 3 && !quick)
                {
                    int through = 0;
                    foreach (var arm in node.arms) if (arm.kind == KaidoNetwork.ArmKind.Through) through++;
                    if (through >= 2 && NodeToggle(net, L10n.C("nodeCenterLineThrough", "Continue through-road center line"), ref node.centerLineThrough)) changed = true;
                    if (NodeToggle(net, L10n.C("nodeTurnGuides", "Right-turn guide lines inside the junction"), ref node.turnGuides)) changed = true;
                }

                for (int ai = 0; ai < arms; ai++)
                {
                    var a = node.arms[ai];
                    var akey = (ni, ai);
                    bool armOpen = armOpenSet.Contains(akey);
                    using (new EditorGUILayout.HorizontalScope())
                    {
                        bool wantArm = EditorGUILayout.Foldout(armOpen, $"Spline {a.spline} {(a.end ? L10n.S("i.end", "end") : L10n.S("i.start", "start"))}", true);
                        if (wantArm != armOpen) { if (wantArm) armOpenSet.Add(akey); else armOpenSet.Remove(akey); armOpen = wantArm; }
                        var kind = (KaidoNetwork.ArmKind)EditorGUILayout.Popup((int)a.kind,
                            L10n.Japanese ? new[] { "道なり", "脇道" } : new[] { "Through", "Side road" }, GUILayout.Width(120));
                        if (kind != a.kind)
                        {
                            Undo.RecordObject(net, "Edit intersection arm");
                            a.SetKind(kind);
                            EditorUtility.SetDirty(net);
                            changed = true;
                        }
                    }
                    if (!armOpen || arms < 3) continue;   // 枝 2 本の継ぎ目は種別だけ
                    // ツリー: 破線 / 横断歩道 > ◇, 横断者注意 / 一時停止 > 停止線, 路面文字, 標識 / 一方通行 > 向き, 標識
                    EditorGUI.indentLevel++;
                    {
                        // 端点の横のずれ。分離帯のある道路の上下線は自動（手で変えない）
                        bool paired = false;
                        foreach (var pr in KaidoNodes.FindPairs(net, node)) if (pr.a == ai || pr.b == ai) paired = true;
                        if (paired) EditorGUILayout.LabelField(L10n.C("a.offset", "Offset from center (m)"), new GUIContent(L10n.Japanese ? "上下線の対（自動）" : "Divided-road pair (auto)"));
                        else
                        {
                            float off = EditorGUILayout.FloatField(L10n.C("a.offset", "Offset from center (m)"), a.offset);
                            if (!Mathf.Approximately(off, a.offset)) { Undo.RecordObjects(new Object[] { net, net.splineContainer }, "Edit intersection"); a.offset = off; EditorUtility.SetDirty(net); changed = true; }
                        }
                    }
                    if (node.signal != null && node.signal.mode == KaidoNetwork.SignalMode.Fixed && !node.signal.autoPlan)
                    {
                        // 手で決める現示: この枝から入る車の青、この枝を渡る歩行者の青（周期の中の秒）
                        EditorGUI.BeginChangeCheck();
                        Vector2 gr = EditorGUILayout.Vector2Field(L10n.C("a.signalGreen", "Green start / length (s)"), new Vector2(a.greenStart, a.greenLength));
                        Vector2 pd = EditorGUILayout.Vector2Field(L10n.C("a.signalPed", "Pedestrian green start / length (s)"), new Vector2(a.pedStart, a.pedLength));
                        if (EditorGUI.EndChangeCheck())
                        {
                            Undo.RecordObject(net, "Edit signal");
                            a.greenStart = gr.x; a.greenLength = Mathf.Max(0f, gr.y); a.pedStart = pd.x; a.pedLength = Mathf.Max(0f, pd.y);
                            EditorUtility.SetDirty(net); changed = true;
                        }
                    }
                    if (a.kind == KaidoNetwork.ArmKind.SideRoad && NodeToggle(net, L10n.C("i.mouthDashes", "Mouth dashes"), ref a.mouthDashes)) changed = true;
                    if (a.kind == KaidoNetwork.ArmKind.SideRoad)
                    {
                        // 脇道の口で本線の歩道をどうするか（本線に歩道の線があるときだけ効く）
                        int sm = EditorGUILayout.Popup(L10n.C("a.sidewalk", "Sidewalk at mouth"), (int)a.sidewalk,
                            L10n.Japanese ? new[] { "自動（巻き込む）", "巻き込む", "続ける" } : new[] { "Auto (wrap)", "Wrap", "Continue" });
                        if (sm != (int)a.sidewalk) { Undo.RecordObject(net, "Edit intersection"); a.sidewalk = (KaidoNetwork.SidewalkMode)sm; EditorUtility.SetDirty(net); changed = true; }
                    }
                    if (NodeToggle(net, L10n.C("i.crosswalk", "Crosswalk"), ref a.crosswalk)) changed = true;
                    if (a.crosswalk)
                    {
                        EditorGUI.indentLevel++;
                        if (NodeToggle(net, L10n.C("a.diamond", "Diamond (crosswalk ahead)"), ref a.diamond)) changed = true;
                        if (!a.stop && NodeToggle(net, L10n.C("a.warningText", "'Pedestrians' road text"), ref a.warningText)) changed = true;
                        if (NodeToggle(net, L10n.C("a.crosswalkSign", "Crosswalk sign"), ref a.crosswalkSign)) changed = true;
                        EditorGUI.indentLevel--;
                    }
                    if (NodeToggle(net, L10n.C("a.stop", "Stop (yield)"), ref a.stop)) changed = true;
                    if (NodeToggle(net, L10n.C("a.slowSign", "Slow sign"), ref a.slowSign)) changed = true;
                    if (a.stop)
                    {
                        EditorGUI.indentLevel++;
                        if (NodeToggle(net, L10n.C("a.stopLine", "Stop line"), ref a.stopLine)) changed = true;
                        if (a.stopLine && NodeToggle(net, L10n.C("a.stopText", "'Stop' road text"), ref a.stopText)) changed = true;
                        if (NodeToggle(net, L10n.C("a.sign", "Sign"), ref a.stopSign)) changed = true;
                        EditorGUI.indentLevel--;
                    }
                    // 交差点の手前だけの車線（18）: この枝から交差点へ入る側に足す
                    if (KaidoFeatures.TurnLanes && KaidoParallel.Approaching(net, a))
                    {
                        if (NodeToggle(net, L10n.C("a.rightTurnLane", "Right-turn lane"), ref a.rightTurnLane)) changed = true;
                        if (NodeToggle(net, L10n.C("a.leftTurnLane", "Left-turn lane"), ref a.leftTurnLane)) changed = true;
                        if (KaidoTurnLanes.Has(a))
                        {
                            EditorGUI.indentLevel++;
                            EditorGUI.BeginChangeCheck();
                            float tl = Mathf.Max(5f, EditorGUILayout.FloatField(L10n.C("a.turnLength", "Lane length (m)"), a.turnLaneLength));
                            float tt = Mathf.Max(5f, EditorGUILayout.FloatField(L10n.C("a.turnTaper", "Taper length (m)"), a.turnTaperLength));
                            float tw = Mathf.Max(2f, EditorGUILayout.FloatField(L10n.C("a.turnWidth", "Lane width (m)"), a.turnLaneWidth));
                            if (EditorGUI.EndChangeCheck())
                            {
                                Undo.RecordObject(net, "Edit turn lane");
                                a.turnLaneLength = tl; a.turnTaperLength = tt; a.turnLaneWidth = tw;
                                EditorUtility.SetDirty(net); changed = true;
                            }
                            EditorGUI.indentLevel--;
                        }
                    }
                    EditorGUILayout.LabelField(L10n.C("a.speed", "Speed limit"), EditorStyles.miniBoldLabel);
                    EditorGUI.indentLevel++;
                    if (NodeToggle(net, L10n.C("a.sign", "Sign"), ref a.speedSign)) changed = true;
                    if (KaidoFeatures.ShowDetails && NodeToggle(net, L10n.C("a.speedText", "Road number"), ref a.speedText)) changed = true;
                    EditorGUI.indentLevel--;
                    if (NodeToggle(net, L10n.C("a.oneWay", "One way"), ref a.oneWay)) changed = true;
                    if (a.oneWay)
                    {
                        EditorGUI.indentLevel++;
                        int dir = EditorGUILayout.Popup(L10n.C("a.oneWayDir", "Direction"), a.oneWayOut ? 0 : 1,
                            L10n.Japanese ? new[] { "交差点から出る", "交差点へ入る" } : new[] { "Out of the intersection", "Into the intersection" });
                        if ((dir == 0) != a.oneWayOut) { Undo.RecordObject(net, "Edit intersection"); a.oneWayOut = dir == 0; EditorUtility.SetDirty(net); changed = true; }
                        if (NodeToggle(net, L10n.C("a.sign", "Sign"), ref a.oneWaySign)) changed = true;
                        EditorGUI.indentLevel--;
                    }
                    EditorGUI.indentLevel--;
                }
                EditorGUI.indentLevel--;
            }
            return changed;
        }

        static readonly HashSet<int> segOpen = new HashSet<int>();
        bool segChanged;

        static int seenPick;   // 一覧の折りたたみを開いた選択（KaidoSceneLabels.PickSerial）

        /// <summary>シーンのラベルで選んだ交差点・区間の中身（一覧の Node N / Spline N を開いたときと同じ）。道具の列のすぐ下に出す。変えたら true。</summary>
        bool DrawPicked(KaidoNetwork net)
        {
            if (!KaidoSceneLabels.ValidatePick(net)) return false;
            int n = KaidoSceneLabels.PickedNode, s = KaidoSceneLabels.PickedSpline;
            if (seenPick != KaidoSceneLabels.PickSerial)
            {
                // 下の一覧の方も開いておく
                seenPick = KaidoSceneLabels.PickSerial;
                string k = n >= 0 ? "Kaido.ui.node" : "Kaido.ui.segments";
                foldCache[k] = true; EditorPrefs.SetBool(k, true);
                if (n >= 0) nodeOpenSet.Add(n); else segOpen.Add(s);
            }
            bool changed = false;
            using (new EditorGUILayout.VerticalScope(EditorStyles.helpBox))
            {
                using (new EditorGUILayout.HorizontalScope())
                {
                    EditorGUILayout.LabelField(n >= 0 ? $"Node {n}" : $"Spline {s}", EditorStyles.boldLabel);
                    if (GUILayout.Button("×", GUILayout.Width(22))) { KaidoSceneLabels.ClearPick(); return false; }
                }
                if (n >= 0)
                {
                    // DrawNodeBody は target を直接編集するので、前後でシリアライズ状態を合わせる
                    serializedObject.ApplyModifiedProperties();
                    changed = DrawNodeBody(net, n, true);
                    serializedObject.Update();
                }
                else
                {
                    KaidoNodes.SyncSegments(net);
                    segChanged = false;
                    changed = DrawSegmentSettings(net, s, true) || segChanged;
                    serializedObject.ApplyModifiedProperties();
                }
            }
            return changed;
        }

        /// <summary>
        /// 区間の橋の範囲（m）。欄干・桁・橋脚が付き、テレイン合わせの対象から外れる。始め・終わりを m で直せて、足す・消す・区間全体を橋にする。
        /// </summary>
        void DrawBridgeRanges(KaidoNetwork net, int i)
        {
            var seg = net.segments[i];
            float len = net.splineContainer.Splines[i].GetLength();
            if (len < 1e-3f) return;
            if (seg.bridges == null) seg.bridges = new List<Vector2>();
            EditorGUILayout.LabelField(L10n.C("seg.bridges", "Bridges"), new GUIContent(seg.bridges.Count == 0 ? (L10n.Japanese ? "なし" : "None") : seg.bridges.Count.ToString()));
            EditorGUI.indentLevel++;
            for (int k = 0; k < seg.bridges.Count; k++)
            {
                var r = seg.bridges[k];
                using (new EditorGUILayout.HorizontalScope())
                {
                    EditorGUILayout.LabelField(L10n.Japanese ? $"橋 {k + 1}" : $"Bridge {k + 1}");
                    if (GUILayout.Button(L10n.Japanese ? "消す" : "Remove", GUILayout.Width(50)))
                    {
                        Undo.RecordObject(net, "Remove bridge"); seg.bridges.RemoveAt(k); EditorUtility.SetDirty(net); segChanged = true; break;
                    }
                }
                EditorGUI.indentLevel++;
                float a = EditorGUILayout.FloatField(L10n.Japanese ? "始まり（m）" : "Start (m)", r.x * len);
                float b = EditorGUILayout.FloatField(L10n.Japanese ? "終わり（m）" : "End (m)", r.y * len);
                EditorGUI.indentLevel--;
                if (!Mathf.Approximately(a, r.x * len) || !Mathf.Approximately(b, r.y * len))
                {
                    Undo.RecordObject(net, "Edit bridge");
                    seg.bridges[k] = new Vector2(Mathf.Clamp01(Mathf.Min(a, b) / len), Mathf.Clamp01(Mathf.Max(a, b) / len));
                    EditorUtility.SetDirty(net); segChanged = true;
                }
            }
            using (new EditorGUILayout.HorizontalScope())
            {
                GUILayout.Space(EditorGUI.indentLevel * 15f);
                if (GUILayout.Button(L10n.Japanese ? "真ん中に橋を足す" : "Add bridge in the middle"))
                { Undo.RecordObject(net, "Add bridge"); KaidoGradeSep.AddBridge(seg, 0.4f, 0.6f); EditorUtility.SetDirty(net); segChanged = true; }
                if (GUILayout.Button(L10n.Japanese ? "道路全体を橋に" : "Whole segment"))
                { Undo.RecordObject(net, "Add bridge"); KaidoGradeSep.AddBridge(seg, 0f, 1f); EditorUtility.SetDirty(net); segChanged = true; }
            }
            EditorGUI.indentLevel--;
        }

        /// <summary>区間 i の端（end = 終点側）が枝 2 本のつなぎ目なら、つながる相手の区間のその端の幅。それ以外は null。</summary>
        static float? SeamWidth(KaidoNetwork net, int i, bool end)
        {
            foreach (var n in net.nodes)
            {
                if (n.arms.Count != 2) continue;
                int me = n.arms.FindIndex(a => a.spline == i && a.end == end);
                if (me < 0) continue;
                var o = n.arms[1 - me];
                if (o.spline == i) return null;
                return net.SegmentWidthAtEnd(o.spline, o.end);
            }
            return null;
        }

        /// <summary>
        /// 道幅の欄。自動のときは「幅」を灰色の表示だけにして「車線の幅」を編集できる。手で決めるに切り替えるのは詳細を表示のときだけ。
        /// pre は区間のプロパティの前置き（ブラシは空）。
        /// </summary>
        /// <summary>
        /// 道幅・車線の幅・路肩（縁から外側線まで）は「幅 = 車線の数 × 車線の幅 + 左右の路肩」で釣り合う 3 つの値。
        /// ここで実際に作られる値（KaidoMarkings.Span と同じ数え方）を出し、1 つを変えたら残りを決め直して書き戻す。
        /// 以前の道（余りが中央の導流帯になる道）は対象外（false）。
        /// </summary>
        struct LaneDims
        {
            public SerializedProperty spAuto, spW, spLane, spInset, spRight;
            public int n; public bool oneWay, ownRight, widen;
            public float w, lane, left, right;
            public const float MinLane = 0.5f;

            public static bool Read(SerializedObject so, string root, out LaneDims d)
            {
                d = default;
                string m = root + "markings.";
                d.spAuto = so.FindProperty(root.Length == 0 ? "brushAutoWidth" : root + "autoWidth");
                d.spW = so.FindProperty(root + "width");
                d.spLane = so.FindProperty(m + "laneWidth"); d.spInset = so.FindProperty(m + "edgeLineInset"); d.spRight = so.FindProperty(m + "rightShoulder");
                var spLanes = so.FindProperty(m + "lanes"); var spToShoulder = so.FindProperty(m + "extraToShoulder"); var spWiden = so.FindProperty(m + "widenLanes");
                var spOw = so.FindProperty(root.Length == 0 ? "brushOneWay" : root + "oneWay");
                if (d.spAuto == null || d.spW == null || d.spLane == null || d.spInset == null || d.spRight == null || spLanes == null || spToShoulder == null || spWiden == null || spOw == null) return false;
                if (!spToShoulder.boolValue) return false;
                d.oneWay = spOw.enumValueIndex != 0; d.widen = spWiden.boolValue;
                d.n = d.oneWay ? Mathf.Max(1, spLanes.intValue) : Mathf.Max(2, spLanes.intValue / 2 * 2);
                d.ownRight = d.oneWay && d.spRight.floatValue >= 0f;
                d.w = d.spW.floatValue;
                float l = d.spInset.floatValue, r = d.ownRight ? d.spRight.floatValue : l, lw = d.spLane.floatValue;
                float avail = d.w - l - r;
                float extra = !d.widen && lw > 0.5f ? avail - d.n * lw : 0f;
                if (extra > 0f) { d.lane = lw; d.left = l + extra * 0.5f; d.right = r + extra * 0.5f; }   // 余りは左右の路肩へ半分ずつ
                else { d.lane = Mathf.Max(0.01f, avail / d.n); d.left = l; d.right = r; }                  // 足りなければ車線が等分で縮む
                return true;
            }

            /// <summary>車線の幅を決めて、路肩に差を回す（幅はそのまま）。</summary>
            public void SetLane(float v)
            {
                lane = Mathf.Clamp(v, MinLane, Mathf.Max(MinLane, w / n));
                float total = Mathf.Max(0f, w - n * lane), old = left + right;
                if (!ownRight || old <= 1e-4f) { left = right = total * 0.5f; }
                else { float dl = (total - old) * 0.5f; left = Mathf.Clamp(left + dl, 0f, total); right = total - left; }
            }

            /// <summary>路肩を決めて、車線の幅に差を回す（幅はそのまま）。right が負なら「左と同じ」。</summary>
            public void SetShoulders(float l, float r)
            {
                float room = Mathf.Max(0f, w - n * MinLane);
                if (!oneWay || r < 0f) { ownRight = false; left = right = Mathf.Clamp(l, 0f, room * 0.5f); }
                else { ownRight = true; right = Mathf.Clamp(r, 0f, room); left = Mathf.Clamp(l, 0f, room - right); }
                lane = Mathf.Max(MinLane, (w - left - right) / n);
            }

            /// <summary>幅を決める。差は路肩が受け、路肩が 0 になったら車線が縮む（車線を太くする道は車線が受ける）。</summary>
            public void SetWidth(float v)
            {
                w = Mathf.Max(n * MinLane, v);
                if (widen) { float sh = Mathf.Min(left + right, Mathf.Max(0f, w - n * MinLane)); float k = left + right > 1e-4f ? sh / (left + right) : 0f; left *= k; right *= k; lane = (w - left - right) / n; return; }
                float total = w - n * lane;
                if (total < 0f) { left = right = 0f; lane = w / n; return; }
                float old = left + right;
                if (!ownRight || old <= 1e-4f) { left = right = total * 0.5f; }
                else { float dl = (total - old) * 0.5f; left = Mathf.Clamp(left + dl, 0f, total); right = total - left; }
            }

            public void Write()
            {
                spW.floatValue = w; spLane.floatValue = lane; spInset.floatValue = left;
                spRight.floatValue = ownRight ? right : -1f;
            }
        }

        void DrawWidthFields(string pre, string autoProp, string widthProp, string laneProp, bool quick = false)
        {
            var spAuto = serializedObject.FindProperty(pre + autoProp);
            var spW = serializedObject.FindProperty(pre + widthProp);
            var spL = serializedObject.FindProperty(pre + laneProp);
            if (LaneDims.Read(serializedObject, pre, out var d))
            {
                // 入力は確定（Enter・欄を離れる）したときに決め直す。打っている途中の値（12 の「1」）で車線が縮まないように
                // 幅だけが路面の大きさを変える。車線の幅を変えたら路肩を、幅を変えたら路肩（無くなれば車線）を決め直す
                float nw = EditorGUILayout.DelayedFloatField(L10n.C("seg.width", "Width (m)"), d.w);
                if (!Mathf.Approximately(nw, d.w)) { d.SetWidth(Mathf.Max(1f, nw)); d.Write(); spAuto.boolValue = false; }
                if (quick) return;
                float nl = EditorGUILayout.DelayedFloatField(L10n.C("seg.laneWidth", "Lane width (m)"), d.lane);
                if (!Mathf.Approximately(nl, d.lane)) { d.SetLane(nl); d.Write(); }
                return;
            }
            // 以前の道: 今までどおり
            float w = EditorGUILayout.FloatField(L10n.C("seg.width", "Width (m)"), spW.floatValue);
            if (!Mathf.Approximately(w, spW.floatValue)) { spW.floatValue = Mathf.Max(1f, w); spAuto.boolValue = false; }
            if (quick) return;
            float cur = spL.floatValue > 0f ? spL.floatValue : KaidoMarkings.DefaultLaneWidth;
            float v = EditorGUILayout.FloatField(L10n.C("seg.laneWidth", "Lane width (m)"), cur);
            if (!Mathf.Approximately(v, cur)) spL.floatValue = Mathf.Max(0.5f, v);
        }
        /// <summary>
        /// 区間ごとの上書き設定。変更したら true。
        /// quick: 道を選んだとき最初に出る上の枠。よく使う物（幅・マテリアルプリセット・道路タイプ・一方通行・車線数・中央線・外側線）だけ出す。
        /// 残りは下の「区間」の一覧（選ぶと一緒に開く）で変える。
        /// </summary>
        bool DrawSegmentSettings(KaidoNetwork net, int i, bool quick = false)
        {
            string path = $"segments.Array.data[{i}]";
            var sp = serializedObject.FindProperty(path);
            if (sp == null) return false;
            serializedObject.Update();
            EditorGUI.BeginChangeCheck();
            EditorGUI.indentLevel++;
            DrawWidthFields(path + ".", "autoWidth", "width", "markings.laneWidth", quick);
            bool autoW = sp.FindPropertyRelative("autoWidth").boolValue;
            if (KaidoFeatures.ShowDetails && !quick) DrawBridgeRanges(net, i);
            if (!quick)
            {
                // 終わりの幅: 始まりの幅から変える（すり付けの位置は「車線が変わる所」）
                var spW = sp.FindPropertyRelative("width"); var spE = sp.FindPropertyRelative("endWidth");
                bool on = spE.floatValue > 0f;
                bool on2 = EditorGUILayout.Toggle(L10n.C("seg.taper", "Change width along"), on);
                if (on2 != on) { spE.floatValue = on2 ? spW.floatValue : -1f; sp.FindPropertyRelative("autoWidth").boolValue = false; }
                if (on2)
                {
                    EditorGUI.indentLevel++;
                    float v = EditorGUILayout.FloatField(L10n.C("seg.endWidth", "End width"), spE.floatValue);
                    if (!Mathf.Approximately(v, spE.floatValue)) spE.floatValue = Mathf.Max(0.1f, v);
                    // 枝 2 本のつなぎ目でつながる区間の幅に合わせる（始まり・終わりそれぞれ）
                    float? nS = SeamWidth(net, i, false), nE = SeamWidth(net, i, true);
                    if (nS.HasValue || nE.HasValue)
                        using (new EditorGUILayout.HorizontalScope())
                        {
                            GUILayout.Space(EditorGUI.indentLevel * 15f);
                            if (GUILayout.Button(L10n.C("b.matchSeams", "Match the connected roads")))
                            {
                                if (nS.HasValue) spW.floatValue = nS.Value;
                                if (nE.HasValue) spE.floatValue = nE.Value;
                            }
                        }
                    EditorGUI.indentLevel--;
                }
            }
            if (!quick)
            {
                // 車線が変わる所: 幅か車線数が変わる区間だけ。すり付けの長さは速度から自動
                var spW = sp.FindPropertyRelative("width"); var spE = sp.FindPropertyRelative("endWidth");
                float cw0 = spW.floatValue > 0f ? spW.floatValue : net.SegmentWidth(i), cw1 = spE.floatValue > 0f ? spE.floatValue : cw0;
                if (KaidoGenerator.HasLaneChange(net, i, cw0, cw1))
                {
                    var spAt = sp.FindPropertyRelative("laneChangeAt");
                    bool linear = spAt.intValue == (int)KaidoNetwork.LaneChangeAt.Linear;
                    var names = L10n.Japanese ? new[] { "終わり寄せ", "始め寄せ", "真ん中", "距離で決める", "道路全体（以前の形）" } : new[] { "Toward the end", "Toward the start", "Middle", "By distance", "Whole segment (old)" };
                    if (!linear) System.Array.Resize(ref names, 4);
                    int at = EditorGUILayout.Popup(L10n.C("seg.laneChangeAt", "Lane change at"), spAt.intValue, names);
                    if (at != spAt.intValue) spAt.intValue = at;
                    if (spAt.intValue == (int)KaidoNetwork.LaneChangeAt.Manual)
                    {
                        EditorGUI.indentLevel++;
                        var spD = sp.FindPropertyRelative("laneChangeDistance");
                        float segLen = net.splineContainer.Splines[i].GetLength();
                        float dv = Mathf.Clamp(EditorGUILayout.FloatField(L10n.C("seg.laneChangeDistance", "Distance from start (m)"), spD.floatValue), 0f, segLen);
                        if (!Mathf.Approximately(dv, spD.floatValue)) spD.floatValue = dv;
                        EditorGUI.indentLevel--;
                    }
                }
            }
            if (!quick) P(path + ".material", "seg.material");
            var segMat = net.segments[i].material;
            bool presetPicked = PresetPopup(L10n.C("materialPreset", "Material Preset"), ref segMat, false);
            bool typeApplied = false;
            {
                int rt = RoadTypePopup(net, i);
                if (rt >= 0)
                {
                    // Apply は target を直接編集するので、前後でシリアライズ状態を合わせる
                    serializedObject.ApplyModifiedProperties();
                    KaidoRoadTypes.Apply(net, i, (KaidoRoadTypes.RoadType)rt);
                    serializedObject.Update();
                    typeApplied = true;
                    segMat = net.segments[i].material;
                }
            }
            if (KaidoFeatures.ShowDetails && !quick)
            {
                var spSpeed = sp.FindPropertyRelative("speed");
                int auto = KaidoSpeed.Auto(net, i);
                string autoLabel = (L10n.Japanese ? "自動 (" : "Auto (") + auto + ")";
                int v = EditorGUILayout.IntPopup(L10n.C("seg.speed", "Speed limit"), spSpeed.intValue,
                    new[] { new GUIContent(autoLabel), new GUIContent("30"), new GUIContent("40"), new GUIContent("50"), new GUIContent("60"), new GUIContent("80"), new GUIContent("100") },
                    new[] { 0, 30, 40, 50, 60, 80, 100 });
                if (v != spSpeed.intValue) spSpeed.intValue = v;
            }
            if (!quick)
            {
                // 最小カーブ半径: 直線ツールの角があるか、半径の足りない所があるときだけ出す
                var spline = net.splineContainer.Splines[i];
                bool corner = false;
                for (int k = 1; k < spline.Count - 1; k++)
                {
                    var tm = spline.GetTangentMode(k);
                    if (tm == UnityEngine.Splines.TangentMode.Linear || tm == UnityEngine.Splines.TangentMode.Broken) corner = true;
                }
                bool tightHere = false;
                foreach (var w in KaidoWarnings.Get(net)) if (w.spline == i && w.kind == KaidoWarnings.Kind.Curve) tightHere = true;
                var spR = sp.FindPropertyRelative("minRadius");
                if (corner || tightHere || spR.floatValue >= 0f)
                {
                    string autoLabel = (L10n.Japanese ? "自動 (" : "Auto (") + net.AutoMinRadius(i).ToString("F1") + "m)";
                    int mode = EditorGUILayout.Popup(L10n.C("seg.minRadius", "Min curve radius"), spR.floatValue < 0f ? 0 : 1,
                        new[] { autoLabel, L10n.Japanese ? "手入力" : "Manual" });
                    if (mode == 0 && spR.floatValue >= 0f) spR.floatValue = -1f;
                    if (mode == 1)
                    {
                        if (spR.floatValue < 0f) spR.floatValue = Mathf.Round(net.AutoMinRadius(i) * 10f) / 10f;
                        EditorGUI.indentLevel++;
                        spR.floatValue = Mathf.Max(0f, EditorGUILayout.FloatField(L10n.C("seg.minRadiusValue", "Radius (m)"), spR.floatValue));
                        EditorGUI.indentLevel--;
                    }
                }
            }
            {
                // 一方通行: なし / あり。向きはシーンビューの矢印を見ながら「向きを反転」で切り替える（17）。
                // 交差点の一方通行・進入禁止の標識と区画線はこれから自動で決まる
                var spOw = sp.FindPropertyRelative("oneWay");
                using (new EditorGUILayout.HorizontalScope())
                {
                    bool on = spOw.enumValueIndex != 0;
                    bool want = EditorGUILayout.Toggle(L10n.C("seg.oneWay", "One-way"), on);
                    if (want != on) spOw.enumValueIndex = want ? 1 : 0;
                    using (new EditorGUI.DisabledScope(!want))
                        if (GUILayout.Button(L10n.C("b.reverseOneWay", "Reverse direction"), GUILayout.Width(110)) && want)
                            spOw.enumValueIndex = spOw.enumValueIndex == 1 ? 2 : 1;
                }            }
            if (quick) DrawMarkingFields(path + ".markings.", sp.FindPropertyRelative("oneWay").enumValueIndex != 0, net, i, true);
            else if (Fold("seg.markings", L10n.S("seg.markings", "Markings")))
            {
                EditorGUI.indentLevel++;
                DrawMarkingFields(path + ".markings.", sp.FindPropertyRelative("oneWay").enumValueIndex != 0, net, i);
                EditorGUI.indentLevel--;
            }
            if (KaidoFeatures.ShowDetails && !quick)
            {
                // 平行な区間
                var spPar = sp.FindPropertyRelative("parallelOf");
                if (spPar.intValue >= 0)
                {
                    EditorGUILayout.LabelField(L10n.C("seg.parallelOf", "Parallel to"), new GUIContent(KaidoNodes.SplineLabel(net, spPar.intValue)));
                    EditorGUI.indentLevel++;
                    P(path + ".parallelOffset", "seg.parallelOffset");
                    using (new EditorGUILayout.HorizontalScope())
                    {
                        GUILayout.Space(EditorGUI.indentLevel * 15f);
                        if (GUILayout.Button(L10n.C("b.detachParallel", "Detach (edit freely)"))) spPar.intValue = -1;
                    }
                    EditorGUI.indentLevel--;
                }
                else
                {
                    // その側に平行な区間がもうあれば作らない（押すたびに増えないように）。代わりにその区間を開く
                    int hasL = -1, hasR = -1;
                    for (int j = 0; j < net.segments.Count; j++)
                    {
                        var sj = net.segments[j];
                        if (sj == null || sj.parallelOf != i) continue;
                        if (sj.parallelOffset < 0f) hasL = j; else hasR = j;
                    }
                    using (new EditorGUILayout.HorizontalScope())
                    {
                        GUILayout.Space(EditorGUI.indentLevel * 15f);
                        float off = net.SegmentWidth(i) + 3f;
                        bool l = false, r = false;
                        if (hasL >= 0) { if (GUILayout.Button(new GUIContent((L10n.Japanese ? "左の平行: " : "Left parallel: ") + KaidoNodes.SplineLabel(net, hasL)))) segOpen.Add(hasL); }
                        else l = GUILayout.Button(L10n.C("b.parallelLeft", "Add parallel road (left)"));
                        if (hasR >= 0) { if (GUILayout.Button(new GUIContent((L10n.Japanese ? "右の平行: " : "Right parallel: ") + KaidoNodes.SplineLabel(net, hasR)))) segOpen.Add(hasR); }
                        else r = GUILayout.Button(L10n.C("b.parallelRight", "Add parallel road (right)"));
                        if (l || r)
                        {
                            serializedObject.ApplyModifiedProperties();
                            KaidoParallel.Create(net, i, r ? off : -off, KaidoNetwork.OneWay.None);
                            serializedObject.Update();
                            typeApplied = true;
                        }
                    }
                }
            }
            EditorGUI.indentLevel--;
            bool changed = EditorGUI.EndChangeCheck() || typeApplied;
            serializedObject.ApplyModifiedProperties();
            if (changed && net.segments[i].autoWidth)
            {
                // 道幅が自動: 車線の数・幅・路肩・一方通行が変わったので幅を決め直す（交差点などは値の width を読む）
                Undo.RecordObject(net, "Auto width");
                if (KaidoMarkings.SyncAutoWidth(net.segments[i])) EditorUtility.SetDirty(net);
            }
            if (presetPicked)
            {
                Undo.RecordObject(net, "Change segment material");
                net.segments[i].material = segMat;
                EditorUtility.SetDirty(net);
                changed = true;
            }
            return changed;
        }

        static GUIContent[] LaneLabels => System.Array.ConvertAll(LaneValues, v => new GUIContent(v.ToString()));
        /// <summary>車線数の欄。</summary>
        SerializedProperty DrawLaneCount(string pre)
        {
            var lanes = serializedObject.FindProperty(pre + "lanes");
            int cur = lanes.intValue;
            var values = new List<int>(LaneValues); var labels = new List<GUIContent>(LaneLabels);
            if (!values.Contains(cur)) { values.Add(cur); labels.Add(new GUIContent(cur.ToString())); }
            int lv = EditorGUILayout.IntPopup(L10n.C("m.lanes"), cur, labels.ToArray(), values.ToArray());
            if (lv != cur) lanes.intValue = lv;
            return lanes;
        }
        /// <summary>中央線の種類の欄。選ばれている線の形を返す。</summary>
        KaidoNetwork.LineStyle DrawCenterKind(string pre)
        {
            var spStyle = serializedObject.FindProperty(pre + "centerLine");
            var spColor = serializedObject.FindProperty(pre + "centerLineColor");
            var style = (KaidoNetwork.LineStyle)spStyle.enumValueIndex; var color = (KaidoNetwork.LineColor)spColor.enumValueIndex;
            int ci = KaidoMarkings.CenterKindIndex(style, color);
            var names = new string[KaidoMarkings.CenterKinds.Length];
            for (int i = 0; i < names.Length; i++) names[i] = L10n.Japanese ? KaidoMarkings.CenterKinds[i].ja : KaidoMarkings.CenterKinds[i].en;
            int ni = EditorGUILayout.Popup(L10n.C("m.centerKind", "Center line"), ci, names);
            if (ni != ci) { spStyle.enumValueIndex = (int)KaidoMarkings.CenterKinds[ni].style; spColor.enumValueIndex = (int)KaidoMarkings.CenterKinds[ni].color; }
            return KaidoMarkings.CenterKinds[ni].style;
        }
        static readonly int[] LaneValues = KaidoFeatures.LaneVariety ? new[] { 1, 2, 3, 4, 5, 6, 8 } : new[] { 1, 2, 4 };

        static readonly HashSet<int> sideOpen = new HashSet<int>();
        static int sideBulk = -1;   // 一覧の「種類で選ぶ」（RoadsideType、-1 = 選ばない）

        /// <summary>沿道の種類の選択肢: 出せる種類だけ（keep があればその種類は隠れていても残す）。並びは enum の順。</summary>
        static KaidoNetwork.RoadsideType[] TypeChoices(KaidoNetwork.RoadsideType? keep)
        {
            var list = new List<KaidoNetwork.RoadsideType>();
            for (int i = 0; i < RoadsideNamesJa.Length; i++)
            {
                var t = (KaidoNetwork.RoadsideType)i;
                if (KaidoFeatures.Visible(t) || (keep.HasValue && keep.Value == t)) list.Add(t);
            }
            return list.ToArray();
        }

        /// <summary>種類の選択肢の表示名（TypeChoices と同じ並び）。</summary>
        static string[] TypeNames(KaidoNetwork.RoadsideType[] types)
        {
            var names = RoadsideTypeNames();
            var result = new string[types.Length];
            for (int i = 0; i < types.Length; i++) result[i] = names[(int)types[i]];
            return result;
        }

        /// <summary>沿道: brush なら塗る道具の設定（種類・オフセット・大きさ）、list なら塗った物の一覧。target を直接編集する。変わったら true。</summary>
        /// <summary>道具「路面」の設定: 塗る / 消す、何を、どれに（ポールは間隔）。</summary>
        static void DrawPaintSettings()
        {
            using (new EditorGUILayout.HorizontalScope())
            {
                GUILayout.Space(EditorGUI.indentLevel * 15f);
                bool paint = GUILayout.Toggle(!KaidoStroke.PaintErase, L10n.C("paint.paint", "Paint"), "ButtonLeft");
                bool erase = GUILayout.Toggle(KaidoStroke.PaintErase, L10n.C("paint.erase", "Erase"), "ButtonRight");
                if (erase && !KaidoStroke.PaintErase) KaidoStroke.PaintErase = true;   // 選んでいる方をもう一度押しても変えない
                else if (paint && KaidoStroke.PaintErase) KaidoStroke.PaintErase = false;
            }
            bool ja = L10n.Japanese;
            var targets = ja ? new[] { "中央線", "車線の境", "外側線", "中央のポール", "橋", "テレインを合わせない" } : new[] { "Center line", "Lane line", "Edge line", "Center poles", "Bridge", "No terrain fit" };
            var target = (KaidoNetwork.PaintTarget)EditorGUILayout.Popup(L10n.C("paint.what", "Type"), (int)KaidoStroke.PaintTarget, targets);
            if (target != KaidoStroke.PaintTarget) { KaidoStroke.PaintTarget = target; KaidoStroke.PaintKind = target == KaidoNetwork.PaintTarget.CenterLine ? 3 : 0; }   // 中央線は「黄の実線」から（「なし」だと塗ると線が消える）
            if (KaidoStroke.PaintErase) return;
            switch (target)
            {
                case KaidoNetwork.PaintTarget.CenterLine:
                {
                    var names = new string[KaidoMarkings.CenterKinds.Length];
                    for (int i = 0; i < names.Length; i++) names[i] = ja ? KaidoMarkings.CenterKinds[i].ja : KaidoMarkings.CenterKinds[i].en;
                    KaidoStroke.PaintKind = EditorGUILayout.Popup(L10n.C("paint.kind", "Kind"), Mathf.Clamp(KaidoStroke.PaintKind, 0, names.Length - 1), names);
                    break;
                }
                case KaidoNetwork.PaintTarget.LaneLine:
                {
                    var names = ja ? new[] { "白の破線", "白の実線", "黄の実線", "なし" } : new[] { "White dashed", "White solid", "Yellow solid", "None" };
                    KaidoStroke.PaintKind = EditorGUILayout.Popup(L10n.C("paint.kind", "Kind"), Mathf.Clamp(KaidoStroke.PaintKind, 0, names.Length - 1), names);
                    break;
                }
                case KaidoNetwork.PaintTarget.EdgeLine:
                {
                    var names = ja ? new[] { "実線", "破線", "なし" } : new[] { "Solid", "Dashed", "None" };
                    KaidoStroke.PaintKind = EditorGUILayout.Popup(L10n.C("paint.kind", "Kind"), Mathf.Clamp(KaidoStroke.PaintKind, 0, names.Length - 1), names);
                    break;
                }
                case KaidoNetwork.PaintTarget.Bridge:
                case KaidoNetwork.PaintTarget.NoTerrain:
                    break;
                default:
                    KaidoStroke.PaintSpacing = EditorGUILayout.FloatField(L10n.C("paint.spacing", "Spacing (m)"), KaidoStroke.PaintSpacing);
                    break;
            }
        }

        bool DrawSideLines(KaidoNetwork net, bool brush, bool list)
        {
            bool changed = false;
            var names = RoadsideTypeNames();
            if (brush) {
            // 塗る / 消す
            using (new EditorGUILayout.HorizontalScope())
            {
                GUILayout.Space(EditorGUI.indentLevel * 15f);
                bool paint = GUILayout.Toggle(!KaidoStroke.SideErase, L10n.C("side.paint", "Paint"), "ButtonLeft");
                bool erase = GUILayout.Toggle(KaidoStroke.SideErase, L10n.C("side.erase", "Erase"), "ButtonRight");
                if (erase && !KaidoStroke.SideErase) KaidoStroke.SideErase = true;   // 選んでいる方をもう一度押しても変えない
                else if (paint && KaidoStroke.SideErase) KaidoStroke.SideErase = false;
            }
            var prevType = KaidoStroke.SideType;
            // 選べるのは出せる種類だけ。今の種類が隠れていたら先頭の出せる種類に寄せる（大きさ・寸法もその種類の既定値に）
            var choices = TypeChoices(null);
            if (!KaidoFeatures.Visible(KaidoStroke.SideType)) KaidoStroke.SideType = choices[0];
            if (KaidoStroke.SideErase)
            {
                // 消すとき: 種類の一覧の先頭に「全部」（なぞった範囲の沿道を種類を問わず外す）
                var withAll = new string[choices.Length + 1];
                withAll[0] = L10n.Japanese ? "全部" : "Everything";
                System.Array.Copy(TypeNames(choices), 0, withAll, 1, choices.Length);
                int sel = KaidoStroke.SideEraseAll ? 0 : System.Array.IndexOf(choices, KaidoStroke.SideType) + 1;
                sel = EditorGUILayout.Popup(L10n.C("side.type", "Type"), sel, withAll);
                KaidoStroke.SideEraseAll = sel == 0;
                if (sel > 0) KaidoStroke.SideType = choices[sel - 1];
            }
            else KaidoStroke.SideType = choices[EditorGUILayout.Popup(L10n.C("side.type", "Type"), System.Array.IndexOf(choices, KaidoStroke.SideType), TypeNames(choices))];
            // 種類を変えたら、大きさ・寸法はその種類の既定値（実際の値）から
            if (KaidoStroke.SideType != prevType || (KaidoStroke.SideSize <= 0f && KaidoSideLines.DefaultSize(KaidoStroke.SideType) > 0f))
            {
                KaidoStroke.SideSize = KaidoSideLines.DefaultSize(KaidoStroke.SideType);
                KaidoStroke.SideDims = KaidoSideLines.DefaultDims(KaidoStroke.SideType);
            }
            if (!KaidoStroke.SideErase)
            {
                KaidoStroke.SideOffset = EditorGUILayout.FloatField(L10n.C("side.offset", "Offset from edge (m)"), KaidoStroke.SideOffset);
                var sizeLabel = SizeLabel(KaidoStroke.SideType);
                if (sizeLabel != null) KaidoStroke.SideSize = Mathf.Max(SizeMin(KaidoStroke.SideType), EditorGUILayout.FloatField(sizeLabel, KaidoStroke.SideSize));
                if (KaidoStroke.SideType == KaidoNetwork.RoadsideType.Sidewalk)
                {
                    var sm = KaidoStroke.SideMaterial;
                    if (SidewalkPresetPopup(L10n.C("side.material", "Surface"), ref sm)) KaidoStroke.SideMaterial = sm;
                }
                if (HasPrefab(KaidoStroke.SideType))
                    KaidoStroke.SidePrefab = (GameObject)EditorGUILayout.ObjectField(L10n.C("side.prefab", "Prefab"), KaidoStroke.SidePrefab, typeof(GameObject), false);
                KaidoStroke.SideDims = DimsField(KaidoStroke.SideType, KaidoStroke.SideDims);
                if (KaidoStroke.SideType == KaidoNetwork.RoadsideType.Gutter) KaidoStroke.SideGutter = VariantField(KaidoStroke.SideType, KaidoStroke.SideGutter);
                if (KaidoStroke.SideType == KaidoNetwork.RoadsideType.Guardrail) KaidoStroke.SideRailExtras = VariantField(KaidoStroke.SideType, KaidoStroke.SideRailExtras);
                if (KaidoStroke.SideType == KaidoNetwork.RoadsideType.GuardCable) KaidoStroke.SideCables = VariantField(KaidoStroke.SideType, KaidoStroke.SideCables);
                if (KaidoStroke.SideType == KaidoNetwork.RoadsideType.Chevron) KaidoStroke.SideChevron = VariantField(KaidoStroke.SideType, KaidoStroke.SideChevron);
                if (KaidoStroke.SideType == KaidoNetwork.RoadsideType.StreetLight) KaidoStroke.SideLight = VariantField(KaidoStroke.SideType, KaidoStroke.SideLight);
                if (KaidoStroke.SideType == KaidoNetwork.RoadsideType.CurveMirror) KaidoStroke.SideMirror = VariantField(KaidoStroke.SideType, KaidoStroke.SideMirror);
            }
            }
            if (!list) return changed;
            KaidoSideLines.FillDefaults(net);   // 古いデータの 0 を実際の値で見せる
            if (DrawSideBulk(net, names)) return true;
            // 一覧: 区間 → 左右 → 物と範囲
            var splines = net.splineContainer != null ? net.splineContainer.Splines : null;
            var order = new List<int>();
            for (int k = 0; k < net.sideLines.Count; k++) if (net.sideLines[k] != null) order.Add(k);
            order.Sort((x, y) =>
            {
                var a = net.sideLines[x]; var c = net.sideLines[y];
                int d = a.spline.CompareTo(c.spline); if (d != 0) return d;
                d = c.left.CompareTo(a.left); if (d != 0) return d;
                d = a.layer.CompareTo(c.layer); if (d != 0) return d;
                return Mathf.Min(a.from, a.to).CompareTo(Mathf.Min(c.from, c.to));
            });
            int lastSpline = -1; bool lastLeft = false;
            foreach (int k in order)
            {
                var r = net.sideLines[k];
                float len = splines != null && r.spline < splines.Count ? splines[r.spline].GetLength() : 0f;
                if (r.spline != lastSpline || r.left != lastLeft)
                {
                    lastSpline = r.spline; lastLeft = r.left;
                    EditorGUILayout.LabelField($"{KaidoNodes.SplineLabel(net, r.spline)}  {(r.left ? L10n.S("i.left", "L") : L10n.S("i.right", "R"))}", EditorStyles.miniBoldLabel);
                }
                bool open = sideOpen.Contains(k);
                using (new EditorGUILayout.HorizontalScope())
                {
                    string layerTag = r.layer > 0 ? (L10n.Japanese ? $"  [外 {r.layer}]" : $"  [outer {r.layer}]") : "";
                    string what = r.type == KaidoNetwork.RoadsideType.Prefab && r.prefab != null ? r.prefab.name : names[(int)r.type];
                    string head = $"   {what}{layerTag}  {Mathf.Min(r.from, r.to) * len:F0}-{Mathf.Max(r.from, r.to) * len:F0} m";
                    bool want = EditorGUILayout.Foldout(open, head, true);
                    if (want != open) { if (want) sideOpen.Add(k); else sideOpen.Remove(k); open = want; }
                    if (GUILayout.Button(L10n.S("b.deleteNode", "Delete"), GUILayout.Width(60)))
                    {
                        Undo.RecordObject(net, "Delete roadside line");
                        KaidoSideLines.Remove(net, r); sideOpen.Clear();
                        EditorUtility.SetDirty(net);
                        return true;
                    }
                }
                if (!open) continue;
                EditorGUI.indentLevel++;
                EditorGUI.BeginChangeCheck();
                // 一覧の線の種類: 出せる種類 + この線が今持っている種類（隠す種類でも残す）
                var typeChoices = TypeChoices(r.type);
                var type = typeChoices[EditorGUILayout.Popup(L10n.C("side.type", "Type"), System.Array.IndexOf(typeChoices, r.type), TypeNames(typeChoices))];
                bool left = EditorGUILayout.Popup(L10n.C("side.side", "Side"), r.left ? 0 : 1, L10n.Japanese ? new[] { "左", "右" } : new[] { "Left", "Right" }) == 0;
                float from = EditorGUILayout.FloatField(L10n.C("side.from", "From (m)"), r.from * len);
                float to = EditorGUILayout.FloatField(L10n.C("side.to", "To (m)"), r.to * len);
                float offset = EditorGUILayout.FloatField(L10n.C("side.offset", "Offset from edge (m)"), r.offset);
                float size = r.size;
                var sl = SizeLabel(type);
                if (type == KaidoNetwork.RoadsideType.Sidewalk)
                {
                    // 幅: 自動（向かいの車道・歩道まで埋める。上下線の間に置けば中央分離帯）か、手入力
                    bool auto = EditorGUILayout.Popup(L10n.C("side.widthMode", "Width"), r.size < 0f ? 1 : 0,
                        L10n.Japanese ? new[] { "手入力", "自動" } : new[] { "Manual", "Auto" }) == 1;
                    if (auto) size = -1f;
                    else size = Mathf.Max(SizeMin(type), EditorGUILayout.FloatField(sl, r.size > 0f ? r.size : KaidoSideLines.DefaultSize(type)));
                }
                else if (sl != null) size = Mathf.Max(SizeMin(type), EditorGUILayout.FloatField(sl, r.size));
                // 縁石・歩道・コンクリート壁はコンクリートのマテリアルで描くので色の欄は出さない
                var color = HasColor(type) ? EditorGUILayout.ColorField(L10n.C("side.color", "Color"), r.color) : r.color;
                var smat = r.material;
                bool matPicked = false;
                var prefab = r.prefab;
                if (type == KaidoNetwork.RoadsideType.Sidewalk)
                {
                    matPicked = SidewalkPresetPopup(L10n.C("side.material", "Surface"), ref smat);
                    var om = (Material)EditorGUILayout.ObjectField(L10n.C("side.materialObj", "Surface material"), smat, typeof(Material), false);
                    if (om != smat) { smat = om; matPicked = true; }
                }
                if (HasPrefab(type))
                    prefab = (GameObject)EditorGUILayout.ObjectField(L10n.C("side.prefab", "Prefab"), r.prefab, typeof(GameObject), false);
                int variant = VariantField(type, r.variant);
                var dims = DimsField(type, r.dims);
                int layer = Mathf.Max(0, EditorGUILayout.IntField(L10n.C("side.layer", "Layer"), r.layer));
                if (EditorGUI.EndChangeCheck() || matPicked)
                {
                    Undo.RecordObject(net, "Edit roadside line");
                    r.material = smat; r.prefab = prefab; r.layer = layer; r.variant = variant; r.dims = dims;
                    if (type != r.type)
                    {
                        if (r.color == KaidoNetwork.SideLine.DefaultColor(r.type)) color = KaidoNetwork.SideLine.DefaultColor(type);
                        size = KaidoSideLines.DefaultSize(type); r.dims = KaidoSideLines.DefaultDims(type);   // 大きさは新しい種類の既定値から
                    }
                    r.type = type; r.left = left; r.offset = offset; r.size = size; r.color = color;
                    if (len > 1e-3f) { r.from = Mathf.Clamp01(from / len); r.to = Mathf.Clamp01(to / len); }
                    // 変えた線で塗り直す（重なる同じ物・置けない物は上書き、つながる範囲はまとまる）
                    net.sideLines.RemoveAt(k);
                    KaidoSideLines.Paint(net, r);
                    sideOpen.Clear();
                    EditorUtility.SetDirty(net);
                    EditorGUI.indentLevel--;
                    return true;
                }
                EditorGUI.indentLevel--;
            }
            return changed;
        }

        static bool HasPrefab(KaidoNetwork.RoadsideType t) => t == KaidoNetwork.RoadsideType.Prefab || t == KaidoNetwork.RoadsideType.StreetTree || t == KaidoNetwork.RoadsideType.BusStop;
        static bool HasColor(KaidoNetwork.RoadsideType t) => t != KaidoNetwork.RoadsideType.Sidewalk && t != KaidoNetwork.RoadsideType.Curb && t != KaidoNetwork.RoadsideType.ConcreteWall;

        /// <summary>
        /// 一覧の上の「種類で選ぶ」: 選んだ種類の全部の線の共通の欄を 1 組だけ出し、変えた欄をその種類の全部の線に入れる（Undo 1 回）。
        /// 線ごとに値が違う欄は「—」で見せる。変わったら true。
        /// </summary>
        bool DrawSideBulk(KaidoNetwork net, string[] names)
        {
            var types = new List<KaidoNetwork.RoadsideType>();
            foreach (var r in net.sideLines) if (r != null && !types.Contains(r.type)) types.Add(r.type);
            types.Sort();
            var labels = new string[types.Count + 1];
            labels[0] = "—";
            for (int k = 0; k < types.Count; k++) labels[k + 1] = $"{names[(int)types[k]]} ({net.sideLines.FindAll(r => r != null && r.type == types[k]).Count})";
            int cur = sideBulk >= 0 ? types.IndexOf((KaidoNetwork.RoadsideType)sideBulk) + 1 : 0;
            int sel = EditorGUILayout.Popup(L10n.C("side.bulk", "Select by type"), cur, labels);
            sideBulk = sel > 0 ? (int)types[sel - 1] : -1;
            if (sel <= 0) return false;
            var t = types[sel - 1];
            var lines = net.sideLines.FindAll(r => r != null && r.type == t);
            var first = lines[0];
            bool any = false;
            bool Mixed<T>(System.Func<KaidoNetwork.SideLine, T> get) { var v = get(first); return lines.Exists(r => !EqualityComparer<T>.Default.Equals(get(r), v)); }
            void Set(System.Action<KaidoNetwork.SideLine> set) { KaidoSideLines.SetAll(net, t, set); any = true; }
            EditorGUI.indentLevel++;
            // 縁からの距離
            EditorGUI.BeginChangeCheck();
            EditorGUI.showMixedValue = Mixed(r => r.offset);
            float off = EditorGUILayout.FloatField(L10n.C("side.offset", "Offset from edge (m)"), first.offset);
            if (EditorGUI.EndChangeCheck()) Set(r => r.offset = off);
            // 大きさ（歩道は手入力 / 自動）
            var sl = SizeLabel(t);
            if (t == KaidoNetwork.RoadsideType.Sidewalk)
            {
                EditorGUI.BeginChangeCheck();
                EditorGUI.showMixedValue = Mixed(r => r.size < 0f);
                bool auto = EditorGUILayout.Popup(L10n.C("side.widthMode", "Width"), first.size < 0f ? 1 : 0, L10n.Japanese ? new[] { "手入力", "自動" } : new[] { "Manual", "Auto" }) == 1;
                if (EditorGUI.EndChangeCheck()) Set(r => r.size = auto ? -1f : (r.size > 0f ? r.size : KaidoSideLines.DefaultSize(t)));
            }
            if (sl != null)
            {
                var manual = t == KaidoNetwork.RoadsideType.Sidewalk ? lines.FindAll(r => r.size >= 0f) : lines;
                if (manual.Count > 0)
                {
                    float v0 = manual[0].size > 0f ? manual[0].size : KaidoSideLines.DefaultSize(t);
                    EditorGUI.BeginChangeCheck();
                    EditorGUI.showMixedValue = manual.Exists(r => !Mathf.Approximately(r.size, manual[0].size));
                    float size = Mathf.Max(SizeMin(t), EditorGUILayout.FloatField(sl, v0));
                    if (EditorGUI.EndChangeCheck()) Set(r => { if (manual.Contains(r)) r.size = size; });
                }
            }
            // 色
            if (HasColor(t))
            {
                EditorGUI.BeginChangeCheck();
                EditorGUI.showMixedValue = Mixed(r => r.color);
                var color = EditorGUILayout.ColorField(L10n.C("side.color", "Color"), first.color);
                if (EditorGUI.EndChangeCheck()) Set(r => r.color = color);
            }
            // 歩道面・縁石
            if (t == KaidoNetwork.RoadsideType.Sidewalk)
            {
                var m = first.material;
                EditorGUI.showMixedValue = Mixed(r => r.material);
                if (SidewalkPresetPopup(L10n.C("side.material", "Surface"), ref m)) Set(r => r.material = m);
                EditorGUI.BeginChangeCheck();
                var om = (Material)EditorGUILayout.ObjectField(L10n.C("side.materialObj", "Surface material"), first.material, typeof(Material), false);
                if (EditorGUI.EndChangeCheck()) Set(r => r.material = om);
            }
            // プレハブ
            if (HasPrefab(t))
            {
                EditorGUI.BeginChangeCheck();
                EditorGUI.showMixedValue = Mixed(r => r.prefab);
                var pf = (GameObject)EditorGUILayout.ObjectField(L10n.C("side.prefab", "Prefab"), first.prefab, typeof(GameObject), false);
                if (EditorGUI.EndChangeCheck()) Set(r => r.prefab = pf);
            }
            // 変種（側溝の種類、ガードレールの反射材・矢印板は 1 つずつ）
            if (t == KaidoNetwork.RoadsideType.Gutter)
            {
                EditorGUI.BeginChangeCheck();
                EditorGUI.showMixedValue = Mixed(r => r.variant);
                int v = VariantField(t, first.variant);
                if (EditorGUI.EndChangeCheck()) Set(r => r.variant = v);
            }
            if (t == KaidoNetwork.RoadsideType.Guardrail)
            {
                foreach (var (bit, key, en) in new[] { (1, "side.reflector", "Reflectors"), (2, "side.arrowPlate", "Arrow plates") })
                {
                    EditorGUI.BeginChangeCheck();
                    EditorGUI.showMixedValue = Mixed(r => (r.variant & bit) != 0);
                    bool on = EditorGUILayout.Toggle(L10n.C(key, en), (first.variant & bit) != 0);
                    if (EditorGUI.EndChangeCheck()) Set(r => r.variant = on ? r.variant | bit : r.variant & ~bit);
                }
            }
            // 寸法（街路樹の植えます）
            if (t == KaidoNetwork.RoadsideType.StreetTree)
            {
                var dl = DimsLabels();
                for (int c = 0; c < 3; c++)
                {
                    int ci = c;
                    EditorGUI.BeginChangeCheck();
                    EditorGUI.showMixedValue = Mixed(r => r.dims[ci]);
                    float v = Mathf.Max(DimsMin[ci], EditorGUILayout.FloatField(dl[ci], first.dims[ci]));
                    if (EditorGUI.EndChangeCheck()) Set(r => { var d = r.dims; d[ci] = v; r.dims = d; });
                }
            }
            EditorGUI.showMixedValue = false;
            EditorGUI.indentLevel--;
            EditorGUILayout.Space(2);
            if (!any) return false;
            sideOpen.Clear();
            EditorUtility.SetDirty(net);
            return true;
        }

        /// <summary>歩道面のプリセット（Assets/Kaido/SidewalkMaterials）。先頭は「色で塗る」。選んだら true。</summary>
        static bool SidewalkPresetPopup(GUIContent label, ref Material material)
        {
            var mats = KaidoPresets.FindSidewalkMaterials(popupStyle);
            var labels = new string[mats.Count + 1];
            labels[0] = L10n.Japanese ? "(色で塗る)" : "(plain color)";
            for (int i = 0; i < mats.Count; i++) labels[i + 1] = SidewalkName(KaidoPresets.BaseName(mats[i]));
            int current = Mathf.Max(0, mats.IndexOf(material) + 1);
            int chosen = EditorGUILayout.Popup(label, current, labels);
            if (chosen == current) return false;
            material = chosen == 0 ? null : mats[chosen - 1];
            return true;
        }

        static string SidewalkName(string n)
        {
            if (!L10n.Japanese) return n;
            switch (n)
            {
                case "Interlocking": return "インターロッキング 赤";
                case "InterlockingGray": return "インターロッキング 灰";
                case "ConcreteTile": return "コンクリート平板";
                case "SidewalkAsphalt": return "アスファルト（歩道）";
                case "ColorPaving": return "カラー舗装";
                default: return n;
            }
        }

        /// <summary>種類ごとの「大きさ」欄の名前。使わない種類は null（欄を出さない）。値は KaidoSideLines.DefaultSize が既定。</summary>
        static GUIContent SizeLabel(KaidoNetwork.RoadsideType t)
        {
            switch (t)
            {
                case KaidoNetwork.RoadsideType.Sidewalk: case KaidoNetwork.RoadsideType.CircuitKerb: case KaidoNetwork.RoadsideType.Hedge:
                    return L10n.C("side.sizeWidth", "Width (m)");
                case KaidoNetwork.RoadsideType.ConcreteWall: case KaidoNetwork.RoadsideType.SoundWall:
                    return L10n.C("side.sizeHeight", "Height (m)");
                case KaidoNetwork.RoadsideType.Delineator: case KaidoNetwork.RoadsideType.StreetLight: case KaidoNetwork.RoadsideType.UtilityPole:
                case KaidoNetwork.RoadsideType.Prefab: case KaidoNetwork.RoadsideType.StreetTree: case KaidoNetwork.RoadsideType.CenterPole:
                    return L10n.C("side.sizeSpacing", "Spacing (m)");
                case KaidoNetwork.RoadsideType.CurveMirror:
                    return L10n.C("side.mirrorDistance", "Real-mirror distance (m)");
                case KaidoNetwork.RoadsideType.MeshFence: case KaidoNetwork.RoadsideType.Guardrail: case KaidoNetwork.RoadsideType.GuardCable: case KaidoNetwork.RoadsideType.BoxBeam:
                case KaidoNetwork.RoadsideType.GuardPipe: case KaidoNetwork.RoadsideType.WoodRail: case KaidoNetwork.RoadsideType.BridgeRail: case KaidoNetwork.RoadsideType.PedestrianFence:
                    return L10n.C("side.sizePost", "Post spacing (m)");
                default: return null;
            }
        }

        /// <summary>「大きさ」欄の下限。間隔は 1m、幅・高さは 0.3m（これより小さいと生成側が既定値に読み替える）。</summary>
        static float SizeMin(KaidoNetwork.RoadsideType t)
        {
            switch (t)
            {
                case KaidoNetwork.RoadsideType.Sidewalk: case KaidoNetwork.RoadsideType.CircuitKerb: case KaidoNetwork.RoadsideType.Hedge:
                case KaidoNetwork.RoadsideType.ConcreteWall: case KaidoNetwork.RoadsideType.SoundWall: return 0.3f;
                case KaidoNetwork.RoadsideType.CurveMirror: return 3f;
                default: return 1f;
            }
        }

        static readonly float[] DimsMin = { 0.3f, 0.3f, 0.02f };

        static GUIContent[] DimsLabels() => new[]
        {
            L10n.C("side.pitWidth", "Pit width (m)"), L10n.C("side.pitLength", "Pit length (m)"), L10n.C("side.pitRim", "Rim width (m)")
        };

        /// <summary>街路樹の寸法の欄（植えますの横・縦・縁取りの幅）。それ以外の種類はそのまま返す。</summary>
        static Vector3 DimsField(KaidoNetwork.RoadsideType type, Vector3 d)
        {
            if (type != KaidoNetwork.RoadsideType.StreetTree) return d;
            var dd = KaidoSideLines.DefaultDims(type);
            var dl = DimsLabels();
            for (int c = 0; c < 3; c++) d[c] = Mathf.Max(DimsMin[c], EditorGUILayout.FloatField(dl[c], d[c] > 0f ? d[c] : dd[c]));
            return d;
        }

        /// <summary>沿道の物の種類の欄（側溝: 蓋・グレーチングだけ・蓋なし・L 形、ガードレール: 反射材・矢印板）。それ以外の物はそのまま返す。</summary>
        static int VariantField(KaidoNetwork.RoadsideType type, int v)
        {
            if (type == KaidoNetwork.RoadsideType.Gutter)
                return EditorGUILayout.Popup(L10n.C("side.gutter", "Gutter"), Mathf.Clamp(v, 0, 3),
                    L10n.Japanese ? new[] { "蓋", "グレーチングだけ", "蓋なし", "L 形" } : new[] { "Concrete lids", "Grating only", "Open", "L-shaped" });
            if (type == KaidoNetwork.RoadsideType.Guardrail)
            {
                bool refl = EditorGUILayout.Toggle(L10n.C("side.reflector", "Reflectors"), (v & 1) != 0);
                return refl ? 1 : 0;
            }
            if (type == KaidoNetwork.RoadsideType.GuardCable)
                return EditorGUILayout.Popup(L10n.C("side.cables", "Cables"), Mathf.Clamp(v, 0, 2), new[] { "3", "4", "5" });
            if (type == KaidoNetwork.RoadsideType.Chevron)
                return EditorGUILayout.Popup(L10n.C("side.chevronColor", "Colors"), Mathf.Clamp(v, 0, 2),
                    L10n.Japanese ? new[] { "黒地に黄緑", "黄緑地に赤", "黄色地に黒" } : new[] { "Yellow-green on black", "Red on yellow-green", "Black on yellow" });
            if (type == KaidoNetwork.RoadsideType.StreetLight)
                return EditorGUILayout.Popup(L10n.C("side.lightMode", "Lighting"), Mathf.Clamp(v, 0, 2),
                    L10n.Japanese ? new[] { "光らせない", "焼き込み", "光の輪" } : new[] { "Off", "Baked", "Light pool" });
            if (type == KaidoNetwork.RoadsideType.CurveMirror)
                return EditorGUILayout.Popup(L10n.C("side.mirrorCount", "Mirrors"), Mathf.Clamp(v, 0, 1),
                    L10n.Japanese ? new[] { "1 面", "2 面" } : new[] { "1 face", "2 faces" });
            if (type == KaidoNetwork.RoadsideType.BusStop)
                return EditorGUILayout.Toggle(L10n.C("side.busBay", "Bus bay"), v == 0) ? 0 : 1;   // 0 = バスベイあり
            return v;
        }

        static string[] ArrowNames => L10n.Japanese
            ? new[] { "自動", "なし", "直進", "右折", "左折", "直進・右折", "直進・左折", "右左折" }
            : new[] { "Auto", "None", "Straight", "Right", "Left", "Straight + right", "Straight + left", "Right + left" };

        /// <summary>
        /// 区間だけの車線の項目: 終点の車線数（幅が変わる区間か指定があるとき）と、車線ごとの矢印。
        /// 始点と終点で車線数が違うと、間で車線の線が直線で移る（増える車線は中央側から生まれ、減る車線は中央側で消える）。
        /// </summary>
        void DrawLaneExtras(string pre, bool oneWay, KaidoNetwork net, int seg)
        {
            var m = net.SegmentMarkings(seg);
            int ow = KaidoMarkings.OneWayDir(net.SegmentOneWay(seg));
            float w0 = net.SegmentWidth(seg), w1 = net.SegmentEndWidth(seg);
            var spEF = serializedObject.FindProperty(pre + "endForwardLanes"); var spEB = serializedObject.FindProperty(pre + "endBackwardLanes");
            KaidoMarkings.Counts(m, ow, out int f0, out int b0);
            bool custom = spEF.intValue >= 0 || spEB.intValue >= 0;
            if (custom || (KaidoFeatures.LaneVariety && Mathf.Abs(w1 - w0) > 1e-3f))
            {
                KaidoMarkings.EndCounts(m, ow, w0, w1, out int f1, out int b1);
                bool on = EditorGUILayout.Toggle(L10n.C("m.endLanes", "Set lanes at the end"), custom);
                if (on != custom)
                {
                    if (on) { spEF.intValue = ow < 0 ? 0 : f1; spEB.intValue = ow > 0 ? 0 : b1; }
                    else { spEF.intValue = -1; spEB.intValue = -1; }
                }
                if (on)
                {
                    EditorGUI.indentLevel++;
                    if (ow >= 0) { int v = EditorGUILayout.IntSlider(L10n.C("m.endFwd", "To end (at the end)"), Mathf.Max(1, spEF.intValue), 1, 6); if (v != spEF.intValue) spEF.intValue = v; }
                    if (ow <= 0) { int v = EditorGUILayout.IntSlider(L10n.C("m.endBwd", "To start (at the end)"), Mathf.Max(1, spEB.intValue), 1, 6); if (v != spEB.intValue) spEB.intValue = v; }
                    EditorGUI.indentLevel--;
                }
                // 始点 → 終点の車線数（値だけ）
                var sbx = new System.Text.StringBuilder();
                if (ow >= 0) sbx.Append(L10n.Japanese ? $"終点へ向かう車線 {f0} → {f1}" : $"To end: {f0} -> {f1}");
                if (ow == 0) sbx.Append(L10n.Japanese ? "、" : ", ");
                if (ow <= 0) sbx.Append(L10n.Japanese ? $"始点へ向かう車線 {b1} → {b0}" : $"To start: {b1} -> {b0}");
                EditorGUILayout.HelpBox(sbx.ToString(), MessageType.None);
            }
            // 車線ごとの矢印（行き先の端の手前に描く）
            if (Fold("seg.arrows", L10n.S("seg.arrows", "Lane arrows")))
            {
                KaidoMarkings.EndCounts(m, ow, w0, w1, out int f1, out int b1);
                EditorGUI.indentLevel++;
                if (ow >= 0) ArrowList(pre + "forwardArrows", f1, L10n.S("m.arrowsFwd", "To end"));
                if (ow <= 0) ArrowList(pre + "backwardArrows", b0, L10n.S("m.arrowsBwd", "To start"));
                EditorGUI.indentLevel--;
            }
        }

        /// <summary>矢印の列（車線の数ぶん）。どれかを変えると車線の数に合わせて揃え、全部「自動」に戻すと空にする。</summary>
        void ArrowList(string path, int n, string title)
        {
            if (n <= 0) return;
            EditorGUILayout.LabelField(title, EditorStyles.miniBoldLabel);
            var sp = serializedObject.FindProperty(path);
            bool match = sp.arraySize == n;
            for (int k = 0; k < n; k++)
            {
                int cur = match ? sp.GetArrayElementAtIndex(k).enumValueIndex : 0;
                int nv = EditorGUILayout.Popup((L10n.Japanese ? "車線 " : "Lane ") + (k + 1), cur, ArrowNames);
                if (nv == cur) continue;
                if (!match) { sp.arraySize = n; for (int q = 0; q < n; q++) sp.GetArrayElementAtIndex(q).enumValueIndex = 0; match = true; }
                sp.GetArrayElementAtIndex(k).enumValueIndex = nv;
            }
            if (match)
            {
                bool allAuto = true;
                for (int k = 0; k < n; k++) if (sp.GetArrayElementAtIndex(k).enumValueIndex != 0) allAuto = false;
                if (allAuto) sp.arraySize = 0;
            }
        }

        /// <summary>
        /// 縁から外側線までの距離（路肩）の欄。実際の値を出し、変えたら幅はそのままで車線の幅を決め直す。この形で描いたら true。
        /// </summary>
        bool DrawEdgeInsetFixedWidth(string pre, bool oneWay)
        {
            const string tail = "markings.";
            if (!pre.EndsWith(tail)) return false;
            if (!LaneDims.Read(serializedObject, pre.Substring(0, pre.Length - tail.Length), out var d)) return false;
            float shownR = d.ownRight ? d.right : -1f;
            float newL = EditorGUILayout.DelayedFloatField(L10n.C("m.edgeLineInset"), d.left);
            float newR = d.oneWay ? EditorGUILayout.DelayedFloatField(L10n.C("m.rightShoulder"), shownR) : shownR;
            if (Mathf.Approximately(newL, d.left) && Mathf.Approximately(newR, shownR)) return true;
            d.SetShoulders(newL, d.oneWay ? newR : -1f);
            d.Write();
            return true;
        }
        void DrawMarkingFields(string pre, bool oneWay = false, KaidoNetwork net = null, int seg = -1, bool quick = false)
        {
            if (quick)
            {
                // 上の枠: 車線数・中央線・外側線だけ。区画線を描かない道では出さない
                if (serializedObject.FindProperty(pre + "unpaved").boolValue) return;
                DrawLaneCount(pre);
                if (!oneWay && serializedObject.FindProperty(pre + "lanes").intValue >= 2) DrawCenterKind(pre);
                P(pre + "edgeLines", "m.edgeLines");
                return;
            }
            // 保存の値は unpaved（未舗装）のまま、欄は「描く」の向きで出す: チェックあり = 区画線を描く
            var unpaved = serializedObject.FindProperty(pre + "unpaved");
            bool paint = EditorGUILayout.Toggle(L10n.C("m.paint", "Paint markings"), !unpaved.boolValue);
            if (paint == unpaved.boolValue) unpaved.boolValue = !paint;
            if (!paint) return;   // 塗るものが無いので他の項目は出さない
            var lanes = DrawLaneCount(pre);
            // 対面通行で 3 車線以上: 向きごとの数（自動は半分、奇数なら終点へ向かう側を 1 つ多く）
            var spFwd = serializedObject.FindProperty(pre + "forwardLanes");
            int total = lanes.intValue;
            int fwdNow = !oneWay && total >= 2 ? (spFwd.intValue > 0 && spFwd.intValue < total ? spFwd.intValue : (total + 1) / 2) : total;
            if (!oneWay && total >= 3 && (KaidoFeatures.LaneVariety || spFwd.intValue > 0))
            {
                var fv = new List<int> { -1 }; var fl = new List<GUIContent> { new GUIContent((L10n.Japanese ? "自動 (" : "Auto (") + (total + 1) / 2 + " + " + total / 2 + ")") };
                for (int f = 1; f < total; f++) { fv.Add(f); fl.Add(new GUIContent(f + " + " + (total - f))); }
                int curF = spFwd.intValue > 0 && spFwd.intValue < total ? spFwd.intValue : -1;
                int nf = EditorGUILayout.IntPopup(L10n.C("m.forwardLanes", "Lanes (to end + to start)"), curF, fl.ToArray(), fv.ToArray());
                if (nf != curF) spFwd.intValue = nf;
            }
            // 車線境界線は、どちらかの向きに 2 車線以上あるときだけ
            bool laneLines = oneWay ? total >= 2 : Mathf.Max(fwdNow, total - fwdNow) >= 2;
            if (net != null && seg >= 0) DrawLaneExtras(pre, oneWay, net, seg);
            if (laneLines) { P(pre + "laneDashLength", "m.laneDashLength"); P(pre + "laneDashGap", "m.laneDashGap"); }
            // 中央線: 実在する組み合わせから 1 つ選ぶ（19）。一方通行・1 車線の狭い道には無いので出さない
            if (!oneWay && lanes.intValue >= 2)
            {
                var k = DrawCenterKind(pre);
                if (k != KaidoNetwork.LineStyle.None)
                {
                    P(pre + "centerLineWidth", "m.centerLineWidth");
                    bool dashed = k == KaidoNetwork.LineStyle.Dashed || k == KaidoNetwork.LineStyle.SolidDashed || k == KaidoNetwork.LineStyle.DashedSolid;
                    if (dashed) { P(pre + "dashLength", "m.dashLength"); P(pre + "dashGap", "m.dashGap"); }
                }
            }
            P(pre + "edgeLines", "m.edgeLines");
            if (serializedObject.FindProperty(pre + "edgeLines").boolValue)
            {
                P(pre + "edgeLineWidth", "m.edgeLineWidth");
                if (!DrawEdgeInsetFixedWidth(pre, oneWay))
                {
                    P(pre + "edgeLineInset", "m.edgeLineInset");
                    if (oneWay) P(pre + "rightShoulder", "m.rightShoulder");   // 右の路肩は一方通行のときだけ効く
                }
            }
        }

        /// <summary>交差点まわりの区画線の寸法（IntersectionSettings）。</summary>
        void DrawIntersectionDims(string pre)
        {
            Sub("d.stopLine", "Stop line");
            P(pre + "stopLineWidth", "m.stopLineWidth"); P(pre + "stopLineGap", "m.stopLineGap");
            Sub("d.stopText", "'Stop' text");
            P(pre + "stopTextLength", "m.stopTextLength"); P(pre + "stopTextWidth", "m.stopTextWidth"); P(pre + "stopTextGap", "m.stopTextGap");
            Sub("d.crosswalk", "Crosswalk");
            P(pre + "crosswalkLength", "m.crosswalkLength"); P(pre + "crosswalkStripeWidth", "m.crosswalkStripeWidth");
            P(pre + "crosswalkStripeGap", "m.crosswalkStripeGap"); P(pre + "crosswalkInset", "m.crosswalkInset");
            Sub("d.warningText", "'Pedestrians' text");
            P(pre + "warningTextLength", "m.warningTextLength"); P(pre + "warningTextWidth", "m.warningTextWidth"); P(pre + "warningTextGap", "m.warningTextGap");
            Sub("d.diamond", "Diamond");
            P(pre + "diamondDistance1", "m.diamondDistance1"); P(pre + "diamondDistance2", "m.diamondDistance2");
            P(pre + "diamondLength", "m.diamondLength"); P(pre + "diamondWidth", "m.diamondWidth"); P(pre + "diamondLineWidth", "m.diamondLineWidth");
            Sub("d.mouthDashes", "Mouth dashes");
            P(pre + "sideRoadDashLength", "m.sideRoadDashLength"); P(pre + "sideRoadDashGap", "m.sideRoadDashGap");
            Sub("d.speed", "Speed limit");
            P(pre + "speedSignOffset", "m.speedSignOffset"); P(pre + "speedTextLength", "m.speedTextLength");
            P(pre + "speedTextWidth", "m.speedTextWidth"); P(pre + "speedTextInterval", "m.speedTextInterval");
            Sub("d.warning", "Warning signs");
            P(pre + "warningSignDistance", "m.warningSignDistance");
        }

        void DrawSegments(KaidoNetwork net)
        {
            if (net.splineContainer == null) return;
            EditorGUI.indentLevel++;
            var splines = net.splineContainer.Splines;
            int hover = -1;
            for (int i = 0; i < splines.Count; i++)
            {
                var row = EditorGUILayout.BeginHorizontal();
                KaidoNodes.SyncSegments(net);
                var seg = net.segments[i];
                bool open = segOpen.Contains(i);
                bool want = EditorGUILayout.Foldout(open, $"Spline {i}", true);
                if (want != open) { if (want) segOpen.Add(i); else segOpen.Remove(i); }
                string nm = EditorGUILayout.TextField(seg.name, GUILayout.MinWidth(60));
                if (nm != seg.name) { Undo.RecordObject(net, "Rename segment"); seg.name = nm; EditorUtility.SetDirty(net); SceneView.RepaintAll(); }
                EditorGUILayout.LabelField($"{splines[i].GetLength():F0} m  {splines[i].Count} {L10n.S("i.points", "pts")}", GUILayout.Width(110));
                if (KaidoFeatures.ShowDetails && GUILayout.Button(new GUIContent("▶", L10n.S("b.drive", "Drive along this segment (driver's view)")), GUILayout.Width(26)))
                {
                    Selection.activeGameObject = net.gameObject;
                    KaidoDrive.Start(net, i);
                }
                if (GUILayout.Button(L10n.S("b.frame", "Frame"), GUILayout.Width(60)))
                {
                    var v = SceneView.lastActiveSceneView;
                    if (v != null && splines[i].Count >= 2)
                    {
                        Vector3 mid = net.transform.TransformPoint((Vector3)splines[i].EvaluatePosition(0.5f));
                        v.LookAt(mid, v.rotation, Mathf.Max(splines[i].GetLength() * 0.6f, 30f));
                    }
                    KaidoSceneLabels.HighlightNet = net; KaidoSceneLabels.HighlightSpline = i;
                }
                if (GUILayout.Button(L10n.S("b.deleteNode", "Delete"), GUILayout.Width(60)))
                {
                    KaidoStroke.RemoveSpline(net, i);
                    EditorGUILayout.EndHorizontal();
                    break;
                }
                EditorGUILayout.EndHorizontal();
                if (row.Contains(Event.current.mousePosition)) hover = i;
                if (segOpen.Contains(i) && DrawSegmentSettings(net, i)) segChanged = true;
            }
            EditorGUI.indentLevel--;
            // 行にマウスを乗せている間、その区間をシーンビューで黄色く強調する
            if (Event.current.type == EventType.Repaint && hover >= 0 &&
                (KaidoSceneLabels.HighlightSpline != hover || KaidoSceneLabels.HighlightNet != net))
            {
                KaidoSceneLabels.HighlightNet = net; KaidoSceneLabels.HighlightSpline = hover;
                SceneView.RepaintAll();
            }
        }
    }

    [CustomPropertyDrawer(typeof(KaidoNetwork.Attachment))]
    public class KaidoAttachmentDrawer : PropertyDrawer
    {
        static readonly (string prop, string ja, string en)[] Fields =
        {
            ("prefab", "プレハブ", "Prefab"),
            ("spacing", "間隔 (m)", "Spacing"),
            ("side", "側", "Side"),
            ("lateralOffset", "横オフセット (m)", "Lateral Offset"),
            ("heightOffset", "高さオフセット (m)", "Height Offset"),
            ("startMargin", "始点の余白 (m)", "Start Margin"),
            ("endMargin", "終点の余白 (m)", "End Margin"),
            ("continuous", "連続モジュール", "Continuous"),
        };

        public override float GetPropertyHeight(SerializedProperty property, GUIContent label)
        {
            if (!property.isExpanded) return EditorGUIUtility.singleLineHeight;
            return (Fields.Length + 1) * (EditorGUIUtility.singleLineHeight + 2);
        }

        public override void OnGUI(Rect rect, SerializedProperty property, GUIContent label)
        {
            float h = EditorGUIUtility.singleLineHeight;
            var r = new Rect(rect.x, rect.y, rect.width, h);
            var prefab = property.FindPropertyRelative("prefab").objectReferenceValue;
            property.isExpanded = EditorGUI.Foldout(r, property.isExpanded, prefab != null ? prefab.name : label.text, true);
            if (!property.isExpanded) return;
            EditorGUI.indentLevel++;
            foreach (var (prop, ja, en) in Fields)
            {
                r.y += h + 2;
                EditorGUI.PropertyField(r, property.FindPropertyRelative(prop), new GUIContent(L10n.Japanese ? ja : en));
            }
            EditorGUI.indentLevel--;
        }
    }
}
