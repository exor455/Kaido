using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using RT = KaidoTool.KaidoNetwork.RoadsideType;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 道路タイプ（EasyRoads3D の Road Types 相当）。幅・区画線・マテリアル・速度・一方通行をまとめて適用する。
    /// 区間に適用したときだけ、そのタイプの沿道の線（区間の全長）と平行な区間も作る。寸法は道路構造令に合わせる。
    /// </summary>
    public static class KaidoRoadTypes
    {
        public enum RoadType { Local, LocalSidewalk, Local4, OneWay, Highway, Dirt }

        public static readonly string[] LabelsJa = { "一般道（2 車線）", "一般道＋歩道", "4 車線（中央線は実線）", "一方通行（1 車線）", "高速道路（上下線を平行に作る）", "土の道" };
        public static readonly string[] LabelsEn = { "Local (2 lanes)", "Local + sidewalks", "4 lanes", "One-way (1 lane)", "Highway (creates both carriageways)", "Dirt road" };
        public static string[] Labels => L10n.Japanese ? LabelsJa : LabelsEn;

        // 高速道路（第1種）: 車線 3.5 ×2、左路肩 2.5、右路肩 0.75、中央帯 3.0
        const float HwLane = 3.5f, HwLeft = 2.5f, HwRight = 0.75f, HwMedian = 3f;
        static float HwWidth => HwLeft + HwLane * 2f + HwRight;

        struct Spec
        {
            public float width; public string material; public KaidoNetwork.MarkingSettings m; public int speed; public KaidoNetwork.OneWay oneWay;
            public List<(RT type, bool left, float offset, float size)> sides;
        }

        static Spec Make(RoadType t)
        {
            var m = new KaidoNetwork.MarkingSettings();
            var sides = new List<(RT, bool, float, float)>();
            switch (t)
            {
                case RoadType.Local:
                    // 第3種3級: 車線 3.0 ×2、路肩 0.5
                    m.lanes = 2; m.edgeLineInset = 0.5f; m.centerLine = KaidoNetwork.LineStyle.Dashed;
                    return new Spec { width = 7f, material = "Asphalt", m = m, sides = sides };
                case RoadType.LocalSidewalk:
                    m.lanes = 2; m.edgeLineInset = 0.5f; m.centerLine = KaidoNetwork.LineStyle.Dashed;
                    sides.Add((RT.Sidewalk, true, 0f, 2.5f)); sides.Add((RT.Sidewalk, false, 0f, 2.5f));
                    sides.Add((RT.Curb, true, 0f, 0f)); sides.Add((RT.Curb, false, 0f, 0f));   // 縁石付きの歩道 = 歩道＋縁石
                    return new Spec { width = 7f, material = "Asphalt", m = m, sides = sides };
                case RoadType.Local4:
                    // 第4種1級: 車線 3.25 ×4、路肩 0.5、中央線は実線
                    m.lanes = 4; m.edgeLineInset = 0.5f; m.centerLine = KaidoNetwork.LineStyle.Solid; m.laneDashLength = 6f; m.laneDashGap = 9f;
                    return new Spec { width = 14f, material = "Asphalt", m = m, speed = 50, sides = sides };
                case RoadType.OneWay:
                    m.lanes = 1; m.edgeLineInset = 0.5f; m.centerLine = KaidoNetwork.LineStyle.None;
                    return new Spec { width = 4f, material = "Asphalt", m = m, oneWay = KaidoNetwork.OneWay.Forward, sides = sides };
                case RoadType.Highway:
                    // 片側の車道（一方通行 2 車線）。外側線 0.20、車線境界線 8m/12m。外側（進行方向の左）にガードレールと視線誘導標
                    m.lanes = 2; m.edgeLineInset = HwLeft; m.rightShoulder = HwRight; m.edgeLineWidth = 0.2f; m.centerLine = KaidoNetwork.LineStyle.None;
                    m.laneDashLength = 8f; m.laneDashGap = 12f;
                    sides.Add((RT.Guardrail, true, -0.3f, 0f)); sides.Add((RT.Delineator, true, -0.15f, 50f));
                    sides.Add((RT.Sidewalk, false, 0f, -1f));   // 進行方向の右（中央側）に幅が自動の歩道 = 中央分離帯（向かいと真ん中で突き合わせる、中は土）
                    sides.Add((RT.Curb, false, 0f, 0f));        // 分離帯の縁石
                    return new Spec { width = HwWidth, material = "Asphalt", m = m, speed = 100, oneWay = KaidoNetwork.OneWay.Forward, sides = sides };
                default: // Dirt
                    m.unpaved = true; m.lanes = 2; m.centerLine = KaidoNetwork.LineStyle.None; m.edgeLines = false;
                    return new Spec { width = 4f, material = "Dirt", m = m, sides = sides };
            }
        }

        /// <summary>
        /// 道幅が自動の道に適用するときの区画線: タイプの幅と車線数・路肩から車線の幅を逆算して入れる
        /// （そこから計算した道幅がタイプの幅と一致する = 見た目は手で決めた幅のときと同じ）。
        /// </summary>
        static KaidoNetwork.MarkingSettings Fitted(Spec sp)
        {
            var m = KaidoNodes.CloneMarkings(sp.m);
            int ow = KaidoMarkings.OneWayDir(sp.oneWay);
            KaidoMarkings.Counts(m, ow, out int f, out int b);
            float l = m.edgeLineInset, r = ow != 0 && m.rightShoulder >= 0f ? m.rightShoulder : m.edgeLineInset;
            m.laneWidth = Mathf.Max(0.1f, (sp.width - l - r) / Mathf.Max(1, f + b));
            return m;
        }

        static KaidoNetwork.Style style;
        static Material FindPreset(string name) => KaidoPresets.FindPreset(name, style);

        /// <summary>
        /// 今の値がどの道路タイプと一致するか（無ければ -1）。segment が負ならブラシ（幅・マテリアル・区画線）、
        /// そうでなければその区間（加えて一方通行・速度）を比べる。
        /// </summary>
        public static int Match(KaidoNetwork net, int segment)
        {
            style = net.style;
            var seg = segment >= 0 ? net.Segment(segment) : null;
            if (segment >= 0 && seg == null) return -1;
            float width = seg != null ? net.SegmentWidth(segment) : net.width;
            var mat = seg != null ? net.SegmentMaterial(segment) : net.material;
            bool auto = seg != null ? seg.autoWidth : net.brushAutoWidth;
            string mk = JsonUtility.ToJson(seg != null ? net.SegmentMarkings(segment) : net.markings);
            foreach (RoadType t in System.Enum.GetValues(typeof(RoadType)))
            {
                var sp = Make(t);
                if (Mathf.Abs(width - sp.width) > 0.001f) continue;
                var preset = FindPreset(sp.material);
                if (preset != null && mat != preset) continue;
                if (mk != JsonUtility.ToJson(auto ? Fitted(sp) : sp.m)) continue;
                if (seg != null)
                {
                    if (seg.speed != sp.speed) continue;
                    bool owOk = seg.oneWay == sp.oneWay || (t == RoadType.Highway && seg.oneWay == KaidoNetwork.OneWay.Backward);
                    if (!owOk) continue;
                }
                return (int)t;
            }
            return -1;
        }

        /// <summary>segment が負ならブラシ（これから引く道路の幅・区画線・マテリアル）に、そうでなければその区間に適用する。</summary>
        public static void Apply(KaidoNetwork net, int segment, RoadType type)
        {
            var sp = Make(type);
            style = net.style;
            Undo.RecordObject(net, "Apply road type");
            if (net.splineContainer != null) Undo.RecordObject(net.splineContainer, "Apply road type");
            var mat = FindPreset(sp.material);
            if (segment < 0)
            {
                net.width = sp.width;
                net.markings = net.brushAutoWidth ? Fitted(sp) : sp.m;   // 引いてある区間は変えない（区間は自分の値を持つ）
                net.brushOneWay = sp.oneWay;
                KaidoMarkings.SyncBrushWidth(net);
                if (mat != null) net.material = mat;
                // 沿道と一方通行もブラシに入れる（これから引く道路に付く）
                net.brushOneWay = sp.oneWay;
                net.brushSides = new List<KaidoNetwork.SideLine>();
                foreach (var (t, left, offset, size) in sp.sides) net.brushSides.Add(MakeSide(t, -1, left, offset, size));
                EditorUtility.SetDirty(net);
                return;
            }
            KaidoNodes.SyncSegments(net);
            ApplySegment(net, segment, sp, mat, sp.oneWay);
            if (type == RoadType.Highway)
            {
                // 反対側の車道: この区間の進行方向の右（中央帯の向こう）に、逆向きの一方通行で平行に作る
                float offset = HwWidth + HwMedian;
                int other = KaidoParallel.Create(net, segment, offset, KaidoNetwork.OneWay.Backward);
                ApplySegment(net, other, sp, mat, KaidoNetwork.OneWay.Backward);
                net.segments[other].parallelOf = segment; net.segments[other].parallelOffset = offset;
            }
            EditorUtility.SetDirty(net);
        }

        static void ApplySegment(KaidoNetwork net, int i, Spec sp, Material mat, KaidoNetwork.OneWay ow)
        {
            var seg = net.segments[i];
            seg.width = sp.width; seg.endWidth = -1f;   // タイプは幅が一定の道
            seg.customMarkings = true; seg.markings = JsonUtility.FromJson<KaidoNetwork.MarkingSettings>(JsonUtility.ToJson(seg.autoWidth ? Fitted(sp) : sp.m));
            seg.speed = sp.speed;
            seg.oneWay = ow;
            KaidoMarkings.SyncAutoWidth(seg);   // 道幅が自動なら車線から（= タイプの幅）
            if (mat != null) seg.material = mat;
            // このタイプの沿道の線を区間の全長に作る（既にある線は残す）。left は進行方向の左なので、逆向きの区間では反転する
            foreach (var (type, left, offset, size) in sp.sides)
            {
                bool l = ow == KaidoNetwork.OneWay.Backward ? !left : left;
                KaidoSideLines.Paint(net, MakeSide(type, i, l, offset, size));   // 同じ物が既にあれば 1 本にまとまる
            }
        }

        static KaidoNetwork.SideLine MakeSide(RT type, int spline, bool left, float offset, float size)
        {
            var line = KaidoNetwork.SideLine.Create(type, spline, left);
            line.offset = offset; line.size = size;
            if (type == RT.Sidewalk) line.material = size < 0f ? KaidoPresets.FindPreset("Dirt", style) : KaidoPresets.FindSidewalkMaterial("Interlocking", style);
            if (type == RT.Guardrail) line.variant = 1;   // 実際のガードレールにはほぼ反射材がある
            return line;
        }

        /// <summary>ブラシの沿道を、引いた区間 s の全長に付ける（一方通行が逆向きなら左右を入れ替え）。</summary>
        public static void PaintBrushSides(KaidoNetwork net, int s)
        {
            if (net.brushSides == null) return;
            bool flip = net.SegmentOneWay(s) == KaidoNetwork.OneWay.Backward;
            foreach (var t in net.brushSides)
            {
                if (t == null) continue;
                var line = JsonUtility.FromJson<KaidoNetwork.SideLine>(JsonUtility.ToJson(t));
                line.material = t.material; line.prefab = t.prefab;
                line.spline = s; line.from = 0f; line.to = 1f;
                if (flip) line.left = !line.left;
                KaidoSideLines.Paint(net, line);
            }
        }
    }
}
