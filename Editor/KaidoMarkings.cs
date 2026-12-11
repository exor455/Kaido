using System.Collections.Generic;
using UnityEngine;
using Builder = KaidoTool.Editor.KaidoMeshBuilder.Builder;
using Sample = KaidoTool.Editor.KaidoMeshBuilder.Sample;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 区画線メッシュ。サブメッシュ 0 = 白、1 = 黄。路面から heightOffset だけ浮かせる。
    /// 線は道路メッシュと同じ分割点でしか折らず、横断歩道の縞・停止線・◇は各 1〜4 枚の四角形（ローポリ）。
    /// 日本の左側通行に合わせ、終点側の停止線は進行方向左の車線、始点側は右の車線に引く。
    /// </summary>
    public static class KaidoMarkings
    {
        /// <summary>区間の端 1 つぶんの「何を描くか」。交差点の枝（または継ぎ目ノード）の設定から Generator が組み立てる。</summary>
        public struct EndMarks
        {
            public bool stopLine, stopText, crosswalk, diamond, warningText;
            public bool midNode;   // 継ぎ目の横断歩道: 端を中心に横断歩道を置く（線は半分だけ切る）
            public bool draw;      // midNode のとき、この側が横断歩道の縞を描く
            public float cwHalf;   // midNode のとき、縞を並べる半幅（両側の狭い方。両側が自分の半分ずつ描くので縞をそろえる）
            public bool centerAnchor; // 中央線を交差点内も続ける側: 破線の位相を交差点の中心（nodeDist）に合わせる
            public float nodeDist;    // この端の交差点の中心のストリップ距離（始点 0 / 終点 スプライン長）
            public bool turnR, turnL; // 交差点の手前だけの右折・左折車線（18）
            public float turnLength, turnTaper, turnWidth;
            public bool junction;     // 枝 3 本以上の交差点の端（自動の車線の矢印はここだけ）
            public bool exitL, exitS, exitR;   // この端の交差点で、入ってくる車が左・まっすぐ・右へ出られる枝があるか（自動の車線の矢印が使う）
        }

        /// <summary>今描いている区間の一方通行の向き（0: 対面通行、+1: 始点→終点、-1: 終点→始点）。</summary>
        static int oneWayDir;

        public static int OneWayDir(KaidoNetwork.OneWay ow) => ow == KaidoNetwork.OneWay.Forward ? 1 : ow == KaidoNetwork.OneWay.Backward ? -1 : 0;

        // ---- 車線の並び（向きごとの車線数・奇数・途中で変わる区間） ----

        /// <summary>
        /// 区間の片端の車線の並び。横位置は帯の横位置（右が正）。終点へ向かう車（fwd 本）は負の側、始点へ向かう車（bwd 本）は正の側。
        /// 車線の幅は外側線の内側を全車線で等分。center は向きの境（中央線）。一方通行なら境は右の縁（増える・減る車線はそこから）。
        /// </summary>
        public struct Layout
        {
            public float lo, hi, center;
            public int fwd, bwd;
            public bool noCenter;   // 中央線を描かない（一方通行・1 車線の狭い道）
            public float lw;        // 車線の幅
            public float zw;        // 中央の導流帯の幅（0 = 無し。center はその真ん中）
            public float LaneW => lw > 0f ? lw : fwd + bwd > 0 ? (hi - lo) / (fwd + bwd) : 0f;
            /// <summary>向き toward の車の車線のいちばん中央側の縁（導流帯があればその縁、無ければ中央線）。</summary>
            public float ZEdge(int toward) => toward > 0 ? center - zw * 0.5f : center + zw * 0.5f;
            /// <summary>向き toward の車の j 本目の車線の境（外側から。0 = 外側線、本数以上 = 中央側の縁）。</summary>
            public float Bound(int toward, int j)
            {
                int n = toward > 0 ? fwd : bwd;
                if (j >= n) return ZEdge(toward);
                return toward > 0 ? lo + j * LaneW : hi - j * LaneW;
            }
            public int Count(int toward) => toward > 0 ? fwd : bwd;
        }

        /// <summary>始点での向きごとの車線数。対面通行の 1 車線（狭い道）は 1+1 で中央線なし。</summary>
        public static void Counts(KaidoNetwork.MarkingSettings m, int oneWay, out int f, out int b)
        {
            if (oneWay > 0) { f = Mathf.Max(1, m.lanes); b = 0; return; }
            if (oneWay < 0) { f = 0; b = Mathf.Max(1, m.lanes); return; }
            if (m.lanes <= 1) { f = b = 1; return; }
            f = m.forwardLanes > 0 && m.forwardLanes < m.lanes ? m.forwardLanes : (m.lanes + 1) / 2;
            b = m.lanes - f;
        }

        /// <summary>
        /// 終点での向きごとの車線数。指定が無ければ自動: 終点が始点より広ければ、その幅（3m で 1 車線）だけ終点へ向かう側に右折車線を足し、
        /// 狭ければ終点へ向かう側（一方通行はその向き）を減らす（1 本は残す）。
        /// </summary>
        public static void EndCounts(KaidoNetwork.MarkingSettings m, int oneWay, float w0, float w1, out int f, out int b)
        {
            Counts(m, oneWay, out f, out b);
            if (oneWay == 0 && m.lanes <= 1) return;
            if (m.endForwardLanes >= 0 || m.endBackwardLanes >= 0)
            {
                if (oneWay >= 0 && m.endForwardLanes >= 0) f = oneWay > 0 ? Mathf.Max(1, m.endForwardLanes) : Mathf.Max(1, m.endForwardLanes);
                if (oneWay <= 0 && m.endBackwardLanes >= 0) b = Mathf.Max(1, m.endBackwardLanes);
                if (oneWay > 0) b = 0; if (oneWay < 0) f = 0;
                return;
            }
            if (m.extraToShoulder) return;   // 新しい道: 道幅が変わっても車線数は同じ（余りは路肩）
            int diff = Mathf.RoundToInt((w1 - w0) / 3f);
            if (diff == 0) return;
            if (oneWay < 0) b = Mathf.Max(1, b + diff);
            else f = Mathf.Max(1, f + diff);
        }

        public static Layout LayoutOf(KaidoNetwork.MarkingSettings m, float half, int oneWay, int f, int b)
        {
            var L = new Layout { fwd = f, bwd = b };
            Span(m, half, oneWay, out L.lo, out L.hi);
            if (oneWay > 0) { L.center = L.hi; L.noCenter = true; }
            else if (oneWay < 0) { L.center = L.lo; L.noCenter = true; }
            else
            {
                // 車線の幅が決めてあって道幅が余れば、余りは中央の導流帯（0.5m 未満の余りは車線に配る）
                float span = L.hi - L.lo; int n = Mathf.Max(1, f + b);
                if (m.laneWidth > 0.5f && m.lanes > 1 && !m.widenLanes && span - n * m.laneWidth >= 0.5f) { L.lw = m.laneWidth; L.zw = span - n * m.laneWidth; }
                else { L.lw = span / n; L.zw = 0f; }
                L.center = L.lo + f * L.lw + L.zw * 0.5f;
                L.noCenter = m.lanes <= 1 || m.centerLine == KaidoNetwork.LineStyle.None;
            }
            if (oneWay != 0) L.lw = (L.hi - L.lo) / Mathf.Max(1, oneWay > 0 ? f : b);
            return L;
        }

        /// <summary>
        /// 向き toward の j 本目の境（外側から。j-1 本目と j 本目の車線の間）の両側のどちらかが右折だけ・左折だけの車線なら true
        /// （専用車線との境は白の実線）。
        /// </summary>
        static bool TurnOnlyBoundary(KaidoNetwork.MarkingSettings m, int toward, int j)
        {
            var list = toward > 0 ? m.forwardArrows : m.backwardArrows;
            if (list == null) return false;
            bool Only(int k) => k >= 0 && k < list.Count && (list[k] == KaidoNetwork.LaneArrow.Right || list[k] == KaidoNetwork.LaneArrow.Left);
            return Only(j - 1) || Only(j);
        }

        /// <summary>
        /// 区間の端（end = 終点側）の車線境界線の横位置と、白の実線か（専用車線との境・この区間で増える車線の境）。
        /// 枝 2 本のつなぎ目で線をつなぐのに使う。
        /// </summary>
        public static List<(float lat, bool solid)> EndLaneLines(KaidoNetwork net, int spline, bool end)
        {
            var m = net.SegmentMarkings(spline);
            int ow = OneWayDir(net.SegmentOneWay(spline));
            float w0 = net.SegmentWidth(spline), w1 = net.SegmentEndWidth(spline);
            Counts(m, ow, out int f0, out int b0);
            EndCounts(m, ow, w0, w1, out int f1, out int b1);
            var L = LayoutAtEnd(net, spline, end);
            var res = new List<(float, bool)>();
            foreach (int t in new[] { +1, -1 })
                for (int j = 1; j < L.Count(t); j++)
                {
                    bool atS = j < (t > 0 ? f0 : b0), atE = j < (t > 0 ? f1 : b1);
                    bool added = !(atS && atE) && (t > 0 ? atE : atS);
                    bool dest = t > 0 ? end : !end;   // この端が、その向きの車の行き先（交差点の手前の進路変更禁止の側）
                    res.Add((L.Bound(t, j), added || (dest && TurnOnlyBoundary(m, t, j))));
                }
            return res;
        }

        /// <summary>
        /// 右折車線が中央線の隣にある区間（どちらかの向きで行き先へ車線が増える、または中央側の車線の矢印が右折だけ）では、
        /// 白の破線の中央線を白の実線にする（航空写真の実例と基準図: 右折車線の中央側は実線）。それ以外はそのまま。
        /// </summary>
        public static KaidoNetwork.MarkingSettings CenterFor(KaidoNetwork net, int spline)
        {
            var m = net.SegmentMarkings(spline);
            BeginLayout(m, OneWayDir(net.SegmentOneWay(spline)), net.SegmentWidth(spline), net.SegmentEndWidth(spline));
            try { return CenterBesideTurnLane(m); } finally { EndLayout(); }
        }

        static KaidoNetwork.MarkingSettings CenterBesideTurnLane(KaidoNetwork.MarkingSettings m)
        {
            if (m.centerLine != KaidoNetwork.LineStyle.Dashed) return m;
            bool RightOnly(List<KaidoNetwork.LaneArrow> l) => l != null && l.Count > 0 && l[l.Count - 1] == KaidoNetwork.LaneArrow.Right;
            bool born = layoutMode && (L1.fwd > L0.fwd || L0.bwd > L1.bwd);
            if (!born && !RightOnly(m.forwardArrows) && !RightOnly(m.backwardArrows)) return m;
            var c = JsonUtility.FromJson<KaidoNetwork.MarkingSettings>(JsonUtility.ToJson(m));
            c.centerLine = KaidoNetwork.LineStyle.Solid;
            return c;
        }

        /// <summary>
        /// 枝 arm（交差点の端）へ入ってくる車の右折車線の中心の横位置（帯の横位置）。右折車線が無ければ false。
        /// 右折車線 = 交差点の枝の右折車線、またはその端で車線が増えている（生まれた右折車線）、または中央側の車線の矢印が右折だけ。
        /// </summary>
        public static bool RightTurnLaneLat(KaidoNetwork net, KaidoNetwork.Arm arm, int armCount, out float lat)
        {
            lat = 0f;
            int t = arm.end ? +1 : -1;   // 交差点へ向かう向き
            if (arm.rightTurnLane && KaidoTurnLanes.FullExtra(net, arm, armCount) > 0f)
            {
                // 交差点の枝の右折車線: 中央線（対向側へ e だけずれる）と元の車線の間。KaidoTurnLanes.Marks の右折の矢印と同じ位置
                int side = arm.end ? -1 : +1;
                float L = arm.leftTurnLane ? arm.turnLaneWidth : 0f;
                lat = -side * (L * 0.5f);
                return true;
            }
            var m = net.SegmentMarkings(arm.spline);
            int ow = OneWayDir(net.SegmentOneWay(arm.spline));
            if (ow != 0 && ow != t) return false;
            Counts(m, ow, out int f0, out int b0);
            EndCounts(m, ow, net.SegmentWidth(arm.spline), net.SegmentEndWidth(arm.spline), out int f1, out int b1);
            int nDest = t > 0 ? f1 : b0, nFrom = t > 0 ? f0 : b1;
            var list = t > 0 ? m.forwardArrows : m.backwardArrows;
            bool explicitRight = list != null && list.Count == nDest && nDest > 0 && list[nDest - 1] == KaidoNetwork.LaneArrow.Right;
            if (nDest <= nFrom && !explicitRight) return false;
            var Lay = LayoutAtEnd(net, arm.spline, arm.end);
            int n = Lay.Count(t);
            if (n == 0) return false;
            lat = (Lay.Bound(t, n - 1) + Lay.Bound(t, n)) * 0.5f;
            return true;
        }

        /// <summary>枝 arm から交差点を出ていく車の、いちばん中央側の車線の中心の横位置。出ていけなければ false。</summary>
        public static bool OutgoingInnerLaneLat(KaidoNetwork net, KaidoNetwork.Arm arm, out float lat, out int count)
        {
            lat = 0f; count = 0;
            int t = arm.end ? -1 : +1;   // 交差点から離れる向き
            int ow = OneWayDir(net.SegmentOneWay(arm.spline));
            if (ow != 0 && ow != t) return false;
            var Lay = LayoutAtEnd(net, arm.spline, arm.end);
            int n = Lay.Count(t);
            if (n == 0) return false;
            count = n;
            lat = (Lay.Bound(t, n - 1) + Lay.Bound(t, n)) * 0.5f;
            return true;
        }

        /// <summary>
        /// 中央の導流帯の帯（つなぎ目の曲線の上など）: 帯の中心線 s の両側に、幅 w0 → w1（距離で直線）の外形の実線と斜線。
        /// </summary>
        public static void ZebraBand(Builder b, List<Sample> s, float w0, float w1, float lift)
        {
            if (s == null || s.Count < 2) return;
            float len = s[s.Count - 1].distance;
            if (len < 0.5f) return;
            float H(float d) => Mathf.Lerp(w0, w1, Mathf.Clamp01(d / len)) * 0.5f;
            noTaper = true;
            try
            {
                latBase = d => H(d); AddLine(b, s, 0f, len, 0f, 0.15f, lift, 0, true, 0f, 0f);
                latBase = d => -H(d); AddLine(b, s, 0f, len, 0f, 0.15f, lift, 0, true, 0f, 0f);
                latBase = null;
                Zebra(b, s, 0f, len, d => H(d), d => -H(d), lift);
            }
            finally { latBase = null; noTaper = false; }
        }

        /// <summary>並びの車線境界線の横位置（外側線と中央線を除く）。</summary>
        public static List<float> LaneLines(Layout L)
        {
            var res = new List<float>();
            foreach (int t in new[] { +1, -1 }) for (int j = 1; j < L.Count(t); j++) res.Add(L.Bound(t, j));
            return res;
        }

        /// <summary>区間の端（end = 終点側）の車線の並び（交差点の中の線をつなぐのに使う）。</summary>
        public static Layout LayoutAtEnd(KaidoNetwork net, int spline, bool end)
        {
            var m = net.SegmentMarkings(spline);
            int ow = OneWayDir(net.SegmentOneWay(spline));
            float w0 = net.SegmentWidth(spline), w1 = net.SegmentEndWidth(spline);
            int f, b;
            if (end) EndCounts(m, ow, w0, w1, out f, out b); else Counts(m, ow, out f, out b);
            return LayoutOf(m, (end ? w1 : w0) * 0.5f, ow, f, b);
        }

        /// <summary>
        /// 区間 spline の距離 d での中央線の横位置（中央線を描くのと同じ写し方。右折車線のずれ・車線の増減・3:2 の並びに付いていく）。
        /// 中央に置く物（ポールなど）は必ずこれを使う。中央線の無い所（一方通行・1 車線）は NaN。
        /// </summary>
        public static float CenterLat(KaidoNetwork net, int spline, List<Sample> strip, float d)
        {
            var m = net.SegmentMarkings(spline);
            int ow = OneWayDir(net.SegmentOneWay(spline));
            if (ow != 0 || strip == null || strip.Count < 2) return float.NaN;
            BeginLayout(m, ow, net.SegmentWidth(spline), net.SegmentEndWidth(spline));
            try
            {
                bool none = layoutMode ? (Frac(strip, d) < 0.5f ? L0.noCenter : L1.noCenter) : m.lanes < 2;
                if (none) return float.NaN;
                if (layoutMode) { latBase = x => CenterAt(strip, x); noTaper = true; }   // LayoutLines と同じ
                return Map(strip, d, 0f);
            }
            finally { latBase = null; noTaper = false; EndLayout(); }
        }

        /// <summary>
        /// 区間ごとの「変わり目」（道に沿った距離）: 停止線・横断歩道の縁、車線の増減・右折車線の始まりと終わり、導流帯の端、バスベイの端など。
        /// 生成のたびに作り直す（Generator が ClearChangePoints してから区間ごとに積む）。路面の塗りの端を吸い付けるのに使う。
        /// 道路網ごとに持つ（積む・消すのは今作っている道路網 ChangeNet の分。別の道路網を作り直しても消えない）。
        /// </summary>
        static readonly Dictionary<(int net, int spline), List<float>> changePoints = new Dictionary<(int, int), List<float>>();
        public static KaidoNetwork ChangeNet;
        static int NetKey(KaidoNetwork net) => net != null ? net.GetInstanceID() : 0;
        public static void ClearChangePoints() => changePoints.Clear();
        public static void ClearChangePoints(int spline) => changePoints.Remove((NetKey(ChangeNet), spline));
        public static void AddChangePoint(int spline, float d) { var k = (NetKey(ChangeNet), spline); if (!changePoints.TryGetValue(k, out var l)) changePoints[k] = l = new List<float>(); l.Add(d); }
        public static List<float> ChangePoints(KaidoNetwork net, int spline) => changePoints.TryGetValue((NetKey(net), spline), out var l) ? l : new List<float>();

        /// <summary>今描いている区間の路面の塗り（Generator が AddStrip の前に入れ、終わったら null に戻す）。null なら塗り無し。</summary>
        public static List<KaidoNetwork.RoadPaint> Paints;
        /// <summary>Paints の区間のスプラインの長さ（割合 × 長さ = ストリップの距離）。</summary>
        public static float PaintLength;
        /// <summary>Paints の区間の番号（変わり目を積む先）。</summary>
        public static int PaintSpline = -1;

        /// <summary>距離 d が (from, to) の内側にあれば、その区間の変わり目として積む。</summary>
        static void Change(float d, float from, float to) { if (d > from && d < to) AddChangePoint(PaintSpline, d); }

        /// <summary>
        /// [from, to] を路面の塗りの範囲で切る（target が同じ・left が null でなければ left も同じ塗り）。後に足した塗りが上に来る。
        /// 塗りの無い所は p = null。塗りが 1 つも無ければ [from, to] をそのまま 1 つ返す。0.05m 未満の切れ端は捨てる。
        /// </summary>
        static List<(float a, float b, KaidoNetwork.RoadPaint p)> Pieces(float from, float to, KaidoNetwork.PaintTarget target, bool? left)
        {
            float lo = Mathf.Min(from, to), hi = Mathf.Max(from, to);
            var res = new List<(float a, float b, KaidoNetwork.RoadPaint p)>();
            var mine = new List<(float a, float b, KaidoNetwork.RoadPaint p)>();
            if (Paints != null)
                foreach (var p in Paints)
                {
                    if (p == null || p.target != target || (left.HasValue && p.left != left.Value)) continue;
                    float a = Mathf.Min(p.from, p.to) * PaintLength, c = Mathf.Max(p.from, p.to) * PaintLength;
                    if (c > lo && a < hi) mine.Add((a, c, p));
                }
            if (mine.Count == 0) { res.Add((lo, hi, null)); return res; }
            var cuts = new List<float> { lo, hi };
            foreach (var m in mine) { if (m.a > lo && m.a < hi) cuts.Add(m.a); if (m.b > lo && m.b < hi) cuts.Add(m.b); }
            cuts.Sort();
            for (int k = 0; k + 1 < cuts.Count; k++)
            {
                float a = cuts[k], c = cuts[k + 1];
                if (c - a < 1e-4f) continue;
                float mid = (a + c) * 0.5f;
                KaidoNetwork.RoadPaint hit = null;
                foreach (var m in mine) if (mid >= m.a && mid <= m.b) hit = m.p;   // 後に足した塗りが上
                int last = res.Count - 1;
                if (last >= 0 && res[last].p == hit) res[last] = (res[last].a, c, hit);
                else res.Add((a, c, hit));
            }
            res.RemoveAll(q => q.b - q.a < 0.05f);   // 切れ端は捨てる
            return res;
        }

        /// <summary>中央線。路面の塗りで種類と色が変わる所はその範囲だけ別の種類で描く（anchor の位相は同じ）。</summary>
        static void AddCenterLinePainted(Builder b, List<Sample> strip, float from, float to, KaidoNetwork.MarkingSettings m, float anchor)
        {
            foreach (var pc in Pieces(from, to, KaidoNetwork.PaintTarget.CenterLine, null))
            {
                if (pc.p == null) { AddCenterLine(b, strip, pc.a, pc.b, m, anchor); continue; }
                var k = CenterKinds[Mathf.Clamp(pc.p.kind, 0, CenterKinds.Length - 1)];
                var pm = KaidoNodes.CloneMarkings(m);
                pm.centerLine = k.style; pm.centerLineColor = k.color;
                AddCenterLine(b, strip, pc.a, pc.b, pm, anchor);
            }
        }

        /// <summary>車線の境。塗りの種類: 0 白の破線 / 1 白の実線 / 2 黄の実線 / 3 なし。t > 0 は始点→終点に向かって左の境（塗りもその側）。</summary>
        static void LaneLinePainted(Builder b, List<Sample> strip, float from, float to, float lat, float lift, int t, KaidoNetwork.MarkingSettings m)
        {
            foreach (var pc in Pieces(from, to, KaidoNetwork.PaintTarget.LaneLine, t > 0))
            {
                int kind = pc.p == null ? 0 : pc.p.kind;
                if (kind == 0) AddLinePattern(b, strip, pc.a, pc.b, lat, 0.15f, lift, 0, false, m.laneDashLength, m.laneDashGap, from + m.laneDashLength * 0.5f);   // 位相は範囲全体の始まりから（塗りの境で破線の並びがずれない）
                else if (kind == 1) AddLine(b, strip, pc.a, pc.b, lat, 0.15f, lift, 0, true, 0f, 0f);
                else if (kind == 2) AddLine(b, strip, pc.a, pc.b, lat, 0.15f, lift, 1, true, 0f, 0f);
            }
        }

        /// <summary>外側線。塗りの種類: 0 実線 / 1 破線 / 2 なし。left は始点→終点に向かって左の縁。</summary>
        static void EdgeLinePainted(Builder b, List<Sample> strip, float from, float to, float lat, float w, float lift, bool left, KaidoNetwork.MarkingSettings m)
        {
            foreach (var pc in Pieces(from, to, KaidoNetwork.PaintTarget.EdgeLine, left))
            {
                int kind = pc.p == null ? 0 : pc.p.kind;
                if (kind == 0) Line(b, strip, pc.a, pc.b, lat, w, lift, 0);
                else if (kind == 1) AddLine(b, strip, pc.a, pc.b, lat, w, lift, 0, false, m.laneDashLength, m.laneDashGap);
            }
        }

        /// <summary>並びが「左右対称で両端同じ」でない区間（奇数・向きで違う車線数・途中で変わる）。このときだけ並びの式で線を引く（それ以外は前と同じ）。</summary>
        static bool layoutMode;

        /// <summary>いま描いている区間の速度（km/h）。右折車線のテーパ長に使う。Generator が AddStrip の前に入れる。</summary>
        public static int LayoutSpeed = 40;

        /// <summary>減速のために必要な最小長（道路構造令の解説と運用 表4-6、地方部の従道路・都市部の道路）。</summary>
        internal static float TaperMin(int kmh) => kmh >= 80 ? 45f : kmh >= 60 ? 30f : kmh >= 50 ? 20f : kmh >= 40 ? 15f : 10f;
        static Layout L0, L1;          // 始点・終点の並び
        static bool noTaper;           // 横位置がその場所の実際の位置（幅の変化で写さない）
        static System.Func<float, float> latBase;   // 線の横位置の基準を距離で変える（中央線・車線の境が移る区間）

        static float Frac(List<Sample> strip, float d) => KaidoMeshBuilder.FracAt(strip, d);

        /// <summary>向き toward の j 本目の境の、距離 d での横位置（始点の並びから終点の並びへ直線で）。</summary>
        static float BoundAt(List<Sample> strip, float d, int toward, int j) => Mathf.Lerp(L0.Bound(toward, j), L1.Bound(toward, j), Frac(strip, d));

        static float CenterAt(List<Sample> strip, float d) => Mathf.Lerp(L0.center, L1.center, Frac(strip, d));

        /// <summary>距離 d で向き toward に走る車の車線の中心（外側から）。幅 1.5m 未満の車線（生まれかけ・消えかけ）は除く。</summary>
        static List<float> LaneCentersAt(List<Sample> strip, float d, int toward)
        {
            var res = new List<float>();
            int n = Mathf.Max(L0.Count(toward), L1.Count(toward));
            for (int k = 0; k < n; k++)
            {
                float a = BoundAt(strip, d, toward, k), c = BoundAt(strip, d, toward, k + 1);
                if (Mathf.Abs(c - a) < 1.5f) continue;
                res.Add((a + c) * 0.5f);
            }
            return res;
        }

        /// <summary>距離 frac の所の距離（ストリップの移り具合から逆算）。</summary>
        static float DistAtFrac(List<Sample> strip, float f)
        {
            for (int k = 0; k + 1 < strip.Count; k++)
            {
                float a = strip[k].frac, c = strip[k + 1].frac;
                if ((f >= a && f <= c) || (f <= a && f >= c))
                    return Mathf.Lerp(strip[k].distance, strip[k + 1].distance, Mathf.Abs(c - a) > 1e-6f ? (f - a) / (c - a) : 0f);
            }
            return f <= strip[0].frac ? strip[0].distance : strip[strip.Count - 1].distance;
        }

        /// <summary>
        /// 並びの式で中央線と車線の境を引く。両端にある境は車線境界線（破線）、増える車線の境は中央側から生まれる白の実線（右折車線など）、
        /// 減る車線の境は中央側へ寄って消える破線。増える・減るは、その車線を走る車の行き先の端にあるか・出発の端にあるかで決める。
        /// </summary>
        static void LayoutLines(Builder b, List<Sample> strip, KaidoNetwork.MarkingSettings m, float from, float to, float lift, float anchor)
        {
            if (to - from < 0.5f) return;
            noTaper = true;
            try
            {
                if (L0.zw >= 0.3f || L1.zw >= 0.3f)
                {
                    // 中央の導流帯: 幅 0.3m 以上の所は外形の実線と斜線、細くなりきった先は中央線
                    float za = from, zc = to;
                    if (L0.zw < 0.3f) za = Mathf.Max(from, DistAtFrac(strip, (0.3f - L0.zw) / Mathf.Max(1e-4f, L1.zw - L0.zw)));
                    if (L1.zw < 0.3f) zc = Mathf.Min(to, DistAtFrac(strip, (L0.zw - 0.3f) / Mathf.Max(1e-4f, L0.zw - L1.zw)));
                    Change(za, from, to); Change(zc, from, to);
                    float EdgeAt(float d, int tt) => Mathf.Lerp(L0.ZEdge(tt), L1.ZEdge(tt), Frac(strip, d));
                    if (zc - za > 0.5f)
                    {
                        latBase = d => EdgeAt(d, +1); AddLine(b, strip, za, zc, 0f, 0.15f, lift, 0, true, 0f, 0f);
                        latBase = d => EdgeAt(d, -1); AddLine(b, strip, za, zc, 0f, 0.15f, lift, 0, true, 0f, 0f);
                        latBase = null;
                        Zebra(b, strip, za, zc, d => EdgeAt(d, +1), d => EdgeAt(d, -1), lift);
                    }
                    latBase = d => CenterAt(strip, d);
                    if (!(L0.noCenter && L1.noCenter))
                    {
                        if (za - from > 0.5f) AddCenterLinePainted(b, strip, from, za, CenterBesideTurnLane(m), anchor);
                        if (to - zc > 0.5f) AddCenterLinePainted(b, strip, zc, to, CenterBesideTurnLane(m), anchor);
                    }
                    latBase = null;
                }
                else if (!L0.noCenter || !L1.noCenter)
                {
                    latBase = d => CenterAt(strip, d);
                    AddCenterLinePainted(b, strip, from, to, CenterBesideTurnLane(m), anchor);
                }
                foreach (int t in new[] { +1, -1 })
                {
                    int n0 = L0.Count(t), n1 = L1.Count(t), n = Mathf.Max(n0, n1);
                    for (int j = 1; j < n; j++)
                    {
                        int jj = j;
                        latBase = d => BoundAt(strip, d, t, jj);
                        bool atS = j < n0, atE = j < n1;
                        if (atS && atE)
                        {
                            if (TurnOnlyBoundary(m, t, j)) TurnOnlyLine(b, strip, from, to, t, lift, m);
                            else LaneLinePainted(b, strip, from, to, 0f, lift, t, m);
                            continue;
                        }
                        // 生まれる・消える車線の三角: 外形は白の実線、中は導流帯（ゼブラ）。中央線から 0.3m 離れた所から（重なる所は引かない）
                        float sepS = L0.Bound(t, j) - L0.center, sepE = L1.Bound(t, j) - L1.center;
                        float full = atS ? sepS : sepE;
                        if (Mathf.Abs(full) < 0.31f) continue;
                        float f = 0.3f / Mathf.Abs(full);
                        float a, c;
                        if (atE) { a = Mathf.Max(from, DistAtFrac(strip, f)); c = to; }          // 終点の側にだけある境
                        else { a = from; c = Mathf.Min(to, DistAtFrac(strip, 1f - f)); }      // 始点の側にだけある境
                        {
                            // すり付けが区間の一部だけのとき（車線が変わる所）: 導流帯はすり付け＋車線が生まれる長さの中だけ。
                            // その先（増える側）・その手前（減る側）は普通の車線の境（区間全体で直線の区間では今までどおり区間いっぱい）
                            float r0 = strip[0].distance, r1 = strip[strip.Count - 1].distance;
                            foreach (var s in strip) { if (s.frac <= 1e-4f) r0 = s.distance; }
                            for (int q = strip.Count - 1; q >= 0; q--) if (strip[q].frac >= 1f - 1e-4f) r1 = strip[q].distance;
                            float born = Mathf.Max(TaperMin(LayoutSpeed), LayoutSpeed * Mathf.Abs((atE ? L1 : L0).LaneW) / 6f);
                            if (atE && r1 + born < c - 0.5f) { LaneLinePainted(b, strip, r1 + born, c, 0f, lift, t, m); c = r1 + born; }
                            if (!atE && r0 - born > a + 0.5f) { LaneLinePainted(b, strip, a, r0 - born, 0f, lift, t, m); a = r0 - born; }
                        }
                        if (c - a < 0.5f) continue;
                        Change(a, from, to); Change(c, from, to);
                        bool added = t > 0 ? atE : atS;
                        // 導流帯は両側を実線で囲む: 中央側（中央線が破線・無し・一方通行の縁）にも白の実線を重ねる
                        bool centerSolid = !L0.noCenter && (m.centerLine != KaidoNetwork.LineStyle.Dashed || m.centerLineColor == KaidoNetwork.LineColor.Yellow);
                        if (!centerSolid)
                        {
                            latBase = d => CenterAt(strip, d);
                            AddLine(b, strip, a, c, 0f, 0.15f, lift, 0, true, 0f, 0f);
                        }
                        if (added && (t > 0 ? L0 : L1).zw >= 0.3f)
                        {
                            // 中央の導流帯が細って右折車線が生まれる: 右折車線と元の車線の境の線だけ（導流帯は上で描いた）
                            latBase = d => BoundAt(strip, d, t, jj);
                            AddLine(b, strip, from, to, 0f, 0.15f, lift, 0, true, 0f, 0f);
                            latBase = null;
                            continue;
                        }
                        if (added)
                        {
                            // 増える車線（右折車線）: 基準図（道路構造令の解説 図3-8）と航空写真の実例（常陸大宮）の形。導流帯はレンズ形で、
                            // シフト（境が中央線から離れて導流帯が太る）のあと、行き先の手前のテーパ長 ld で中央線へ戻りながら細り、
                            // そこで境の線と導流帯の間に右折車線が生まれる。ld = 速度 × 車線の幅 / 6（最小は速度の表）。区間が短ければ 4 割まで
                            float laneW = Mathf.Abs((t > 0 ? L1 : L0).LaneW);
                            float ld = Mathf.Max(TaperMin(LayoutSpeed), LayoutSpeed * laneW / 6f);
                            ld = Mathf.Min(ld, (c - a) * 0.4f);
                            float dm = atE ? c - ld : a + ld;                 // 導流帯がいちばん太い所
                            Change(dm, from, to);
                            float Rel(float d) => BoundAt(strip, d, t, jj) - CenterAt(strip, d);
                            float relM = Rel(dm);
                            float Edge(float d)
                            {
                                float r = atE ? (d <= dm ? Rel(d) : relM * Mathf.Clamp01(1f - (d - dm) / Mathf.Max(1e-3f, c - dm)))
                                              : (d >= dm ? Rel(d) : relM * Mathf.Clamp01((d - a) / Mathf.Max(1e-3f, dm - a)));
                                return CenterAt(strip, d) + r;
                            }
                            float sa = atE ? a : dm, sc = atE ? dm : c;      // シフト（境の線 = 導流帯の外形）
                            float ta = atE ? dm : a, tc = atE ? c : dm;      // テーパ（導流帯が細る所）
                            latBase = d => BoundAt(strip, d, t, jj);
                            if (sc - sa > 0.3f) AddLine(b, strip, sa, sc, 0f, 0.15f, lift, 0, true, 0f, 0f);
                            if (tc - ta > 0.3f) AddLine(b, strip, ta, tc, 0f, 0.15f, lift, 0, false, m.laneDashLength, m.laneDashGap);   // 右折車線の境（車線境界線）
                            latBase = Edge;
                            if (tc - ta > 0.3f) AddLine(b, strip, ta, tc, 0f, 0.15f, lift, 0, true, 0f, 0f);   // 導流帯の細る側の外形
                            latBase = null;
                            Zebra(b, strip, a, c, Edge, d => CenterAt(strip, d), lift);
                            continue;
                        }
                        AddLine(b, strip, a, c, 0f, 0.15f, lift, 0, true, 0f, 0f);
                        latBase = null;
                        Zebra(b, strip, a, c, d => BoundAt(strip, d, t, jj), d => CenterAt(strip, d), lift);
                        // 行き先で消える車線（車線減少）: その車線の始まりに、残る車線へ移る斜めの矢印
                        if (!added)
                        {
                            var Lo = t > 0 ? L0 : L1;
                            float latFrom = (Lo.Bound(t, j) + Lo.Bound(t, j + 1)) * 0.5f, latTo = (Lo.Bound(t, j - 1) + Lo.Bound(t, j)) * 0.5f;
                            float tail = t > 0 ? from - 8f : to + 8f;   // 狭まり始める手前（ゼブラに重ねない）
                            // 矢印は帯の上だけ（帯の端より先は交差点の面で、帯を延ばした高さでは面に潜る）。入らなければ帯の端へ寄せ、ゼブラに掛かるなら描かない
                            tail = t > 0 ? Mathf.Max(tail, strip[0].distance) : Mathf.Min(tail, strip[strip.Count - 1].distance);
                            if (t > 0 ? tail + 5f <= from : tail - 5f >= to)
                            MergeArrow(b, strip, tail, t, latFrom - Mathf.Sign(latTo - latFrom) * 0.4f, latFrom + Mathf.Sign(latTo - latFrom) * 0.8f, lift);   // 車線の中で残る車線の側へ斜めに（線をまたがない）
                        }
                    }
                }
            }
            finally { latBase = null; noTaper = false; }
        }

        /// <summary>
        /// 右折・左折だけの車線との境: 行き先の端の手前 30m（進路変更禁止の区間）は白の実線、それより手前は車線境界線の破線。
        /// </summary>
        static void TurnOnlyLine(Builder b, List<Sample> strip, float from, float to, int t, float lift, KaidoNetwork.MarkingSettings m)
        {
            const float NoChange = 30f;
            if (t > 0)
            {
                float k = Mathf.Max(from, to - NoChange);
                if (k - from > 0.5f) AddLine(b, strip, from, k, 0f, 0.15f, lift, 0, false, m.laneDashLength, m.laneDashGap);
                AddLine(b, strip, k, to, 0f, 0.15f, lift, 0, true, 0f, 0f);
            }
            else
            {
                float k = Mathf.Min(to, from + NoChange);
                if (to - k > 0.5f) AddLine(b, strip, to, k, 0f, 0.15f, lift, 0, false, m.laneDashLength, m.laneDashGap);
                AddLine(b, strip, from, k, 0f, 0.15f, lift, 0, true, 0f, 0f);
            }
        }

        /// <summary>
        /// 導流帯（ゼブラ）: 横位置 latA(d) と latB(d) に挟まれた所を、45° の白い斜線（幅 0.45m、2m おき）で埋める。外形の線は別に引く。
        /// </summary>
        static void Zebra(Builder b, List<Sample> strip, float from, float to, System.Func<float, float> latA, System.Func<float, float> latB, float lift)
        {
            const float W = 0.45f, Period = 2f, Inset = 0.1f;
            Vector3 P(float d, float lat)
            {
                KaidoMeshBuilder.Interpolate(strip, d, out var p, out _, out var r, out var u);
                return p + r * lat + u * (lift + StackLift);
            }
            for (float d0 = from + 0.5f; d0 < to; d0 += Period)
            {
                // 中央側（latB）から境（latA）へ、進む向きへ 45° 傾けた帯
                float sep = Mathf.Abs(latA(d0) - latB(d0));
                if (sep < 0.4f) continue;
                float d1 = d0 + sep;
                if (d1 + W > to) break;
                float a0 = latB(d0), a1 = latB(d0 + W), b0 = latA(d1), b1 = latA(d1 + W);
                float s0 = Mathf.Sign(b0 - a0);
                a0 += s0 * Inset; a1 += s0 * Inset; b0 -= s0 * Inset; b1 -= s0 * Inset;   // 外形の線に重ねない
                Vector3 q0 = P(d0, a0), q1 = P(d0 + W, a1), q2 = P(d1 + W, b1), q3 = P(d1, b0);
                if (s0 > 0f) b.Quad(q0, q1, q2, q3, Vector3.up, 0); else b.Quad(q0, q3, q2, q1, Vector3.up, 0);
            }
        }

        /// <summary>車線減少の斜めの矢印（長さ 5m）: tail から向き toward へ進みながら、横位置 latFrom から latTo へ移る。</summary>
        static void MergeArrow(Builder b, List<Sample> strip, float tail, int toward, float latFrom, float latTo, float lift)
        {
            const float L = 5f, Shaft = 0.3f, HeadL = 1.4f, HeadW = 1.0f;
            Vector3 P(float d, float lat)
            {
                KaidoMeshBuilder.Interpolate(strip, d, out var p, out _, out var r, out var u);
                return p + r * lat + u * (lift + StackLift);
            }
            // 道に沿って MarkStep 以下に区切る（長い 1 枚だと、曲がった坂・傾いた路面で中ほどが路面に潜る）。
            // 中心の横位置は tail から頭の先へ直線、半幅は軸の所で Shaft/2、頭は首で HeadW/2 から先で 0 へ（横の動きが小さいので横位置で太らせる）
            float Lat(float s) => Mathf.Lerp(latFrom, latTo, s / L);   // s = tail からの長さ
            var cuts = new List<float>();
            int n = Mathf.Max(1, Mathf.CeilToInt(L / MarkStep));
            for (int k = 0; k <= n; k++) cuts.Add(L * k / n);
            if (!cuts.Exists(c => Mathf.Abs(c - (L - HeadL)) < 1e-4f)) { cuts.Add(L - HeadL); cuts.Sort(); }
            for (int k = 1; k < cuts.Count; k++)
            {
                float sa = cuts[k - 1], sb = cuts[k];
                bool head = sa >= L - HeadL - 1e-4f;   // 首から先は三角の頭
                float ha = head ? HeadW * 0.5f * (L - sa) / HeadL : Shaft * 0.5f;
                float hb = head ? HeadW * 0.5f * (L - sb) / HeadL : Shaft * 0.5f;
                Vector3 a0 = P(tail + toward * sa, Lat(sa) - ha), a1 = P(tail + toward * sa, Lat(sa) + ha);
                Vector3 b0 = P(tail + toward * sb, Lat(sb) - hb), b1 = P(tail + toward * sb, Lat(sb) + hb);
                if (toward > 0) b.Quad(a0, b0, b1, a1, Vector3.up, 0); else b.Quad(a0, a1, b1, b0, Vector3.up, 0);
            }
        }

        /// <summary>路面の上の 1 枚の印を、道に沿ってこれ以下の長さに区切る (m)。路面の帯の区切り（傾き 1° ごと）より細かく、曲がった坂でも潜らない。</summary>
        const float MarkStep = 0.5f;

        /// <summary>
        /// 車線ごとの路面の矢印。toward に走る車の行き先の端（limit = 停止線か横断歩道の手前、無ければ区間の端）から 5m・25m 手前に。
        /// 指定（list）が車線数と合わなければ自動: 行き先で車線が増えるなら、増えた車線に右折・元の車線に直進。増えないなら描かない。
        /// </summary>
        static void LaneArrows(Builder b, List<Sample> strip, KaidoNetwork.MarkingSettings m, float half, int toward, float limit, float otherLimit, float lift, EndMarks e)
        {
            var list = toward > 0 ? m.forwardArrows : m.backwardArrows;
            int nDest = layoutMode ? (toward > 0 ? L1 : L0).Count(toward) : LaneCenters(m, half, toward).Count;
            int nFrom = layoutMode ? (toward > 0 ? L0 : L1).Count(toward) : nDest;
            if (nDest == 0) return;
            bool explicitList = list != null && list.Count == nDest && list.Exists(a => a != KaidoNetwork.LaneArrow.Auto);
            if (!explicitList && (!e.junction || e.turnR || e.turnL)) return;   // 自動で描くのは交差点の手前だけ（枝の右左折車線があればそちらが描く）
            // 自動: 車線が増える所は、増えた車線に右折・元の車線に直進。増えない所は、同じ向きに 2 車線以上あるときだけ、出られる向きを外側・内側の車線に振る
            bool grow = nDest > nFrom;
            if (!explicitList && !grow && (nDest < 2 || !(e.exitL || e.exitS || e.exitR))) return;
            foreach (float back in new[] { 5f, 25f })
            {
                // 置いてある記号（止まれ・◇・先の矢印）と重ならない、決めた位置にいちばん近い所
                float tip = FreeTip(limit - toward * back, 5f, toward, limit, otherLimit);
                if (float.IsNaN(tip)) continue;
                float tail = tip - toward * 5f;
                if ((toward > 0 ? tail <= otherLimit : tail >= otherLimit)) break;
                Claim(tip, tail, toward);
                List<float> centers;
                if (layoutMode)
                {
                    // その場所で幅のある車線だけ（外側から）。生まれかけの車線は飛ばすので、行き先の端の並びで番号を合わせる
                    centers = new List<float>();
                    for (int k = 0; k < nDest; k++)
                    {
                        float a = BoundAt(strip, tip, toward, k), c = BoundAt(strip, tip, toward, k + 1);
                        centers.Add(Mathf.Abs(c - a) < 2f ? float.NaN : (a + c) * 0.5f);
                    }
                }
                else
                {
                    centers = new List<float>();
                    foreach (float lat in LaneCenters(m, half, toward)) centers.Add(Map(strip, tip, lat));
                    // 並びを外側（走る向きの左）からにそろえる。LaneCenters は対面通行では中央線の側から、一方通行では横位置の小さい方から返す
                    if (oneWayDir == 0 || toward < 0) centers.Reverse();
                }
                for (int k = 0; k < centers.Count; k++)
                {
                    if (float.IsNaN(centers[k])) continue;
                    var kind = explicitList ? list[k] : grow ? (k >= nFrom ? KaidoNetwork.LaneArrow.Right : KaidoNetwork.LaneArrow.Straight) : KaidoNetwork.LaneArrow.Auto;
                    float lat = centers[k];
                    bool st = kind == KaidoNetwork.LaneArrow.Straight || kind == KaidoNetwork.LaneArrow.StraightRight || kind == KaidoNetwork.LaneArrow.StraightLeft;
                    bool rt = kind == KaidoNetwork.LaneArrow.Right || kind == KaidoNetwork.LaneArrow.StraightRight || kind == KaidoNetwork.LaneArrow.RightLeft;
                    bool lt = kind == KaidoNetwork.LaneArrow.Left || kind == KaidoNetwork.LaneArrow.StraightLeft || kind == KaidoNetwork.LaneArrow.RightLeft;
                    if (kind == KaidoNetwork.LaneArrow.Auto && !grow)
                    {
                        // いちばん外側（左）の車線に左折、いちばん内側（右）の車線に右折、まっすぐ出られるなら全部の車線に直進。
                        // まっすぐ出られない突き当たりでは、外側の半分が左折・内側の半分が右折
                        bool outer = k == 0, inner = k == centers.Count - 1;
                        st = e.exitS;
                        lt = e.exitL && (outer || (!e.exitS && k < (centers.Count + 1) / 2));
                        rt = e.exitR && (inner || (!e.exitS && k >= centers.Count / 2));
                        if (!e.exitS && !lt && !rt) { lt = e.exitL; rt = e.exitR; }
                    }
                    // 1 つの形として描く（直進と右左折を重ねない）。狭い車線では、頭の先が線の 0.15m 内側に収まるよう横だけ縮める
                    float room = (layoutMode ? Mathf.Abs(BoundAt(strip, tip, toward, k + 1) - BoundAt(strip, tip, toward, k)) : (m.laneWidth > 0f ? m.laneWidth : DefaultLaneWidth)) * 0.5f - 0.15f;
                    KaidoTurnLanes.Mark(b, strip, tip, toward, lat, st, rt, lt, lift, Mathf.Clamp(room / KaidoTurnLanes.ArrowReach, 0.5f, 1f));
                }
            }
        }

        public static void AddStrip(Builder b, List<Sample> strip, KaidoNetwork.MarkingSettings m, KaidoNetwork.IntersectionSettings x,
            float width, EndMarks start, EndMarks end, int oneWay = 0, float endWidth = -1f)
        {
            if (strip.Count < 2) return;
            oneWayDir = oneWay;
            BeginLayout(m, oneWay, width, endWidth);
            try { AddStripInner(b, strip, m, x, width, start, end, oneWay); }
            finally { EndLayout(); PeriodScale = 1f; }
        }

        /// <summary>
        /// 区間の両端の車線の並びを入れる（AddStrip と、そのあと同じ区間に描く路面の数字で使う）。
        /// 左右対称で両端同じなら前と同じ描き方、違えば並びの式で描く。終わったら EndLayout。
        /// </summary>
        public static void BeginLayout(KaidoNetwork.MarkingSettings m, int oneWay, float width, float endWidth)
        {
            if (endWidth <= 0f) endWidth = width;
            Counts(m, oneWay, out int f0, out int b0);
            EndCounts(m, oneWay, width, endWidth, out int f1, out int b1);
            L0 = LayoutOf(m, width * 0.5f, oneWay, f0, b0);
            L1 = LayoutOf(m, endWidth * 0.5f, oneWay, f1, b1);
            layoutMode = f0 != f1 || b0 != b1 || (oneWay == 0 && m.lanes > 1 && f0 != b0) || L0.zw > 0.01f || L1.zw > 0.01f;
            // 新しい道で道幅だけが変わり、車線の帯（外側線の内側）が両端で同じなら、線は広がりに付いていかない（路肩だけが広がる）
            fixedBand = false;
            if (!layoutMode && m.extraToShoulder && !m.widenLanes && m.laneWidth > 0.5f && Mathf.Abs(endWidth - width) > 1e-3f)
            {
                Span(m, width * 0.5f, oneWay, out float a0, out float c0); Span(m, endWidth * 0.5f, oneWay, out float a1, out float c1);
                fixedBand = Mathf.Abs(a0 - a1) < 0.01f && Mathf.Abs(c0 - c1) < 0.01f;
            }
        }

        public static void EndLayout() { layoutMode = false; fixedBand = false; }
        static bool fixedBand;

        /// <summary>
        /// 路面の記号（止まれ・横断者注意・◇・矢印・速度の数字）が、車の進む向き（toward）ごとに占める帯の距離の範囲。区間ごとに AddStrip が空にする。
        /// 距離の決まっている記号（止まれ・横断者注意・◇）を先に置き、矢印・速度の数字は、置いてある記号と SymbolGap 以上離れる、決めた位置にいちばん近い所へずらす
        /// （停止線と横断歩道が近いと、停止線から 25m の矢印と横断歩道から 30m の ◇ が同じ所に来る）。
        /// </summary>
        static readonly List<(float lo, float hi, int toward)> symbols = new List<(float lo, float hi, int toward)>();
        /// <summary>路面の記号どうしの間 (m)、矢印・数字を決めた位置から動かしてよい距離 (m)。</summary>
        public const float SymbolGap = 1f, SymbolShift = 12f;

        /// <summary>toward に進む車の車線に、帯の距離 a..b の記号を置いた。</summary>
        internal static void Claim(float a, float b, int toward) => symbols.Add((Mathf.Min(a, b), Mathf.Max(a, b), toward));

        /// <summary>
        /// 近すぎる道と縁を切り合った区間で、帯の距離 d の所のこの区間の取り分（中間の線）の横位置の範囲（x = 左, y = 右。切っていない側は ±∞）。
        /// 区間の標示を作る間だけ入れる（無ければ null）。文字・矢印・◇・横断歩道・停止線は取り分の中にだけ置く（相手の道の上に重ねない）
        /// </summary>
        public static System.Func<float, Vector2> Share;
        const float ShareTol = 0.05f;

        /// <summary>帯の距離 d0..d1 の間でいちばん狭い取り分の横の範囲。</summary>
        internal static Vector2 ShareSpan(float d0, float d1)
        {
            var res = new Vector2(float.NegativeInfinity, float.PositiveInfinity);
            if (Share == null) return res;
            int n = Mathf.Max(1, Mathf.CeilToInt(Mathf.Abs(d1 - d0)));
            for (int k = 0; k <= n; k++) { Vector2 s = Share(Mathf.Lerp(d0, d1, k / (float)n)); res.x = Mathf.Max(res.x, s.x); res.y = Mathf.Min(res.y, s.y); }
            return res;
        }

        /// <summary>横位置 lo..hi（実際の位置）が、帯の距離 d0..d1 の間ずっと取り分の中か。</summary>
        internal static bool InShare(float d0, float d1, float lo, float hi)
        {
            if (Share == null) return true;
            Vector2 s = ShareSpan(d0, d1);
            return lo >= s.x - ShareTol && hi <= s.y + ShareTol;
        }

        /// <summary>toward に進む車の車線の、帯の距離 a..b に、置いてある記号（SymbolGap 以内）があるか。</summary>
        internal static bool Taken(float a, float b, int toward)
        {
            float lo = Mathf.Min(a, b), hi = Mathf.Max(a, b);
            foreach (var q in symbols) if (q.toward == toward && lo < q.hi + SymbolGap && hi > q.lo - SymbolGap) return true;
            return false;
        }

        /// <summary>
        /// 長さ len の記号の先（進む向きの側の端）を tip0 のいちばん近くで、置いてある記号と SymbolGap 以上離れる所へ。
        /// 先は near（交差点の側）を越えず、根元は far を越えない。動かすのは SymbolShift まで。置けなければ NaN。
        /// </summary>
        internal static float FreeTip(float tip0, float len, int toward, float near, float far)
        {
            // 進む向きの座標 u = toward * 距離。記号は u の [t - len, t]
            float t0 = toward * tip0, uNear = toward * near, uFar = toward * far;
            bool Ok(float t)
            {
                if (t > uNear + 1e-3f || t - len < uFar - 1e-3f || Mathf.Abs(t - t0) > SymbolShift) return false;
                foreach (var q in symbols)
                {
                    if (q.toward != toward) continue;
                    float p0 = Mathf.Min(toward * q.lo, toward * q.hi), p1 = Mathf.Max(toward * q.lo, toward * q.hi);
                    if (t - len < p1 + SymbolGap - 1e-4f && t > p0 - SymbolGap + 1e-4f) return false;
                }
                return true;
            }
            if (Ok(t0)) return tip0;
            var cands = new List<float>();
            foreach (var q in symbols)
            {
                if (q.toward != toward) continue;
                float p0 = Mathf.Min(toward * q.lo, toward * q.hi), p1 = Mathf.Max(toward * q.lo, toward * q.hi);
                cands.Add(p0 - SymbolGap); cands.Add(p1 + SymbolGap + len);
            }
            cands.Add(uNear); cands.Add(uFar + len);
            cands.Sort((a, c) => Mathf.Abs(a - t0).CompareTo(Mathf.Abs(c - t0)));
            foreach (float t in cands) if (Ok(t)) return toward * t;
            return float.NaN;
        }

        static void AddStripInner(Builder b, List<Sample> strip, KaidoNetwork.MarkingSettings m, KaidoNetwork.IntersectionSettings x,
            float width, EndMarks start, EndMarks end, int oneWay)
        {
            symbols.Clear();
            // 一方通行: 車が向かってこない端には停止線・止まれ・◇・横断者注意を描かない（横断歩道は歩行者用なので残す）
            if (oneWay > 0) { start.stopLine = start.stopText = start.diamond = start.warningText = false; }
            if (oneWay < 0) { end.stopLine = end.stopText = end.diamond = end.warningText = false; }
            float half = width * 0.5f;
            float lift = m.heightOffset;
            float d0 = strip[0].distance, d1 = strip[strip.Count - 1].distance;
            float edgeStart = d0, edgeEnd = d1;
            float limitStart = d0, limitEnd = d1;

            // 短い区間に横断歩道・停止線が収まらないときは省く
            float need = x.crosswalkInset + x.crosswalkLength + x.stopLineGap + x.stopLineWidth + 1f;
            int ends = (start.crosswalk || start.stopLine ? 1 : 0) + (end.crosswalk || end.stopLine ? 1 : 0);
            if (ends > 0 && d1 - d0 < need * ends && !start.midNode && !end.midNode)
            {
                start.crosswalk = start.stopLine = start.diamond = false;
                end.crosswalk = end.stopLine = end.diamond = false;
            }

            // 端の横断歩道（道路端から crosswalkInset の位置。継ぎ目の横断歩道は端を中心に）
            float cwStartEdge = d0, cwEndEdge = d1; // ◇ や注意文字の基準になる横断歩道の縁
            if (start.crosswalk)
            {
                float a = start.midNode ? d0 - x.crosswalkLength * 0.5f : d0 + x.crosswalkInset;
                // 継ぎ目の横断歩道は、両側の区間が自分の帯の上の半分ずつを描く（帯の外へ直線に延ばすと坂の頂上で浮き、谷で潜る）
                if (!start.midNode) Crosswalk(b, strip, a, a + x.crosswalkLength, half, lift, x);
                else Crosswalk(b, strip, Mathf.Max(a, strip[0].distance), a + x.crosswalkLength, half, lift, x, start.cwHalf > 0f ? start.cwHalf : float.MaxValue);
                limitStart = edgeStart = cwStartEdge = a + x.crosswalkLength;
            }
            if (end.crosswalk)
            {
                float a = end.midNode ? d1 - x.crosswalkLength * 0.5f : d1 - x.crosswalkInset - x.crosswalkLength;
                if (!end.midNode) Crosswalk(b, strip, a, a + x.crosswalkLength, half, lift, x);
                else Crosswalk(b, strip, a, Mathf.Min(a + x.crosswalkLength, strip[strip.Count - 1].distance), half, lift, x, end.cwHalf > 0f ? end.cwHalf : float.MaxValue);
                limitEnd = edgeEnd = cwEndEdge = a;
            }
            // 停止線（横断歩道から stopLineGap 手前）
            if (start.stopLine)
            {
                float c = limitStart + x.stopLineGap + x.stopLineWidth * 0.5f;
                StopSpan(m, half, -1, out float sa, out float sb);
                Bar(b, strip, c, x.stopLineWidth, sa, sb, lift);
                limitStart = c + x.stopLineWidth * 0.5f;
                if (start.stopText) StopText(b, strip, limitStart, -1, half, lift, m, x);
            }
            if (end.stopLine)
            {
                float c = limitEnd - x.stopLineGap - x.stopLineWidth * 0.5f;
                StopSpan(m, half, +1, out float sa, out float sb);
                Bar(b, strip, c, x.stopLineWidth, sa, sb, lift);
                limitEnd = c - x.stopLineWidth * 0.5f;
                if (end.stopText) StopText(b, strip, limitEnd, +1, half, lift, m, x);
            }
            // 路面の塗りの変わり目（停止線・横断歩道の手前の縁）
            Change(limitStart, d0, d1); Change(limitEnd, d0, d1); Change(cwStartEdge, d0, d1); Change(cwEndEdge, d0, d1);
            // ◇ 横断歩道の予告。横断歩道から 30m / 50m の所に ◇ の手前側（運転者側）の頂点が来る。進行方向の車線の中央
            if (start.crosswalk && start.diamond) DiamondsBefore(b, strip, cwStartEdge, +1, half, lift, m, x, limitStart, limitEnd);
            if (end.crosswalk && end.diamond) DiamondsBefore(b, strip, cwEndEdge, -1, half, lift, m, x, limitStart, limitEnd);
            // 「横断者注意」: 停止線の無い側（道なり）の横断歩道と、継ぎ目の横断歩道の手前
            if (start.crosswalk && start.warningText && (!start.stopLine || start.midNode)) WarningText(b, strip, cwStartEdge, -1, half, lift, m, x);
            if (end.crosswalk && end.warningText && (!end.stopLine || end.midNode)) WarningText(b, strip, cwEndEdge, +1, half, lift, m, x);

            // 区間の途中の横断歩道: 線を切る範囲（中央線・車線境界線用と外側線用）
            var centerRanges = new List<(float a, float b)> { (limitStart, limitEnd) };
            var edgeRanges = new List<(float a, float b)> { (edgeStart, edgeEnd) };
            // 中央線。黄色は実線のみ（日本に黄色の破線は無い）。破線の位相は、交差点内に続ける側があればその中心に 1 本が来るように
            float anchor = start.centerAnchor ? start.nodeDist : end.centerAnchor ? end.nodeDist : limitStart + m.dashLength * 0.5f;
            // 両端とも中心に揃える区間（両端が継ぎ目の輪など）: 両端の間がちょうど周期の整数倍になるよう、破線の周期をわずかに伸び縮みさせる
            if (start.centerAnchor && end.centerAnchor && !layoutMode)
            {
                float span = Mathf.Abs(end.nodeDist - start.nodeDist), period = m.dashLength + m.dashGap;
                if (period > 0.05f && span > period) PeriodScale = span / (Mathf.Max(1, Mathf.Round(span / period)) * period);
            }
            if (layoutMode)
            {
                // 奇数・向きで違う車線数・途中で変わる区間: 両端の並びの間を直線で移る
                foreach (var r in centerRanges) LayoutLines(b, strip, m, r.a, r.b, lift, anchor);
            }
            else
            {
                if (oneWay == 0) foreach (var r in centerRanges) AddCenterLinePainted(b, strip, r.a, r.b, CenterBesideTurnLane(m), anchor);
                // 車線境界線: 白の破線（一般道 6/9、高速 8/12）。車線は左右の路肩を除いた車道部分で割る。右折・左折だけの車線との境は白の実線
                Span(m, half, oneWay, out float slo, out float shi);
                float slw = (shi - slo) / Mathf.Max(1, TotalLanes(m));
                foreach (float lat in LaneLines(m, half))
                {
                    int t = oneWay != 0 ? oneWay : (lat < 0f ? 1 : -1);
                    int j = Mathf.RoundToInt(t > 0 ? (lat - slo) / slw : (shi - lat) / slw);
                    bool solid = TurnOnlyBoundary(m, t, j);
                    foreach (var r in centerRanges)
                    {
                        if (r.b - r.a < 0.5f) continue;
                        if (solid) { latBase = _ => lat; try { TurnOnlyLine(b, strip, r.a, r.b, t, lift, m); } finally { latBase = null; } }
                        else LaneLinePainted(b, strip, r.a, r.b, lat, lift, t, m);
                    }
                }
            }

            // 外側線（横断歩道で切る）
            if (m.edgeLines)
            {
                Span(m, half, oneWay, out float lo, out float hi);
                float hw = m.edgeLineWidth * 0.5f;
                edgeMode = true;   // 外側線は道の縁に付いて広がる
                try
                {
                    foreach (var r in edgeRanges)
                    {
                        if (r.b - r.a < 0.5f) continue;
                        EdgeLinePainted(b, strip, r.a, r.b, lo + hw, m.edgeLineWidth, lift, true, m);
                        EdgeLinePainted(b, strip, r.a, r.b, hi - hw, m.edgeLineWidth, lift, false, m);
                    }
                }
                finally { edgeMode = false; }
            }
            // 交差点の手前だけの車線: 境の線と矢印（停止線の手前から）
            KaidoTurnLanes.Marks(b, strip, start, false, limitStart, limitEnd, half, lift, layoutMode ? LaneCentersAt(strip, limitStart, -1) : LaneCenters(m, half, -1));
            KaidoTurnLanes.Marks(b, strip, end, true, limitEnd, limitStart, half, lift, layoutMode ? LaneCentersAt(strip, limitEnd, +1) : LaneCenters(m, half, +1));
            // 車線ごとの矢印（行き先の端の手前）
            noTaper = layoutMode;
            try
            {
                if (oneWay >= 0) LaneArrows(b, strip, m, half, +1, limitEnd, limitStart, lift, end);
                if (oneWay <= 0) LaneArrows(b, strip, m, half, -1, limitStart, limitEnd, lift, start);
            }
            finally { noTaper = false; }
        }

        /// <summary>
        /// 車道の範囲（外側線の内側）。中心からの横位置で lo..hi。対面通行は左右対称。
        /// 一方通行は進行方向の左が edgeLineInset、右が rightShoulder（負なら左と同じ）の路肩。
        /// </summary>
        public static void Span(KaidoNetwork.MarkingSettings m, float half, int oneWay, out float lo, out float hi)
        {
            float l = m.edgeLineInset, r = oneWay != 0 && m.rightShoulder >= 0f ? m.rightShoulder : m.edgeLineInset;
            // 進行方向 +1（始点→終点）なら左 = 負の横位置
            if (oneWay < 0) { float t = l; l = r; r = t; }
            lo = -Mathf.Max(0.25f, half - l); hi = Mathf.Max(0.25f, half - r);
            // 新しい道: 車線の幅が決まっていれば、車道は「車線数 × 車線の幅」だけ。余りは両側の路肩（足りなければ車線を縮める＝そのまま）
            if (m.extraToShoulder && !m.widenLanes && m.laneWidth > 0.5f)
            {
                int n = oneWay != 0 ? Mathf.Max(1, m.lanes) : Mathf.Max(2, m.lanes / 2 * 2);   // TotalLanes と同じ数え方（引数の向きで）
                float extra = (hi - lo) - n * m.laneWidth;
                if (extra > 0.01f) { lo += extra * 0.5f; hi -= extra * 0.5f; }
            }
        }

        public const float DefaultLaneWidth = 3f;

        /// <summary>
        /// Span の逆: 向きごとの車線数から道幅を出す。道幅 = 車線の数 × 車線の幅（m.laneWidth、0 なら 3.0m）＋左右の路肩（Span と同じ）。
        /// 中央の導流帯（余った幅）は 0 として計算する。
        /// </summary>
        public static float WidthForLanes(KaidoNetwork.MarkingSettings m, int forward, int backward, int oneWay)
        {
            float l = m.edgeLineInset, r = oneWay != 0 && m.rightShoulder >= 0f ? m.rightShoulder : m.edgeLineInset;
            float lw = m.laneWidth > 0f ? m.laneWidth : DefaultLaneWidth;
            return Mathf.Max(1, forward + backward) * lw + l + r;
        }

        /// <summary>自動の道幅（始まり・終わり）。車線数は Counts / EndCounts と同じ数え方（終わりは指定が無ければ始まりと同じ）。</summary>
        public static void AutoWidths(KaidoNetwork.MarkingSettings m, int oneWay, out float w0, out float w1)
        {
            Counts(m, oneWay, out int f0, out int b0);
            w0 = WidthForLanes(m, f0, b0, oneWay);
            EndCounts(m, oneWay, w0, w0, out int f1, out int b1);
            w1 = WidthForLanes(m, f1, b1, oneWay);
        }

        /// <summary>autoWidth の区間の width / endWidth を車線から決め直す（車線の幅が 0 なら既定を入れる）。変わったら true。手で決める区間は何もしない。</summary>
        public static bool SyncAutoWidth(KaidoNetwork.SegmentSettings s)
        {
            if (s == null || !s.autoWidth || s.markings == null) return false;
            if (s.markings.laneWidth <= 0f) s.markings.laneWidth = DefaultLaneWidth;
            AutoWidths(s.markings, OneWayDir(s.oneWay), out float w0, out float w1);
            float e = Mathf.Abs(w1 - w0) < 0.001f ? -1f : w1;
            bool changed = !Mathf.Approximately(s.width, w0) || !Mathf.Approximately(s.endWidth, e);
            s.width = w0; s.endWidth = e;
            return changed;
        }

        /// <summary>ブラシ（これから引く道路）の道幅を車線から決め直す。brushAutoWidth でなければ何もしない。</summary>
        public static bool SyncBrushWidth(KaidoNetwork net)
        {
            if (!net.brushAutoWidth) return false;
            if (net.markings.laneWidth <= 0f) net.markings.laneWidth = DefaultLaneWidth;
            AutoWidths(net.markings, OneWayDir(net.brushOneWay), out float w0, out _);
            bool changed = !Mathf.Approximately(net.width, w0);
            net.width = w0;
            return changed;
        }

        static float Outer(KaidoNetwork.MarkingSettings m, float half) => Mathf.Max(0.5f, half - m.edgeLineInset);

        static int TotalLanes(KaidoNetwork.MarkingSettings m) => oneWayDir != 0 ? Mathf.Max(1, m.lanes) : Mathf.Max(2, m.lanes / 2 * 2);

        /// <summary>
        /// toward（+1: 距離が増える向き、-1: 減る向き）に走る車の車線の中心（横位置）。左側通行。
        /// 一方通行なら全車線がその向き（逆向きなら空）。
        /// </summary>
        public static List<float> LaneCenters(KaidoNetwork.MarkingSettings m, float half, int toward)
        {
            var res = new List<float>();
            float outer = Outer(m, half);
            if (oneWayDir != 0)
            {
                if (toward != oneWayDir) return res;
                Span(m, half, oneWayDir, out float lo, out float hi);
                int n = TotalLanes(m); float w = (hi - lo) / n;
                for (int k = 0; k < n; k++) res.Add(lo + w * (k + 0.5f));
                return res;
            }
            int per = TotalLanes(m) / 2; float lw = outer / per;
            for (int k = 0; k < per; k++) res.Add((toward > 0 ? -1f : 1f) * lw * (k + 0.5f));
            return res;
        }

        /// <summary>車線境界線の横位置（帯の横位置。oneWay は OneWayDir）。交差点の中で線をつなぐのに使う。</summary>
        public static List<float> LaneLinesFor(KaidoNetwork.MarkingSettings m, float half, int oneWay)
        {
            oneWayDir = oneWay;
            return LaneLines(m, half);
        }

        /// <summary>車線境界線の横位置。</summary>
        static List<float> LaneLines(KaidoNetwork.MarkingSettings m, float half)
        {
            var res = new List<float>();
            float outer = Outer(m, half);
            int n = TotalLanes(m);
            if (oneWayDir != 0) { Span(m, half, oneWayDir, out float lo, out float hi); float w = (hi - lo) / n; for (int k = 1; k < n; k++) res.Add(lo + w * k); return res; }
            int per = n / 2; float lw = outer / per;
            for (int k = 1; k < per; k++) { res.Add(lw * k); res.Add(-lw * k); }
            return res;
        }

        /// <summary>toward に走る車の停止線の横範囲。対面通行なら片側、一方通行なら全幅。</summary>
        static void StopSpan(KaidoNetwork.MarkingSettings m, float half, int toward, out float a, out float b)
        {
            if (layoutMode)
            {
                // 行き先の端の並び: 終点へ向かう車は終点の並びの外側線〜中央線、始点へ向かう車は始点の並び
                var L = toward > 0 ? L1 : L0;
                if (oneWayDir != 0) { a = L.lo; b = L.hi; }
                else if (toward > 0) { a = L.lo; b = L.ZEdge(+1); } else { a = L.ZEdge(-1); b = L.hi; }
                return;
            }
            float outer = Outer(m, half);
            if (oneWayDir != 0) { Span(m, half, oneWayDir, out a, out b); return; }
            if (toward < 0) { a = 0f; b = outer; } else { a = -outer; b = 0f; }
        }

        /// <summary>
        /// 路面文字（縦書き、各車線の中央）。edge は文字の停止線側（進行方向側）の基準位置、toward は進行方向（+1: 距離が増える向き、-1: 減る向き）。
        /// テクスチャは上が進行方向（先頭の文字が運転者側）。sub はサブメッシュ（2 = 止まれ、3 = 横断者注意）。
        /// </summary>
        static void RoadText(Builder b, List<Sample> strip, float edge, int toward, float half, float lift, KaidoNetwork.MarkingSettings m,
            float length, float width, float gap, int sub)
        {
            float near = edge - toward * (gap + length); // 運転者側の端
            float far = edge - toward * gap;             // 進行方向側の端
            float lo = Mathf.Min(near, far), hi = Mathf.Max(near, far);
            if (lo < strip[0].distance || hi > strip[strip.Count - 1].distance) return;
            Claim(lo, hi, toward);
            // 近い端から遠い端まで、路面の分割点ごとに折って置く（坂の頂上で文字が路面に潜らない）。V は近 0 → 遠 1
            var ds = new List<float> { near };
            foreach (var smp in strip)
                if (smp.distance > lo + 0.01f && smp.distance < hi - 0.01f) ds.Add(smp.distance);
            ds.Add(far);
            if (toward < 0) { ds.Sort(); ds.Reverse(); } else ds.Sort();
            float hw = width * 0.5f;
            // 横も TextColumn ごとに分け、各点の高さは路面の三角形（AddRoadStrip と同じ切り方）から取る。
            // 曲がりながら上り下りする所では路面の四角がねじれていて、文字の四角を別の対角線で切ると路面に潜る
            int nc = Mathf.Max(1, Mathf.CeilToInt(width / TextColumn));
            var prev = new int[nc + 1]; var cur = new int[nc + 1]; var cross = new int[nc + 1];
            foreach (float lat in layoutMode ? LaneCentersAt(strip, edge, toward) : LaneCenters(m, half, toward))   // 並びが変わる区間はその端の並び
            {
                // 近すぎる道と縁を切り合った所で、文字が取り分（中間の線）の外へ出る車線には書かない
                if (Share != null)
                {
                    bool fits = true;
                    foreach (float d in ds) { float ml0 = Map(strip, d, lat); if (!InShare(d, d, ml0 - hw, ml0 + hw)) { fits = false; break; } }
                    if (!fits) continue;
                }
                bool first = true; float dPrev = 0f;
                foreach (float d in ds)
                {
                    KaidoMeshBuilder.Interpolate(strip, d, out var p, out _, out var r, out var u);
                    float v = Mathf.Abs(d - near) / Mathf.Max(1e-4f, Mathf.Abs(far - near));
                    float ml = Map(strip, d, lat);
                    for (int j = 0; j <= nc; j++)
                    {
                        float fu = j / (float)nc;
                        Vector3 q = p + r * (ml + toward * hw * (2f * fu - 1f));
                        q.y = SurfaceY(strip, half, d, q) + lift;
                        cur[j] = b.Add(q, u, new Vector2(fu, v));
                    }
                    if (!first)
                    {
                        // 文字の四角を、その行が乗る路面の四角の対角線で切る（路面は対角線で折れている。対角線をまたぐ文字の辺・四角は折れ目の上を
                        // まっすぐ渡って路面に潜る・浮く）。切った点の高さも路面の三角形から。列の境の切った点は隣の列と共有する
                        float dm = (dPrev + d) * 0.5f;
                        bool fold = RoadDiagonal(strip, half, dm, out Vector2 da, out Vector2 dc);
                        float F(int i) => (dc.x - da.x) * (b.v[i].z - da.y) - (dc.y - da.y) * (b.v[i].x - da.x);
                        int Cut(int i0, int i1)
                        {
                            float f0 = F(i0), f1 = F(i1);
                            if (!fold || !(f0 * f1 < 0f)) return -1;
                            float s = f0 / (f0 - f1);
                            Vector3 q = Vector3.Lerp(b.v[i0], b.v[i1], s);
                            q.y = SurfaceY(strip, half, dm, q) + lift;
                            return b.Add(q, b.n[i0], Vector2.Lerp(b.uv[i0], b.uv[i1], s));
                        }
                        for (int j = 0; j <= nc; j++) cross[j] = Cut(prev[j], cur[j]);
                        for (int j = 0; j < nc; j++)   // 近左(0,v0) 遠左(0,v1) 遠右(1,v1) 近右(1,v0)
                            TextCell(b, prev[j], cross[j], cur[j], Cut(cur[j], cur[j + 1]), cur[j + 1], cross[j + 1], prev[j + 1], Cut(prev[j + 1], prev[j]), sub);
                    }
                    first = false; dPrev = d;
                    var t = prev; prev = cur; cur = t;
                }
            }
        }

        /// <summary>
        /// 文字の四角 c0→c1→c2→c3（間の x01 などは辺の上の対角線との交点。無ければ -1）を三角形にする。交点が 2 つなら対角線で 2 つに分けて、
        /// それぞれを扇で（どちらも路面の 1 枚の三角形の上の平らな多角形）。交点が無ければ四角のまま。
        /// </summary>
        static void TextCell(Builder b, int c0, int x01, int c1, int x12, int c2, int x23, int c3, int x30, int sub)
        {
            var ring = new List<int>(8); var cutAt = new List<int>(2);
            foreach (var (i, isCut) in new[] { (c0, false), (x01, true), (c1, false), (x12, true), (c2, false), (x23, true), (c3, false), (x30, true) })
            {
                if (i < 0) continue;
                if (isCut) cutAt.Add(ring.Count);
                ring.Add(i);
            }
            if (cutAt.Count != 2) { b.Quad(c0, c1, c2, c3, Vector3.up, sub); return; }
            int n = ring.Count;
            for (int part = 0; part < 2; part++)
            {
                int s = cutAt[part], e = cutAt[1 - part];
                var poly = new List<int>();
                for (int k = s; ; k = (k + 1) % n) { poly.Add(ring[k]); if (k == e) break; }
                for (int k = 1; k + 1 < poly.Count; k++) b.Tri(poly[0], poly[k], poly[k + 1], Vector3.up, sub);
            }
        }

        /// <summary>
        /// 道に沿った距離 d の所の路面の四角（分割点 lo〜lo+1）を切る対角線の両端（左 lo・右 lo+1。SurfaceY と同じ）の水平位置。
        /// 返り値は四角がその対角線で折れているか（4 つ目の角が残りの 3 つの面から 0.1mm 以上外れる）。平らなら切らなくてよい。
        /// </summary>
        static bool RoadDiagonal(List<Sample> strip, float half, float d, out Vector2 a, out Vector2 c)
        {
            RoadCell(strip, d, out int lo, out int hi);
            Vector3 pa = RoadEdge(strip[lo], half, -1), pb = RoadEdge(strip[hi], half, -1), pc = RoadEdge(strip[hi], half, +1), pe = RoadEdge(strip[lo], half, +1);
            a = new Vector2(pa.x, pa.z); c = new Vector2(pc.x, pc.z);
            float y = TriY(pa, pb, pc, pe, out _);
            return !float.IsNaN(y) && Mathf.Abs(y - pe.y) > 1e-4f;
        }

        // 道に沿った距離 d を含む路面の四角の分割点 lo・hi（端の外は端の四角）
        static void RoadCell(List<Sample> strip, float d, out int lo, out int hi)
        {
            int n = strip.Count;
            lo = 0; hi = n - 1;
            if (d <= strip[0].distance) hi = 1;
            else if (d >= strip[n - 1].distance) lo = n - 2;
            else while (hi - lo > 1) { int mid = (lo + hi) / 2; if (strip[mid].distance <= d) lo = mid; else hi = mid; }
        }

        // 路面の縁の点（AddRoadStrip の EdgePoints と同じ）
        static Vector3 RoadEdge(Sample s, float half, int sg) => s.pos + s.right * (sg * (half + s.extra + s.taper + KaidoMeshBuilder.Bay(s, sg)));

        const float TextColumn = 0.25f;   // 路面文字を横に分ける幅 (m)

        /// <summary>線に重ねて塗る物（導流帯の斜線・車線減少の矢印）を浮かせ量よりさらに上げる高さ (m)。Drape はこの範囲の浮かせ量だけを残す。</summary>
        public const float StackLift = 0.002f;

        /// <summary>
        /// 路面（AddRoadStrip と同じ三角形: 分割点 i〜i+1 の四角を 左i–右i+1 の対角線で切った 2 枚）の、水平位置 q での高さ。
        /// d は q の道に沿った距離（どの分割点の間かを決める）。half は路面の半幅。
        /// </summary>
        static float SurfaceY(List<Sample> strip, float half, float d, Vector3 q)
        {
            int n = strip.Count;
            if (n < 2) return q.y;
            RoadCell(strip, d, out int lo, out int hi);
            // 分割点の上ちょうど（文字の端以外の点）は、前後どちらの四角でも同じ高さ
            Vector3 Edge(Sample s, int sg) => RoadEdge(s, half, sg);
            Sample A = strip[lo], B = strip[hi];
            Vector3 a = Edge(A, -1), bb = Edge(B, -1), c = Edge(B, +1), e = Edge(A, +1);
            float y1 = TriY(a, bb, c, q, out float m1), y2 = TriY(a, c, e, q, out float m2);
            if (float.IsNaN(y1) && float.IsNaN(y2)) return q.y;
            if (float.IsNaN(y2) || (!float.IsNaN(y1) && m1 >= m2)) return y1;
            return y2;
        }

        /// <summary>三角形 abc の面の、水平位置 q での高さ（外なら面を延ばす）。inside は重心座標の最小値（0 以上なら中）。</summary>
        static float TriY(Vector3 a, Vector3 b, Vector3 c, Vector3 q, out float inside)
        {
            inside = float.NegativeInfinity;
            float den = (b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z);
            if (Mathf.Abs(den) < 1e-9f) return float.NaN;
            float u = ((b.z - c.z) * (q.x - c.x) + (c.x - b.x) * (q.z - c.z)) / den;
            float v = ((c.z - a.z) * (q.x - c.x) + (a.x - c.x) * (q.z - c.z)) / den;
            float w = 1f - u - v;
            inside = Mathf.Min(u, Mathf.Min(v, w));
            return u * a.y + v * b.y + w * c.y;
        }

        /// <summary>路面の数字など: near（運転者側の端）から進行方向 toward に length だけ描く。</summary>
        public static void TextFrom(Builder b, List<Sample> strip, float near, int toward, float half, float lift, KaidoNetwork.MarkingSettings m, float length, float width, int sub, int oneWay = 0)
        {
            oneWayDir = oneWay;
            RoadText(b, strip, near + toward * length, toward, half, lift, m, length, width, 0f, sub);
        }

        static void StopText(Builder b, List<Sample> strip, float stopEdge, int toward, float half, float lift, KaidoNetwork.MarkingSettings m, KaidoNetwork.IntersectionSettings x)
            => RoadText(b, strip, stopEdge, toward, half, lift, m, x.stopTextLength, x.stopTextWidth, x.stopTextGap, 2);

        static void WarningText(Builder b, List<Sample> strip, float cwEdge, int toward, float half, float lift, KaidoNetwork.MarkingSettings m, KaidoNetwork.IntersectionSettings x)
            => RoadText(b, strip, cwEdge, toward, half, lift, m, x.warningTextLength, x.warningTextWidth, x.warningTextGap, 3);

        /// <summary>
        /// 道路に沿う線（実線か破線）。from から to へ引く（from > to なら逆向きに進み、破線の位相は from 側に揃う）。
        /// </summary>
        public static void AddLine(Builder b, List<Sample> strip, float from, float to, float lat, float w, float lift, int sub, bool solid, float dashLen, float dashGap)
        {
            if (Mathf.Abs(to - from) < 0.01f) return;
            if (solid) { Line(b, strip, Mathf.Min(from, to), Mathf.Max(from, to), lat, w, lift, sub); return; }
            dashLen *= PeriodScale; dashGap *= PeriodScale;
            float period = dashLen + dashGap;
            if (period < 0.05f) return;
            if (from <= to)
                for (float s = from; s < to; s += period) Line(b, strip, s, Mathf.Min(s + dashLen, to), lat, w, lift, sub);
            else
                for (float s = from; s > to; s -= period) Line(b, strip, Mathf.Max(s - dashLen, to), s, lat, w, lift, sub);
        }

        /// <summary>本線の縁の線の続きとして開口部の破線を引く。</summary>
        public static void AddEdgeDashes(Builder b, List<Sample> strip, float from, float to, float lat, KaidoNetwork.MarkingSettings m, KaidoNetwork.IntersectionSettings x, bool fixedLat = false)
        {
            edgeMode = true; noTaper = fixedLat;   // 縁の線の続き（右左折車線で広がった所は広がった縁に）。fixedLat: lat はその端の実際の位置（幅の広がりで写さない）
            try { AddLine(b, strip, from, to, lat, m.edgeLineWidth, m.heightOffset, 0, false, x.sideRoadDashLength, x.sideRoadDashGap); }
            finally { edgeMode = false; noTaper = false; }
        }

        /// <summary>
        /// 道路に沿う線（実線か破線）。破線は「anchor の位置に 1 本の中心が来る」位相で [from, to] に切り出すので、
        /// 同じ anchor を使えば別の範囲・別のストリップに分けて描いてもつながって見える。
        /// </summary>
        /// <summary>破線の周期の倍率（AddStrip の間だけ。両端を継ぎ目の中心に揃える区間で、周期を区間の長さに合わせる）。</summary>
        static float PeriodScale = 1f;

        public static void AddLinePattern(Builder b, List<Sample> strip, float from, float to, float lat, float w, float lift, int sub, bool solid, float dashLen, float dashGap, float anchor)
        {
            float lo = Mathf.Min(from, to), hi = Mathf.Max(from, to);
            if (hi - lo < 0.01f) return;
            if (solid) { Line(b, strip, lo, hi, lat, w, lift, sub); return; }
            dashLen *= PeriodScale; dashGap *= PeriodScale;
            float period = dashLen + dashGap;
            if (period < 0.05f) return;
            int k0 = Mathf.FloorToInt((lo - anchor - dashLen * 0.5f) / period);
            for (int k = k0; ; k++)
            {
                float a = anchor + k * period - dashLen * 0.5f, c = a + dashLen;
                if (a >= hi) break;
                if (c <= lo) continue;
                Line(b, strip, Mathf.Max(a, lo), Mathf.Min(c, hi), lat, w, lift, sub);
            }
        }

        /// <summary>中央線（m のスタイル・色）。None なら何もしない。黄色は常に実線。anchor は破線 1 本の中心を置く距離。</summary>
        public static void AddCenterLine(Builder b, List<Sample> strip, float from, float to, KaidoNetwork.MarkingSettings m, float anchor)
        {
            if (m.centerLine == KaidoNetwork.LineStyle.None || m.lanes < 2) return;   // 1 車線の対面通行（狭い道）は中央線なし
            if (Mathf.Abs(to - from) < 0.3f) return;
            bool yellow = m.centerLineColor == KaidoNetwork.LineColor.Yellow;
            int sub = yellow ? 1 : 0;
            float w = m.centerLineWidth, off = w;   // 2 本のときは線と線の間を線の幅だけあける
            switch (m.centerLine)
            {
                case KaidoNetwork.LineStyle.Double:
                    AddLinePattern(b, strip, from, to, -off, w, m.heightOffset, sub, true, m.dashLength, m.dashGap, anchor);
                    AddLinePattern(b, strip, from, to, off, w, m.heightOffset, sub, true, m.dashLength, m.dashGap, anchor);
                    break;
                case KaidoNetwork.LineStyle.SolidDashed:
                case KaidoNetwork.LineStyle.DashedSolid:
                {
                    // 実線の側（始点→終点の車は進行方向の左 = 負の横位置）はその向きの車がはみ出し禁止。破線は白
                    float s = m.centerLine == KaidoNetwork.LineStyle.SolidDashed ? -1f : 1f;
                    AddLinePattern(b, strip, from, to, s * off, w, m.heightOffset, sub, true, m.dashLength, m.dashGap, anchor);
                    AddLinePattern(b, strip, from, to, -s * off, w, m.heightOffset, 0, false, m.dashLength, m.dashGap, anchor);
                    break;
                }
                default:
                    // 古いデータの「黄の破線」は以前どおり実線で描く（選択肢には出さない）
                    bool solid = m.centerLine == KaidoNetwork.LineStyle.Solid || yellow;
                    AddLinePattern(b, strip, from, to, 0f, w, m.heightOffset, sub, solid, m.dashLength, m.dashGap, anchor);
                    break;
            }
        }

        /// <summary>中央線の選択肢（実在する組み合わせ）。Inspector の 1 つのドロップダウン。</summary>
        public static readonly (KaidoNetwork.LineStyle style, KaidoNetwork.LineColor color, string ja, string en)[] CenterKinds =
        {
            (KaidoNetwork.LineStyle.None, KaidoNetwork.LineColor.White, "なし", "None"),
            (KaidoNetwork.LineStyle.Dashed, KaidoNetwork.LineColor.White, "白の破線（はみ出し追越し可）", "White dashed"),
            (KaidoNetwork.LineStyle.Solid, KaidoNetwork.LineColor.White, "白の実線", "White solid"),
            (KaidoNetwork.LineStyle.Solid, KaidoNetwork.LineColor.Yellow, "黄の実線（はみ出し追越し禁止）", "Yellow solid (no passing)"),
            (KaidoNetwork.LineStyle.Double, KaidoNetwork.LineColor.Yellow, "黄の実線 2 本", "Double yellow"),
            (KaidoNetwork.LineStyle.Double, KaidoNetwork.LineColor.White, "白の実線 2 本", "Double white"),
            (KaidoNetwork.LineStyle.SolidDashed, KaidoNetwork.LineColor.Yellow, "黄＋白の破線（始点→終点の車だけ禁止）", "Yellow + white dashed (no passing start->end)"),
            (KaidoNetwork.LineStyle.DashedSolid, KaidoNetwork.LineColor.Yellow, "黄＋白の破線（終点→始点の車だけ禁止）", "Yellow + white dashed (no passing end->start)"),
        };

        /// <summary>今の線種と色に当たる選択肢の番号。古いデータの「黄の破線」は黄の実線として見せる。</summary>
        public static int CenterKindIndex(KaidoNetwork.LineStyle s, KaidoNetwork.LineColor c)
        {
            if (s == KaidoNetwork.LineStyle.Dashed && c == KaidoNetwork.LineColor.Yellow) s = KaidoNetwork.LineStyle.Solid;
            if (s == KaidoNetwork.LineStyle.None) return 0;
            for (int i = 0; i < CenterKinds.Length; i++) if (CenterKinds[i].style == s && CenterKinds[i].color == c) return i;
            return 0;
        }

        static void DrawLine(Builder b, List<Sample> strip, float from, float to, float lat, float w, float lift, int sub, bool solid, KaidoNetwork.MarkingSettings m)
        {
            if (to - from < 0.5f) return;
            AddLine(b, strip, from, to, lat, w, lift, sub, solid, m.dashLength, m.dashGap);
        }

        /// <summary>
        /// 横断歩道の手前の ◇。edge は横断歩道の縁の距離、dir は車が来る向き（+1: 横断歩道より先（終点側）から始点へ戻ってくる…ではなく、
        /// +1 = 横断歩道の縁から距離が増える側に ◇ を置く（終点側から来る車、右車線）、-1 = 距離が減る側（始点側から来る車、左車線）。
        /// </summary>
        static void DiamondsBefore(Builder b, List<Sample> strip, float edge, int dir, float half, float lift, KaidoNetwork.MarkingSettings m, KaidoNetwork.IntersectionSettings x, float limitStart, float limitEnd)
        {
            // 進行方向側の各車線の中央に置く（左側通行: 始点側から来る車は左半分、終点側から来る車は右半分）
            var lanes = LaneCenters(m, half, -dir);
            foreach (float dist in new[] { x.diamondDistance1, x.diamondDistance2 })
            {
                if (dist <= 0f) continue;
                float c = edge + dir * (dist - x.diamondLength * 0.5f);
                if (c - x.diamondLength * 0.5f <= limitStart || c + x.diamondLength * 0.5f >= limitEnd) continue;
                Claim(c - x.diamondLength * 0.5f, c + x.diamondLength * 0.5f, -dir);
                foreach (float lat in layoutMode ? LaneCentersAt(strip, c, -dir) : lanes)
                {
                    float ml = Map(strip, c, lat), dl = x.diamondLength * 0.5f, dw = x.diamondWidth * 0.5f;
                    if (!InShare(c - dl, c + dl, ml - dw, ml + dw)) continue;   // 取り分の外へ出る車線には置かない
                    Diamond(b, strip, c, lat, half, lift, x);
                }
            }
        }

        /// <summary>道路に沿う帯。道路メッシュの分割点でだけ折る。</summary>
        static void Line(Builder b, List<Sample> strip, float from, float to, float lat, float w, float lift, int sub)
        {
            if (to - from < 0.01f) return;
            var pts = new List<float> { from };
            foreach (var s in strip) if (s.distance > from + 0.01f && s.distance < to - 0.01f) pts.Add(s.distance);
            pts.Add(to);
            var row = Row(strip, lat);
            Vector3 pl = default, pr = default, pn = default;
            for (int i = 0; i < pts.Count; i++)
            {
                KaidoMeshBuilder.Interpolate(strip, pts[i], out _, out _, out var right, out var up);
                right = right.normalized;
                Vector3 c = RowAt(strip, row, pts[i]) + up * lift;
                Vector3 l = c - right * (w * 0.5f), r = c + right * (w * 0.5f);
                // 折り返しを切り落として縮んだ所（長さ 0）は描かない
                if (i > 0 && (c - (pl + pr) * 0.5f).sqrMagnitude > 1e-6f) b.Quad(pl, l, r, pr, pn, sub);
                pl = l; pr = r; pn = up;
            }
        }

        // 線の中心の折れ線（ストリップの分割点ごと）。急カーブの内側で折り返す輪は路面の縁と同じく切り落とす（Unfold）。
        // 同じストリップ・同じ横位置の線（破線の 1 本ずつ）で使い回す。生成のたびに ClearCache で捨てる
        static readonly Dictionary<(List<Sample>, float), Vector3[]> rows = new Dictionary<(List<Sample>, float), Vector3[]>();

        public static void ClearCache() => rows.Clear();

        static bool raw, edgeMode;

        /// <summary>幅の変化で写さない（並びの式で出した横位置。外側線は縁に付くので写す）。</summary>
        static bool SkipTaper => noTaper || fixedBand || (layoutMode && !edgeMode);

        /// <summary>距離 d での横位置 lat の写し先（右左折車線で広がった所）。</summary>
        static float Map(List<Sample> strip, float d, float lat)
        {
            if (latBase != null) lat += latBase(d);
            if (raw) return lat;
            KaidoMeshBuilder.WidenAt(strip, d, out float e, out float sh, out int side);
            float l = KaidoMeshBuilder.MapLat(lat, e, sh, side, edgeMode);
            if (edgeMode) { KaidoMeshBuilder.BayAt(strip, d, out float bl, out float br); l += l < 0f ? -bl : br; }   // 縁に付く線はバスベイのふくらみにも沿う
            if (SkipTaper) return l;   // 並びの式で出した横位置はその場所の実際の位置
            KaidoMeshBuilder.TaperAt(strip, d, out float tp, out float hf);
            return KaidoMeshBuilder.MapTaper(l, tp, hf, edgeMode);   // 幅の変わる区間も
        }

        /// <summary>写さずにそのままの横位置で引く線（右左折車線の境の線）。</summary>
        public static void LineRaw(Builder b, List<Sample> strip, float from, float to, float lat, float w, float lift)
        {
            raw = true;
            try { Line(b, strip, from, to, lat, w, lift, 0); } finally { raw = false; }
        }

        static Vector3[] Row(List<Sample> strip, float lat)
        {
            // 右左折車線で広がった所は、横位置を広がった車線の並びに写す（raw なら写さない、edgeMode なら縁に付く線として）
            // latBase（距離で移る線）があるときは使い回さない
            float keyLat = Mathf.Round(lat * 1000f) / 1000f + (raw ? 100000f : edgeMode ? 200000f : 0f) + (SkipTaper ? 400000f : 0f);
            var key = (strip, keyLat);
            if (latBase == null && rows.TryGetValue(key, out var row)) return row;
            // 折り返しは路面の縁と同じ関数で切る（切らずに通す継ぎ目の向こうの帯もつないだ 1 本の線で）
            row = KaidoMeshBuilder.UnfoldedRow(strip, sk =>
            {
                float lk = latBase != null ? lat + latBase(sk.distance) : lat;
                float l = raw ? lk : KaidoMeshBuilder.MapLat(lk, sk.extra, sk.inShift, sk.inSide, edgeMode);
                if (!raw && edgeMode) l += l < 0f ? -sk.bayL : sk.bayR;   // 縁に付く線はバスベイのふくらみにも沿う
                if (!raw && !SkipTaper) l = KaidoMeshBuilder.MapTaper(l, sk.taper, sk.half, edgeMode);
                return sk.pos + sk.right * l;
            });
            if (latBase == null) rows[key] = row;
            return row;
        }

        static Vector3 RowAt(List<Sample> strip, Vector3[] row, float d)
        {
            int n = strip.Count;
            if (d <= strip[0].distance) return row[0] + strip[0].forward * (d - strip[0].distance);
            if (d >= strip[n - 1].distance) return row[n - 1] + strip[n - 1].forward * (d - strip[n - 1].distance);
            int lo = 0, hi = n - 1;
            while (hi - lo > 1) { int mid = (lo + hi) / 2; if (strip[mid].distance <= d) lo = mid; else hi = mid; }
            return Vector3.Lerp(row[lo], row[hi], Mathf.InverseLerp(strip[lo].distance, strip[hi].distance, d));
        }

        /// <summary>道路を横切る帯（停止線）。1 枚。</summary>
        static void Bar(Builder b, List<Sample> strip, float center, float w, float latA, float latB, float lift)
        {
            KaidoMeshBuilder.Interpolate(strip, center, out var pos, out var fwd, out var right, out var up);
            Vector3 c = pos + up * lift;
            latA = Map(strip, center, latA); latB = Map(strip, center, latB);
            if (Share != null)
            {
                // 取り分（近すぎる道との中間の線）までに切る
                Vector2 sh = ShareSpan(center - w * 0.5f, center + w * 0.5f);
                float lo = Mathf.Max(Mathf.Min(latA, latB), sh.x), hi = Mathf.Min(Mathf.Max(latA, latB), sh.y);
                if (hi - lo < 0.1f) return;
                if (latA <= latB) { latA = lo; latB = hi; } else { latA = hi; latB = lo; }
            }
            b.Quad(c + right * latA - fwd * (w * 0.5f), c + right * latA + fwd * (w * 0.5f),
                   c + right * latB + fwd * (w * 0.5f), c + right * latB - fwd * (w * 0.5f), up, 0);
        }

        /// <summary>横断歩道。進行方向に平行な縞を幅いっぱいに並べる（日本式、側線なし）。縞 1 本 = 四角形 1 枚。</summary>
        /// <summary>
        /// 分離帯の切れ目を渡る横断歩道の縞。四隅 a0（片方の縁・手前）、b0（もう片方の縁・手前）、a1・b1（奥）の間に、
        /// 進む向きに平行な縞を、上下線の縞と同じ間隔で並べる（2 本が平行でなくても縁から縁まで）。
        /// </summary>
        public static void MedianCrosswalkQuad(Builder b, Vector3 a0, Vector3 b0, Vector3 a1, Vector3 b1, float lift, KaidoNetwork.IntersectionSettings x)
        {
            float width = (Vector3.Distance(a0, b0) + Vector3.Distance(a1, b1)) * 0.5f;
            float period = x.crosswalkStripeWidth + x.crosswalkStripeGap;
            int count = Mathf.FloorToInt((width + x.crosswalkStripeGap) / period);
            if (count < 1) return;
            float total = count * period - x.crosswalkStripeGap;
            float t0 = (width - total) * 0.5f / Mathf.Max(0.01f, width), tw = x.crosswalkStripeWidth / Mathf.Max(0.01f, width), tp = period / Mathf.Max(0.01f, width);
            Vector3 up = Vector3.up * lift;
            for (int i = 0; i < count; i++)
            {
                float s0 = t0 + i * tp, s1 = s0 + tw;
                b.Quad(Vector3.Lerp(a0, b0, s0) + up, Vector3.Lerp(a1, b1, s0) + up, Vector3.Lerp(a1, b1, s1) + up, Vector3.Lerp(a0, b0, s1) + up, Vector3.up, 0);
            }
        }

        /// <summary>分離帯の切れ目を渡る横断歩道の縞（中心 C、向き dir、横 right の帯 [-inner, inner] を d0..d1）。height は距離 → 路面の高さ。</summary>
        public static void MedianCrosswalk(Builder b, Vector3 C, Vector3 dir, Vector3 right, float d0, float d1, float inner, float lift,
            KaidoNetwork.IntersectionSettings x, System.Func<float, float> height)
        {
            float period = x.crosswalkStripeWidth + x.crosswalkStripeGap, hw = x.crosswalkStripeWidth * 0.5f;
            int count = Mathf.FloorToInt((inner * 2f + x.crosswalkStripeGap) / period);
            if (count < 1) return;
            float total = count * period - x.crosswalkStripeGap;
            float lat0 = -total * 0.5f + hw;
            for (int i = 0; i < count; i++)
            {
                float lat = lat0 + i * period;
                Vector3 P(float d, float l) { var v = C + dir * d + right * l; v.y = height(d) + lift; return v; }
                b.Quad(P(d0, lat - hw), P(d1, lat - hw), P(d1, lat + hw), P(d0, lat + hw), Vector3.up, 0);
            }
        }

        static void Crosswalk(Builder b, List<Sample> strip, float from, float to, float half, float lift, KaidoNetwork.IntersectionSettings x, float cap = float.MaxValue)
        {
            if (to - from < 0.1f) return;
            KaidoMeshBuilder.WidenAt(strip, (from + to) * 0.5f, out float wide, out _, out _);
            KaidoMeshBuilder.TaperAt(strip, (from + to) * 0.5f, out float tp, out _);
            half = Mathf.Min(half + wide + tp, cap);   // 右左折車線・幅の変化で広がった所は広がった幅いっぱいに。継ぎ目は両側の狭い方の幅（cap）まで
            float period = x.crosswalkStripeWidth + x.crosswalkStripeGap;
            int count = Mathf.Max(1, Mathf.FloorToInt((half * 2f + x.crosswalkStripeGap) / period));
            float total = count * period - x.crosswalkStripeGap;
            float lat0 = -total * 0.5f + x.crosswalkStripeWidth * 0.5f;
            float hw = x.crosswalkStripeWidth * 0.5f;
            // 縞は自分の帯の上だけに置く。近すぎる道と縁を切り合った所では取り分（中間の線）までに切る（相手の横断歩道と重ねない）
            Vector2 share = ShareSpan(from, to);
            int steps = 1;   // 縞は前後に分けない（分けると点ごとの横の向きの違いで潜る所が出る。坂の継ぎ目は両側が半分ずつ描くので浮かない）
            for (int s = 0; s < steps; s++)
            {
                float da = Mathf.Lerp(from, to, (float)s / steps), db = Mathf.Lerp(from, to, (float)(s + 1) / steps);
                KaidoMeshBuilder.Interpolate(strip, da, out var p0, out _, out var r0, out var u0);
                KaidoMeshBuilder.Interpolate(strip, db, out var p1, out _, out var r1, out var u1);
                for (int i = 0; i < count; i++)
                {
                    float lat = lat0 + i * period;
                    float la = Mathf.Max(lat - hw, share.x), lb = Mathf.Min(lat + hw, share.y);
                    if (lb - la < 0.1f) continue;
                    Vector3 a = p0 + r0 * la + u0 * lift, bb = p1 + r1 * la + u1 * lift;
                    Vector3 c = p1 + r1 * lb + u1 * lift, d = p0 + r0 * lb + u0 * lift;
                    b.Quad(a, bb, c, d, u0, 0);
                }
            }
        }

        /// <summary>道に沿った距離 d、横の位置 lat（中心からのずれ off を足す）の路面上の点。路面と同じ写し方。</summary>
        static Vector3 OnRoad(List<Sample> strip, float half, float d, float lat, float off, float lift, out Vector3 up)
        {
            KaidoMeshBuilder.Interpolate(strip, d, out var p, out _, out var r, out up);
            Vector3 q = p + r * (Map(strip, d, lat) + off);
            q.y = SurfaceY(strip, half, d, q) + lift;   // 高さは路面の三角形から（文字と同じ。ねじれた路面で帯の補間だと潜る）
            return q;
        }

        /// <summary>◇（白い枠線のひし形）。4 枚の四角形。</summary>
        static void Diamond(Builder b, List<Sample> strip, float center, float lat, float half, float lift, KaidoNetwork.IntersectionSettings x)
        {
            float L = x.diamondLength * 0.5f, W = x.diamondWidth * 0.5f, t = x.diamondLineWidth;
            // 枠線の太さ t を均一にする: ひし形の 4 辺は中心から等距離 d なので、内側は一律 (d - t) / d 倍
            float d = L * W / Mathf.Sqrt(L * L + W * W);
            float k = Mathf.Max(0.05f, (d - t) / d);
            // 頂点は（道に沿った距離, 横）で持ち、辺を 0.5m 以下に分けて点ごとに路面と同じ写し方で置く（坂の頂上・谷で浮かない・潜らない）
            var outer = new[] { new Vector2(L, 0f), new Vector2(0f, W), new Vector2(-L, 0f), new Vector2(0f, -W) };
            int steps = Mathf.Max(1, Mathf.CeilToInt(Mathf.Sqrt(L * L + W * W) / 0.5f));
            for (int e = 0; e < 4; e++)
            {
                Vector2 o0 = outer[e], o1 = outer[(e + 1) % 4];
                for (int s = 0; s < steps; s++)
                {
                    Vector2 a = Vector2.Lerp(o0, o1, (float)s / steps), bb = Vector2.Lerp(o0, o1, (float)(s + 1) / steps);
                    Vector3 A = OnRoad(strip, half, center + a.x, lat, a.y, lift, out var up), B = OnRoad(strip, half, center + bb.x, lat, bb.y, lift, out _);
                    Vector3 BI = OnRoad(strip, half, center + bb.x * k, lat, bb.y * k, lift, out _), AI = OnRoad(strip, half, center + a.x * k, lat, a.y * k, lift, out _);
                    b.Quad(A, B, BI, AI, up, 0);
                }
            }
        }
    }
}
