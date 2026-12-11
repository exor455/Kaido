using System.Collections.Generic;
using System.IO;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;
using Builder = KaidoTool.Editor.KaidoMeshBuilder.Builder;
using Sample = KaidoTool.Editor.KaidoMeshBuilder.Sample;
using RT = KaidoTool.KaidoNetwork.RoadsideType;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 沿道の構造物（防護柵・縁石・歩道など）を、断面を道路に沿って押し出して 1 枚のメッシュにする。
    /// プレハブを並べないので GameObject とドローコールが増えない（色ごとに 1 サブメッシュ）。
    /// 断面の x は線から道路の外側向き、y は路面からの高さ。寸法は防護柵の設置基準・道路構造令に合わせた低ポリ。
    /// </summary>
    public static class KaidoRoadside
    {
        const float Base = -0.15f;   // 路面より少し下まで伸ばして隙間を出さない

        /// <summary>
        /// 沿道の線を生成する。strips は区画線と同じく交差点の手前で止めたストリップ（splines がその区間番号）。
        /// 線の範囲は区間の全長に対する割合なので、距離に直してストリップの範囲に切り詰める（交差点の中には入らない）。
        /// </summary>
        // 歩道の縁石の高さ（車道面から）。セミフラット: 歩道面 +0.05、縁石 +0.15
        public const float CurbTop = 0.15f, WalkTop = 0.05f;
        public const float DrivewayCurbTop = 0.05f;   // 車両乗入れ部
        public const float CrossingCurbTop = 0.02f;   // 横断歩道の接続部

        /// <summary>区間 spline の、縁石を下げる範囲（ストリップ距離）。横断歩道の接続部（両側）。Generator が埋める。</summary>
        public static System.Func<int, List<(float a, float b, float top)>> LoweredRanges;

        /// <summary>
        /// 交差点の角で、歩道の帯（その側の沿道の線）を枝の端から何 m で切るか。キー: (区間, 終点側か, 区間の左か)。
        /// 交差点の切り口（trim）より手前で切る組だけ入っている。Generator が ComputeWalkCuts で埋める。
        /// </summary>
        public static Dictionary<(int spline, bool end, bool left), float> WalkCuts;

        /// <summary>
        /// 点で立つ物（電柱・街路樹・照明など、層 0）を切る距離。街区の角 Q までの切り詰めだけ（坂の角で角の歩道を延ばした分は切らない。
        /// 延ばした分も歩道は角の歩道として続き、縁石側の高さは直線の歩道と同じなので、そのまま立てられる）。ComputeWalkCuts が埋める。
        /// </summary>
        public static Dictionary<(int spline, bool end, bool left), float> StandCuts;
        /// <summary>角の歩道が街区の角 Q まで受け持てなかった枝の組（区間が短く、切り詰めが区間の半分で止まった）。その先で重なる分は直線の歩道どうしが突き合わせる。</summary>
        public static HashSet<(int a, int b)> ShortPairs;

        /// <summary>Generator が沿道を作る間だけ: 区間ごとの切り詰めていないストリップ。角の歩道の端（EdgePoint）を直線の歩道と同じ補間で決める。</summary>
        public static List<Sample>[] CenterStrips;

        /// <summary>
        /// 沿道の線 r の、縁石を下げる範囲（ストリップ距離）: 横断歩道の接続部（区間の両側）と、同じ側・同じ層に描いた乗入れ部。
        /// 層 0 の物だけ（外の層は車道に面しない）。
        /// </summary>
        static List<(float a, float b, float top)> LowRanges(KaidoNetwork net, KaidoNetwork.SideLine r, float len)
        {
            var low = new List<(float a, float b, float top)>();
            if (r.layer != 0) return low;
            if (LoweredRanges != null) low.AddRange(LoweredRanges(r.spline));
            foreach (var d in net.sideLines)
                if (d != null && d.type == RT.Driveway && d.spline == r.spline && d.left == r.left && d.layer == r.layer)
                    low.Add((Mathf.Min(d.from, d.to) * len, Mathf.Max(d.from, d.to) * len, DrivewayCurbTop));
            return low;
        }

        /// <summary>縁石の線 r が距離 d（区間の距離）で下げてある（乗り入れ・横断歩道の所と前後のすりつけ）か。LowRanges と同じ規則。</summary>
        public static bool CurbLowAt(KaidoNetwork net, KaidoNetwork.SideLine r, float d)
        {
            float len = net.splineContainer.Splines[r.spline].GetLength();
            foreach (var l in LowRanges(net, r, len)) if (d >= l.a - Ramp && d <= l.b + Ramp) return true;
            return false;
        }

        public static void Build(KaidoNetwork net, List<List<Sample>> strips, List<int> splines, List<float> widths,
            Builder b, List<Material> mats)
        {
            var col = ColliderOut;
            Build(net, strips, splines, widths, null, sp => (b, mats, col));
        }

        /// <summary>
        /// 区間ごとに出力先を分ける版（部分再生成用）。only にある区間の沿道だけを作り、target(区間) が返す組み立て台・マテリアル・当たり判定へ出す。
        /// 歩道の突き合わせ相手は only に無い区間も含めて全部見る。
        /// </summary>
        public static void Build(KaidoNetwork net, List<List<Sample>> strips, List<int> splines, List<float> widths,
            HashSet<int> only, System.Func<int, (Builder b, List<Material> mats, Builder col)> target)
        {
            var bySpline = new Dictionary<int, int>();
            for (int si = 0; si < splines.Count; si++) bySpline[splines[si]] = si;
            var container = net.splineContainer;
            var edges = Edges(net, strips, splines, widths);
            lastEdges = edges;   // 交差点の角の歩道（BuildNodes）が、幅が自動の歩道の端の幅を同じ相手で決めるために残す
            var savedCol = ColliderOut;
            var poles = new List<PoleRun>();
            var standPoles = new List<(Vector3 p, float top, float r)>();
            walkNet = net;
            try
            {
            foreach (var r in net.sideLines)
            {
                if (r == null || !bySpline.TryGetValue(r.spline, out int si)) continue;
                bool emit = only == null || only.Contains(r.spline);
                // 電柱は電線を道路網全体でつなぐので、作らない区間の分も柱の位置だけは集める（支線がよける道路照明・カーブミラーの柱も）
                if (!emit && r.type != RT.UtilityPole && r.type != RT.StreetLight && r.type != RT.CurveMirror) continue;
                var strip = strips[si];
                if (strip == null || strip.Count < 2) continue;
                if (r.type == RT.Driveway || r.type == RT.Prefab || r.type == RT.StreetTree) continue;   // 乗入れ部は縁石を下げる範囲。プレハブと街路樹の木は KaidoAttachments が並べる（街路樹の植えますは歩道を作るときに穴を開ける）
                float len = container.Splines[r.spline].GetLength();
                float half = widths[si] * 0.5f;
                int sgn = r.left ? -1 : 1;
                KaidoMeshBuilder.ShiftSide = sgn;   // 右左折車線で道が広がった所は、沿道もその分外へ
                if (r.type == RT.BusStop)
                {
                    // バス停の標識は層の外へ積まない。位置は KaidoBusBays.SignSpot（歩道があればその上）で 1 本
                    var (bb, bmats, bcol) = target(r.spline);
                    ColliderOut = bcol; lastMats = bmats;
                    var bCoverB = Snap(bb); var bCoverC = Snap(bcol);
                    try
                    {
                        if (KaidoBusBays.SignSpot(net, r, strip, len, half, out float bd, out float bx, out _, out _))
                            BusSign(bb, strip, bd, sgn * (half + bx), r.left ? +1 : -1, SubOf(bmats, MaterialOf(r)), bmats);
                    }
                    finally { CoverApply(net, r, bb, bCoverB, bcol, bCoverC); }
                    continue;
                }
                // 層の基準（道路の縁からの距離）ごとに分けて作る。基準になる物が無い所には出さない
                foreach (var piece in KaidoSideLines.Bases(net, r.spline, r.left, r.layer, Mathf.Min(r.from, r.to), Mathf.Max(r.from, r.to)))
                foreach (var (pa, pb) in OnDeck(net, r, piece.base_ + r.offset, piece.a * len, piece.b * len, len))   // 橋の範囲では床版の上（欄干の内側）の物だけ
                {
                float from = Mathf.Max(pa, strip[0].distance), to = Mathf.Min(pb, strip[strip.Count - 1].distance);
                // 交差点の角で歩道の帯どうしが重なる所（鋭角）は、角の歩道に譲って手前で切る（ComputeWalkCuts）
                var lineCuts = r.layer == 0 && StandCuts != null && StandsAt(r.type, out _, out _) ? StandCuts : WalkCuts;
                if (lineCuts != null)
                {
                    if (lineCuts.TryGetValue((r.spline, false, r.left), out float c0)) from = Mathf.Max(from, c0);
                    if (lineCuts.TryGetValue((r.spline, true, r.left), out float c1)) to = Mathf.Min(to, len - c1);
                }
                if (to - from < 0.3f) continue;
                float off = piece.base_ + r.offset;   // 道路の縁から線までの距離
                if (StandsAt(r.type, out float px, out float pr)) off = KaidoStandPlace.ClearOfLines(net, r.spline, r.left, from, to, off + px, pr, r, r.type == RT.StreetLight ? StreetLightTop : 0f) - px;   // 点で立つ物は同じ所の柵・植え込みなどの外へ（道路照明は電柱の通信線の帯も）
                if (r.type == RT.StreetLight || r.type == RT.CurveMirror)
                {
                    // 支線がよける柱（AddType と同じ位置: 道路照明は MidDs、カーブミラーは MirrorD の道路の縁から 0.3m 外）
                    float lat0 = sgn * (half + off);
                    var sds = r.type == RT.StreetLight ? OffWalk(strip, MidDs(from, to, r.size > 0f ? r.size : 30f), lat0, from, to) : new List<float> { MirrorD(strip, from, to, lat0, sgn) };
                    foreach (float d in sds)
                    {
                        if (float.IsNaN(d)) continue;
                        KaidoMeshBuilder.Interpolate(strip, d, out var sp0, out _, out var sr0, out _);
                        standPoles.Add((sp0 + sr0 * (lat0 + (r.type == RT.CurveMirror ? sgn * 0.3f : 0f)), r.type == RT.StreetLight ? StreetLightTop : 3.2f, pr));
                    }
                    if (!emit) continue;
                }
                if (r.type == RT.UtilityPole)
                {
                    float spacing = r.size > 0f ? r.size : 35f;
                    poles.Add(new PoleRun { spline = r.spline, emit = emit, tops = PoleTops(strip, from, to, sgn * (half + off), sgn, spacing, out var pds), s = -sgn, strip = strip, lat = sgn * (half + off) + sgn * 0.3f, ds = pds, net = net });
                    if (!emit) continue;
                }
                var (b, mats, colOut) = target(r.spline);
                ColliderOut = colOut;
                lastMats = mats;
                var coverB = Snap(b); var coverC = Snap(colOut);
                noseHalf = half;
                try
                {
                int sub = SubOf(mats, MaterialOf(r));
                if (r.type == RT.Sidewalk || r.type == RT.Curb)
                {
                    var low = LowRanges(net, r, len);
                    if (r.type == RT.Curb)
                    {
                        // 縁石単品: 歩道と同じ所で下げる（12）。同じ所に歩道があれば、そこは歩道の側が縁石付きの歩道として作る
                        foreach (var cp in KaidoSideLines.SplitBy(from, to, KaidoSideLines.Paired(net, r, RT.Sidewalk), len))
                        {
                            if (cp.inside) continue;
                            CurbRanges(b, strip, cp.a, cp.b, sgn * (half + off), sgn, sub, low);
                        }
                        continue;
                    }
                    pits = TreePits(net, r, len, off, AutoWidth(r) ? 2.5f : SidewalkWidth(r));
                    // 同じ所に縁石の線がある範囲は縁石付きの歩道、無い範囲は段差の無い歩道面だけ
                    float walkFrom = from, walkTo = to;
                    foreach (var cp in KaidoSideLines.SplitBy(walkFrom, walkTo, KaidoSideLines.Paired(net, r, RT.Curb), len))
                    {
                    from = cp.a; to = cp.b;
                    noCurb = !cp.inside;
                    if (AutoWidth(r))
                    {
                        // 幅が自動: 向かいの車道（の歩道）まで埋める。向かいが無ければ 2.5m。上下線の間に置けば中央分離帯になる
                        var lim = OuterLimit(net, edges, strip, r.spline, sgn, half + Mathf.Max(0f, off), AutoMaxWidth, true);
                        walkOuter = LevelOuter(d => { var o = lim(d); if (!o.joined && o.w > 2.5f) { o.w = 2.5f; o.road = false; } return o; },   // 2.5m で止めた所は車道に届かない
                            strip, sgn * (half + off), sgn, AutoMaxWidth, walkFrom, walkTo);
                        // 横断歩道の所では切る（分離帯の切れ目は交差点側で舗装し、横断歩道の縞を通す）。手前の短い残りも作らない
                        var cuts = new List<(float a, float b)>();
                        var keepLow = new List<(float a, float b, float top)>();
                        // 切る線は横断歩道の帯の両端（上下線とも同じ線。区間ごとの距離で切ると、斜めの横断歩道・開いていく上下線で両側のノーズがずれて縁石が切れる）
                        var edgeAt = KaidoWalkBands.OnStrip(strip, sgn * (half + Mathf.Max(0f, off)));
                        foreach (var l in low)
                        {
                            if (Mathf.Abs(l.top - CrossingCurbTop) >= 1e-3f) { keepLow.Add(l); continue; }
                            cuts.Add(walkNet != null && KaidoWalkBands.CutAt(walkNet, edgeAt, l.a - 0.3f, l.b + 0.3f, KaidoWalkBands.Margin - 0.3f, out float ca, out float cb) ? (ca, cb) : (l.a - 0.3f, l.b + 0.3f));
                        }
                        cuts.Sort((p, q) => p.a.CompareTo(q.a));
                        float s0 = strip[0].distance, s1 = strip[strip.Count - 1].distance;
                        var pieces = new List<(float a, float b, bool noseA, bool noseB)>();
                        float cur = from; bool curNose = Mathf.Abs(from - s0) < 0.01f;
                        foreach (var c2 in cuts)
                        {
                            if (c2.a - cur >= 1.5f) pieces.Add((cur, Mathf.Min(c2.a, to), curNose, c2.a < to));
                            if (c2.b > cur) { cur = c2.b; curNose = true; }
                        }
                        if (to - cur >= 1.5f) pieces.Add((cur, to, curNose, Mathf.Abs(to - s1) < 0.01f));
                        var outerFn = walkOuter;
                        // ノーズの半径 = 縁石の内側から中間線まで（向かいと突き合わせていないときは丸めない）
                        float NoseR(float d) { var o = outerFn(d); return o.joined ? 0.18f + o.w : 0f; }
                        float lat = half + off;
                        int wsub = WalkSub(mats, r, sub);
                        foreach (var pc in pieces)
                        {
                            float ra = pc.noseA ? NoseR(pc.a) : 0f, rb = pc.noseB ? NoseR(pc.b) : 0f;
                            float a2 = pc.a + ra, b2 = pc.b - rb;
                            if (b2 - a2 < 0.5f) continue;
                            walkOuter = outerFn;
                            SidewalkRanges(b, strip, a2, b2, sgn * lat, sgn, AutoMaxWidth, sub, wsub, keepLow);
                            walkOuter = null;
                            if (ra > 0.2f) Nose(b, strip, a2, true, lat, sgn, ra, sub, wsub);
                            if (rb > 0.2f) Nose(b, strip, b2, false, lat, sgn, rb, sub, wsub);
                        }
                    }
                    else
                    {
                        walkOuter = LevelOuter(OuterLimit(net, edges, strip, r.spline, sgn, half + Mathf.Max(0f, off), SidewalkWidth(r)), strip, sgn * (half + off), sgn, SidewalkWidth(r), walkFrom, walkTo);
                        SidewalkRanges(b, strip, from, to, sgn * (half + off), sgn, SidewalkWidth(r), sub, WalkSub(mats, r, sub), low);
                    }
                    }
                    walkOuter = null;
                    noCurb = false;
                    pits = null;
                    continue;
                }
                if (r.type == RT.CenterPole)
                {
                    KaidoMeshBuilder.ShiftSide = 0;
                    CenterPoles(b, net, strip, r, from, to, sub, mats);
                    continue;
                }
                if (r.type == RT.Chevron)
                {
                    Chevrons(b, net, strip, r, from, to, sgn * (half + off), sgn, sub, mats);
                    continue;
                }
                if (Fence(r.type))
                {
                    // 柵は横断歩道の歩く帯の所で切る（端はそれぞれの切れ目で普通の端）
                    foreach (var (fa, fb) in KaidoWalkBands.Open(net, KaidoWalkBands.OnStrip(strip, sgn * (half + off)), from, to))
                    {
                        AddType(b, strip, fa, fb, sgn * (half + off), sgn, r, sub, false, mats);
                        ColliderFor(r, strip, fa, fb, sgn * (half + off), sgn, false);
                    }
                    continue;
                }
                AddType(b, strip, from, to, sgn * (half + off), sgn, r, sub, false, mats);
                ColliderFor(r, strip, from, to, sgn * (half + off), sgn, false);
                }
                finally { noseHalf = -1f; CoverApply(net, r, b, coverB, colOut, coverC); }
                }
            }
            // 路面の塗りの中央線のポール（区間ごと。沿道の線と同じ形・色）
            foreach (var p in net.roadPaints)
            {
                if (p == null || p.target != KaidoNetwork.PaintTarget.CenterPole || !bySpline.TryGetValue(p.spline, out int pi)) continue;
                if (only != null && !only.Contains(p.spline)) continue;
                var pstrip = strips[pi];
                if (pstrip == null || pstrip.Count < 2) continue;
                float plen = container.Splines[p.spline].GetLength();
                float pfrom = Mathf.Max(Mathf.Min(p.from, p.to) * plen, pstrip[0].distance), pto = Mathf.Min(Mathf.Max(p.from, p.to) * plen, pstrip[pstrip.Count - 1].distance);
                if (pto - pfrom < 0.3f) continue;
                var (pb, pmats, pcol) = target(p.spline);
                ColliderOut = pcol;
                KaidoMeshBuilder.ShiftSide = 0;
                int psub = SubOf(pmats, MaterialOf(KaidoNetwork.SideLine.Create(RT.CenterPole, p.spline, false)));
                PaintPoles(pb, net, pstrip, p.spline, pfrom, pto, p.size > 0.5f ? p.size : 3f, psub, pmats);
            }
            // 近すぎる道と重なりの中間で縁を切った所: 切った縁に沿って中央の仕切り（橋の中央の壁と同じ断面。橋の上も同じ）を 1 本（KaidoClearance.Divider）
            for (int si = 0; si < splines.Count; si++)
            {
                int s = splines[si];
                if (only != null && !only.Contains(s)) continue;
                if (strips[si] == null || strips[si].Count < 2) continue;
                List<Sample> dstrip = null;
                foreach (int sgn in new[] { -1, 1 })
                {
                    var ranges = KaidoClearance.Divider(net, s, sgn < 0);
                    if (ranges.Count == 0) continue;
                    if (dstrip == null)
                    {
                        // 縁は口で全幅に戻す前の中間の線（KaidoClearance.Apply の middle。区間の帯の縁は口で全幅に戻してある）
                        dstrip = new List<Sample>();
                        foreach (var q0 in strips[si])
                        {
                            var q = q0;
                            KaidoClearance.Cut(net, s, q.distance, false, out float fl, out float fr);
                            KaidoClearance.Cut(net, s, q.distance, true, out float ml, out float mr);
                            q.bayL += fl - ml; q.bayR += fr - mr;
                            dstrip.Add(q);
                        }
                    }
                    var (db, dmats, dcol) = target(s);
                    ColliderOut = dcol;
                    var conc = KaidoPresets.FindPreset("Concrete", CurrentStyle);
                    int dsub = SubOf(dmats, conc != null ? conc : MaterialFor(new Color(0.55f, 0.55f, 0.53f)));
                    KaidoMeshBuilder.ShiftSide = sgn;   // 切った縁（バスベイと同じ縁の動き）に沿う
                    // 仕切りの高さ: 上端は両側の路面の高い方から、下端は低い方より下まで（高さの違う 2 本の段を覆い、高い側の車道に低く出ない）
                    var hstrip = new List<Sample>(dstrip.Count); var drop = new float[dstrip.Count];
                    for (int k = 0; k < dstrip.Count; k++)
                    {
                        var q = dstrip[k];
                        KaidoMeshBuilder.Interpolate(dstrip, q.distance, out var mp, out _, out var mr, out _);
                        Vector3 M = mp + mr * (sgn * widths[si] * 0.5f);
                        float hiY = M.y, loY = M.y;
                        if (Cover != null) foreach (float o in new[] { -0.3f, 0.3f }) { float y = Cover.Height(M + mr * o, Level); if (!float.IsNaN(y)) { hiY = Mathf.Max(hiY, y); loY = Mathf.Min(loY, y); } }
                        q.pos.y += hiY - M.y; drop[k] = hiY - loY;
                        hstrip.Add(q);
                    }
                    foreach (var (a, b2) in ranges)
                    {
                        float from = Mathf.Max(a, dstrip[0].distance), to = Mathf.Min(b2, dstrip[dstrip.Count - 1].distance);
                        if (to - from < 0.5f) continue;
                        float st = 0f;
                        for (int k = 0; k < dstrip.Count; k++) if (dstrip[k].distance >= from - 2f && dstrip[k].distance <= to + 2f) st = Mathf.Max(st, drop[k]);
                        var wall = new[] { DividerWall[0] - new Vector2(0f, st), DividerWall[1] - new Vector2(0f, st), DividerWall[2], DividerWall[3] };
                        Extrude(db, hstrip, from, to, sgn * widths[si] * 0.5f, sgn, wall, dsub, true);
                        ColBox(hstrip, from, to, sgn * widths[si] * 0.5f, sgn, -0.15f, 0.15f, wall[0].y, 0.60f);
                    }
                    KaidoMeshBuilder.ShiftSide = 0;
                    // 標示の無い枝 2 本の継ぎ目の面の上: 切り口の仕切りの端から、相手の枝の仕切りと落ち合う点（KaidoClearance.Joint）まで真っ直ぐに
                    foreach (bool atEnd in new[] { false, true })
                    {
                        float de = atEnd ? dstrip[dstrip.Count - 1].distance : dstrip[0].distance;
                        if (!KaidoClearance.Joint(net, s, sgn < 0, atEnd, out var J)) continue;
                        if (!ranges.Exists(q => atEnd ? q.b >= de - 0.05f : q.a <= de + 0.05f)) continue;
                        KaidoMeshBuilder.ShiftSide = sgn;
                        KaidoMeshBuilder.Interpolate(dstrip, de, out var mp, out _, out var mr, out var mu);
                        KaidoMeshBuilder.ShiftSide = 0;
                        Vector3 M = mp + mr * (sgn * widths[si] * 0.5f), dv = J - M; dv.y = 0f;
                        float L = dv.magnitude;
                        if (L < 0.05f) continue;
                        Vector3 fw = dv / L, rt = Vector3.Cross(Vector3.up, fw);
                        float over = -DividerWall[0].x;   // 両端とも隣の仕切りの中まで（折れる所の角に隙間を出さない）
                        var seg = new List<Sample> { new Sample { pos = M - fw * over, forward = fw, right = rt, up = Vector3.up, distance = 0f }, new Sample { pos = J + fw * over, forward = fw, right = rt, up = Vector3.up, distance = L + 2f * over } };
                        Extrude(db, seg, 0f, L + 2f * over, 0f, sgn, DividerWall, dsub, true, false);
                        ColBox(seg, 0f, L + 2f * over, 0f, sgn, -0.15f, 0.15f, DividerWall[0].y, 0.60f);
                    }
                }
            }
            // 電線: 道路網の電柱を、区間・交差点・線の切れ目をまたいでつなぐ（7）
            KaidoMeshBuilder.ShiftSide = 0;
            Wires(poles, target, standPoles);
            // 橋の範囲: 欄干・桁・橋脚
            Bridges(net, strips, splines, widths, only, target);
            }
            finally { ColliderOut = savedCol; noCurb = false; walkOuter = null; pits = null; KaidoMeshBuilder.ShiftSide = 0; walkNet = null; }
        }

        // ---- 橋 ----

        const float GirderDepth = 1.2f;   // 路面から桁の下まで
        const float PierSpacing = 25f;

        /// <summary>
        /// 区間の「橋の範囲」に、欄干（橋梁用防護柵。歩道があればその外縁）、桁（路面の下のコンクリートの箱）、
        /// 橋脚（25m おき、テレインまで。下を通る道路の上には立てない）を作る。
        /// </summary>
        static void Bridges(KaidoNetwork net, List<List<Sample>> strips, List<int> splines, List<float> widths,
            HashSet<int> only, System.Func<int, (Builder b, List<Material> mats, Builder col)> target)
        {
            var container = net.splineContainer;
            KaidoMeshBuilder.ShiftSide = 0;
            var geoms = new Dictionary<KaidoNetwork.Node, KaidoNodes.Geometry>();
            for (int si = 0; si < splines.Count; si++)
            {
                int s = splines[si];
                var seg = net.Segment(s);
                if (seg == null || seg.bridges == null || seg.bridges.Count == 0) continue;
                if (only != null && !only.Contains(s)) continue;
                // 切り詰めない帯（区間の端から端まで）。枝 2 本のつなぎ目の面の上も欄干と桁が続く。枝 3 本以上の交差点の手前で坂が終わるので、そこへは入らない
                var strip = KaidoMeshBuilder.SampleSpline(container.Splines[s], Matrix4x4.identity, net.minSegmentLength, net.maxSegmentLength, net.angleThreshold, 0f, 0f, net.SegmentMinRadius(s), null, KaidoMeshBuilder.FlattenHalf(net, s));
                KaidoGenerator.ApplyWidth(net, s, strip, container.Splines[s].GetLength());   // 幅の変わる区間なら欄干も縁に付いて動く
                KaidoClearance.Apply(net, s, strip);   // 近すぎる道との重なりの中間で切った縁にも
                if (strip == null || strip.Count < 2) continue;
                var (b, mats, colOut) = target(s);
                ColliderOut = colOut;
                float len = container.Splines[s].GetLength(), half = widths[si] * 0.5f;
                var rail = KaidoNetwork.SideLine.Create(RT.BridgeRail, s, false);
                int rsub = SubOf(mats, MaterialOf(rail));
                var conc = KaidoPresets.FindPreset("Concrete", CurrentStyle);
                int csub = SubOf(mats, conc != null ? conc : MaterialFor(new Color(0.55f, 0.55f, 0.53f)));
                foreach (var r in seg.bridges)
                {
                    float from = Mathf.Max(r.x * len, strip[0].distance), to = Mathf.Min(r.y * len, strip[strip.Count - 1].distance);
                    // 端の近く（1.5m 以内）で止まっている橋は、そこが枝 2 本のつなぎ目か行き止まりなら端まで伸ばす（隣の区間の橋と継ぎ目で途切れない）
                    if (from < 1.5f && ArmsAt(net, s, false) <= 2) from = strip[0].distance;
                    if (to > len - 1.5f && ArmsAt(net, s, true) <= 2) to = strip[strip.Count - 1].distance;
                    // 枝 3 本以上の交差点: 区間の橋は交差点の口（枝の切り口）で止める。口より交差点側へ入る橋なら、交差点の面が橋（BridgeFace。交差点の部品として作る）
                    foreach (bool end in new[] { false, true })
                    {
                        var jg = JunctionAt(net, s, end, geoms, out float trim);
                        if (jg == null) continue;
                        float mouth = end ? len - trim : trim;
                        if (end) to = Mathf.Min(to, mouth); else from = Mathf.Max(from, mouth);
                    }
                    if (to - from < 1f) continue;
                    bool jFrom = from <= strip[0].distance + 1e-3f && ArmsAt(net, s, false) == 2, jTo = to >= strip[strip.Count - 1].distance - 1e-3f && ArmsAt(net, s, true) == 2;   // 枝 2 本のつなぎ目まで続く
                    // 欄干: 左右。歩道（層 0）があればその外縁に
                    foreach (int sgn in new[] { -1, 1 })
                    {
                        float off = RailOff(net, s, sgn < 0, from, to, len);
                        rail.left = sgn < 0;
                        KaidoMeshBuilder.ShiftSide = sgn;
                        var open = KaidoClearance.Open(net, s, sgn < 0, from, to);   // 近すぎる道と縁を切り合った所（縁の向こうは相手の床版）には立てない
                        open = OffOtherDecks(net, s, strip, sgn * (half + off), open, geoms, len);   // 交差点の口の先で隣の枝の床版に載る所にも立てない
                        foreach (var (ra, rb) in open)
                        {
                            if (rb - ra < 0.3f) continue;
                            AddType(b, strip, ra, rb, sgn * (half + off), sgn, rail, rsub, false, mats);
                            ColliderFor(rail, strip, ra, rb, sgn * (half + off), sgn, false);
                        }
                        KaidoMeshBuilder.ShiftSide = 0;
                        // つなぎ目で折れていると、折れの外側で隣の区間の壁との間にくさび形の隙間ができる（桁が隠していた）。
                        // 外側の壁だけ、折れの二等分線までつなぎ目の先へ延ばす（内側は隣の壁と重なっていて、延ばすと車道へ出る）
                        foreach (bool end in new[] { false, true })
                        {
                            if (!(end ? jTo : jFrom)) continue;
                            if (!open.Exists(q => end ? q.b >= to - 1e-3f : q.a <= from + 1e-3f)) continue;
                            float ext = JointWallExt(net, s, end, sgn, half + off + 0.30f);
                            if (ext <= 0f) continue;
                            float a0 = end ? to : from - ext, a1 = end ? to + ext : from;
                            Extrude(b, strip, a0, a1, sgn * (half + off), sgn, BridgeWall(false), csub, true);
                            ColliderFor(rail, strip, a0, a1, sgn * (half + off), sgn, false);
                        }
                    }
                    // 桁: 路面の下に、上が幅いっぱい・下が少し狭い箱
                    // 枝 2 本のつなぎ目で隣の区間と折れていても隙間が出ないよう、桁はつなぎ目の先へ少し重ねる
                    float gFrom = jFrom ? from - 0.6f : from;
                    float gTo = jTo ? to + 0.6f : to;
                    // 近すぎる道と縁を切った区間（KaidoClearance）は、左右の半分ずつ、その側の縁に付けて押し出し、切った所では張り出さずに縁で止める（相手の桁と重ねない）
                    var openL = KaidoClearance.Open(net, s, true, gFrom, gTo); var openR = KaidoClearance.Open(net, s, false, gFrom, gTo);
                    bool whole = openL.Count == 1 && openR.Count == 1 && openL[0].a <= gFrom && openL[0].b >= gTo && openR[0].a <= gFrom && openR[0].b >= gTo;
                    if (whole) Extrude(b, strip, gFrom, gTo, 0f, 1, new[] { new Vector2(-(half - 0.3f), -GirderDepth), new Vector2(half - 0.3f, -GirderDepth), new Vector2(half + 0.3f, -0.12f), new Vector2(-(half + 0.3f), -0.12f) }, csub, true);
                    else foreach (int sgn in new[] { -1, 1 })
                    {
                        KaidoMeshBuilder.ShiftSide = sgn;
                        float prev = gFrom;
                        foreach (var (oa, ob) in sgn < 0 ? openL : openR)
                        {
                            if (oa > prev) Extrude(b, strip, prev, oa, 0f, sgn, Girder(half, false), csub, true);
                            Extrude(b, strip, oa, ob, 0f, sgn, Girder(half, true), csub, true);
                            prev = ob;
                        }
                        if (gTo > prev) Extrude(b, strip, prev, gTo, 0f, sgn, Girder(half, false), csub, true);
                        KaidoMeshBuilder.ShiftSide = 0;
                    }
                    // 橋脚: 範囲の中を等間隔に。桁の下と真下の地面の間が PierClearance 以上の所だけ。
                    // 下の道路（車道＋路肩＋0.5m）の上に来るなら、橋に沿って前後へ間隔の半分までずらして外に出す。出せなければ立てない
                    int n = Mathf.Max(1, Mathf.FloorToInt((to - from) / PierSpacing));
                    float maxShift = Mathf.Max(0f, (to - from - 8f) / n) * 0.5f;
                    float colHalf = Mathf.Max(0.6f, half * 0.35f);
                    for (int k = 0; k <= n; k++)
                    {
                        float d0 = Mathf.Lerp(from + 4f, to - 4f, k / (float)n);
                        int fit = PierFit(net, s, strip, d0, colHalf, out var pos, out var fw, out float groundLocal);
                        if (fit == 1) continue;   // 地面との間が足りない
                        for (float sh = 0.5f; fit == 2 && sh <= maxShift + 1e-3f; sh += 0.5f)
                            foreach (float sg in new[] { 1f, -1f })
                            {
                                float d = d0 + sg * sh;
                                if (d < from + 1f || d > to - 1f) continue;
                                if (PierFit(net, s, strip, d, colHalf, out var p2, out var f2, out float g2) != 0) continue;
                                fit = 0; pos = p2; fw = f2; groundLocal = g2; break;
                            }
                        if (fit != 0) continue;
                        float topY = pos.y - GirderDepth;
                        Vector3 rt = Vector3.Cross(Vector3.up, fw);
                        float h = (topY - groundLocal) * 0.5f + 0.5f;
                        Vector3 c = new Vector3(pos.x, (topY + groundLocal - 1f) * 0.5f, pos.z);
                        BoxAt(b, c, rt, Vector3.up, fw, new Vector3(colHalf, h, 0.6f), csub);
                        BoxAt(b, new Vector3(pos.x, topY - 0.4f, pos.z), rt, Vector3.up, fw, new Vector3(half * 0.85f, 0.4f, 0.8f), csub);   // 頭の梁
                    }
                }
            }
            ColliderOut = null;
        }

        /// <summary>交差点 g の枝ごとの床版（中心線: 交差点の側から 1m おき 80m まで、半幅: 車道＋層 0 の歩道。左右別々に。hl = 中心線の向きで左、hr = 右）。</summary>
        static List<(List<Vector3> pts, float hl, float hr, KaidoNodes.Approach ap)> ArmDecks(KaidoNetwork net, KaidoNodes.Geometry g)
        {
            var sps = net.splineContainer.Splines;
            var res = new List<(List<Vector3> pts, float hl, float hr, KaidoNodes.Approach ap)>();
            foreach (var ap in g.approaches)
            {
                if (ap.arm.spline < 0 || ap.arm.spline >= sps.Count) continue;
                var sp = sps[ap.arm.spline]; float lo = sp.GetLength();
                var pts = new List<Vector3>();
                for (float x = 0f; x <= Mathf.Min(lo, 80f) + 1e-3f; x += 1f)
                {
                    float d = Mathf.Clamp(ap.arm.end ? lo - x : x, 0f, lo);
                    pts.Add((Vector3)sp.EvaluatePosition(sp.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Normalized)));
                }
                if (pts.Count < 2) continue;
                float w = net.SegmentMaxWidth(ap.arm.spline) * 0.5f;
                float hL = w + RailOff(net, ap.arm.spline, true, 0f, lo, lo), hR = w + RailOff(net, ap.arm.spline, false, 0f, lo, lo);
                res.Add((pts, ap.arm.end ? hR : hL, ap.arm.end ? hL : hR, ap));   // 終点の枝は区間と逆向きに並べるので左右が入れ替わる
            }
            return res;
        }

        /// <summary>
        /// 点 q（ローカル）が、skip でない枝の床版の上（縁の 5cm 内側より内、高さの差 1m 未満）か。
        /// edge なら、枝の口より先で床版の縁の上（縁から 10cm 以内）も含める（そこは枝の欄干が立つ所。交差点の面の欄干は立てない）。
        /// </summary>
        static bool OnArmDeck(Vector3 q, List<(List<Vector3> pts, float hl, float hr, KaidoNodes.Approach ap)> bands, KaidoNodes.Approach skip, bool edge = false)
        {
            foreach (var (pts, hl, hr, ap) in bands)
            {
                if (ap == skip) continue;
                float run = 0f;
                for (int k = 0; k + 1 < pts.Count; k++)
                {
                    Vector3 a = pts[k], c = pts[k + 1];
                    Vector2 ab = new Vector2(c.x - a.x, c.z - a.z), aq = new Vector2(q.x - a.x, q.z - a.z);
                    float u = Mathf.Clamp01(Vector2.Dot(aq, ab) / Mathf.Max(1e-6f, ab.sqrMagnitude));
                    Vector3 m = Vector3.Lerp(a, c, u);
                    float dist = new Vector2(q.x - m.x, q.z - m.z).magnitude;
                    float oh = ab.x * aq.y - ab.y * aq.x > 0f ? hl : hr;   // 上から見て中心線の左か右か
                    if (Mathf.Abs(q.y - m.y) < 1f && (dist < oh - 0.05f || (edge && dist < oh + 0.1f && run + u * ab.magnitude > ap.trim + 0.05f))) return true;
                    run += ab.magnitude;
                }
            }
            return false;
        }

        /// <summary>帯 strip の横 lat の線の a..b のうち、on（その点）が真の所の範囲（0.1m 刻み）。</summary>
        static List<(float a, float b)> Covered(List<Sample> strip, float lat, float a, float b, System.Func<Vector3, bool> on)
        {
            var res = new List<(float a, float b)>();
            float start = float.NaN, prev = a;
            int n = Mathf.Max(1, Mathf.CeilToInt((b - a) / 0.1f));
            for (int k = 0; k <= n; k++)
            {
                float d = Mathf.Lerp(a, b, k / (float)n);
                KaidoMeshBuilder.Interpolate(strip, d, out var p, out _, out var r, out _);
                bool c = on(p + r * lat);
                if (c && float.IsNaN(start)) start = k == 0 ? a : (prev + d) * 0.5f;
                if (!c && !float.IsNaN(start)) { res.Add((start, (prev + d) * 0.5f)); start = float.NaN; }
                prev = d;
            }
            if (!float.IsNaN(start)) res.Add((start, b));
            return res;
        }

        /// <summary>範囲 open から範囲 cut を除く。</summary>
        static List<(float a, float b)> Subtract(List<(float a, float b)> open, List<(float a, float b)> cut)
        {
            foreach (var (ca, cb) in cut)
            {
                var res = new List<(float a, float b)>();
                foreach (var (a, b) in open)
                {
                    if (b <= ca || a >= cb) { res.Add((a, b)); continue; }
                    if (a < ca) res.Add((a, ca));
                    if (b > cb) res.Add((cb, b));
                }
                open = res;
            }
            return open;
        }

        /// <summary>
        /// 欄干の線（区間 s の帯の横 lat）の範囲 open から、枝 3 本以上の交差点の口から外へ、ほかの枝の床版（車道＋層 0 の歩道。高さの差 1m 未満）の上に載る所を外す。
        /// 鋭い角で隣の枝と床版が重なる所では、欄干は重なりを抜けた所（床版の外の縁）から立てる（相手の歩道・車道を横切らない）。
        /// </summary>
        static List<(float a, float b)> OffOtherDecks(KaidoNetwork net, int s, List<Sample> strip, float lat, List<(float a, float b)> open,
            Dictionary<KaidoNetwork.Node, KaidoNodes.Geometry> geoms, float len)
        {
            foreach (bool end in new[] { false, true })
            {
                var g = JunctionAt(net, s, end, geoms, out float trim);
                if (g == null) continue;
                var bands = ArmDecks(net, g);
                var own = g.approaches.Find(ap => ap.arm.spline == s && ap.arm.end == end);
                // 口から外へ、相手の床版を抜けるまで
                float mouth = end ? len - trim : trim, cut = mouth;
                for (float x = 0f; x <= 60f; x += 0.1f)
                {
                    float d = mouth + (end ? -x : x);
                    if (d < strip[0].distance || d > strip[strip.Count - 1].distance) break;
                    KaidoMeshBuilder.Interpolate(strip, d, out var p, out _, out var r, out _);
                    if (!OnArmDeck(p + r * lat, bands, own)) break;
                    cut = d;
                }
                if (Mathf.Abs(cut - mouth) > 1e-3f) open = Subtract(open, new List<(float a, float b)> { (Mathf.Min(mouth, cut), Mathf.Max(mouth, cut)) });
            }
            return open;
        }

        /// <summary>
        /// 桁の片側（x は外向き）: 中心から、下は縁の 0.3m 内側まで。open なら上は縁の 0.3m 外まで張り出す。
        /// 近すぎる道と縁を切り合った側（open でない）は張り出さず、上も中央の仕切りの下まで下げる（口の近くで全幅に戻した所でも、高さの違う相手の路面の上に出ない）。
        /// </summary>
        static Vector2[] Girder(float half, bool open) => open
            ? new[] { new Vector2(0f, -GirderDepth), new Vector2(half - 0.3f, -GirderDepth), new Vector2(half + 0.3f, -0.12f), new Vector2(0f, -0.12f) }
            : new[] { new Vector2(0f, -GirderDepth), new Vector2(half - 0.3f, -GirderDepth), new Vector2(half, DividerWall[0].y), new Vector2(0f, DividerWall[0].y) };

        /// <summary>区間 s の始点（end=false）か終点の、枝 3 本以上の交差点の形と、その枝の切り口までの長さ（trim）。交差点でなければ null。</summary>
        static KaidoNodes.Geometry JunctionAt(KaidoNetwork net, int s, bool end, Dictionary<KaidoNetwork.Node, KaidoNodes.Geometry> geoms, out float trim)
        {
            trim = 0f;
            foreach (var n in net.nodes)
            {
                if (n.arms.Count < 3 || !n.arms.Exists(a => a.spline == s && a.end == end)) continue;
                if (!geoms.TryGetValue(n, out var g)) geoms[n] = g = KaidoNodes.ComputeGeometry(net, n);
                foreach (var ap in g.approaches) if (ap.arm.spline == s && ap.arm.end == end) { trim = ap.trim; return g; }
                return null;
            }
            return null;
        }

        /// <summary>交差点 g（枝 3 本以上）の面が橋か: どれかの枝の橋の範囲が、その枝の口（切り口）より交差点側へ入っている。</summary>
        public static bool FaceIsBridge(KaidoNetwork net, KaidoNodes.Geometry g)
        {
            if (g == null || g.approaches.Count < 3) return false;
            foreach (var ap in g.approaches)
            {
                var seg = net.Segment(ap.arm.spline);
                if (seg == null || seg.bridges == null) continue;
                float len = net.splineContainer.Splines[ap.arm.spline].GetLength(), mouth = ap.arm.end ? len - ap.trim : ap.trim;
                foreach (var r in seg.bridges) if (ap.arm.end ? r.y * len > mouth + 0.05f : r.x * len < mouth - 0.05f) return true;
            }
            return false;
        }

        /// <summary>BuildNodes で作った角の歩道の外縁（枝 A の左縁の側から次の枝 B の右縁の側へ、ローカル）。BridgeFace が床版の縁に使う。</summary>
        static readonly Dictionary<KaidoNodes.Approach, List<Vector3>> walkCorners = new Dictionary<KaidoNodes.Approach, List<Vector3>>();

        /// <summary>
        /// 交差点 g の床版の縁（隣り合う枝 A → B の角ごと、A の左縁の側から B の右縁の側へ）。床版 = 路面＋層 0 の歩道なので、
        /// 角の歩道があればその外縁、無ければ面の角の曲線。両端は枝の切り口での床版の縁（DeckEdge）。上下線の対の間（分離帯の切れ目）は null。
        /// </summary>
        static List<Vector3> DeckCorner(KaidoNetwork net, KaidoNodes.Geometry g, int i)
        {
            int n = g.approaches.Count;
            var A = g.approaches[i]; var B = g.approaches[(i + 1) % n];
            if (A.partner == B) return null;
            // 両端は枝の床版の縁の切り口の所（区間の欄干の端）。間は角の歩道の外縁（街区の角 1 点に集まることもある）、無ければ面の角の曲線
            var pts = new List<Vector3> { DeckEdge(net, A, true) };
            pts.AddRange(walkCorners.TryGetValue(A, out var w) && w.Count >= 1 ? w : A.cornerToNext);
            pts.Add(DeckEdge(net, B, false));
            return pts;
        }

        /// <summary>床版の縁の、車道の縁からの距離: 層 0 の歩道（幅の決まった物）があればその外縁、無ければ 0（区間の欄干と交差点の欄干で同じ）。</summary>
        static float DeckOff(KaidoNetwork.SideLine walk) => walk == null || walk.size < 0f ? 0f : Mathf.Max(0f, walk.offset) + KaidoSideLines.Footprint(walk);

        /// <summary>枝 A の切り口での、左縁（leftOfArm）か右縁の床版の縁の点。</summary>
        static Vector3 DeckEdge(KaidoNetwork net, KaidoNodes.Approach A, bool leftOfArm)
        {
            EdgePoint(net, A, leftOfArm, A.trim, out Vector3 p, out Vector3 outward);
            Vector3 rightOfArm = Vector3.Cross(Vector3.up, outward);
            return p + (leftOfArm ? -rightOfArm : rightOfArm) * DeckOff(FindSidewalk(net, A, leftOfArm));
        }

        /// <summary>
        /// 面が橋の交差点（FaceIsBridge）の部品。BuildNodes（角の歩道）の後に、交差点の部品として作る。
        /// 欄干は床版の縁（DeckCorner: 角の歩道の外縁か面の角の曲線）に沿って角ごとに回す。切り口（区間とつながる所）には作らないので脇道へ通れ、
        /// 区間の欄干（床版の縁 = 歩道の外縁）と口でつながる。桁は床版の縁を外形にした箱（側面と底）。
        /// 橋脚は面の下に、区間の橋脚と同じ間隔（PierSpacing）で 2 方向に区切った真ん中（小さい面なら中心の 1 本）。
        /// 桁の下と地面の間が足りない所には立てず、下の道路の上に来るなら前後左右へ間隔の半分までずらし、出せなければ立てない（区間と同じ）。
        /// </summary>
        public static void BridgeFace(KaidoNetwork net, KaidoNodes.Geometry g, Builder b, List<Material> mats)
        {
            try
            {
                if (!FaceIsBridge(net, g)) return;
                int n = g.approaches.Count;
                Vector3 C = g.center;
                var rail = KaidoNetwork.SideLine.Create(RT.BridgeRail, g.approaches[0].arm.spline, false);
                int rsub = SubOf(mats, MaterialOf(rail));
                var conc = KaidoPresets.FindPreset("Concrete", CurrentStyle);
                int csub = SubOf(mats, conc != null ? conc : MaterialFor(new Color(0.55f, 0.55f, 0.53f)));
                var deck = new List<Vector3>();   // 床版の外形（角の縁を順につなぐ。角と角の間が切り口）
                for (int i = 0; i < n; i++)
                {
                    var run = DeckCorner(net, g, i);
                    if (run == null) continue;
                    deck.AddRange(run);
                    var strip = PolyStrip(run);
                    if (strip.Count < 2) continue;
                    Vector3 mid = strip[strip.Count / 2].pos, rt = strip[strip.Count / 2].right;
                    int sgn = Vector3.Dot(rt, new Vector3(mid.x - C.x, 0f, mid.z - C.z)) >= 0f ? 1 : -1;
                    float to = strip[strip.Count - 1].distance;
                    KaidoMeshBuilder.ShiftSide = sgn;
                    // 欄干も柵なので、区間の柵と同じく横断歩道の歩く帯の所で切る（支柱が帯に立たない）
                    // 鋭い角では角の縁が隣の枝の床版の上に入る: 枝の床版に載る所には立てない（区間の欄干が重なりを抜けた所から立つ）
                    var bands = ArmDecks(net, g);
                    foreach (var (fa, fb) in Subtract(KaidoWalkBands.Open(net, KaidoWalkBands.OnStrip(strip, 0f), 0f, to), Covered(strip, 0f, 0f, to, q => OnArmDeck(q, bands, null, true))))
                    {
                        AddType(b, strip, fa, fb, 0f, sgn, rail, rsub, false, mats);
                        ColliderFor(rail, strip, fa, fb, 0f, sgn, false);
                    }
                    KaidoMeshBuilder.ShiftSide = 0;
                }
                int m = deck.Count;
                if (m < 3) return;
                // 桁: 床版の外形の側面（縁の少し下から桁の下まで）と底。底は平らに、床版（外形と中心）のいちばん低い所から GirderDepth 下
                // （坂の途中の交差点で外形の高さがそろわなくても、底が面より上に出ない）
                float bottom = C.y; foreach (var p in deck) bottom = Mathf.Min(bottom, p.y);
                bottom -= GirderDepth;
                Vector3 Bot(Vector3 p) => new Vector3(p.x, bottom, p.z);
                for (int i = 0; i < m; i++)
                {
                    Vector3 p0 = deck[i], p1 = deck[(i + 1) % m];
                    Vector3 e = p1 - p0; e.y = 0f;
                    if (e.sqrMagnitude < 1e-6f) continue;
                    Vector3 nn = Vector3.Cross(e, Vector3.up).normalized;
                    if (Vector3.Dot(nn, new Vector3((p0.x + p1.x) * 0.5f - C.x, 0f, (p0.z + p1.z) * 0.5f - C.z)) < 0f) nn = -nn;
                    b.Quad(p0 + Vector3.down * 0.12f, p1 + Vector3.down * 0.12f, Bot(p1), Bot(p0), nn, csub);
                    int ia = b.Add(Bot(C), Vector3.down, new Vector2(0f, 0f)), ib = b.Add(Bot(p0), Vector3.down, new Vector2(1f, 0f)), ic = b.Add(Bot(p1), Vector3.down, new Vector2(0f, 1f));
                    b.Tri(ia, ib, ic, Vector3.down, csub);
                }
                // 橋脚
                float half = 0f; foreach (var ap in g.approaches) half = Mathf.Max(half, ap.half);
                float colHalf = Mathf.Max(0.6f, half * 0.35f);
                Vector3 fw = g.approaches[0].dir; fw.y = 0f; fw = fw.sqrMagnitude > 1e-6f ? fw.normalized : Vector3.forward;
                Vector3 rgt = Vector3.Cross(Vector3.up, fw);
                var poly2 = deck.ConvertAll(p => XZ(p));
                float f0 = float.MaxValue, f1 = float.MinValue, r0 = float.MaxValue, r1 = float.MinValue;
                foreach (var p in deck) { Vector3 d = p - C; float a = Vector3.Dot(d, fw), c = Vector3.Dot(d, rgt); f0 = Mathf.Min(f0, a); f1 = Mathf.Max(f1, a); r0 = Mathf.Min(r0, c); r1 = Mathf.Max(r1, c); }
                bool Inside(Vector3 q) => InsidePoly(XZ(q), poly2) && DistToPoly(XZ(q), poly2) >= colHalf + 0.3f;
                foreach (float a in MidDs(f0, f1, PierSpacing))
                    foreach (float c in MidDs(r0, r1, PierSpacing))
                    {
                        Vector3 q0 = C + fw * a + rgt * c;
                        bool done = false;
                        for (float sh = 0f; !done && sh <= PierSpacing * 0.5f + 1e-3f; sh += 0.5f)
                            foreach (var dir in sh == 0f ? new[] { Vector3.zero } : new[] { fw, -fw, rgt, -rgt })
                            {
                                Vector3 q = q0 + dir * sh;
                                if (!Inside(q)) continue;
                                q.y = KaidoNodes.FaceHeight(net, g, q);
                                float ground = GroundBelow(net, -1, null, q);
                                int fit = PierFitAt(net, -1, q, fw, ground, colHalf);
                                if (fit == 1) { done = true; break; }   // 地面との間が足りない: 立てない
                                if (fit != 0) continue;
                                float topY = q.y - GirderDepth, h = (topY - ground) * 0.5f + 0.5f;
                                BoxAt(b, new Vector3(q.x, (topY + ground - 1f) * 0.5f, q.z), rgt, Vector3.up, fw, new Vector3(colHalf, h, colHalf), csub);
                                BoxAt(b, new Vector3(q.x, topY - 0.4f, q.z), rgt, Vector3.up, fw, new Vector3(colHalf + 0.6f, 0.4f, colHalf + 0.6f), csub);   // 頭の梁

                                done = true; break;
                            }
                    }
            }
            finally { walkCorners.Clear(); KaidoMeshBuilder.ShiftSide = 0; }
        }


        static bool InsidePoly(Vector2 p, List<Vector2> poly)
        {
            bool inside = false;
            for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++)
                if ((poly[i].y > p.y) != (poly[j].y > p.y) && p.x < (poly[j].x - poly[i].x) * (p.y - poly[i].y) / (poly[j].y - poly[i].y) + poly[i].x) inside = !inside;
            return inside;
        }

        static float DistToPoly(Vector2 p, List<Vector2> poly)
        {
            float best = float.MaxValue;
            for (int i = 0; i < poly.Count; i++)
            {
                Vector2 a = poly[i], ab = poly[(i + 1) % poly.Count] - a;
                float t = ab.sqrMagnitude > 1e-8f ? Mathf.Clamp01(Vector2.Dot(p - a, ab) / ab.sqrMagnitude) : 0f;
                best = Mathf.Min(best, (a + ab * t - p).magnitude);
            }
            return best;
        }

        /// <summary>折れ線（ローカル）を沿道の部品を作る帯にする。横向きは前後の辺の向きの中間（留め継ぎ）。</summary>
        static List<Sample> PolyStrip(List<Vector3> pts)
        {
            var strip = new List<Sample>();
            float acc = 0f;
            for (int k = 0; k < pts.Count; k++)
            {
                if (k > 0) acc += Vector2.Distance(XZ(pts[k - 1]), XZ(pts[k]));
                if (k > 0 && acc - strip[strip.Count - 1].distance < 0.02f) continue;
                strip.Add(new Sample { pos = pts[k], up = Vector3.up, distance = acc });
            }
            for (int k = 0; k < strip.Count && strip.Count >= 2; k++)
            {
                Vector3 fin = k > 0 ? strip[k].pos - strip[k - 1].pos : strip[k + 1].pos - strip[k].pos;
                Vector3 fout = k + 1 < strip.Count ? strip[k + 1].pos - strip[k].pos : fin;
                fin.y = 0f; fout.y = 0f; fin.Normalize(); fout.Normalize();
                Vector3 f = fin + fout; f = f.sqrMagnitude > 1e-6f ? f.normalized : fout;
                float c = Mathf.Max(0.5f, Vector3.Dot(f, fout));
                var smp = strip[k]; smp.forward = f; smp.right = Vector3.Cross(Vector3.up, f) / c; strip[k] = smp;
            }
            return strip;
        }

        /// <summary>点で立つ沿道の物の、線の位置から柱の中心まで（px）と柱の半径（pr）。点で立つ物でなければ false。</summary>
        internal static bool StandsAt(RT t, out float px, out float pr)
        {
            switch (t)
            {
                case RT.StreetLight: px = 0f; pr = 0.0825f; return true;   // 根元 φ165
                case RT.UtilityPole: px = 0.3f; pr = 0.18f; return true;   // 根元 φ352
                case RT.CurveMirror: px = 0.3f; pr = 0.04f; return true;   // φ76.3
                default: px = pr = 0f; return false;
            }
        }

        /// <summary>橋の欄干の、道路の縁からの距離: 範囲 from..to（区間の距離）に重なる層 0 の歩道があればその外縁。</summary>
        static float RailOff(KaidoNetwork net, int s, bool left, float from, float to, float len)
        {
            float off = 0f;
            foreach (var l in net.sideLines)
                if (l != null && l.spline == s && l.left == left && l.layer == 0 && l.type == RT.Sidewalk && l.size >= 0f
                    && Mathf.Min(l.from, l.to) * len < to && Mathf.Max(l.from, l.to) * len > from)
                    off = Mathf.Max(off, DeckOff(l));
            return off;
        }

        /// <summary>
        /// 沿道の線 r の a..b（区間の距離）のうち、作る範囲。近すぎる道と縁を切り合った所（KaidoClearance.Open）は作らない。橋の範囲（Bridges と同じ。端の近くで止まる橋は端まで）では、
        /// 線のいちばん外（道路の縁から off ＋ 幅。点で立つ物は 0.3m）が欄干より外にかかる物は作らない（床版の外に浮く・欄干や桁にめり込む。欄干が代わりの柵）。
        /// </summary>
        static List<(float a, float b)> OnDeck(KaidoNetwork net, KaidoNetwork.SideLine r, float off, float a, float b, float len)
        {
            // 近すぎる道と重なりの中間で縁を切った所は、縁の向こうが相手の車道なので、その側の沿道は作らない（KaidoClearance）
            var res = KaidoClearance.Open(net, r.spline, r.left, a, b);
            var seg = net.Segment(r.spline);
            if (seg == null || seg.bridges == null || seg.bridges.Count == 0 || r.type == RT.BridgeRail) { res.RemoveAll(p => p.b - p.a < 0.3f); return res; }
            float outer = Mathf.Max(0f, off) + Mathf.Max(KaidoSideLines.Footprint(r), 0.3f);
            foreach (var br in seg.bridges)
            {
                float f = br.x * len, t = br.y * len;
                if (f < 1.5f && ArmsAt(net, r.spline, false) <= 2) f = -1f;
                if (t > len - 1.5f && ArmsAt(net, r.spline, true) <= 2) t = len + 1f;
                if (t - f < 1f || outer <= RailOff(net, r.spline, r.left, f, t, len) + 1e-3f) continue;
                var next = new List<(float a, float b)>();
                foreach (var (x, y) in res)
                {
                    if (f > x) next.Add((x, Mathf.Min(y, f)));
                    if (t < y) next.Add((Mathf.Max(x, t), y));
                }
                res = next;
            }
            res.RemoveAll(p => p.b - p.a < 0.3f);
            return res;
        }

        /// <summary>沿道の線 r が距離 d（区間の距離）に作られるか（層の基準と橋の範囲。Build と同じ規則）。</summary>
        public static bool BuiltAt(KaidoNetwork net, KaidoNetwork.SideLine r, float d)
        {
            float len = net.splineContainer.Splines[r.spline].GetLength();
            foreach (var piece in KaidoSideLines.Bases(net, r.spline, r.left, r.layer, Mathf.Min(r.from, r.to), Mathf.Max(r.from, r.to)))
                foreach (var (pa, pb) in OnDeck(net, r, piece.base_ + r.offset, piece.a * len, piece.b * len, len))
                    if (d >= pa && d <= pb) return true;
            return false;
        }

        /// <summary>区間 s の始点（end=false）か終点の交差点の枝の数。交差点が無ければ 1。</summary>
        /// <summary>近すぎる道の間の中央の仕切り: 幅 0.30・高さ 0.60 の側面の立った壁（両側が車道なので、傾けた側面が車道の上に低く出ない）。下は 2 本の高さの段より深くまで（低い側の路面との間に隙間を出さない）。</summary>
        static readonly Vector2[] DividerWall = { new Vector2(-0.15f, -0.45f), new Vector2(0.15f, -0.45f), new Vector2(0.15f, 0.60f), new Vector2(-0.15f, 0.60f) };

        /// <summary>橋梁用防護柵の壁の断面（幅 0.30、高さ 0.60、車道側に傾斜。center は分離帯の両面）。</summary>
        static Vector2[] BridgeWall(bool center) => center
            ? new[] { new Vector2(-0.15f, Base), new Vector2(0.15f, Base), new Vector2(0.10f, 0.60f), new Vector2(-0.10f, 0.60f) }
            : new[] { new Vector2(0f, Base), new Vector2(0.30f, Base), new Vector2(0.30f, 0.60f), new Vector2(0.08f, 0.60f) };

        /// <summary>
        /// 区間 s の端（end）が枝 2 本のつなぎ目で、隣の区間の橋も端まで来ているとき、sgn の側が折れの外側なら、その側の欄干の壁を
        /// つなぎ目の先へ延ばす長さ（道路の中心から lat の所で、折れの二等分線まで）。内側・折れていない・隣が橋でなければ 0。
        /// </summary>
        static float JointWallExt(KaidoNetwork net, int s, bool end, int sgn, float lat)
        {
            KaidoNetwork.Arm other = null;
            foreach (var n in net.nodes)
            {
                if (n.arms.Count != 2 || !n.arms.Exists(a => a.spline == s && a.end == end)) continue;
                other = n.arms.Find(a => !(a.spline == s && a.end == end));
                break;
            }
            if (other == null || other.spline < 0 || other.spline >= net.splineContainer.Splines.Count) return 0f;
            var seg2 = net.Segment(other.spline);
            if (seg2 == null || seg2.bridges == null) return 0f;
            var sp2 = net.splineContainer.Splines[other.spline]; float len2 = sp2.GetLength();
            bool deck = false;
            foreach (var r in seg2.bridges) if (other.end ? r.y * len2 > len2 - 1.5f : r.x * len2 < 1.5f) deck = true;
            if (!deck) return 0f;
            var sp = net.splineContainer.Splines[s];
            Vector3 d1 = end ? (Vector3)sp.EvaluateTangent(1f) : -(Vector3)sp.EvaluateTangent(0f);         // つなぎ目へ入る向き
            Vector3 d2 = other.end ? -(Vector3)sp2.EvaluateTangent(1f) : (Vector3)sp2.EvaluateTangent(0f);  // つなぎ目から出る向き
            d1.y = 0f; d2.y = 0f;
            if (d1.sqrMagnitude < 1e-8f || d2.sqrMagnitude < 1e-8f) return 0f;
            d1.Normalize(); d2.Normalize();
            float ang = Vector3.Angle(d1, d2);
            if (ang < 0.5f) return 0f;
            bool right = Vector3.Cross(d1, d2).y > 0f;            // 右へ折れる（外側は d1 の左）
            int outer = (right ? -1 : 1) * (end ? 1 : -1);        // 帯の向きに対する外側（始点側は帯の向きと d1 が逆）
            if (sgn != outer) return 0f;
            return Mathf.Min(lat * Mathf.Tan(ang * 0.5f * Mathf.Deg2Rad) + 0.02f, 2f);
        }

        static int ArmsAt(KaidoNetwork net, int s, bool end)
        {
            foreach (var n in net.nodes) foreach (var a in n.arms) if (a.spline == s && a.end == end) return n.arms.Count;
            return 1;
        }

        const float PierClearance = 2f;     // 桁の下と真下の地面の間がこれ以上の所にだけ橋脚を立てる
        const float PierRoadMargin = 0.5f;  // 下の道路（車道＋路肩）の幅に足す余裕
        const float GroundSearch = 60f;     // テレインが無いとき、地面の高さにする周りの道路を探す範囲（水平）

        /// <summary>
        /// 区間 s の距離 d に橋脚を立てられるか。0 = 立てられる、1 = 桁の下と地面の間が PierClearance 未満、2 = 下の道路の上にかかる。
        /// pos は路面の中心、fw は水平の進行方向、ground は真下の地面の高さ（道路網のローカル）。
        /// </summary>
        static int PierFit(KaidoNetwork net, int s, List<Sample> strip, float d, float colHalf, out Vector3 pos, out Vector3 fw, out float ground)
        {
            KaidoMeshBuilder.Interpolate(strip, d, out pos, out var fwd, out _, out _);
            fw = fwd; fw.y = 0f; fw.Normalize();
            ground = GroundBelow(net, s, strip, pos);
            return PierFitAt(net, s, pos, fw, ground, colHalf);
        }

        /// <summary>路面の位置 pos（水平の進行方向 fw、真下の地面 ground）に橋脚を立てられるか（PierFit と同じ返り値）。区間 s は下の道路として見ない（-1 なら全部見る）。</summary>
        static int PierFitAt(KaidoNetwork net, int s, Vector3 pos, Vector3 fw, float ground, float colHalf)
        {
            float topY = pos.y - GirderDepth;
            if (float.IsNaN(ground) || topY - ground < PierClearance) return 1;
            Vector3 rt = Vector3.Cross(Vector3.up, fw);
            var sps = net.splineContainer.Splines;
            for (int i = 0; i < sps.Count; i++)
            {
                if (i == s || sps[i].Count < 2) continue;
                float lim = net.SegmentMaxWidth(i) * 0.5f + PierRoadMargin;
                // 柱の足元（横 colHalf × 前後 0.6）の 9 点のどれかが、桁の下より低い路面の上にかかるか
                foreach (float a in new[] { -colHalf, 0f, colHalf })
                    foreach (float z in new[] { -0.6f, 0f, 0.6f })
                    {
                        Vector3 q = pos + rt * a + fw * z;
                        if (KaidoGenerator.FarXZ(net, i, q, lim)) continue;
                        SplineUtility.GetNearestPoint(sps[i], (Unity.Mathematics.float3)q, out var np, out _, 4, 2);
                        if (np.y >= topY) continue;   // 桁より高い（同じ高さでつながる隣の区間など）は下の道路でない
                        if (new Vector2(np.x - q.x, np.z - q.z).magnitude < lim) return 2;
                    }
            }
            return 0;
        }

        /// <summary>
        /// local の真下の地面の高さ（道路網のローカル）。テレインがあればその高さ。無ければ周りの道路（橋の範囲でない路面、水平 GroundSearch 以内、
        /// 桁の下より低いもの）のいちばん低い高さ。見つからなければ NaN。
        /// </summary>
        static float GroundBelow(KaidoNetwork net, int s, List<Sample> strip, Vector3 local)
        {
            Vector3 world = net.transform.TransformPoint(local);
            float ty = KaidoTerrainTool.TerrainY(world);
            if (!float.IsNaN(ty)) return net.transform.InverseTransformPoint(new Vector3(world.x, ty, world.z)).y;
            float best = float.NaN, top = local.y - GirderDepth;
            void Take(Vector3 p) { if (p.y < top && new Vector2(p.x - local.x, p.z - local.z).magnitude <= GroundSearch && (float.IsNaN(best) || p.y < best)) best = p.y; }
            if (s >= 0 && strip != null)
            {
                float slen = net.splineContainer.Splines[s].GetLength();
                foreach (var smp in strip) if (!KaidoGradeSep.OnBridge(net, s, smp.distance, slen)) Take(smp.pos);
            }
            var sps = net.splineContainer.Splines;
            for (int i = 0; i < sps.Count; i++)
            {
                if (i == s || sps[i].Count < 2 || KaidoGenerator.FarXZ(net, i, local, GroundSearch)) continue;
                SplineUtility.GetNearestPoint(sps[i], (Unity.Mathematics.float3)local, out var np, out float t, 4, 2);
                float len = sps[i].GetLength();
                if (KaidoGradeSep.OnBridge(net, i, t * len, len)) continue;
                Take(np);
            }
            return best;
        }

        // ---- 電柱と電線 ----

        /// <summary>1 本の沿道の線に並ぶ電柱。tops は柱の根元と道路に直角な横向き、s は車道側の符号（通信線の向き）。</summary>
        class PoleRun
        {
            public int spline; public bool emit; public List<(Vector3 c, Vector3 rt)> tops; public int s;
            public List<Sample> strip; public float lat; public List<float> ds; public KaidoNetwork net;   // 柱の並ぶ帯と横の位置、柱ごとの区間の距離（支線の根元を同じ帯の上に置く）

            /// <summary>
            /// 端の柱 ek から外へ StayRun m の支線の根元。帯の範囲の中なら柱と同じ帯の上（柱と同じ式の位置と高さ）、
            /// 帯の外（区間の端の先）ならそこの地面（テレイン。無ければ柱の根元の高さ）。
            /// </summary>
            /// swing（度）: 道路から離れる側へ振る角度。振った根元は帯の外（そこの地面）。
            public Vector3 StayFoot(int ek, Vector3 away, float swing = 0f)
            {
                Vector3 P = tops[ek].c;
                float d0 = ds[ek];
                KaidoMeshBuilder.Interpolate(strip, d0, out _, out var fwd, out var right0, out _);
                fwd.y = 0f;
                float ca = Mathf.Cos(swing * Mathf.Deg2Rad), sa = Mathf.Sin(swing * Mathf.Deg2Rad);
                float d = d0 + (Vector3.Dot(fwd, away) >= 0f ? StayRun : -StayRun) * ca;
                if (swing <= 0f && d >= strip[0].distance && d <= strip[strip.Count - 1].distance)
                {
                    int keep = KaidoMeshBuilder.ShiftSide; KaidoMeshBuilder.ShiftSide = -s;   // 柱を並べたときと同じ側の広がり
                    KaidoMeshBuilder.Interpolate(strip, d, out var pos, out _, out var right, out _);
                    KaidoMeshBuilder.ShiftSide = keep;
                    return pos + right * lat;
                }
                Vector3 outw = right0; outw.y = 0f; outw = outw.normalized * -s;   // 道路から離れる向き（lat の側）
                Vector3 A = P + (away * ca + outw * sa) * StayRun;
                if (net != null)
                {
                    Vector3 w = net.transform.TransformPoint(A);
                    float ty = KaidoTerrainTool.TerrainY(w);
                    if (!float.IsNaN(ty)) A.y = net.transform.InverseTransformPoint(new Vector3(w.x, ty, w.z)).y;
                }
                return A;
            }
        }
        const float StayRun = 4f;   // 支線の根元までの柱からの距離 (m)
        const float StaySwing = 20f;
        const float StreetLightTop = 8.1f;   // 道路照明の高さ（柱 7.6m ＋ 腕の立ち上がり）   // 支線が沿道の柱に当たるとき、道路から離れる側へ振る角度の刻み（度）

        /// <summary>支線（top から foot への直線）が立てる柱（根元 p、高さ top、半径 r）を通るか。</summary>
        static bool StayHits(Vector3 top, Vector3 foot, List<(Vector3 p, float top, float r)> standPoles)
        {
            Vector2 a = new Vector2(top.x, top.z), ab = new Vector2(foot.x - top.x, foot.z - top.z);
            foreach (var (p, h, r) in standPoles)
            {
                Vector2 c = new Vector2(p.x, p.z);
                float t = ab.sqrMagnitude > 1e-8f ? Mathf.Clamp01(Vector2.Dot(c - a, ab) / ab.sqrMagnitude) : 0f;
                if ((a + ab * t - c).magnitude > r + 0.05f) continue;   // 支線の半径 0.01 と隙間
                float y = Mathf.Lerp(top.y, foot.y, t);
                if (y >= p.y && y <= p.y + h) return true;
            }
            return false;
        }

        const float MaxSpan = 50f;   // 電線 1 径間の最大 (m)
        // 腕金の碍子の位置（柱の中心から腕金に沿って）。真ん中の碍子は柱の脇（柱の中を電線が通らない）
        const float MidInsulator = 0.3f;
        const float LinkTurn = 45f;   // 線の端の柱をほかの線の柱と結ぶときの、続く向きからの曲がりの最大 (°)
        static readonly float[] Insulators = { -0.75f, MidInsulator, 0.75f };

        /// <summary>電柱の位置（MidDs の間隔）と、そこでの道路に直角な横向き。</summary>
        static List<(Vector3 c, Vector3 rt)> PoleTops(List<Sample> strip, float from, float to, float lat, int sgn, float spacing, out List<float> ds)
        {
            var res = new List<(Vector3, Vector3)>();
            ds = new List<float>();
            foreach (float d in OffWalk(strip, PoleDs(from, to, spacing), lat + sgn * 0.3f, from, to))   // 横断歩道の帯に当たった柱はずらす（AddType の電柱と同じ式）
            {
                ds.Add(d);
                KaidoMeshBuilder.Interpolate(strip, d, out var pos, out _, out var right, out _);
                Vector3 rt = right; rt.y = 0f; rt.Normalize();
                res.Add((pos + right * (lat + sgn * 0.3f), rt));
            }
            return res;
        }

        static void Span(Builder b, (Vector3 c, Vector3 rt) A, (Vector3 c, Vector3 rt) B, int s, int wsub)
        {
            var (p0, r0) = A; var (p1, r1) = B;
            // 横向きの符号をそろえる（向かい合う区間の柱どうしで腕金の端が入れ違わないように）
            if (Vector3.Dot(r0, r1) < 0f) r1 = -r1;
            foreach (float o in Insulators)
            {
                float yy = 10.6f + (o == MidInsulator ? 0.275f : 0.2f);   // 碍子の頭（腕金 + 0.12/0.045 + 0.14）の上に載せる
                Wire(b, p0 + r0 * o + Vector3.up * yy, p1 + r1 * o + Vector3.up * yy, 0.45f, 0.012f, wsub);
            }
            Wire(b, p0 + r0 * s * 0.29f + Vector3.up * 6f, p1 + r1 * s * 0.29f + Vector3.up * 6f, 0.35f, 0.02f, wsub);   // 通信線の金具（0.14〜0.26m）の外の面に沿わせる
        }

        /// <summary>
        /// 線の中の隣り合う柱を結び、線の端の柱は、ほかの線の柱でいちばん近いもの（MaxSpan 以内）と結ぶ。
        /// どこともつながらない端の柱には支線（引き留め）を張る。電線はつなぐ 2 本のうち先の線（区間番号の小さい方）が作る。
        /// </summary>
        static void Wires(List<PoleRun> runs, System.Func<int, (Builder b, List<Material> mats, Builder col)> target, List<(Vector3 p, float top, float r)> standPoles)
        {
            int WireSub(List<Material> mats) => SubOf(mats, MaterialFor(new Color(0.12f, 0.12f, 0.12f)));
            for (int i = 0; i < runs.Count; i++)
            {
                var R = runs[i];
                if (!R.emit) continue;
                var (b, mats, _) = target(R.spline);
                int wsub = WireSub(mats);
                for (int k = 0; k + 1 < R.tops.Count; k++) Span(b, R.tops[k], R.tops[k + 1], R.s, wsub);
            }
            // 線の端どうし
            var linked = new HashSet<(int, int, int, int)>();
            var endLinked = new HashSet<(int, int)>();
            for (int i = 0; i < runs.Count; i++)
            {
                var R = runs[i];
                if (R.tops.Count == 0) continue;
                foreach (int ek in R.tops.Count == 1 ? new[] { 0 } : new[] { 0, R.tops.Count - 1 })
                {
                    Vector3 P = R.tops[ek].c;
                    // 線の続く向き（端の柱から外へ）。腕金は道路に直角なので、続く向きから LinkTurn 以上曲がる先（道路を横切る先など）とは結ばない（電線が柱・腕金の中を通る）
                    Vector3 onward = R.tops.Count >= 2 ? P - R.tops[ek == 0 ? 1 : ek - 1].c : Vector3.Cross(Vector3.up, R.tops[ek].rt);
                    onward.y = 0f; onward.Normalize();
                    int bj = -1, bk = -1; float best = MaxSpan;
                    for (int j = 0; j < runs.Count; j++)
                    {
                        if (j == i) continue;
                        var Q = runs[j];
                        for (int k = 0; k < Q.tops.Count; k++)
                        {
                            Vector3 v = Q.tops[k].c - P; v.y = 0f;
                            float dd = v.magnitude;
                            if (dd < 2f || dd >= best) continue;   // 同じ所に重なる柱は結ばない
                            float k2 = Vector3.Dot(v / dd, onward);
                            if ((R.tops.Count >= 2 ? k2 : Mathf.Abs(k2)) < Mathf.Cos(LinkTurn * Mathf.Deg2Rad)) continue;
                            Vector3 qAlong = Vector3.Cross(Vector3.up, Q.tops[k].rt); qAlong.y = 0f;   // 相手の柱でも腕金に沿って入らない向き
                            if (Mathf.Abs(Vector3.Dot(v / dd, qAlong.normalized)) < Mathf.Cos(LinkTurn * Mathf.Deg2Rad)) continue;
                            best = dd; bj = j; bk = k;
                        }
                    }
                    if (bj < 0) continue;
                    endLinked.Add((i, ek));
                    if (bk == 0 || bk == runs[bj].tops.Count - 1) endLinked.Add((bj, bk));
                    var key = i < bj ? (i, ek, bj, bk) : (bj, bk, i, ek);
                    if (!linked.Add(key)) continue;
                    // 作るのは先の線（i と bj の小さい方）
                    int owner = Mathf.Min(i, bj);
                    if (!runs[owner].emit) continue;
                    var (b, mats, _) = target(runs[owner].spline);
                    Span(b, R.tops[ek], runs[bj].tops[bk], R.s, WireSub(mats));
                }
            }
            // つながらない端の柱: 道路に沿って外へ支線を張る（引き留め）
            for (int i = 0; i < runs.Count; i++)
            {
                var R = runs[i];
                if (!R.emit || R.tops.Count == 0) continue;
                var (b, mats, _) = target(R.spline);
                int wsub = WireSub(mats);
                foreach (int ek in R.tops.Count == 1 ? new[] { 0 } : new[] { 0, R.tops.Count - 1 })
                {
                    if (endLinked.Contains((i, ek))) continue;
                    Vector3 P = R.tops[ek].c;
                    Vector3 away;
                    if (R.tops.Count >= 2) { away = P - R.tops[ek == 0 ? 1 : ek - 1].c; away.y = 0f; away.Normalize(); }
                    else away = Vector3.Cross(Vector3.up, R.tops[ek].rt);
                    // 支線の上端: 柱の外から（柱の根元の半径 0.18m より外。柱の中を通さない）
                    Vector3 Top(Vector3 ft) { Vector3 dir = ft - P; dir.y = 0f; return P + dir.normalized * 0.18f + Vector3.up * 9.5f; }
                    // 支線が沿道の柱（道路照明・カーブミラー）を通るなら、道路から離れる側へ StaySwing ずつ振る（どこも当たるなら道路に沿う向き）
                    float swing = 0f;
                    for (float q = 0f; q < 90f; q += StaySwing) { var ft = R.StayFoot(ek, away, q); if (!StayHits(Top(ft), ft, standPoles)) { swing = q; break; } }
                    Vector3 foot = R.StayFoot(ek, away, swing);
                    Tube(b, Top(foot), foot, 0.01f, 0.01f, 4, wsub);
                    Tube(b, foot + Vector3.down * 0.3f, foot + Vector3.up * 0.25f, 0.06f, 0.06f, 6, SubOf(mats, MaterialFor(new Color(0.95f, 0.8f, 0.1f))));   // 支線の黄色い保護カバー（根元）
                }
            }
        }

        /// <summary>縁石単品を、下げる範囲（乗入れ部・横断歩道の接続部）で下げながら押し出す。すりつけは歩道と同じ長さ。</summary>
        static void CurbRanges(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, int sub, List<(float a, float b, float top)> low)
        {
            var keys = CurbKeys(from, to, low);
            for (int k = 1; k < keys.Count; k++)
            {
                var a = keys[k - 1]; var c = keys[k];
                if (c.d - a.d < 0.01f) continue;
                bool morph = Mathf.Abs(a.top - c.top) > 1e-4f;
                Slab(b, strip, a.d, c.d, lat, sgn, CurbPolyAt(a.top), sub, true, true, 4f, CurbSmooth, morph ? CurbPolyAt(c.top) : null);
            }
        }

        /// <summary>
        /// 縁石・歩道面（人が歩く板）の押し出し。当たり判定にも見た目と同じ断面・同じ分割・同じすりつけで押し出す
        /// （当たり判定は見た目と同じ形・高さ。箱で近似すると縁石の天端・下げた所の高さがずれる）。
        /// </summary>
        static void Slab(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, Vector2[] poly, int sub, bool caps, bool follow = true, float uvLen = 4f, float smoothAngle = 0f, Vector2[] polyEnd = null,
            System.Func<float, Outer> outer = null, System.Func<float, Vector2?> outerXZ = null, bool shiftAll = false)
        {
            Extrude(b, strip, from, to, lat, sgn, poly, sub, caps, follow, uvLen, smoothAngle, polyEnd, outer, outerXZ, shiftAll: shiftAll);
            if (ColliderOut != null) Extrude(ColliderOut, strip, from, to, lat, sgn, poly, 0, caps, follow, uvLen, 0f, polyEnd, outer, outerXZ, shiftAll: shiftAll);
        }

        /// <summary>歩道の縁石を下げない（段差の無い歩道）。Build が歩道ごとに設定する。</summary>
        static bool noCurb;

        public static float SidewalkWidth(KaidoNetwork.SideLine r) => r.size > 0f ? r.size : 2.5f;

        /// <summary>
        /// 中央分離帯の丸い端（ノーズ）の片側 4 分の 1。縁石の内側の線（路面の縁）上の距離 d から、向かいとの中間線までの半径 R の弧を、
        /// 切れ目の側（towardLower なら距離の小さい側）へ回す。上下線の両側の 4 分の 1 が合わさって半円になる。
        /// 弧に沿って縁石と歩道面（中は分離帯と同じ）を押し出し、歩道面の外縁は弧の中心に集まる。
        /// </summary>
        static void Nose(Builder b, List<Sample> strip, float d, bool towardLower, float lat, int sgn, float R, int sub, int walkSub)
        {
            KaidoMeshBuilder.Interpolate(strip, d, out var pos, out var fwd, out var right, out _);
            Vector3 n = right; n.y = 0f; n = n.normalized * sgn;      // 路面の縁から分離帯の中へ
            Vector3 f = fwd; f.y = 0f; f.Normalize();
            Vector3 toward = towardLower ? -f : f;
            Vector3 P0 = pos + n * lat, Cn = P0 + n * R;
            const int steps = 10;
            var arc = new List<Sample>(steps + 1);
            float acc = 0f; Vector3 prev = P0;
            for (int k = 0; k <= steps; k++)
            {
                float t = k * Mathf.PI * 0.5f / steps;
                Vector3 p = Cn - n * (R * Mathf.Cos(t)) + toward * (R * Mathf.Sin(t)); p.y = pos.y;
                Vector3 tan = (n * Mathf.Sin(t) + toward * Mathf.Cos(t)).normalized;
                if (k > 0) acc += Vector3.Distance(prev, p);
                prev = p;
                arc.Add(new Sample { pos = p, forward = tan, right = Vector3.Cross(Vector3.up, tan), up = Vector3.up, distance = acc });
            }
            int s2 = Vector3.Dot(arc[0].right, Cn - P0) > 0f ? 1 : -1;  // 弧の中心の側に押し出す
            // 縁石は弧に沿って押し出す。中（歩道面の高さ）は弧の中心からの扇形で埋める（押し出しだと外縁が 1 点に集まって面が潰れる）
            Slab(b, arc, 0f, acc, 0f, s2, CurbPolyAt(CurbTop), sub, true, true, 4f, CurbSmooth);
            float uvLen = walkSub != sub ? 1f : 4f;
            void Fan(Builder fb, int fsub)
            {
                Vector3 c = Cn; c.y = pos.y + WalkTop;
                int ci = fb.Add(c, Vector3.up, new Vector2(c.x, c.z) / uvLen);
                int prevI = -1;
                foreach (var smp in arc)
                {
                    Vector3 q = smp.pos + (Cn - smp.pos).normalized * 0.18f; q.y = pos.y + WalkTop;   // 縁石の内側から
                    int qi = fb.Add(q, Vector3.up, new Vector2(q.x, q.z) / uvLen);
                    if (prevI >= 0) fb.Tri(ci, prevI, qi, Vector3.up, fsub);
                    prevI = qi;
                }
            }
            Fan(b, walkSub);
            if (ColliderOut != null) Fan(ColliderOut, 0);   // 当たり判定も見た目と同じ面
        }

        /// <summary>歩道の幅が自動（size が負）: 向かいの車道・歩道まで埋める（上下線の間なら中央分離帯）。</summary>
        public static bool AutoWidth(KaidoNetwork.SideLine r) => r.type == RT.Sidewalk && r.size < 0f;
        const float AutoMaxWidth = 15f;

        /// <summary>外縁に縁石を付ける歩道の幅の下限 (m)。縁石（0.18）を置いて歩道面が 0.18 以上残る所だけ（くさび形に細る端の先では付けない）。</summary>
        const float OuterCurbMin = 0.36f;

        // ---- 歩道どうしの突き合わせ ----
        // 歩道面の外縁は、ほかの路面（別の区間、同じ区間の折り返した先）が近ければそこで止める。
        // 相手側にも歩道があれば間の中間線で止め、外側の壁を作らず高さを平均にそろえる（2 本が 1 枚の島に見える）。
        // 急カーブの内側で折り返す分は、押し出したあとで輪を切り落とす（Unfold）。

        /// <summary>歩道面の外縁の上限。w = 縁石の外からの幅、dy = 外縁の高さの補正、joined = 相手の歩道と突き合わせている（中間線で分け合っている）、
        /// step = 外縁の先の相手の歩道面の高さ − 自分の外縁の高さ（0 なら同じ高さで接する。負なら自分が高い: 外側の壁を相手の面の下まで下げる）、
        /// road = 外縁が歩道の無い車道（交差点の面も）の縁まで届いている（その所は外縁に縁石を付ける。OuterCurbs）、
        /// faced = 向かいの歩道が幅を決めている（突き合わせか、その先の元の幅へ戻す区間）。</summary>
        public struct Outer { public float w, dy, step, pd; public bool joined, road, faced, self; }   // pd = 相手の足（相手の縁のいちばん近い点）の、帯に沿った距離

        static System.Func<float, Outer> walkOuter;
        static List<Edge> lastEdges;          // Build が最後に作った路面の縁（BuildNodes の角の歩道が使う）
        static List<Sample>[] nodeStrips;     // BuildNodes の間だけ: 区間ごとの切り詰めていないストリップ

        /// <summary>
        /// 沿道の当たり判定の出力先（Generator が設定。null なら作らない）。規則は 1 つ: 人が上に乗る面（縁石・歩道面・植えます・蓋なし側溝・台座）は
        /// 見た目と同じ断面で押し出す（Slab など）。上に乗らない物（柵・壁・植え込み）は断面を囲む箱（上面と両側面）。視線誘導標は当たり判定なし。
        /// </summary>
        public static Builder ColliderOut;

        /// <summary>車道の上に出た沿道を直す相手（Generator が全部の車道で作る）。null なら何もしない。</summary>
        public static KaidoRoadCover Cover;

        public static int[] Snap(Builder b) { if (b == null) return null; var s = new int[b.tri.Count]; for (int i = 0; i < s.Length; i++) s[i] = b.tri[i].Count; return s; }

        /// <summary>いま足した沿道の線を、車道の上に出ないようにする（歩道・縁石・側溝は沈める、柵・塀・生け垣は切る。それ以外はそのまま）。</summary>
        static void CoverApply(KaidoNetwork net, KaidoNetwork.SideLine r, Builder b, int[] sb, Builder col, int[] sc)
        {
            if (Cover == null) return;
            var type = r.type; int spline = r.spline;
            if (type == RT.Sidewalk && AutoWidth(r)) return;   // 幅が自動の歩道（中央分離帯など）は、向かいの車道まで埋める物なので切らない
            foreach (var o in net.sideLines) if (o != null && o.spline == spline && o.left == r.left && AutoWidth(o)) return;   // その上に立つ柵なども
            bool slab = type == RT.Sidewalk || type == RT.Curb || (type == RT.Gutter && r.variant != 3);   // L 形側溝は車道の上に置く物
            bool barrier = type == RT.Guardrail || type == RT.GuardPipe || type == RT.GuardCable || type == RT.ConcreteWall || type == RT.PedestrianFence
                || type == RT.SoundWall || type == RT.BoxBeam || type == RT.WoodRail || type == RT.Hedge || type == RT.MeshFence;
            if (!slab && !barrier) return;
            if (sb != null) Cover.Apply(b, sb, slab, spline);
            if (sc != null) Cover.Apply(col, sc, slab, spline);
        }

        static void ColBox(List<Sample> strip, float from, float to, float lat, int sgn, float x0, float x1, float y0, float y1, System.Func<float, Vector2?> outerXZ = null)
        {
            if (ColliderOut == null || to - from < 0.05f) return;
            var ds = new List<float> { from };
            foreach (var s in strip) if (s.distance > from + 0.05f && s.distance < to - 0.05f) ds.Add(s.distance);
            ds.Add(to);
            int m = ds.Count;
            var inB = new Vector3[m]; var inT = new Vector3[m]; var outB = new Vector3[m]; var outT = new Vector3[m]; var rt = new Vector3[m];
            for (int i = 0; i < m; i++)
            {
                KaidoMeshBuilder.Interpolate(strip, ds[i], out var pos, out _, out var right, out _);
                Vector3 pin = pos + right * (lat + sgn * x0), pout = pos + right * (lat + sgn * x1);
                if (outerXZ != null) { var xz = outerXZ(ds[i]); if (xz.HasValue) { pout.x = xz.Value.x; pout.z = xz.Value.y; } }
                inB[i] = pin + Vector3.up * y0; inT[i] = pin + Vector3.up * y1;
                outB[i] = pout + Vector3.up * y0; outT[i] = pout + Vector3.up * y1;
                Vector3 r = right; r.y = 0f; rt[i] = r.normalized * sgn;
            }
            for (int i = 0; i + 1 < m; i++)
            {
                ColliderOut.Quad(inT[i], inT[i + 1], outT[i + 1], outT[i], Vector3.up);
                ColliderOut.Quad(inB[i], inB[i + 1], inT[i + 1], inT[i], -rt[i]);
                ColliderOut.Quad(outB[i], outB[i + 1], outT[i + 1], outT[i], rt[i]);
            }
        }

        /// <summary>沿道の線 1 本の当たり判定（種類ごとの外形の箱）。</summary>
        static void ColliderFor(KaidoNetwork.SideLine r, List<Sample> strip, float from, float to, float lat, int sgn, bool center)
        {
            switch (r.type)
            {
                case RT.Guardrail: ColBox(strip, from, to, lat, sgn, center ? -0.21f : -0.09f, center ? 0.21f : 0.16f, Base, 0.78f); break;
                case RT.BoxBeam: ColBox(strip, from, to, lat, sgn, center ? -0.09f : 0f, center ? 0.09f : 0.18f, Base, 0.80f); break;
                case RT.WoodRail: ColBox(strip, from, to, lat, sgn, center ? -0.22f : -0.14f, center ? 0.22f : 0.16f, Base, 0.85f); break;
                case RT.Gutter: if (r.variant == 0 || r.variant == 1) ColBox(strip, from, to, lat, sgn, 0f, 0.42f, Base, 0f); break;   // 蓋の上面。蓋なし・L 形は見た目と同じ断面（Gutter / LGutter）   // 蓋の上を歩ける。電柱・照明は柱だけなので当たり判定なし
                case RT.BridgeRail: ColBox(strip, from, to, lat, sgn, center ? -0.15f : 0f, center ? 0.15f : 0.30f, Base, 1.09f); break;
                case RT.GuardPipe: ColBox(strip, from, to, lat, sgn, center ? -0.10f : -0.04f, center ? 0.10f : 0.11f, Base, 0.76f); break;
                case RT.GuardCable: ColBox(strip, from, to, lat, sgn, -0.08f, 0.06f, Base, CableTop(CableCount(r)) + 0.05f); break;
                case RT.ConcreteWall: { float h = r.size > 0f ? r.size : 0.9f; ColBox(strip, from, to, lat, sgn, -0.25f, 0.25f, Base, h); break; }
                case RT.PedestrianFence: ColBox(strip, from, to, lat, sgn, -0.02f, 0.02f, Base, 0.80f); break;
                case RT.CircuitKerb: ColBox(strip, from, to, lat, sgn, 0f, r.size > 0.2f ? r.size : 1f, Base, 0.05f); break;
                case RT.Hedge: ColBox(strip, from, to, lat, sgn, 0f, r.size > 0.2f ? r.size : 0.8f, Base, 0.9f); break;
                case RT.MeshFence: ColBox(strip, from, to, lat, sgn, -0.03f, 0.03f, Base, 1.8f); break;
                case RT.SoundWall: { float h = r.size > 0f ? r.size : 3f; ColBox(strip, from, to, lat, sgn, 0f, 0.27f, Base, h); break; }
                case RT.CurveMirror: { float mid = MirrorD(strip, from, to, lat, sgn); if (float.IsNaN(mid)) break; ColBox(strip, mid - 0.1f, mid + 0.1f, lat, sgn, 0.22f, 0.38f, Base, 3.2f); break; }   // 柱だけ（道路の縁から 0.3m、φ76.3、高さ 3.2m）
                // 歩道は SidewalkRanges / Sidewalk が作る。視線誘導標・乗入れ部は当たり判定なし
            }
        }
        static System.Func<float, Vector2?> walkOuterXZ;   // 角の歩道: 外縁を 2 本の直線の歩道の外縁が交わる角まで伸ばす
        static System.Func<float, float> walkOuterDY;      // 角の歩道: 外縁の高さの補正（縁石の外から外縁へ比例してすりつける）
        const float SliverFill = 2f;   // 向かい合う歩道のすき間がこれ未満なら埋める (m)   // Build が歩道ごとに設定し、歩道面の押し出しだけが使う
        const float Level = 1f;        // 歩道の無い路面の縁は、高さがこれ以上違えば相手にしない（KaidoRoadCover の ±1m と同じ）。向かい合う歩道は、高さの差がここまでなら両方が半分ずつ寄って同じ高さで接する
        const float PreLevel = KaidoGradeSep.Clearance * 0.5f;   // 向かいの歩道を別の階とみなす高さの差（立体交差の上下。KaidoClearance と同じ）。ここまでは中間線で分け合い、Level を超える分は段にする
        const float StepEps = 1e-3f;   // 段とみなさない高さの差 (m)

        /// <summary>路面の縁の線分。spline は区間番号、side は +1 右 / -1 左、d0/d1 はストリップ距離。</summary>
        struct Edge { public Vector3 a, b; public float d0, d1; public int spline, side; public bool walk; }

        static List<Edge> Edges(KaidoNetwork net, List<List<Sample>> strips, List<int> splines, List<float> widths)
        {
            var res = new List<Edge>();
            // 区間×左右ごとの、層 0 の歩道の範囲（縁ごとに沿道の線を全部見ないように先にまとめる）
            var walks = new Dictionary<(int, bool), List<(float lo, float hi)>>();
            foreach (var l in net.sideLines)
            {
                if (l == null || l.type != RT.Sidewalk || l.layer != 0 || l.spline < 0 || l.spline >= net.splineContainer.Splines.Count) continue;
                float len = net.splineContainer.Splines[l.spline].GetLength();
                if (!walks.TryGetValue((l.spline, l.left), out var w)) walks[(l.spline, l.left)] = w = new List<(float lo, float hi)>();
                w.Add((Mathf.Min(l.from, l.to) * len - 0.5f, Mathf.Max(l.from, l.to) * len + 0.5f));
            }
            bool HasWalk(int spline, bool left, float d)
            {
                if (!walks.TryGetValue((spline, left), out var w)) return false;
                foreach (var (lo, hi) in w) if (d >= lo && d <= hi) return true;
                return false;
            }
            for (int si = 0; si < strips.Count; si++)
            {
                var st = strips[si];
                if (st == null || st.Count < 2) continue;
                // 同じ帯（作り直していない区間の帯は前の生成のまま）・同じ幅・同じ歩道なら、前に作った縁を使う（縁の折り返しの切り落としが重い）
                float hw = widths[si] * 0.5f; int sp = splines[si];
                walks.TryGetValue((sp, true), out var wl); walks.TryGetValue((sp, false), out var wr);
                if (edgeMemo.TryGetValue(st, out var memo) && memo.count == st.Count && memo.hw == hw && memo.spline == sp && SameWalks(memo.wl, wl) && SameWalks(memo.wr, wr))
                {
                    res.AddRange(memo.edges);
                    continue;
                }
                var own = new List<Edge>();
                KaidoMeshBuilder.EdgePoints(st, hw, out var L, out var R);
                for (int side = -1; side <= 1; side += 2)
                {
                    var E = side < 0 ? L : R;
                    for (int k = 0; k + 1 < st.Count; k++)
                    {
                        float dm = (st[k].distance + st[k + 1].distance) * 0.5f;
                        own.Add(new Edge { a = E[k], b = E[k + 1], d0 = st[k].distance, d1 = st[k + 1].distance, spline = sp, side = side,
                            walk = HasWalk(sp, side < 0, dm) });
                    }
                }
                edgeMemo.Remove(st);
                edgeMemo.Add(st, new EdgeMemo { count = st.Count, hw = hw, spline = sp, wl = wl != null ? new List<(float lo, float hi)>(wl) : null, wr = wr != null ? new List<(float lo, float hi)>(wr) : null, edges = own });
                res.AddRange(own);
            }
            return res;
        }

        sealed class EdgeMemo { public int count, spline; public float hw; public List<(float lo, float hi)> wl, wr; public List<Edge> edges; }
        static readonly System.Runtime.CompilerServices.ConditionalWeakTable<List<Sample>, EdgeMemo> edgeMemo = new System.Runtime.CompilerServices.ConditionalWeakTable<List<Sample>, EdgeMemo>();
        static bool SameWalks(List<(float lo, float hi)> a, List<(float lo, float hi)> b)
        {
            if (a == null || b == null) return a == b;
            if (a.Count != b.Count) return false;
            for (int i = 0; i < a.Count; i++) if (a[i].lo != b[i].lo || a[i].hi != b[i].hi) return false;
            return true;
        }

        /// <summary>
        /// 路面の縁の格子（XZ）。OuterLimit が近くの縁だけを引くため（全部の縁との総当たりが作り直しの大半を占めていた）。
        /// 縁の一覧ごとに 1 回作って使い回す。返す番号は小さい順なので、総当たりと同じ順に見て同じ結果になる。
        /// </summary>
        sealed class EdgeGrid
        {
            const float Cell = 4f;
            readonly Dictionary<long, List<int>> cells = new Dictionary<long, List<int>>();
            public readonly Dictionary<int, List<int>> bySide = new Dictionary<int, List<int>>();   // 区間×左右 → 縁の番号
            public readonly bool[] first, last;   // その縁が、区間×左右の縁の並びの最初・最後か（帯の端）
            public readonly float[] sag;          // 線分の矢高（縁の点を通るなめらかな線が、線分の中ほどで線分から離れる量。曲がりの中心が進む向きの右なら正）
            const float SagMaxTurn = 0.5f;        // これより大きく折れる所は曲線の分割ではなく角（rad）
            readonly int[] stamp; int tick;
            readonly List<int> found = new List<int>();
            static long Key(int x, int z) => ((long)x << 32) ^ (uint)z;
            public static int SideKey(int spline, int side) => spline * 2 + (side > 0 ? 1 : 0);
            public EdgeGrid(List<Edge> edges)
            {
                stamp = new int[edges.Count];
                for (int i = 0; i < edges.Count; i++)
                {
                    var e = edges[i];
                    int x0 = Mathf.FloorToInt(Mathf.Min(e.a.x, e.b.x) / Cell), x1 = Mathf.FloorToInt(Mathf.Max(e.a.x, e.b.x) / Cell);
                    int z0 = Mathf.FloorToInt(Mathf.Min(e.a.z, e.b.z) / Cell), z1 = Mathf.FloorToInt(Mathf.Max(e.a.z, e.b.z) / Cell);
                    for (int x = x0; x <= x1; x++)
                        for (int z = z0; z <= z1; z++)
                        {
                            long k = Key(x, z);
                            if (!cells.TryGetValue(k, out var l)) cells[k] = l = new List<int>();
                            l.Add(i);
                        }
                    int sk = SideKey(e.spline, e.side);
                    if (!bySide.TryGetValue(sk, out var s)) bySide[sk] = s = new List<int>();
                    s.Add(i);
                }
                first = new bool[edges.Count]; last = new bool[edges.Count];
                foreach (var run in bySide.Values) if (run.Count > 0) { first[run[0]] = true; last[run[run.Count - 1]] = true; }
                sag = new float[edges.Count];
                foreach (var run in bySide.Values)
                    for (int r = 0; r < run.Count; r++)
                    {
                        var e = edges[run[r]];
                        Vector3 d = e.b - e.a; d.y = 0f;
                        float len = d.magnitude;
                        if (len < 1e-3f) continue;
                        float Turn(int rr, bool before)   // となりの線分との折れ角（右が正）。つながっていない・つぶれた線分・角は 0
                        {
                            if (rr < 0 || rr >= run.Count) return 0f;
                            var o = edges[run[rr]];
                            if ((before ? o.b - e.a : o.a - e.b).sqrMagnitude > 1e-6f) return 0f;
                            Vector3 d2 = o.b - o.a; d2.y = 0f;
                            if (d2.sqrMagnitude < 1e-6f) return 0f;
                            Vector3 p0 = before ? d2 : d, p1 = before ? d : d2;
                            float a = Mathf.Atan2(p0.z * p1.x - p0.x * p1.z, p0.x * p1.x + p0.z * p1.z);
                            return Mathf.Abs(a) > SagMaxTurn ? 0f : a;
                        }
                        sag[run[r]] = len * (Turn(r - 1, true) + Turn(r + 1, false)) / 16f;
                    }
            }
            /// <summary>縁 i の線分の上の位置 t（0〜1）で、縁の点を通るなめらかな線が線分から離れている量。点 x から見て、線が線分より遠ければ正。</summary>
            public float Sag(List<Edge> edges, int i, float t, Vector3 x)
            {
                float sg = sag[i];
                if (sg == 0f) return 0f;
                var e = edges[i];
                Vector3 q = Vector3.Lerp(e.a, e.b, t), d = e.b - e.a;
                float side = (x.x - q.x) * d.z - (x.z - q.z) * d.x;   // 進む向きの右が正
                return (side >= 0f ? sg : -sg) * 4f * t * (1f - t);
            }
            /// <summary>点 p（XZ）から半径 r の正方形に掛かる縁の番号（小さい順・重複なし）。次に呼ぶまで有効。</summary>
            public List<int> Near(Vector3 p, float r)
            {
                found.Clear(); tick++;
                int x0 = Mathf.FloorToInt((p.x - r) / Cell), x1 = Mathf.FloorToInt((p.x + r) / Cell);
                int z0 = Mathf.FloorToInt((p.z - r) / Cell), z1 = Mathf.FloorToInt((p.z + r) / Cell);
                for (int x = x0; x <= x1; x++)
                    for (int z = z0; z <= z1; z++)
                        if (cells.TryGetValue(Key(x, z), out var l))
                            foreach (int i in l) if (stamp[i] != tick) { stamp[i] = tick; found.Add(i); }
                found.Sort();
                return found;
            }
        }
        static readonly System.Runtime.CompilerServices.ConditionalWeakTable<List<Edge>, EdgeGrid> edgeGrids = new System.Runtime.CompilerServices.ConditionalWeakTable<List<Edge>, EdgeGrid>();
        static readonly List<int> noEdges = new List<int>();

        static System.Func<float, Outer> OuterLimit(KaidoNetwork net, List<Edge> edges, List<Sample> strip, int spline, int sgn, float root, float w, bool toRoad = false)
        {
            var grid = edgeGrids.GetValue(edges, l => new EdgeGrid(l));
            // 同じ交差点に集まる区間: 交差点の近くは角の歩道が受け持つので、交差点から、相手の縁が届かなくなる所までは相手にしない。
            // その先でまた近づいた相手・一度も離れない相手（上下線の対のように並んで走る）・角の歩道が街区の角まで受け持てなかった相手（ShortPairs）は相手にする。
            // 向きで分ける（斜めなら相手にしない）と、曲がった枝の途中や、ちょうど境目の向きの枝で、相手にする所としない所が入れ替わって外縁がギザギザになる
            var linked = new HashSet<int>();
            foreach (var node in net.nodes)
            {
                bool mine = false;
                foreach (var a in node.arms) if (a.spline == spline) { mine = true; break; }
                if (mine) foreach (var a in node.arms) if (a.spline != spline) linked.Add(a.spline);
            }
            // 区間の端が交差点（継ぎ目も）につながっているか。つながっていない端は行き止まり（その先に相手の歩道は無い）
            var nodeEnds = new HashSet<int>();
            foreach (var node in net.nodes) foreach (var a in node.arms) nodeEnds.Add(a.spline * 2 + (a.end ? 1 : 0));
            // 相手を探す範囲: 中間線が「元の幅へ戻す区間」の終わり（w + SliverFill）にある相手の縁まで。これより狭いと、まっすぐ近づいてくる相手を
            // 突き合わせの幅になってから初めて見つけて、外縁が一気に広がる
            float reach = (w + SliverFill) * 2f + 0.18f;
            var near = new List<int>(); var cands = new List<int>(); var holeEdges = new List<int>();
            var rowLines = new Dictionary<float, (Vector3 p, Vector3 g, bool corner)>();   // 帯に沿った距離 → その行の付け根、行に直角な進む向き、自分の行との間が角か（At の 1 回の中で使い回す）
            float sd0 = strip[0].distance, sd1 = strip[strip.Count - 1].distance;
            // 決まった幅の外縁の列が折り返してできる輪（押し出しの Unfold が 1 点に寄せて角にする範囲。帯の距離）。輪は Unfold が受け持つ:
            // 輪の中の行は自分の区間の縁・路面を相手にせず（押し出しの列が、ここで求めた列と同じ所で輪を閉じる）、端の切り口で閉じた輪をまたぐ同じ側の自分の縁は向かいの歩道として相手にしない。
            // 輪の閉じない折り返し（並んで走る 2 本の足など）は、今まで通り中間線で分け合う。
            // 向きと沿う距離だけで分けると、90°を超える曲がりの途中で相手にする行としない行が入れ替わり、中間線で詰めた行と決まった幅の行が混ざった列を
            // Unfold が切って、両側の継ぎ目が合わなくなる
            float wn = toRoad ? Mathf.Min(w, 2.5f) : w;   // 幅が自動なら、突き合わせない所の幅
            // 鼻先（車道の縁で決めた丸い鼻先）の行も、輪の中の行と同じ: 自分の区間の縁を相手にせず、決まった幅
            // （押し出しが、鼻先の中心より奥の列を、その列の輪の角か鼻先の中心に集める）
            var noses = noseHalf >= 0f ? KaidoMeshBuilder.EdgeNoses(strip, sgn, noseHalf) : null;
            bool InNose(float x)
            {
                if (noses != null) foreach (var q in noses) if (q.Has(x)) return true;
                return false;
            }
            List<(float a, float b)> loopD = null, rootD = null;
            void Loops()
            {
                loopD = new List<(float a, float b)>(); rootD = new List<(float a, float b)>();
                var sd = new List<float>(strip.Count); foreach (var s in strip) sd.Add(s.distance);
                var jd = KaidoMeshBuilder.JoinedDs(strip, sd, out _);
                int mm = jd.Count;
                if (mm < 3) return;
                var col = new Vector3[mm]; var fw = new Vector3[mm];
                for (int i = 0; i < mm; i++)
                {
                    KaidoMeshBuilder.Interpolate(strip, jd[i], out var pos, out fw[i], out var right, out _, sgn * root);
                    col[i] = pos + right * (sgn * (0.18f + wn));
                }
                EndCuts(strip, jd, fw, sgn * root, out var farA, out var farB, out var nearA, out var nearB);
                RoadEndCuts(col, fw, ref farA, ref farB, ref nearA, ref nearB);
                var loops = new List<(float from, float to)>();
                KaidoMeshBuilder.Unfold(col, fw, farA, farB, loops);
                float D(float x) { int i = Mathf.Clamp(Mathf.FloorToInt(x), 0, mm - 2); return Mathf.Lerp(jd[i], jd[i + 1], x - i); }
                foreach (var (from, to) in loops) loopD.Add((float.IsNegativeInfinity(from) ? float.MinValue : D(from), float.IsPositiveInfinity(to) ? float.MaxValue : D(to)));
                // 付け根の列（縁石の外）の輪: 車道の縁そのものが折り返している所（道幅より急な曲がりの内側）
                var rcol = new Vector3[mm];
                for (int i = 0; i < mm; i++)
                {
                    KaidoMeshBuilder.Interpolate(strip, jd[i], out var pos, out _, out var right, out _, sgn * root);
                    rcol[i] = pos + right * (sgn * 0.18f);
                }
                loops.Clear();
                KaidoMeshBuilder.Unfold(rcol, fw, null, null, loops);
                foreach (var (from, to) in loops) rootD.Add((D(from), D(to)));
            }
            // 付け根の列の輪の中: 付け根が車道の中にあって、沿道の面を持たない行
            bool RootLoop(float x)
            {
                if (loopD == null) Loops();
                foreach (var (a, b) in rootD) if (x > a + 1e-3f && x < b - 1e-3f) return true;
                return false;
            }
            // 輪のすぐ外の行で、決まった幅の外縁が、自分の付け根より「折り返した先の自分の縁」に近い（輪の外でも 2 本の足の歩道が重なっている）輪は、
            // 並んで走る 2 本の足の折り返し: 輪の中の行も中立軸で止める（輪を 1 点に寄せない。寄せる角は決まった幅の列どうしが交わる点で、足が並んで走る輪では
            // その点が輪の中の行から何 m も離れ、輪の全部がその 1 点からの扇になる）。すき間も、ほかの区間の歩道と同じ決まりで埋める。
            // 高さは見ない: 輪のすぐ外が別の階として重なる足でも、輪の中の作りは同じ（高さで決めると、坂の勾配で輪の作りが入れ替わる）。
            // 角（輪の外で 2 本の足が開いていく）は、今まで通り輪を 1 点に寄せる
            bool[] seamOf = null;
            // 輪になった道: 自分の区間の縁を、行 x にいちばん近い周へ写す（沿う距離を 1 周の長さを法として測る）。
            // 継ぎ目をまたいで並ぶ自分の縁は、帯の始まりからの距離では 1 周離れているが、同じ線の続き（となり）で、折り返した先の足ではない
            float period = KaidoMeshBuilder.Period(strip);
            Edge Own(Edge e, float x)
            {
                if (period <= 0f || e.spline != spline) return e;
                float k = Mathf.Round((x - (e.d0 + e.d1) * 0.5f) / period) * period;
                e.d0 += k; e.d1 += k;
                return e;
            }
            bool OwnOverlap(float x)
            {
                KaidoMeshBuilder.Interpolate(strip, x, out var pos, out _, out var right, out _, sgn * root);
                Vector3 n = right; n.y = 0f; n = n.normalized * sgn;
                Vector3 B = pos + n * 0.18f, X = B + n * wn;
                bool hit = false;
                foreach (int ei in grid.Near(B, reach))
                {
                    var e = Own(edges[ei], x);
                    if (hit || e.spline != spline || e.side != sgn) continue;
                    Vector3 q = ClosestXZ(e.a, e.b, X, out float t);
                    if (Mathf.Abs(Mathf.Lerp(e.d0, e.d1, t) - x) < (q - B).magnitude * 1.5f + 1f) continue;
                    Vector3 v = q - X; v.y = 0f;
                    hit = v.magnitude - 0.18f < wn;
                }
                return hit;
            }
            bool SeamAt(int i)
            {
                if (seamOf == null)
                {
                    var so = new bool[loopD.Count];
                    for (int k = 0; k < loopD.Count; k++)
                    {
                        var (a, b) = loopD[k];
                        if (a == float.MinValue || b == float.MaxValue) continue;   // 端の切り口で閉じた輪
                        foreach (float e in new[] { a - SeamProbe, b + SeamProbe })
                            if (!so[k] && e >= sd0 && e <= sd1 && !InLoop(e)) so[k] = OwnOverlap(e);
                    }
                    seamOf = so;
                }
                return seamOf[i];
            }
            bool SeamLoop(float x)
            {
                if (loopD == null) Loops();
                for (int i = 0; i < loopD.Count; i++)
                {
                    var (a, b) = loopD[i];
                    if (x > a + 1e-3f && x < b - 1e-3f && SeamAt(i)) return true;
                }
                return false;
            }
            // 自分の付け根の線（折れ線）の上の距離 d の所の矢高（点 x の側を正に）
            int myKey = EdgeGrid.SideKey(spline, sgn);
            float MySag(float d, Vector3 x)
            {
                if (!grid.bySide.TryGetValue(myKey, out var run)) return 0f;
                foreach (int ei in run)
                {
                    var e = Own(edges[ei], d);
                    float lo = Mathf.Min(e.d0, e.d1), hi = Mathf.Max(e.d0, e.d1);
                    if (d < lo || d > hi || hi - lo < 1e-4f) continue;
                    return grid.Sag(edges, ei, Mathf.InverseLerp(e.d0, e.d1, d), x);
                }
                return 0f;
            }
            bool InLoop(float x)
            {
                if (loopD == null) Loops();
                foreach (var (a, b) in loopD) if (x > a + 1e-3f && x < b - 1e-3f) return true;
                return false;
            }
            // 輪をまたぐか（x と y の間に輪がある）。end: 端の切り口で閉じた輪 / 列どうしが交わって閉じた輪（1 点に寄せる輪だけ。中立軸で止める輪は数えない）
            bool Spans(float x, float y, bool end)
            {
                if (loopD == null) Loops();
                float lo = Mathf.Min(x, y), hi = Mathf.Max(x, y);
                for (int i = 0; i < loopD.Count; i++)
                {
                    var (a, b) = loopD[i];
                    if ((a == float.MinValue || b == float.MaxValue) == end && hi > a + 1e-3f && lo < b - 1e-3f && (end || !SeamAt(i))) return true;
                }
                return false;
            }
            bool InReach(float d, int other)
            {
                KaidoMeshBuilder.Interpolate(strip, d, out var pos, out _, out var right, out _, sgn * root);
                Vector3 n = right; n.y = 0f; n = n.normalized * sgn;
                Vector3 B = pos + n * 0.18f;
                foreach (int ei in grid.Near(B, reach))
                {
                    var e = edges[ei];
                    if (e.spline != other) continue;
                    Vector3 v = ClosestXZ(e.a, e.b, B, out _) - B; v.y = 0f;
                    if (v.sqrMagnitude <= reach * reach) return true;
                }
                return false;
            }
            var owned = new Dictionary<int, List<(float lo, float hi)>>();   // 相手の区間 → 角の歩道の持ち分（相手にしない自分の距離の範囲）
            List<(float lo, float hi)> Owned(int other)
            {
                if (owned.TryGetValue(other, out var res)) return res;
                owned[other] = res = new List<(float lo, float hi)>();
                if (ShortPairs != null && ShortPairs.Contains((spline, other))) return res;
                foreach (var node in net.nodes)
                {
                    bool there = false;
                    foreach (var a in node.arms) if (a.spline == other) { there = true; break; }
                    if (!there) continue;
                    foreach (var a in node.arms)
                    {
                        if (a.spline != spline) continue;
                        float from = a.end ? sd1 : sd0, dir = a.end ? -1f : 1f;
                        for (float t = 0f; t <= sd1 - sd0 + 1e-3f; t += 1f)
                        {
                            if (InReach(from + dir * t, other)) continue;
                            res.Add(a.end ? (from - t, float.MaxValue) : (float.MinValue, from + t));
                            break;
                        }
                    }
                }
                return res;
            }
            foreach (int other in linked) Owned(other);   // At の中（縁の格子を引いている途中）で作ると、格子の結果を使い回す一覧を壊す
            bool CornerOwns(int other, float d)
            {
                if (!owned.TryGetValue(other, out var l)) return false;
                foreach (var (lo, hi) in l) if (d >= lo && d <= hi) return true;
                return false;
            }
            Outer At(float d)
            {
                var res = new Outer { w = w };
                // 輪の中の行: 自分の区間の縁と路面は相手にしない（輪の向こうの足。押し出しの Unfold が輪を 1 点に寄せる）。ほかの区間の歩道・車道は今まで通り
                // （区間の始まりの行の間の数 cm の小さな輪でも、向かいの歩道との突き合わせは変わらない）
                bool inLoop = InNose(d) || (InLoop(d) && !SeamLoop(d));
                KaidoMeshBuilder.Interpolate(strip, d, out var pos, out var fwd, out var right, out _, sgn * root);   // 車道の縁の折れ線の上（押し出しの付け根と同じ所・同じ高さ）
                Vector3 n = right; n.y = 0f; n = n.normalized * sgn;
                Vector3 f2 = fwd; f2.y = 0f; f2.Normalize();
                Vector3 B = pos + n * 0.18f;   // 縁石の外（歩道面の付け根）
                // 付け根の列の輪の中（車道の縁そのものが折り返した所）: 付け根が車道の中にあるので幅 0（断面の点は全部、付け根の輪の角に寄る）。
                // 輪を 1 点に寄せる所（inLoop）は今まで通り
                if (!inLoop && RootLoop(d)) { res.w = 0f; res.faced = true; return res; }
                float mySag = MySag(d, B + n);
                bool seamRow = SeamLoop(d);   // 継ぎ目の輪の中の行（中立軸で止める輪）
                // 歩道の無い路面の縁: 前方 60° の範囲で最も近い所（高さの差が Level まで）。
                // 向かいの歩道の候補: 近くにある歩道つきの縁の、区間×左右の全部（高さの差が、別の階とみなす PreLevel まで）。相手にするかどうかは、
                // 下の中間線が届くかどうかだけで決める。いちばん近い所の向き（前方 60°）で決めると、曲がった道・行き止まりの角の手前で、
                // 相手にする行としない行が入れ替わって外縁がのこぎりの歯になる
                float best = float.MaxValue;
                near.Clear(); cands.Clear(); rowLines.Clear();
                foreach (int ei in grid.Near(B, reach))
                {
                    var e = Own(edges[ei], d);
                    if (linked.Contains(e.spline) && CornerOwns(e.spline, d)) continue;
                    if (inLoop && e.spline == spline) continue;
                    near.Add(ei);
                    Vector3 q = ClosestXZ(e.a, e.b, B, out float t);
                    float dh = Mathf.Abs(q.y - B.y);
                    if (e.walk)
                    {
                        int key = EdgeGrid.SideKey(e.spline, e.side);
                        if (dh <= PreLevel && !cands.Contains(key)) cands.Add(key);
                        continue;
                    }
                    if (dh > Level) continue;
                    Vector3 v = q - B; v.y = 0f;
                    float dist = v.magnitude;
                    if (dist >= best) continue;
                    if (Vector3.Dot(v, n) < dist * 0.5f) continue;
                    if (e.spline == spline)
                    {
                        // 同じ区間: 沿って行く距離が直線距離よりずっと長い所（折り返した先・次の曲がり）だけ
                        float dq = Mathf.Lerp(e.d0, e.d1, t);
                        if (Mathf.Abs(dq - d) < dist * 1.5f + 1f) continue;
                        // かつ、向きが 90° 以上変わった先だけ。同じ曲がりの少し先（最小半径の円弧の内側では、沿う距離が直線距離の 2 倍を超える）は折り返しではない
                        if (Vector3.Dot((e.b - e.a) * Mathf.Sign(e.d1 - e.d0), f2) > 0f) continue;
                        if (e.side == sgn && Spans(d, dq, true)) continue;   // 端の切り口で閉じた輪をまたぐ自分の縁（切り口に縁石を置く）
                    }
                    best = dist;
                }
                // 相手の歩道: 横方向の線の上で、自分の付け根と相手の付け根（相手の縁＋縁石）から等距離の点（中間線）を探す。
                // 最短距離の半分を使うと、斜めに向かい合う所で中間線からずれて隙間が出る。
                // 高さの差は、中間線の点から両方の縁へ下ろした足（自分の付け根と、相手の縁のいちばん近い点）で測る。どちらの歩道から見てもほぼ同じ 2 点なので、
                // 両側が同じ幅・同じ高さ・同じ段になる。自分の付け根からいちばん近い相手の縁の高さで決めると、斜めに開く坂の 2 本では見る所が両側で違う。
                // 相手の縁を高さで切って距離を測るのも同じ（切れ目までの距離になって中間線がずれる）なので、距離は PreLevel までの縁で測る。
                // kind: 中間線の点から相手の縁へ下ろした足が、0 歩道のある縁の途中、1 行き止まりの端（その先に相手の歩道は無い。高さの差が PreLevel になって
                //       別の階へ離れていく所も同じ）、2 歩道の無い縁
                bool across = false;   // Other が選んだ縁が、列どうしが交わって閉じた輪の向こうの自分の足か
                bool nodeEnd = false;  // Other が選んだ足が、交差点につながる端の点か（その先は交差点の面と角の歩道。縁の一覧には無い）
                float otherD = 0f;     // Other が選んだ縁の足の、帯に沿った距離
                // 縁 e の上で X にいちばん近い点。相手の縁は、高さの差が PreLevel 以内の部分だけが縁（その先は別の階）: いちばん近い点が外れていれば、
                // 縁の中で PreLevel ちょうどになる点までを見る（clip）。その点は行き止まりの端と同じ（kind 1: 相手の歩道はそこで終わっている）。
                // 線分ごと外すと、相手の縁が頂点の所で切れたことになり、行が進むたびに切れ目が頂点から頂点へ跳ぶ。切れ目までの距離で中間線を決めて突き合わせる
                // （端とみなさない）と、切れ目が遠ざかるにつれて中間線が相手の側へずれ、歩道が決まった幅を超えて相手の階の下（上）へ張り出す
                bool Reach(Edge e, Vector3 X, out Vector3 q, out float t, out bool clip)
                {
                    q = ClosestXZ(e.a, e.b, X, out t); clip = false;
                    if (Mathf.Abs(q.y - X.y) <= PreLevel) return true;
                    float ya = e.a.y - X.y, yb = e.b.y - X.y, lim = PreLevel - 1e-3f;
                    if (Mathf.Abs(yb - ya) < 1e-6f) return false;
                    float t0 = (-lim - ya) / (yb - ya), t1 = (lim - ya) / (yb - ya);
                    if (t0 > t1) { float tmp = t0; t0 = t1; t1 = tmp; }
                    t0 = Mathf.Max(t0, 0f); t1 = Mathf.Min(t1, 1f);
                    if (t0 > t1) return false;
                    t = Mathf.Clamp(t, t0, t1);
                    q = Vector3.Lerp(e.a, e.b, t); clip = true;
                    return true;
                }
                // 同じ側の自分の縁 e から出る行が、自分の行と X の手前で交わっているか（X が、e の自分に近い側の端から出る行の線を越えている）。
                // 相手になるのは、2 本の行が交わる所が決まった幅より先（すき間を埋める所: 行は、付け根の線の中立軸 = 行どうしが交わる点で止まる）か、
                // 継ぎ目の輪の中（並んで走る 2 本の足の折り返し。輪の中の行も中立軸で止める）だけ。
                // 決まった幅より手前で交わるのは、決まった幅の外縁の列が折り返す所（輪）: 相手にしない（折り返した分は、押し出しの Unfold が列ごとに切って
                // 輪の角に寄せる。面の広がりは同じ）。輪の中の行と、中立軸で止めた行を同じ輪に混ぜると、列の輪を切る所が行ごとに変わって外縁に歯ができる。
                // 沿う距離だけで「となり」を外すと、角のそばの行だけ本当の相手が見えず、中立軸を越えて向こうの面に重なる
                bool Crossed(Edge e, Vector3 X)
                {
                    float lo = Mathf.Min(e.d0, e.d1), hi = Mathf.Max(e.d0, e.d1);
                    if (d >= lo - 1e-3f && d <= hi + 1e-3f) return false;   // 自分の付け根のある線分
                    float dn = d < lo ? lo : hi;
                    if (!rowLines.TryGetValue(dn, out var rl))
                    {
                        KaidoMeshBuilder.Interpolate(strip, dn, out var p2, out var fw2, out var r2, out _, sgn * root);
                        Vector3 n2 = r2; n2.y = 0f; n2.Normalize();
                        Vector3 g = fw2; g.y = 0f; g -= n2 * Vector3.Dot(g, n2);
                        g = g.sqrMagnitude > 1e-8f ? g.normalized : Vector3.zero;
                        // 自分の行が相手の行の線を越える所（付け根から sAdm）
                        bool corner = seamRow;
                        if (!corner)
                        {
                            float sgD = Mathf.Sign(dn - d);
                            Vector3 ubC = B - p2; ubC.y = 0f;
                            float cA = sgD * Vector3.Dot(ubC, g), cB = sgD * Vector3.Dot(n, g);
                            corner = cA <= 0f && cB > 1e-6f && -cA / cB >= wn - 0.01f;
                        }
                        rowLines[dn] = rl = (p2, g, corner);
                    }
                    if (!rl.corner) return false;
                    Vector3 u = X - rl.p; u.y = 0f;
                    return Mathf.Sign(dn - d) * Vector3.Dot(u, rl.g) > 1e-3f;
                }
                float Other(int key, Vector3 X, out Vector3 at, out int kind)
                {
                    float m = float.MaxValue; at = X; kind = 0; across = false;
                    foreach (int ei in near)   // 中間線は w + SliverFill までしか探さないので、付け根から reach より遠い縁は関係しない
                    {
                        var e = Own(edges[ei], d);
                        if (EdgeGrid.SideKey(e.spline, e.side) != key) continue;
                        if (!Reach(e, X, out Vector3 q, out float t, out bool clip)) continue;
                        Vector3 v = q - X; v.y = 0f;
                        float dist = v.magnitude;
                        // 同じ区間: 沿って行く距離が直線距離よりずっと長い所だけ（となりの縁は、行どうしが交わった先だけ相手: 上の Crossed）。
                        // 同じ側の自分の縁（折り返した先の足・同じ曲がりの先）は、向きを問わず相手: 行は、自分の縁のどこかが付け根と同じ近さになる所（付け根の線の中立軸。
                        // 向かいの足との中間線・曲がりの中心）で止まる。距離は、縁の点を通るなめらかな線まで（折れ線の弦は線より内側を通るので、弦までの距離だと
                        // 曲がりの中心の手前で止まって、中心に穴が残る）。反対の側の縁は、今まで通り向きが 90° 以上変わった先だけ
                        bool mine = e.spline == spline && e.side == sgn;
                        if (e.spline == spline)
                        {
                            if (Mathf.Abs(Mathf.Lerp(e.d0, e.d1, t) - d) < (q - B).magnitude * 1.5f + 1f && !(mine && Crossed(e, X))) continue;
                            if (!mine && Vector3.Dot((e.b - e.a) * Mathf.Sign(e.d1 - e.d0), f2) > 0f) continue;
                        }
                        if (mine) dist += grid.Sag(edges, ei, t, X) - mySag;
                        // 輪をまたぐ自分の縁: 端の切り口で閉じた輪なら相手にしない（切り口の先の行が、輪の中の足の端の角を相手にして細らないように。切り口には縁石を置く）。
                        // 列どうしが交わって閉じた輪なら、歩道どうしが重なる分だけ分け合う（下の across）
                        bool acrossE = false;
                        if (e.spline == spline && e.side == sgn)
                        {
                            float dq2 = Mathf.Lerp(e.d0, e.d1, t);
                            if (Spans(d, dq2, true)) continue;
                            acrossE = Spans(d, dq2, false);
                        }
                        if (RoadSide(e, q, B)) continue;   // 相手の縁の車道の側から見ている（間に相手の車道がある）
                        if (dist < m) across = acrossE;
                        if (dist >= m) continue;
                        m = dist; at = q; otherD = Mathf.Lerp(e.d0, e.d1, t);
                        bool endA = t <= 1e-3f && grid.first[ei], endB = t >= 1f - 1e-3f && grid.last[ei];
                        kind = !e.walk ? 2 : clip ? 1
                            : (endA && !nodeEnds.Contains(e.spline * 2)) || (endB && !nodeEnds.Contains(e.spline * 2 + 1)) ? 1 : 0;
                        nodeEnd = kind == 0 && (endA || endB);
                    }
                    return m - 0.18f;
                }
                // 点 X が、向かい合う自分の縁の間にあるか: X から同じ側の自分の縁へ下ろした垂線の足（すき間を埋める幅の範囲にある物）の向きの広がり (°)。
                // 自分の付け根の向きを 0° として左右に測る。
                // 点で決める: 行と相手の縁の組ごとに向きで決めると、曲がりの頂点の行だけ相手が見つからず（両側の足がどちらもちょうど 90°）、直角の曲がりの
                // 入口と出口の行だけ曲がりの反対の端を「向かい合う足」に数える。垂線の足だけを数える: 近くにあるだけの縁（曲がりの先のまっすぐな所）を数えると、
                // 見る範囲を広げるほど広がりが増える。曲がりの中心からは曲がりの縁の全部が足（広がり = 曲がった角度）、2 本の足の間からは両側の足（180°）
                float Gap(Vector3 X)
                {
                    Vector3 u = B - X; u.y = 0f;
                    float du = u.magnitude;
                    if (du < 1e-3f) return 0f;
                    float lo = 0f, hi = 0f;
                    float range = 2f * (w + SliverFill + 0.18f) - (du + 0.18f);   // 向かい合う相手が、探す範囲の終わりにあるときの距離まで
                    foreach (int ei in near)
                    {
                        var e = edges[ei];
                        if (e.spline != spline || e.side != sgn) continue;
                        if (!Reach(e, X, out Vector3 q, out _, out _)) continue;
                        Vector3 v = q - X; v.y = 0f;
                        float dist = v.magnitude;
                        if (dist > range || dist < 1e-4f) continue;
                        Vector3 te = e.b - e.a; te.y = 0f;
                        if (Mathf.Abs(Vector3.Dot(v, te)) > 0.17f * dist * te.magnitude) continue;   // 端がいちばん近いだけ（垂線の足ではない）
                        if (RoadSide(e, q, B)) continue;
                        float ang = Vector3.SignedAngle(u, v, Vector3.up);
                        if (ang < lo) lo = ang;
                        if (ang > hi) hi = ang;
                    }
                    return hi - lo;
                }
                // すき間に残す穴に、この行が入る所（付け根から wF〜s の間。入らなければ s）。
                // 穴 = 同じ階のどの縁（縁石の外）からも T = wF + f 以上離れた点の集まりを、半径 f だけ太らせた所（すき間の「開き」: 幅 2f より細い所は消え、
                // 残る所は元の形のまま、端は半径 f の丸になる）。行ごとの中間線までの距離だけで幅を決める（すき間が広がるにつれて元の幅へなめらかに戻す）と、
                // すき間の半分が wF + f をわずかに超えた所に、いくらでも細い穴が残る（並んで走る 2 本の間の細い溝・曲がりの中心の数 cm の穴）。
                // 点は世界に固定した格子（HoleGrid）の上で調べる: 同じ所に集まる行・向かい合う 2 本の歩道が、同じ点を見て同じ答えになる
                // （行ごとの距離で決めると、数 cm の誤差で、埋める行と埋めない行が入り混じる）。格子の点 g が縁から c 離れていれば、g から c - T 以内の点も
                // 穴の元なので、g のまわりは半径 f + (c - T) まで穴（格子の目より先は、となりの点が受け持つ）
                float Hole(float wF, float s, float f)
                {
                    float T = wF + f, rMax = f + HoleGrid, best = s;
                    // 縁は、行ごとに外した物（輪の中の行の自分の区間・角の歩道が受け持つ区間）も入れる: 点で決まる値にする
                    holeEdges.Clear();
                    foreach (int ei in grid.Near(B, reach)) holeEdges.Add(ei);
                    Vector3 p0 = B + n * wF, p1 = B + n * s;
                    int x0 = Mathf.FloorToInt((Mathf.Min(p0.x, p1.x) - rMax) / HoleGrid), x1 = Mathf.CeilToInt((Mathf.Max(p0.x, p1.x) + rMax) / HoleGrid);
                    int z0 = Mathf.FloorToInt((Mathf.Min(p0.z, p1.z) - rMax) / HoleGrid), z1 = Mathf.CeilToInt((Mathf.Max(p0.z, p1.z) + rMax) / HoleGrid);
                    for (int ix = x0; ix <= x1; ix++)
                        for (int iz = z0; iz <= z1; iz++)
                        {
                            var g = new Vector3(ix * HoleGrid, B.y, iz * HoleGrid);
                            float ux = g.x - B.x, uz = g.z - B.z;
                            float a = ux * n.x + uz * n.z, b2 = ux * ux + uz * uz - a * a;
                            if (b2 >= rMax * rMax || a - Mathf.Sqrt(rMax * rMax - b2) >= best) continue;   // いちばん大きい半径でも、今の答えより手前では入らない
                            float c = float.MaxValue;
                            foreach (int ei in holeEdges)
                            {
                                if (!Reach(edges[ei], g, out Vector3 q, out _, out _)) continue;
                                float dx = q.x - g.x, dz = q.z - g.z;
                                c = Mathf.Min(c, Mathf.Sqrt(dx * dx + dz * dz) - 0.18f);
                                if (c < T) break;
                            }
                            if (c < T) continue;
                            float r = f + Mathf.Min(c - T, HoleGrid);
                            if (b2 >= r * r) continue;
                            best = Mathf.Min(best, Mathf.Max(wF, a - Mathf.Sqrt(r * r - b2)));
                            if (best <= wF) return wF;   // これより手前にはならない
                        }
                    return best;
                }
                // 候補のうち、中間線がいちばん手前にある物が相手
                float sBest = float.MaxValue; Vector3 atBest = default; int kindBest = 0; bool selfBest = false, endBest = false; float pdBest = 0f, kfBest = 1f;
                foreach (int key in cands)
                {
                    float hi = w + SliverFill;
                    if (Other(key, B + n * hi, out _, out _) > hi) continue;
                    float lo = 0f;
                    for (int it = 0; it < 14; it++)
                    {
                        float mid = (lo + hi) * 0.5f;
                        if (Other(key, B + n * mid, out _, out _) > mid) lo = mid; else hi = mid;
                    }
                    float sk = hi;   // 条件が成り立つ側の端（Other は、となりの縁を相手にし始める所で飛ぶ。中点で読むと、飛ぶ前の遠い縁を相手として読むことがある）
                    Other(key, B + n * sk, out var at, out int kind);
                    float atD = otherD; bool atEnd = nodeEnd;
                    if (kind == 2 || Mathf.Abs(at.y - B.y) > PreLevel) continue;   // 足が歩道の無い縁: 向かいに歩道は無い（下の「歩道の無い路面」が止める）
                    // 輪の向こうの自分の足: 決まった幅の歩道どうしが重なる所だけ中間線で分け合う。すき間は埋めない（輪を切った角から外縁が自然に開く。
                    // 埋めると、輪の外の行の外縁が決まった幅の列から外れ、押し出しの列が輪を閉じる所が変わって継ぎ目が合わなくなる）
                    if (across && sk >= wn) continue;
                    // 同じ側の自分の縁: 重なる分（決まった幅より手前の中立軸）は分け合う。すき間を埋めるのは、中立軸の点が向かい合う自分の縁の間にあるときだけ
                    // （同じ曲がりの少し先・手前がいちばん近いだけの所は埋めない）。向かい合いの度合い kf を、埋める幅と、埋める限界に掛ける:
                    // 0 か 1 かで決めると、直角に近い曲がりで、広がりの見積もりの数° の差で埋める行と埋めない行が入れ替わる。
                    // 埋めるかどうか・どこまで埋めるかは、下の Hole（すき間の開き）が点で決める
                    float kf = 1f;
                    if (key == myKey && sk >= wn && kind != 1)
                    {
                        kf = Mathf.Clamp01((Gap(B + n * sk) - FaceFrom) / (FaceFull - FaceFrom));
                        if (kf <= 0f) continue;               // 向かい合う自分の縁が無い: すき間を埋めない
                    }
                    if (sk < sBest) { sBest = sk; atBest = at; kindBest = kind; selfBest = key == myKey; pdBest = atD; kfBest = kf; endBest = atEnd; }
                }
                if (sBest < best)   // 歩道の無い路面の縁のほうが手前にあれば、そちらで止める
                {
                    float s = sBest, delta = atBest.y - B.y;
                    // 高さ: 両方が半分ずつ寄って同じ高さで接する。寄るのは Level の半分まで。それを超える分は段（高い側が壁を下げる）。
                    // 差が Level を超えたら相手にしない、とすると、その境目で両方の歩道が元の幅の板に戻って重なる
                    float half = Mathf.Clamp(delta * 0.5f, -Level * 0.5f, Level * 0.5f);
                    // 幅: 中間線が決まった幅より手前なら中間線まで（突き合わせ）。その先のすき間は、細い所（幅 SliverFill 未満）だけ中間線まで埋めて突き合わせ、
                    // 残す穴の中へは入らない（Hole）。同じ側の自分の縁は、向かい合いの度合い（kfBest）の分だけ埋める。
                    // 高さの寄せと段は、中間線までの距離に合わせて元へなめらかに戻す（突き合わせを終えた所で一気に戻すと、高さの違う 2 本ではそこが崖になる）
                    float wF = wn + (w - wn) * kfBest, fill = SliverFill * 0.5f * kfBest;
                    // 行き止まりの端の先: 相手の歩道はそこで終わっているので、広げない・突き合わせない。相手の端の角との中間線までにするだけ
                    // （角の手前から外縁がなめらかに寄っていき、相手の歩道が始まる所で中間線につながる）
                    if (kindBest == 1) res.w = Mathf.Min(w, Mathf.Max(0f, s));
                    else if (s <= wF) { res.w = Mathf.Max(0f, s); res.joined = true; }
                    else
                    {
                        // 中間線が、埋める限界より HoleTrust 以上先: 自分の行の上に穴の元がある（調べるまでもなく決まった幅）
                        float t = s >= wF + fill + HoleTrust ? wF : Hole(wF, s, fill);
                        if (t >= s - 1e-3f) { res.w = s; res.joined = true; } else res.w = t;
                    }
                    float k = res.joined || s <= wF + fill ? 1f : fill > 1e-6f ? Mathf.Clamp01((wF + 2f * fill - s) / fill) : 0f;
                    res.dy = half * k; res.step = (delta - 2f * half) * k; res.faced = true; res.self = selfBest; res.pd = pdBest;
                    // 相手の縁が交差点の切り口で終わった先: その先の車道は交差点の面（縁の一覧には無い）。外縁は交差点の面の手前まで
                    // （端の点との中間線のままだと交差点の面の上に出て、KaidoRoadCover が切った残りが車道の縁に沿って残る）
                    if (endBest && Cover != null && res.w > 0f) res.w = Mathf.Min(res.w, Cover.Reach(B, n, res.w));
                }
                // 幅が自動（分離帯）: 向かいと突き合わせる行も、横向きの先の車道には載らない（上下線が重なって分離帯の幅が 0 の所で、
                // 向かいの縁の当たり外れで中間線が 1 行だけ先へ飛んでも、向かいの車線の上へ出ない）
                if (res.joined && toRoad && Cover != null && !inLoop) res.w = Mathf.Min(res.w, Cover.ReachPast(B, n, res.w));
                if (res.joined) return res;
                float roadAt = float.MaxValue;   // 外縁の先の歩道の無い車道の縁
                if (best < float.MaxValue)
                {
                    roadAt = best;
                    if (best < res.w) res.w = best;   // 歩道の無い路面: その縁まで
                }
                // 幅が自動で向かいの歩道と突き合わせない所は、横向きの先の車道（交差点の面も含む。縁石より狭い分離帯の先の車道も）の手前まで。
                // 区間の縁だけを見ると、相手の区間が交差点の手前で切れている所や、相手の縁が縁石の内側にある所で 2.5m の歩道が相手の車道に乗る
                if (inLoop) { if (!res.faced) res.w = Mathf.Min(res.w, wn); }   // 輪の中: 決まった幅まで（自分の区間の路面で止めない）
                else if (toRoad && Cover != null)
                {
                    float cap = Mathf.Min(res.w, 2.5f);   // 2.5m: 突き合わせない自動の幅の上限（呼び出し側でも詰める）
                    // 付け根が舗装の上にある所（分離帯の切れ目の舗装・交差点の面の上に出た分離帯の端）は、その舗装を越えた先の車道まで。
                    // 付け根の舗装で止めると、分離帯の端が幅 0 のくさびになり、切れ目の舗装との間に地面が見える
                    float rc = Cover.ReachPast(B, n, cap);
                    if (rc < cap) roadAt = Mathf.Min(roadAt, rc);
                    res.w = Mathf.Min(res.w, rc);
                }
                res.road = !res.joined && roadAt <= res.w + 0.01f && res.w >= OuterCurbMin;
                // 急カーブの内側で折り返す分は、押し出しのあとで輪を切り落とす（Unfold）
                return res;
            }
            // 前後 1m の最小（当たり外れでギザギザにしない）
            return d =>
            {
                Outer a = At(d - 1f), c = At(d), e = At(d + 1f);
                // 向かいの歩道が幅を決めている所（突き合わせ・その先の元の幅へ戻す区間）には掛けない: 中間線から決まるなめらかな線なので当たり外れが無く、
                // 掛けると、突き合わせを終えた直後に 1m 先の幅まで一気に戻って外縁に切り欠きができる
                // となりが向かいの歩道で決まった幅なら写さない（歩道の無い路面で止めた行どうしだけ。写すと、相手にし始める所の手前 1m が先の幅まで細くなって、
                // 相手にし始めた所で元に戻る = 外縁に歯ができる）
                if (a.w < c.w && !c.faced && !a.faced) { c.w = a.w; c.road = a.road; }
                if (e.w < c.w && !c.faced && !e.faced) { c.w = e.w; c.road = e.road; }
                return c;
            };
        }

        /// <summary>外縁の高さが、外縁の線に沿って変わってよい勾配（1m あたり m）。付け根の線（車道の縁）がもっと急な所は、付け根の勾配の OuterSteep 倍まで。</summary>
        const float OuterSlope = 0.5f, OuterSteep = 2f;
        /// <summary>向かい合いの度合い（OuterLimit の Gap）: 垂線の足の向きの広がりがこの角度 (°) で 0、この角度で 1。直角の曲がりは埋めず、折り返しは埋める。</summary>
        const float FaceFrom = 95f, FaceFull = 115f;
        /// <summary>すき間に残す穴（OuterLimit の Hole）を調べる格子の目 (m)。中間線が、埋める限界よりこれ以上先なら調べない距離 (m。格子の目より大きく)。</summary>
        const float HoleGrid = 0.2f, HoleTrust = 0.25f;
        /// <summary>折り返した自分の列との継ぎ目: 同じ点とみなす距離 (m)、輪のすぐ外の行を見る距離 (m)、行きと帰りの高さを寄せ合う回数。</summary>
        const float SeamNear = 0.1f, SeamProbe = 0.5f;
        const int SeamIters = 24;
        /// <summary>継ぎ目の点を通る列の見分け: 外縁の線に沿ってこれ以内は同じ列 (m)。段とみなさない高さの差 (m)。</summary>
        const float SeamPass = 0.3f, SeamSnap = 0.005f;

        /// <summary>
        /// 歩道面の外縁の高さを、外縁の線に沿ってなだらかにする（同じ点は同じ高さ）。raw = 外縁の上限（OuterLimit）、[from, to] = この歩道を作る範囲、
        /// lat = 付け根の線の横位置、w = 決まった幅。
        /// 急カーブの内側では外縁が 1 点の近くに集まる（扇）。行ごとの高さ（自分の付け根の高さ＋向かいとの平均への補正）をそのまま使うと、その 1 点に行の数だけ
        /// 高さが積み重なって、行と行の間が刃のような段になる（坂のヘアピンの内側: 付け根は曲がりの間に 1m 以上登るのに、外縁は進まない）。
        /// 規則は 1 つ: 外縁の高さは、外縁の線（押し出しと同じ決まりで輪を切った列）に沿って 1m あたり OuterSlope までしか変わらない。
        /// 上からの包絡と下からの包絡の中間を取るので、もとから収まっている所は変わらず、集まった所は 1 つの高さ（そこに重なっていた高さの幅の中間）になって、
        /// 歩道の横断がそこへ傾く。向かいの歩道面の高さ（自分の外縁＋段）にも同じ規則を掛ける: 向かい合う 2 本が同じ答えになり、段（壁）は扇の所で 0 から
        /// なだらかに立ち上がる。
        /// 動かさない所: 範囲の端（角の歩道・となりの歩道が同じ値で続く）と、外縁が車道に接する行（車道の高さで決まる）。ほかの行は、そこから届く高さに収める。
        /// </summary>
        static System.Func<float, Outer> LevelOuter(System.Func<float, Outer> raw, List<Sample> strip, float lat, int sgn, float w, float from, float to)
        {
            if (raw == null || strip == null || strip.Count < 2 || to - from < 0.05f) return raw;
            var memo = new Dictionary<float, Outer>();
            Outer Raw(float d) { if (!memo.TryGetValue(d, out var o)) memo[d] = o = raw(d); return o; }
            float[] D = null, Yh = null, Oh = null; bool[] moved = null;
            void Table()
            {
                var ds = new List<float> { from };
                foreach (var s in strip) if (s.distance > from + 0.05f && s.distance < to - 0.05f) ds.Add(s.distance);
                ds.Add(to);
                int own = ds.Count;
                ds = KaidoMeshBuilder.JoinedDs(strip, ds, out int own0);   // 切らずに通す継ぎ目の先まで 1 本の線で（押し出しと同じ）
                bool pinA = own0 == 0, pinB = own0 + own == ds.Count;       // 範囲の端が、継ぎ目の先へ続かない本当の端か
                ds = FineRows(ds, Raw, 0.18f + w);                          // 押し出しと同じ行で（輪を切る点が同じになる）
                ds = JoinRows(ds, Raw);     // 先に突き合わせの始まりと終わり。そのあとで、突き合わせの行どうしの間で相手が跳ぶ所を探す
                ds = SwitchRows(ds, Raw);
                int m = ds.Count;
                D = ds.ToArray(); Yh = new float[m]; Oh = new float[m]; moved = new bool[m];
                if (m < 3) return;
                var col = new Vector3[m]; var fix = new Vector3[m]; var fw = new Vector3[m]; var rootP = new Vector3[m];
                var y = new float[m]; var oy = new float[m]; var pin = new bool[m]; var self = new bool[m]; var free = new bool[m];
                var rootB = new Vector3[m]; var zero = new bool[m];
                for (int i = 0; i < m; i++)
                {
                    var o = Raw(D[i]);
                    KaidoMeshBuilder.Interpolate(strip, D[i], out var pos, out fw[i], out var right, out _, lat);
                    rootP[i] = pos;
                    y[i] = pos.y + o.dy; oy[i] = y[i] + o.step;
                    col[i] = pos + right * (sgn * (0.18f + Mathf.Max(0f, o.w))); col[i].y = y[i];
                    rootB[i] = pos + right * (sgn * 0.18f); zero[i] = o.w <= 1e-4f;
                    fix[i] = pos + right * (sgn * (0.18f + w));
                    pin[i] = o.road; self[i] = o.joined && o.self; free[i] = !o.faced;
                }
                if (pinA) pin[0] = true;
                if (pinB) pin[m - 1] = true;
                // 押し出しと同じ決まりで輪を切った列の上で、外縁に沿った距離を測る（輪の中の行は 1 点 = 距離 0）
                EndCuts(strip, ds, fw, lat, out var farA, out var farB, out var nearA, out var nearB);
                if (farA.HasValue || farB.HasValue) RoadEndCuts(fix, fw, ref farA, ref farB, ref nearA, ref nearB);
                // 幅 0 の行（付け根の列の輪の中）は、付け根の列の輪を切った所に置く（押し出しの UnfoldColumns と同じ）
                {
                    var rc = new Vector3[m];
                    for (int i = 0; i < m; i++) { rc[i] = rootB[i]; }
                    KaidoMeshBuilder.Unfold(rc, fw, farA, farB);
                    for (int i = 0; i < m; i++) if (zero[i]) col[i] = new Vector3(rc[i].x, col[i].y, rc[i].z);
                }
                KaidoMeshBuilder.Unfold(col, fw, farA, farB, null, null, self);
                var b = new float[m];   // b[i] = 行 i-1 から行 i までに変わってよい高さ
                for (int i = 1; i < m; i++)
                {
                    float dt = new Vector2(col[i].x - col[i - 1].x, col[i].z - col[i - 1].z).magnitude;
                    float du = new Vector2(rootP[i].x - rootP[i - 1].x, rootP[i].z - rootP[i - 1].z).magnitude;
                    float rs = du > 1e-3f ? Mathf.Abs(rootP[i].y - rootP[i - 1].y) / du : 0f;
                    b[i] = Mathf.Max(OuterSlope, OuterSteep * rs) * dt;
                }
                float[] Env(float[] v, bool[] skip = null)   // skip: 自分の値を持たない行（前後の行の値をつなぐだけ。答えは使わない）
                {
                    var up = (float[])v.Clone(); var dn = (float[])v.Clone();   // v の下にある一番高いなだらかな線 / 上にある一番低いなだらかな線
                    if (skip != null) for (int i = 0; i < m; i++) if (skip[i] && !pin[i]) { up[i] = float.PositiveInfinity; dn[i] = float.NegativeInfinity; }
                    var hi = new float[m]; var lo = new float[m];               // 動かさない行から届く高さの上限 / 下限
                    for (int i = 0; i < m; i++) { hi[i] = pin[i] ? v[i] : float.PositiveInfinity; lo[i] = pin[i] ? v[i] : float.NegativeInfinity; }
                    for (int i = 1; i < m; i++)
                    {
                        up[i] = Mathf.Min(up[i], up[i - 1] + b[i]); dn[i] = Mathf.Max(dn[i], dn[i - 1] - b[i]);
                        hi[i] = Mathf.Min(hi[i], hi[i - 1] + b[i]); lo[i] = Mathf.Max(lo[i], lo[i - 1] - b[i]);
                    }
                    for (int i = m - 2; i >= 0; i--)
                    {
                        up[i] = Mathf.Min(up[i], up[i + 1] + b[i + 1]); dn[i] = Mathf.Max(dn[i], dn[i + 1] - b[i + 1]);
                        hi[i] = Mathf.Min(hi[i], hi[i + 1] + b[i + 1]); lo[i] = Mathf.Max(lo[i], lo[i + 1] - b[i + 1]);
                    }
                    var res = new float[m];
                    for (int i = 0; i < m; i++) res[i] = pin[i] || (skip != null && skip[i]) ? v[i] : Mathf.Clamp((up[i] + dn[i]) * 0.5f, lo[i], hi[i]);
                    return res;
                }
                // 向かいの歩道面の高さは、相手のいる行だけの値: 相手のいない行は自分の値を持たず（前後の行をつなぐだけ）、段は 0 のまま
                Yh = Env(y); Oh = Env(oy, free);
                for (int i = 0; i < m; i++) if (free[i] && !pin[i]) Oh[i] = Yh[i] + (oy[i] - y[i]);
                // 折り返した自分の列と突き合わせた行（継ぎ目）: 継ぎ目の線は、行きの列と帰りの列が同じ線をなぞっている（枝の分かれ目では 3 本）。
                // 同じ点を通る列どうしは、付け根の高さの差が Level までなら同じ高さ（行ごとの決まりと同じ: 両方が寄って同じ高さで接する）。
                // Level を超える相手とは、寄せた残りがそのまま段（高い側が壁を下げる）。枝の分かれ目では、同じ高さで接する 2 組が段のある 1 組とつながるので、
                // 段は分かれ目で 0 になって、そこから立ち上がる（行ごとに決めた段をそのまま使うと、分かれ目で壁の端が宙に切れる）。
                // 行ごとに決めた高さは、相手の選び方が行によって違って合わないので、同じ高さの相手と寄せ合い、外縁の線に沿ってなだらかにし直すのを繰り返す。
                // 向かいの面の高さは、その点を通る相手の列の高さそのもの（面が必ず閉じる）
                bool anySelf = false; for (int i = 0; i < m && !anySelf; i++) anySelf = self[i];
                if (anySelf)
                {
                    var tc = new float[m];
                    for (int i = 1; i < m; i++) tc[i] = tc[i - 1] + new Vector2(col[i].x - col[i - 1].x, col[i].z - col[i - 1].z).magnitude;
                    var pj = new List<(int j, float f, bool flat)>[m];   // 相手の列の位置（線分 j..j+1 の上の f）と、同じ高さで接する相手か
                    var found = new List<(int j, float f, float dist, float at)>();
                    for (int i = 0; i < m; i++)
                    {
                        if (!self[i]) continue;
                        Vector2 q = new Vector2(col[i].x, col[i].z);
                        found.Clear();
                        for (int j = 0; j + 1 < m; j++)
                        {
                            if (!self[j] && !self[j + 1]) continue;
                            Vector2 a = new Vector2(col[j].x, col[j].z), e = new Vector2(col[j + 1].x, col[j + 1].z) - a;
                            float f = e.sqrMagnitude > 1e-10f ? Mathf.Clamp01(Vector2.Dot(q - a, e) / e.sqrMagnitude) : 0f;
                            float dist = (q - (a + e * f)).magnitude;
                            if (dist >= SeamNear) continue;
                            float at = Mathf.Lerp(tc[j], tc[j + 1], f);
                            if (Mathf.Abs(at - tc[i]) < 4f * dist + 0.02f) continue;   // 同じ向きの列の続き（となりの行）
                            found.Add((j, f, dist, at));
                        }
                        found.Sort((u, v) => u.dist.CompareTo(v.dist));
                        foreach (var c in found)
                        {
                            bool dup = false;   // 同じ列の、となりの線分
                            if (pj[i] != null) foreach (var u in pj[i]) if (Mathf.Abs(Mathf.Lerp(tc[u.j], tc[u.j + 1], u.f) - c.at) < SeamPass) { dup = true; break; }
                            if (dup) continue;
                            float ro = Mathf.Lerp(rootP[c.j].y, rootP[c.j + 1].y, c.f);
                            (pj[i] ??= new List<(int j, float f, bool flat)>()).Add((c.j, c.f, Mathf.Abs(ro - rootP[i].y) <= Level + 1e-3f));
                        }
                    }
                    float Opp(float[] src, (int j, float f, bool flat) u) => Mathf.Lerp(src[u.j], src[u.j + 1], u.f);
                    for (int it = 0; it < SeamIters; it++)
                    {
                        var Y2 = (float[])Yh.Clone();
                        for (int i = 0; i < m; i++)
                        {
                            if (pj[i] == null || pin[i]) continue;
                            float sum = Yh[i]; int cnt = 1;
                            foreach (var u in pj[i]) if (u.flat) { sum += Opp(Yh, u); cnt++; }
                            Y2[i] = sum / cnt;
                        }
                        Yh = it + 1 < SeamIters ? Env(Y2) : Y2;
                    }
                    for (int i = 0; i < m; i++)
                    {
                        if (!self[i]) continue;
                        if (pj[i] != null)
                        {
                            float o2 = Yh[i], gap = -1f;   // 段のある相手がいればその面の高さ（差の大きい方）。同じ高さの相手だけなら段は無い
                            foreach (var u in pj[i]) { float yo = Opp(Yh, u); if (!u.flat && Mathf.Abs(yo - Yh[i]) > gap) { o2 = yo; gap = Mathf.Abs(yo - Yh[i]); } }
                            Oh[i] = gap < SeamSnap ? Yh[i] : o2;
                        }
                        else if ((i > 0 && tc[i] - tc[i - 1] < 1e-3f) || (i < m - 1 && tc[i + 1] - tc[i] < 1e-3f)) Oh[i] = Yh[i];   // 行が 1 点に集まった所: 相手はその点そのもの
                    }
                }
                for (int i = 0; i < m; i++) moved[i] = Mathf.Abs(Yh[i] - y[i]) > 1e-4f || Mathf.Abs(Oh[i] - oy[i]) > 1e-4f;
            }
            return d =>
            {
                var o = Raw(d);
                if (D == null) Table();
                int m = D.Length;
                if (m < 3 || d < D[0] - 1e-4f || d > D[m - 1] + 1e-4f) return o;
                int lo = 0, hi = m - 1;
                while (hi - lo > 1) { int mid = (lo + hi) / 2; if (D[mid] <= d) lo = mid; else hi = mid; }
                if (!moved[lo] && !moved[hi]) return o;   // もとから収まっている所はそのまま
                float t = Mathf.InverseLerp(D[lo], D[hi], d);
                KaidoMeshBuilder.Interpolate(strip, d, out var pos, out _, out _, out _, lat);
                float Y = Mathf.Lerp(Yh[lo], Yh[hi], t), O = Mathf.Lerp(Oh[lo], Oh[hi], t);
                o.dy = Y - pos.y; o.step = O - Y;
                return o;
            };
        }

        static Vector3 ClosestXZ(Vector3 a, Vector3 b, Vector3 p, out float t)
        {
            Vector2 a2 = new Vector2(a.x, a.z), b2 = new Vector2(b.x, b.z), p2 = new Vector2(p.x, p.z);
            Vector2 ab = b2 - a2;
            t = ab.sqrMagnitude > 1e-8f ? Mathf.Clamp01(Vector2.Dot(p2 - a2, ab) / ab.sqrMagnitude) : 0f;
            return Vector3.Lerp(a, b, t);
        }

        /// <summary>[from,to] の歩道を、縁石を下げる範囲とそれ以外に分けて押し出す。</summary>
        /// <summary>歩道面のサブメッシュ。マテリアルが無ければ縁石と同じ色。</summary>
        static int WalkSub(List<Material> mats, KaidoNetwork.SideLine r, int colorSub) => r.material != null ? SubOf(mats, r.material) : colorSub;

        /// <summary>
        /// 構造物のマテリアル。縁石・歩道（歩道面のマテリアルが空のとき）・コンクリート壁は同梱のコンクリート（見た目の版）で描く。
        /// 単色だと白く浮くため。プリセットが無ければ色で塗る。柵・ガードレールなどは色。
        /// </summary>
        static Material MaterialOf(KaidoNetwork.SideLine r)
        {
            if (r.type == RT.Curb || r.type == RT.Sidewalk || r.type == RT.ConcreteWall)
            {
                var c = KaidoPresets.FindPreset("Concrete", CurrentStyle);
                if (c != null) return c;
            }
            return MaterialFor(r.color);
        }

        static void SidewalkRanges(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, float w, int sub, int walkSub, List<(float a, float b, float top)> low)
        {
            var keys = noCurb ? new List<(float d, float top)> { (from, WalkTop), (to, WalkTop) } : CurbKeys(from, to, low);
            // 外縁が歩道の無い車道に届く所は、歩道面をその縁石の分だけ手前で止め、外縁に縁石を付ける（どの区間の車道でも、縁石付きの歩道なら縁石で接する）
            var full = walkOuter;
            if (full != null && !noCurb) walkOuter = d => { var o = full(d); if (o.road) o.w = Mathf.Max(0f, o.w - 0.18f); return o; };
            var seenWas = endCutSeen; float reachWas = endCutReach;
            endCutSeen = noCurb ? null : new EndCut[2]; endCutReach = 0.18f + w;
            try
            {
                for (int k = 1; k < keys.Count; k++)
                {
                    var a = keys[k - 1]; var c = keys[k];
                    if (c.d - a.d < 0.01f) continue;
                    SidewalkMorph(b, strip, a.d, c.d, lat, sgn, w, a.top, c.top, sub, walkSub);
                }
                if (endCutSeen != null) EndCurbs(b, sub);
            }
            finally { walkOuter = full; endCutSeen = seenWas; endCutReach = reachWas; }
            if (full != null && !noCurb) OuterCurbs(b, strip, from, to, lat, sgn, w, sub, full);
        }

        /// <summary>
        /// 歩道面の外縁が歩道の無い車道の縁まで届く範囲（Outer.road）に、外縁に沿って縁石（車道の側を外へ向けた断面）を押し出す。
        /// 0.5m ごとに見て、範囲の端は二分で詰める。幅が OuterCurbMin 未満の所（くさび形に細る端）には付けない。
        /// </summary>
        static void OuterCurbs(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, float w, int sub, System.Func<float, Outer> outer)
        {
            var src = CurbPolyAt(CurbTop);
            var poly = new Vector2[src.Length];
            for (int k = 0; k < src.Length; k++) poly[src.Length - 1 - k] = new Vector2(0.18f + w - src[k].x, src[k].y);   // 車道の側（x=0）が外縁 0.18+w に来る（向きを保つため並びを逆に）
            // 断面の外縁（0.18+w）を車道の縁（0.18+o.w）へずらす
            System.Func<float, Outer> shift = d => { var o = outer(d); o.dy = 0f; o.joined = false; return o; };
            const float Step = 0.5f;
            // 範囲の端: on の変わる 2 点の間を二分で詰める
            float Edge(float a, float c, bool onA)
            {
                for (int it = 0; it < 6; it++) { float m = (a + c) * 0.5f; if (outer(m).road == onA) a = m; else c = m; }
                return (a + c) * 0.5f;
            }
            float start = float.NaN, prevD = from;
            for (float d = from; ; d = Mathf.Min(to, d + Step))
            {
                bool on = outer(d).road;
                if (on && float.IsNaN(start)) start = d <= from ? from : Edge(prevD, d, false);
                if ((!on || d >= to) && !float.IsNaN(start))
                {
                    float end = on ? d : Edge(prevD, d, true);
                    if (end - start >= 0.05f) { Slab(b, strip, start, end, lat, sgn, poly, sub, true, true, 4f, CurbSmooth, null, shift, null, shiftAll: true); KaidoMeshBuilder.Interpolate(strip, start, out var hp, out _, out _, out _); KaidoDiag.Hit("walk.outerCurb", hp); }
                    start = float.NaN;
                }
                prevD = d;
                if (d >= to) break;
            }
        }

        public const float Ramp = 0.6f;   // 縁石を下げる所の前後のすりつけの長さ (m)。両側とも同じ

        /// <summary>
        /// 縁石の天端の折れ線（距離, 天端）。下げる範囲の両端で Ramp かけて上げ下げする。
        /// すりつけは範囲の外側に同じ長さで取り（左右対称）、隣の範囲と近くて取れない所だけ両方を詰める。
        /// </summary>
        static List<(float d, float top)> CurbKeys(float from, float to, List<(float a, float b, float top)> low)
        {
            var cuts = new List<(float a, float b, float top)>();
            foreach (var l in low)
            {
                float a = Mathf.Max(from, l.a), c = Mathf.Min(to, l.b);
                if (c - a > 0.05f) cuts.Add((a, c, l.top));
            }
            cuts.Sort((x, y) => x.a.CompareTo(y.a));
            // 重なる・すりつけが入らないほど近い範囲はまとめる（低い方の天端）
            var merged = new List<(float a, float b, float top)>();
            foreach (var c in cuts)
            {
                if (merged.Count > 0 && c.a <= merged[merged.Count - 1].b + 2f * Ramp)
                {
                    var m = merged[merged.Count - 1];
                    merged[merged.Count - 1] = (m.a, Mathf.Max(m.b, c.b), Mathf.Min(m.top, c.top));
                }
                else merged.Add(c);
            }
            var keys = new List<(float d, float top)> { (from, CurbTop) };
            void Key(float d, float top)
            {
                d = Mathf.Clamp(d, from, to);
                if (d < keys[keys.Count - 1].d + 0.01f) { keys[keys.Count - 1] = (keys[keys.Count - 1].d, Mathf.Min(keys[keys.Count - 1].top, top)); return; }
                keys.Add((d, top));
            }
            foreach (var c in merged)
            {
                Key(c.a - Ramp, CurbTop);    // すりつけの始まり
                Key(c.a, c.top);
                Key(c.b, c.top);
                Key(c.b + Ramp, CurbTop);    // すりつけの終わり
            }
            Key(to, CurbTop);
            return keys;
        }

        /// <summary>天端 top の縁石の断面（6 頂点）。車道側と歩道側の面取りは高さに合わせて小さくする。</summary>
        static Vector2[] CurbPolyAt(float top)
        {
            float cf = Mathf.Clamp(top * 0.33f, 0.005f, 0.05f), bf = Mathf.Clamp(top * 0.13f, 0.003f, 0.02f);
            return new[] { new Vector2(0f, Base), new Vector2(0.18f, Base), new Vector2(0.18f, top - bf), new Vector2(0.18f - bf, top), new Vector2(cf, top), new Vector2(0f, top - cf) };
        }

        /// <summary>歩道面の断面（5 頂点）。縁石の天端が歩道面より低いときは、縁石側 ramp の幅で縁石の高さへすりつける。</summary>
        static Vector2[] WalkPolyAt(float w, float curbTop)
        {
            // 縁石なし: 車道の縁から歩道面（縁石の幅の分も歩道面）
            if (noCurb) return new[] { new Vector2(0f, Base), new Vector2(0.18f + w, Base), new Vector2(0.18f + w, WalkTop), new Vector2(0f, WalkTop) };
            float join = Mathf.Min(curbTop, WalkTop), ramp = Mathf.Min(0.6f, w * 0.5f);
            return new[] { new Vector2(0.18f, Base), new Vector2(0.18f + w, Base), new Vector2(0.18f + w, WalkTop), new Vector2(0.18f + ramp, WalkTop), new Vector2(0.18f, join) };
        }

        /// <summary>歩道 1 本（縁石＋歩道面）。curbTop を下げると、縁石から歩道面へ斜めにすりつける（乗入れ部・横断歩道の接続部）。</summary>
        public static void Sidewalk(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, float w, float curbTop, int sub, int walkSub = -1)
        {
            SidewalkMorph(b, strip, from, to, lat, sgn, w, curbTop, curbTop, sub, walkSub);
        }

        /// <summary>縁石の天端を topFrom から topTo へ変えながら押し出す（すりつけ）。同じ高さなら普通の押し出し。</summary>
        static void SidewalkMorph(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, float w, float topFrom, float topTo, int sub, int walkSub)
        {
            if (walkSub < 0) walkSub = sub;
            float uv = walkSub != sub ? 1f : 4f;   // マテリアルの歩道面は UV をメートル単位に（タイルの大きさはマテリアルの Tiling）
            bool morph = Mathf.Abs(topFrom - topTo) > 1e-4f;
            if (!noCurb) Slab(b, strip, from, to, lat, sgn, CurbPolyAt(topFrom), sub, true, true, 4f, CurbSmooth, morph ? CurbPolyAt(topTo) : null);
            // 歩道面: 端の切り口のうち相手の足の車道に面した所は、縁石の分だけ手前で止める（そこに切り口に沿う縁石を置く。SidewalkRanges の EndCurbs）
            float insetWas = endCutInset;
            endCutInset = !noCurb && endCutSeen != null ? 0.18f : 0f;
            try
            {
                if (!morph && pits != null && pits.Count > 0) { WalkWithPits(b, strip, from, to, lat, sgn, w, topFrom, walkSub, uv, sub); return; }
                Slab(b, strip, from, to, lat, sgn, WalkPolyAt(w, topFrom), walkSub, true, true, uv, 0f, morph ? WalkPolyAt(w, topTo) : null, walkOuter, walkOuterXZ);
            }
            finally { endCutInset = insetWas; }
        }

        /// <summary>いま作っている歩道の植えます（ストリップ距離の中心、歩道の断面の横位置 x0..x1）。null なら無し。</summary>
        static List<(float d, float x0, float x1, float hl, float rim)> pits;

        public const float PitDepth = 0.04f;   // 植えますの土の面が歩道面より下がる深さ（歩道面が車道 +0.05 なので、土は車道とほぼ同じ高さ）

        /// <summary>歩道 r（区間の縁から off の位置、幅 w）の中に入る街路樹の植えます。同じ区間・同じ側・同じ層の街路樹の線から。</summary>
        static List<(float d, float x0, float x1, float hl, float rim)> TreePits(KaidoNetwork net, KaidoNetwork.SideLine r, float len, float off, float w)
        {
            List<(float d, float x0, float x1, float hl, float rim)> res = null;
            foreach (var t in net.sideLines)
            {
                if (t == null || t.type != RT.StreetTree || t.spline != r.spline || t.left != r.left || t.layer != r.layer) continue;
                float x = KaidoSideLines.BaseOf(net, t) + KaidoSideLines.TreeLat(t) - off;   // 歩道の断面での横位置
                float x0 = x - KaidoSideLines.PitAcrossOf(t) * 0.5f, x1 = x + KaidoSideLines.PitAcrossOf(t) * 0.5f, hl = KaidoSideLines.PitAlongOf(t) * 0.5f, rim = KaidoSideLines.PitRimOf(t);
                if (x0 < 0.18f + 0.1f || x1 > 0.18f + w - 0.1f) continue;   // 歩道の中に収まらない
                float a = Mathf.Max(Mathf.Min(t.from, t.to), Mathf.Min(r.from, r.to)) * len, c = Mathf.Min(Mathf.Max(t.from, t.to), Mathf.Max(r.from, r.to)) * len;
                foreach (float d in KaidoSideLines.TreeCenters(net, t, len, Mathf.Min(t.from, t.to) * len, Mathf.Max(t.from, t.to) * len))
                {
                    if (d - hl < a || d + hl > c) continue;
                    (res ??= new List<(float, float, float, float, float)>()).Add((d, x0, x1, hl, rim));
                }
            }
            res?.Sort((p, q) => p.d.CompareTo(q.d));
            return res;
        }

        /// <summary>
        /// 植えますの穴を開けた歩道面。穴の前後は普通の断面、穴の所は穴の内側と外側の 2 本に分けて押し出す（端の面が穴の壁になる）。
        /// 穴の底は土の面（歩道面より PitDepth 下）、穴の縁に御影石の縁取り（幅 0.08）。
        /// </summary>
        static void WalkWithPits(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, float w, float top, int walkSub, float uv, int sub)
        {
            float xs = noCurb ? 0f : 0.18f, xo = 0.18f + w;
            var full = WalkPolyAt(w, top);
            int soil = lastMats != null ? SubOf(lastMats, MaterialFor(new Color(0.24f, 0.18f, 0.12f))) : sub;
            int rim = lastMats != null ? SubOf(lastMats, MaterialFor(new Color(0.62f, 0.6f, 0.58f))) : sub;
            float cur = from;
            foreach (var p in pits)
            {
                float a = p.d - p.hl, c = p.d + p.hl;
                if (c <= from || a >= to) continue;
                a = Mathf.Max(a, from); c = Mathf.Min(c, to);
                if (a - cur > 0.005f) Slab(b, strip, cur, a, lat, sgn, full, walkSub, true, true, uv, 0f, null, walkOuter, walkOuterXZ);
                var inner = new[] { new Vector2(xs, Base), new Vector2(p.x0, Base), new Vector2(p.x0, WalkTop), new Vector2(xs, WalkTop) };
                var outerP = new[] { new Vector2(p.x1, Base), new Vector2(xo, Base), new Vector2(xo, WalkTop), new Vector2(p.x1, WalkTop) };
                Slab(b, strip, a, c, lat, sgn, inner, walkSub, false, true, uv);
                Slab(b, strip, a, c, lat, sgn, outerP, walkSub, false, true, uv, 0f, null, walkOuter, walkOuterXZ);
                // 穴の底（土）と縁取り
                Ribbon(b, strip, a, c, lat, sgn, p.x0, p.x1, WalkTop - PitDepth, soil, 1f);
                if (ColliderOut != null) Ribbon(ColliderOut, strip, a, c, lat, sgn, p.x0, p.x1, WalkTop - PitDepth, 0, 1f);
                float R = p.rim;
                Slab(b, strip, a, c, lat, sgn, Rect(p.x0, p.x0 + R, WalkTop - PitDepth, WalkTop + 0.01f), rim, true, true);
                Slab(b, strip, a, c, lat, sgn, Rect(p.x1 - R, p.x1, WalkTop - PitDepth, WalkTop + 0.01f), rim, true, true);
                Slab(b, strip, a, a + R, lat, sgn, Rect(p.x0 + R, p.x1 - R, WalkTop - PitDepth, WalkTop + 0.01f), rim, true, true);
                Slab(b, strip, c - R, c, lat, sgn, Rect(p.x0 + R, p.x1 - R, WalkTop - PitDepth, WalkTop + 0.01f), rim, true, true);
                cur = c;
            }
            if (to - cur > 0.005f) Slab(b, strip, cur, to, lat, sgn, full, walkSub, true, true, uv, 0f, null, walkOuter, walkOuterXZ);
        }

        /// <summary>WalkWithPits が土・縁取りのマテリアルを足す先（Build の今の区間のマテリアル一覧）。</summary>
        static List<Material> lastMats;

        /// <summary>
        /// 交差点まわりの歩道。隣り合う 2 本の枝の、角に面した側の歩道（沿道の線）が交差点まで来ているとき:
        /// - 道なりの対どうし（脇道の無い側）: 交差点の中も歩道を続ける
        /// - 道なりと脇道: 脇道の枝が「続ける」なら本線の歩道を脇道の口をまたいで続け、縁石を下げる（乗入れ部）。
        ///   「巻き込む」なら角の歩道を隅切りに沿って回す（両方の枝に歩道があるとき）
        /// - それ以外（扇形の交差点など）: 角を回す
        /// uncut は切り詰めない（道なりなら交差点の中心まで届く）ストリップ。
        /// </summary>
        public static void BuildNodes(KaidoNetwork net, List<KaidoNodes.Geometry> geoms, List<Sample>[] uncut, Builder b, List<Material> mats)
        {
            nodeStrips = uncut;
            try { BuildNodesInner(net, geoms, uncut, b, mats); }
            finally { nodeStrips = null; }
        }

        static void BuildNodesInner(KaidoNetwork net, List<KaidoNodes.Geometry> geoms, List<Sample>[] uncut, Builder b, List<Material> mats)
        {
            foreach (var g in geoms)
            {
                walkCorners.Clear();
                int n = g.approaches.Count;
                for (int i = 0; i < n; i++)
                {
                    var A = g.approaches[i];
                    var B = g.approaches[(i + 1) % n];
                    switch (PairMode(net, g, A, B, out var SA, out var SB))
                    {
                        case Pair.Through:
                            // 道なりの対の、脇道の無い側: そのまま続ける
                            if (SA != null) Continue(net, A, SA, uncut, b, mats, CurbTop);
                            if (SB != null) Continue(net, B, SB, uncut, b, mats, CurbTop);
                            break;
                        case Pair.Mouth:
                            // 脇道の口をまたいで本線の歩道を続け、縁石を下げる
                            { var T = A.through ? A : B; var ST = A.through ? SA : SB; if (ST != null) Continue(net, T, ST, uncut, b, mats, DrivewayCurbTop); }
                            break;
                        case Pair.Corner:
                            // 角を回す（両方の道に歩道があるとき）
                            Corner(net, g, A, B, SA, SB, b, mats);
                            break;
                        case Pair.Half:
                            // 片方の道だけ: その道の歩道を隅切りに沿って、相手の車道の縁の延長線まで
                            HalfCorner(net, g, A, B, SA, SB, b, mats);
                            break;
                    }
                }
            }
        }

        enum Pair { None, Through, Mouth, Corner, Half }

        /// <summary>隣り合う枝 A（左縁）と B（右縁）の間に、両方の歩道を回す角の歩道（島）ができるか（KaidoNodes が角の先端の形を決めるのに使う）。</summary>
        public static bool IslandAt(KaidoNetwork net, KaidoNodes.Geometry g, KaidoNodes.Approach A, KaidoNodes.Approach B) => PairMode(net, g, A, B, out _, out _) == Pair.Corner;

        /// <summary>隣り合う枝 A（左縁）と B（右縁）の間の歩道の扱い（BuildNodes と ComputeWalkCuts で同じ判定）。</summary>
        static Pair PairMode(KaidoNetwork net, KaidoNodes.Geometry g, KaidoNodes.Approach A, KaidoNodes.Approach B, out KaidoNetwork.SideLine SA, out KaidoNetwork.SideLine SB)
        {
            SA = SB = null;
            int n = g.approaches.Count;
            if (n < 2) return Pair.None;
            if (n == 2 && g.throughMode && !g.cut) return Pair.None;   // 継ぎ目（切らずに通す方式）: 歩道の線はそのまま交差点まで続いている
            if (A.partner == B) return Pair.None;                       // 上下線の対の間（分離帯の切れ目）は角の歩道も通しも作らない
            if (A.lapNext) return Pair.None;                            // 重なったまま切り口まで来る 2 本の間に島は無い
            SA = FindSidewalk(net, A, true);    // A の左縁
            SB = FindSidewalk(net, B, false);   // B の右縁
            // 近すぎる道と帯が重なる端の側の歩道は無いものとする（区間の沿道と同じく作らない。KaidoClearance.Open）
            if (SA != null && OverlapAtEnd(net, A, SA)) SA = null;
            if (SB != null && OverlapAtEnd(net, B, SB)) SB = null;
            if (SA == null && SB == null) return Pair.None;
            if (!g.cut && g.throughMode && A.through && B.through) return Pair.Through;
            if (!g.cut && g.throughMode && A.through != B.through && Mode(net, A.through ? B : A) == KaidoNetwork.SidewalkMode.Continue) return Pair.Mouth;
            // 角を回すのは、角をはさむ 2 本の枝の両方に歩道があるときだけ。片方なら、その枝の歩道を隅切りに沿って相手の車道の縁の延長線まで伸ばす
            // （道なりの 2 本の間は相手の縁が同じ線なので何もしない）
            if (SA == null || SB == null) return A.through && B.through ? Pair.None : Pair.Half;
            return Pair.Corner;
        }

        /// <summary>枝 A の交差点の側の端で、沿道の線 r の側が近すぎる道と帯が重なっているか。</summary>
        static bool OverlapAtEnd(KaidoNetwork net, KaidoNodes.Approach A, KaidoNetwork.SideLine r)
        {
            float len = net.splineContainer.Splines[A.arm.spline].GetLength(), d = A.arm.end ? len : 0f;
            return KaidoClearance.Open(net, r.spline, r.left, d - 0.01f, d + 0.01f).Count == 0;
        }

        /// <summary>
        /// 角の枠: 2 本の縁の、区画線の切れ目の位置の点と向き、歩道の外縁の幅、歩道の帯を切り詰める距離。
        /// 交差点の切り詰め（trim）は車道どうしが重ならない距離なので、車道より広い歩道の帯は鋭角の角で互いに（と相手の車道に）重なる。
        /// 帯どうしの重なりのいちばん遠い点は 2 本の歩道の外縁が交わる街区の角 Q なので、Q が切り口より先にある枝はそこまで切る。
        /// 90° や鈍角では Q は切り口より手前にあり、何も変わらない。片方に歩道が無ければ相手の幅で仮の外縁を置く。
        /// </summary>
        struct Frame { public Vector3 PA, dA, PB, dB; public float wA, wB, cutA, cutB, sA, sB; public bool joined, qA, qB, shortEnd; public float qcutA, qcutB, dyA, dyB; }   // sA / sB: 角の曲線が縁を離れる距離（PA / PB の位置）。joined: 端の外縁を相手と突き合わせて詰めた（外縁の線が無い）。qA / qB: その端を街区の角 Q まで切り詰めた（端の外縁が Q）

        /// <summary>
        /// 枝 2 本の道なりの継ぎ目（切り離し方式）か。KaidoNodes はこの角の車道の縁を隅切り無しの滑らかな曲線にするので、
        /// 歩道の外縁もその曲線を外へずらした曲線にする（街区の角 Q は作らない。Q で切り詰めもしない）。
        /// </summary>
        static bool Seam(KaidoNodes.Geometry g, KaidoNodes.Approach A, KaidoNodes.Approach B) => g.cut && A.through && B.through;

        static Frame CornerFrame(KaidoNetwork net, KaidoNodes.Approach A, KaidoNodes.Approach B, KaidoNetwork.SideLine SA, KaidoNetwork.SideLine SB, bool seam)
        {
            var f = new Frame();
            // 角の曲線は区画線の切れ目から。細い鋭角で鼻先を切り口より先へ下げた角は、その接点から（KaidoNodes.NoseBeyondCut が cornerDist に入れる）
            f.sA = Mathf.Max(A.markTrim, A.cornerDistA); f.sB = Mathf.Max(B.markTrim, A.cornerDistB);
            EdgePoint(net, A, true, f.sA, out f.PA, out f.dA);    // dA: 交差点へ向かう向き（EdgePoint は外向きを返す）
            EdgePoint(net, B, false, f.sB, out f.PB, out f.dB);   // dB: 交差点から外へ向かう向き
            f.dA = -f.dA;
            var r = SA ?? SB;
            f.wA = SA != null ? OuterWidth(net, SA, A) : NominalOuter(r); f.wB = SB != null ? OuterWidth(net, SB, B) : NominalOuter(r);
            f.cutA = f.sA; f.cutB = f.sB;
            Vector3 fa = f.dA; fa.y = 0f; fa.Normalize(); Vector3 fb = f.dB; fb.y = 0f; fb.Normalize();
            Vector2 pao = XZ(f.PA + Vector3.Cross(Vector3.up, fa) * f.wA), pbo = XZ(f.PB + Vector3.Cross(Vector3.up, fb) * f.wB);
            Vector2 u = XZ(fa), v = XZ(fb);
            float cr = u.x * v.y - u.y * v.x;
            bool shortA = false, shortB = false;   // Q まで切り詰められなかった（区間の長さで止まった）端
            if (!seam && Mathf.Abs(cr) > 1e-3f)
            {
                // 外縁どうしの交点 Q = pao + u*tA = pbo + v*tB。tA < 0 なら Q は A の切り口より外（鋭角）、tB > 0 なら B の切り口より外
                Vector2 w = pbo - pao;
                float tA = (w.x * v.y - w.y * v.x) / cr, tB = (w.x * u.y - w.y * u.x) / cr;
                if (tA < 0f) { f.cutA = Mathf.Max(f.sA, Mathf.Min(f.sA - tA, CutCap(net, A))); shortA = f.cutA < f.sA - tA - 0.01f; f.qA = !shortA; }
                if (tB > 0f) { f.cutB = Mathf.Max(f.sB, Mathf.Min(f.sB + tB, CutCap(net, B))); shortB = f.cutB < f.sB + tB - 0.01f; f.qB = !shortB; }
                // Q は切れ目の位置の向きで延ばした線の交点なので、切り詰めた先の実際の縁（分割点の向きの差・曲がり）では数 cm ずれる。
                // 切り詰めた先の縁の点と向きで交点を求め直す（ずれたままだと、直線の歩道の端の外縁の点が両側で別の点になり、角の外縁に細いとがりが出る）。
                // 求め直した Q が区間の半分より先なら、その端は Q まで届いていない（届いた扱いのままだと、その先で重なる分を誰も受け持たない）
                for (int it = 0; it < 6 && (f.qA || f.qB); it++)
                {
                    EdgePoint(net, A, true, f.cutA, out Vector3 qa, out Vector3 oa);
                    EdgePoint(net, B, false, f.cutB, out Vector3 qb, out Vector3 ob);
                    Vector3 fa2 = -oa; fa2.y = 0f; fa2.Normalize(); Vector3 fb2 = ob; fb2.y = 0f; fb2.Normalize();
                    Vector2 a2 = XZ(qa + Vector3.Cross(Vector3.up, fa2) * f.wA), b2 = XZ(qb + Vector3.Cross(Vector3.up, fb2) * f.wB), u2 = XZ(fa2), v2 = XZ(fb2);
                    float c2 = u2.x * v2.y - u2.y * v2.x;
                    if (Mathf.Abs(c2) < 1e-3f) break;
                    Vector2 w2 = b2 - a2;
                    float ta = (w2.x * v2.y - w2.y * v2.x) / c2, tb = (w2.x * u2.y - w2.y * u2.x) / c2;
                    bool moved = false;
                    if (f.qA && Mathf.Abs(ta) > 1e-4f) { float want = f.cutA - ta, c = Mathf.Clamp(want, f.sA, CutCap(net, A)); moved |= Mathf.Abs(c - f.cutA) > 1e-4f; f.cutA = c; if (want > c + 0.01f) { shortA = true; f.qA = false; } }
                    if (f.qB && Mathf.Abs(tb) > 1e-4f) { float want = f.cutB + tb, c = Mathf.Clamp(want, f.sB, CutCap(net, B)); moved |= Mathf.Abs(c - f.cutB) > 1e-4f; f.cutB = c; if (want > c + 0.01f) { shortB = true; f.qB = false; } }
                    if (!moved) break;
                }
            }
            // 街区の角 Q まで届かない（区間が短い）角は、どちらの帯も切り詰めない。島は直線の歩道どうしの突き合わせ（中間線・平均の高さ）が作り、
            // 角の歩道は鼻先の曲線だけを受け持つ。区間の半分まで切り詰めて角の歩道が島を作ると、切り詰めの長さが 2 本で違うので、
            // 片方は角の歩道・向かいは直線の歩道という所ができ、形も高さも合わない
            if (shortA || shortB) { shortA = shortB = true; f.qA = f.qB = false; f.cutA = f.sA; f.cutB = f.sB; }
            f.shortEnd = shortA || shortB;
            // Q まで切り詰められなかった端の外縁は、そこでつながる直線の歩道の端の外縁にそろえる（その先の直線の歩道は相手と突き合わせて細い。
            // 決まった幅のままだと外縁が相手の車道の上に出る。幅が自動の歩道は OuterWidth が既に直線の歩道と同じ相手で詰めている）
            // 狭い側だけでなく、すき間を埋めて決まった幅より広げた側も同じ（片方だけ決まった幅のままだと、角の歩道の端と直線の歩道の端で外縁の位置も高さも違い、島がちぎれる）
            if (shortA && SA != null && SB != null && !AutoWidth(SA)) { float w = EndOuter(net, SA, A, f.cutA, out float dy, out bool jo); if (jo || Mathf.Abs(w - f.wA) > 0.01f) { f.wA = w; f.dyA = dy; f.joined = true; } }
            if (shortB && SA != null && SB != null && !AutoWidth(SB)) { float w = EndOuter(net, SB, B, f.cutB, out float dy, out bool jo); if (jo || Mathf.Abs(w - f.wB) > 0.01f) { f.wB = w; f.dyB = dy; f.joined = true; } }
            // 坂の角: 両端（直線の歩道の端）の路面の縁の高さの差を、角の歩道の外縁（端 → 街区の角 Q → 端）に沿って WalkCornerGrade 以下で配れる長さになるまで、
            // 両方の帯を同じだけ切り詰めて角の歩道に回す（角の歩道の外縁の高さは両端の高さを外縁に沿った長さで補間する。外縁が街区の角の 0.5m しか無いと急な面になる）。
            // 高さの差の無い角は何も変わらない。外縁の長さは決まった幅で測る（ComputeWalkCuts と Corner で同じ切り詰めになるように）
            f.qcutA = f.cutA; f.qcutB = f.cutB;   // 坂で延ばす前（点で立つ物はここまでで切る）
            if (!seam && Cover != null && SA != null && SB != null && !f.joined && !f.shortEnd)
                for (int it = 0; it < 4; it++)
                {
                    EdgePoint(net, A, true, f.cutA, out Vector3 qa, out Vector3 oa);
                    EdgePoint(net, B, false, f.cutB, out Vector3 qb, out Vector3 ob);
                    Vector3 ua = -oa; ua.y = 0f; ua.Normalize(); Vector3 vb = ob; vb.y = 0f; vb.Normalize();
                    Vector3 sa = Vector3.Cross(Vector3.up, ua), sb = Vector3.Cross(Vector3.up, vb);   // 角の歩道の側（外向き）
                    float ya = Cover.Height(qa - sa * 0.05f, Level), yb = Cover.Height(qb - sb * 0.05f, Level);   // SnapToRoad と同じ所
                    if (float.IsNaN(ya) || float.IsNaN(yb)) break;
                    Vector2 a2 = XZ(qa + sa * NominalOuter(SA)), b2 = XZ(qb + sb * NominalOuter(SB)), u2 = XZ(ua), v2 = XZ(vb);
                    float L = Vector2.Distance(a2, b2), c2 = u2.x * v2.y - u2.y * v2.x;
                    if (Mathf.Abs(c2) > 1e-3f) { Vector2 w2 = b2 - a2; float ta = (w2.x * v2.y - w2.y * v2.x) / c2, tb = (w2.x * u2.y - w2.y * u2.x) / c2; if (ta > 0f && tb < 0f) L = ta - tb; }
                    float need = Mathf.Abs(ya - yb) / WalkCornerGrade - L;
                    if (need <= 0.05f) break;
                    float ca = Mathf.Min(f.cutA + need * 0.5f, Mathf.Max(f.cutA, CutCap(net, A))), cb = Mathf.Min(f.cutB + need * 0.5f, Mathf.Max(f.cutB, CutCap(net, B)));
                    if (ca - f.cutA < 0.01f && cb - f.cutB < 0.01f) break;
                    if (ca > f.cutA + 0.01f) f.qA = false;
                    if (cb > f.cutB + 0.01f) f.qB = false;
                    f.cutA = ca; f.cutB = cb;
                }
            return f;
        }

        /// <summary>角の歩道の外縁の勾配の上限（坂の角で、両端の高さの差をこれ以下で配れるまで角の歩道を延ばす）。</summary>
        const float WalkCornerGrade = 0.12f;

        /// <summary>角の歩道の外縁の高さを均すときの勾配の上限（WalkCornerGrade で延ばした長さなら両端の差を入れても収まる）。</summary>
        const float WalkOuterGrade = 0.2f;

        /// <summary>角の歩道の外縁の点をほかの車道の縁で止めるとき、車道を探し始める内縁からの距離 (m)。縁石（0.18）の外。</summary>
        const float CornerReach0 = 0.2f;

        /// <summary>角の歩道が直線の歩道から受け持つ分（切り詰めた分）の、車道の縁に沿った点の間隔 (m)。</summary>
        const float EdgeStep = 1f;

        /// <summary>
        /// 枝 A の車道の縁に沿って a から b まで（交差点からの距離。両端は含まない、a → b の順）の、線を折る所。車道の帯の分割点は必ず入れる
        /// （車道の縁はそこで折れる。飛ばすと線が折れ目を弦で渡り、カーブの内側で車道の縁との間に細い隙間ができる）。間が EdgeStep より長ければ等分する。
        /// </summary>
        static List<float> EdgeStations(KaidoNetwork net, KaidoNodes.Approach A, float a, float b)
        {
            var knots = new List<float> { a };
            var cs = CenterStrips != null && A.arm.spline < CenterStrips.Length ? CenterStrips[A.arm.spline] : null;
            if (cs != null)
            {
                float len = net.splineContainer.Splines[A.arm.spline].GetLength(), lo = Mathf.Min(a, b), hi = Mathf.Max(a, b);
                var rows = new List<float>();
                foreach (var s in cs) { float d = A.arm.end ? len - s.distance : s.distance; if (d > lo + 0.02f && d < hi - 0.02f) rows.Add(d); }
                rows.Sort(); if (a > b) rows.Reverse();
                knots.AddRange(rows);
            }
            knots.Add(b);
            var res = new List<float>();
            for (int i = 0; i + 1 < knots.Count; i++)
            {
                if (i > 0) res.Add(knots[i]);
                int n = Mathf.CeilToInt(Mathf.Abs(knots[i + 1] - knots[i]) / EdgeStep);
                for (int k = 1; k < n; k++) res.Add(Mathf.Lerp(knots[i], knots[i + 1], (float)k / n));
            }
            return res;
        }

        /// <summary>歩道の帯を切り詰められる上限（区間の半分。両端の交差点で取り合わない）。</summary>
        static float CutCap(KaidoNetwork net, KaidoNodes.Approach A) => net.splineContainer.Splines[A.arm.spline].GetLength() * 0.5f;

        /// <summary>歩道の線 r の外縁の、車道の縁からの距離。</summary>
        static float NominalOuter(KaidoNetwork.SideLine r) => r.offset + 0.18f + SidewalkWidth(r);

        /// <summary>
        /// 枝 A の端（区画線の切れ目）での、歩道の線 r の外縁の距離。幅が自動の歩道は、直線の歩道と同じ相手（ほかの路面の縁）で
        /// 向かいの歩道との中間線まで（突き合わせ）に詰めた幅を引き継ぐ。角の歩道だけ決まった幅にすると、狭い分離帯で相手の車道へ出る・
        /// 直線の歩道と幅が合わず段差になる。縁の情報が無いとき（Build より前の ComputeWalkCuts）は決まった幅
        /// </summary>
        static float OuterWidth(KaidoNetwork net, KaidoNetwork.SideLine r, KaidoNodes.Approach A)
            => AutoWidth(r) ? EndOuter(net, r, A, A.markTrim) : NominalOuter(r);

        /// <summary>
        /// 枝 A の端から dist の所での、直線の歩道 r の外縁の距離。直線の歩道と同じ相手（ほかの路面の縁）で詰めた幅
        /// （向かいの歩道との中間線まで。直線の歩道の押し出しが使う外縁と同じ値）。縁の情報が無いとき（ComputeWalkCuts）は決まった幅
        /// </summary>
        static float EndOuter(KaidoNetwork net, KaidoNetwork.SideLine r, KaidoNodes.Approach A, float dist) => EndOuter(net, r, A, dist, out _, out _);

        /// <summary>dy: その所の外縁の高さの補正（直線の歩道の端と同じ。外縁を詰めていなければ 0）。joined: 向かいの歩道と突き合わせている。</summary>
        static float EndOuter(KaidoNetwork net, KaidoNetwork.SideLine r, KaidoNodes.Approach A, float dist, out float dy, out bool joined)
        {
            dy = 0f; joined = false;
            if (lastEdges != null && nodeStrips != null && r.spline >= 0 && r.spline < nodeStrips.Length)
            {
                var strip = nodeStrips[r.spline];
                if (strip != null && strip.Count >= 2)
                {
                    float len = net.splineContainer.Splines[r.spline].GetLength();
                    float d = A.arm.end ? len - dist : dist;
                    bool auto = AutoWidth(r);
                    var o = OuterLimit(net, lastEdges, strip, r.spline, r.left ? -1 : 1, net.SegmentWidth(r.spline) * 0.5f + Mathf.Max(0f, r.offset), auto ? AutoMaxWidth : SidewalkWidth(r), auto)(d);
                    joined = o.joined;
                    if (!auto && (o.joined || Mathf.Abs(o.w - SidewalkWidth(r)) > 0.01f)) dy = o.dy;   // Extrude と同じ: 突き合わせた所・外縁を詰めた所だけ
                    return r.offset + 0.18f + (auto ? (o.joined ? Mathf.Max(0f, o.w) : Mathf.Min(o.w, 2.5f)) : Mathf.Max(0f, o.w));   // 決まった幅でも、近い向かいの歩道とは中間線まで広げて突き合わせる（押し出しと同じ）
                }
            }
            return NominalOuter(r);
        }

        /// <summary>
        /// 全交差点の角について、歩道の帯を切り詰める距離（WalkCuts）を集める。Build（直線の歩道）より前に Generator が呼ぶ。
        /// 切り口（trim）より先まで切る組だけ入れる。
        /// </summary>
        public static Dictionary<(int spline, bool end, bool left), float> ComputeWalkCuts(KaidoNetwork net, List<KaidoNodes.Geometry> geoms)
        {
            var res = new Dictionary<(int, bool, bool), float>();
            StandCuts = new Dictionary<(int, bool, bool), float>();
            ShortPairs = new HashSet<(int, int)>();
            void Put(Dictionary<(int, bool, bool), float> dst, KaidoNodes.Approach A, bool leftOfArm, float cut)
            {
                if (cut <= A.markTrim + 0.02f) return;
                bool splineLeft = A.arm.end ? !leftOfArm : leftOfArm;   // 枝の向きに対する左右 → 区間の向きに対する左右
                var key = (A.arm.spline, A.arm.end, splineLeft);
                if (!dst.TryGetValue(key, out float old) || cut > old) dst[key] = cut;
            }
            foreach (var g in geoms)
            {
                int n = g.approaches.Count;
                for (int i = 0; i < n; i++)
                {
                    var A = g.approaches[i];
                    var B = g.approaches[(i + 1) % n];
                    var mode = PairMode(net, g, A, B, out var SA, out var SB);
                    if (mode == Pair.Half && HalfBand(net, g, SA != null ? B : A) > 0f)
                    {
                        // 片方だけの歩道が相手の縁に沿う帯へ回る角: 街区の角 Q は 2 本の帯の外縁の角。Q が切り口より先なら、歩道のある枝をそこまで切る（HalfCorner が受け持つ）
                        var hf = CornerFrame(net, A, B, SA, SB, false);
                        if (SA != null) { Put(res, A, true, hf.cutA); Put(StandCuts, A, true, hf.qcutA); }
                        else { Put(res, B, false, hf.cutB); Put(StandCuts, B, false, hf.qcutB); }
                        continue;
                    }
                    if (mode != Pair.Corner) continue;
                    var f = CornerFrame(net, A, B, SA, SB, Seam(g, A, B));
                    if (f.shortEnd) { ShortPairs.Add((A.arm.spline, B.arm.spline)); ShortPairs.Add((B.arm.spline, A.arm.spline)); }
                    Put(res, A, true, f.cutA);
                    Put(res, B, false, f.cutB);
                    Put(StandCuts, A, true, f.qcutA);
                    Put(StandCuts, B, false, f.qcutB);
                }
            }
            return res;
        }

        /// <summary>
        /// 片方の枝だけに歩道がある角で、歩道の無い相手の枝 other の縁に沿って続ける帯の長さ（相手の切り口から）。
        /// 相手の枝に横断歩道があれば、その奥の端 +0.5m（歩く人の着く所まで歩道）。無ければ 0（相手の縁の線で止める）。
        /// </summary>
        static float HalfBand(KaidoNetwork net, KaidoNodes.Geometry g, KaidoNodes.Approach other)
            => other.arm.crosswalk && g.approaches.Count >= 3 ? net.intersection.crosswalkInset + net.intersection.crosswalkLength + 0.5f : 0f;

        /// <summary>脇道の口の歩道の扱い。自動は巻き込む（続けるのは手で選んだときだけ）。</summary>
        public static KaidoNetwork.SidewalkMode Mode(KaidoNetwork net, KaidoNodes.Approach S)
            => S.arm.sidewalk == KaidoNetwork.SidewalkMode.Continue ? KaidoNetwork.SidewalkMode.Continue : KaidoNetwork.SidewalkMode.Wrap;

        /// <summary>
        /// 枝 A の角に面した側（leftOfArm: 枝の向き＝交差点から外へ、に対して左）にある歩道の線で、交差点の近くまで来ているもの。
        /// </summary>
        static KaidoNetwork.SideLine FindSidewalk(KaidoNetwork net, KaidoNodes.Approach A, bool leftOfArm)
        {
            foreach (var r in AtNode(net, A, leftOfArm, 0)) if (r.type == RT.Sidewalk) return r;
            return null;
        }

        /// <summary>枝 A の歩道の線 r と組になる縁石（同じ側・層・オフセット）が、交差点の近くまで来ているか（縁石付きの歩道として角・交差点の中へ続けるか）。</summary>
        static bool CurbNear(KaidoNetwork net, KaidoNodes.Approach A, KaidoNetwork.SideLine r)
        {
            if (r == null) return true;   // 歩道の無い枝は縁石の有無を決めない（相手の側で決まる）
            float len = net.splineContainer.Splines[A.arm.spline].GetLength();
            foreach (var c in net.sideLines)
            {
                if (c == null || c.type != RT.Curb || c.spline != r.spline || c.left != r.left || c.layer != r.layer || Mathf.Abs(c.offset - r.offset) > 0.05f) continue;
                float a = Mathf.Min(c.from, c.to) * len, e = Mathf.Max(c.from, c.to) * len;
                if (A.arm.end ? e >= len - A.markTrim - 1f : a <= A.markTrim + 1f) return true;
            }
            return false;
        }

        /// <summary>枝 A の角に面した側で、層 layer の、交差点の近くまで来ている沿道の線。</summary>
        static List<KaidoNetwork.SideLine> AtNode(KaidoNetwork net, KaidoNodes.Approach A, bool leftOfArm, int layer)
        {
            var res = new List<KaidoNetwork.SideLine>();
            // 枝の向きは、始点の枝ならスプラインの向き、終点の枝なら逆向き
            bool splineLeft = A.arm.end ? !leftOfArm : leftOfArm;
            float len = net.splineContainer.Splines[A.arm.spline].GetLength();
            foreach (var r in net.sideLines)
            {
                if (r == null || r.layer != layer || r.spline != A.arm.spline || r.left != splineLeft) continue;
                float a = Mathf.Min(r.from, r.to) * len, c = Mathf.Max(r.from, r.to) * len;
                if (A.arm.end ? c >= len - A.markTrim - 1f : a <= A.markTrim + 1f) res.Add(r);
            }
            return res;
        }

        /// <summary>道なりの枝の、切り詰めていないストリップ上で、区画線の切れ目から交差点の中心まで歩道を続ける。</summary>
        static void Continue(KaidoNetwork net, KaidoNodes.Approach T, KaidoNetwork.SideLine r, List<Sample>[] uncut, Builder b, List<Material> mats, float curbTop)
        {
            var strip = uncut[T.arm.spline];
            if (strip == null || strip.Count < 2 || T.markTrim < 0.05f) return;
            float len = strip[strip.Count - 1].distance;
            float a = T.arm.end ? len - T.markTrim : 0f, c = T.arm.end ? len : T.markTrim;
            // なぞった範囲の分だけ（交差点の中で止めたなら、そこまで）
            float rl = net.splineContainer.Splines[T.arm.spline].GetLength(), lo = Mathf.Min(r.from, r.to), hi = Mathf.Max(r.from, r.to);
            if (lo > 0.001f) a = Mathf.Max(a, lo * rl);
            if (hi < 0.999f) c = Mathf.Min(c, hi * rl);
            if (c - a < 0.05f) return;
            int sgn = r.left ? -1 : 1;
            float half = net.SegmentWidth(T.arm.spline) * 0.5f;
            int csub = SubOf(mats, MaterialOf(r));
            noCurb = !CurbNear(net, T, r);
            foreach (var (oa, ob) in KaidoClearance.Open(net, T.arm.spline, r.left, a, c))   // 近すぎる道と帯が重なる所は作らない（区間の沿道と同じ）
            {
                if (ob - oa < 0.05f) continue;
                KaidoMeshBuilder.ShiftSide = sgn;
                try { Sidewalk(b, strip, oa, ob, sgn * (half + r.offset), sgn, SidewalkWidth(r), curbTop, csub, WalkSub(mats, r, csub)); }
                finally { KaidoMeshBuilder.ShiftSide = 0; }
            }
            noCurb = false;
        }

        /// <summary>角の曲線の点のうち、両端（PA / PB）からこの距離 (m) 以内の点は両端と同じ点とみなす。</summary>
        const float EndNear = 0.05f;

        /// <summary>角の縁石の線: A の縁の点 PA から、隅切りの曲線（切り離し方式なら交差点の面の角の曲線）を通って B の縁の点 PB まで。ua: A の交差点へ向かう向き、ub: B の外へ向かう向き。</summary>
        static void CurvePoints(KaidoNodes.Geometry g, KaidoNodes.Approach A, Vector3 PA, Vector3 PB, Vector2 ua, Vector2 ub, float radius, List<Vector3> pts)
        {
            Vector2 pa = XZ(PA), pb = XZ(PB);
            float cross = ua.x * ub.y - ua.y * ub.x;
            pts.Add(PA);
            if (g.cut && A.cornerToNext.Count > 0)
            {
                // 切り離し方式: 交差点の面の角の曲線そのものに沿う（縁石が路面の縁と一致する）
                // 両端（PA / PB）とほぼ同じ点は入れない: 鼻先の弧（KaidoNodes.NoseBeyondCut）は両端の接点を含む。PA / PB は帯の分割点の間の補間、弧の端は
                // スプラインそのものなので、曲がった枝では 1〜2cm ずれて重ならず、端に向きの違う短い辺ができて、そこから外縁へ引く線が暴れる
                foreach (var p in A.cornerToNext)
                {
                    Vector2 q = XZ(p);
                    if ((q - pa).sqrMagnitude < EndNear * EndNear || (q - pb).sqrMagnitude < EndNear * EndNear) continue;
                    pts.Add(new Vector3(p.x, 0f, p.z));
                }
            }
            else if (Mathf.Abs(cross) > 1e-3f)
            {
                // 2 本の縁の直線の交点 X
                Vector2 w = pb - pa;
                float t = (w.x * ub.y - w.y * ub.x) / cross;
                Vector2 X = pa + ua * t;
                float da = Vector2.Distance(X, pa), db = Vector2.Distance(X, pb);
                float phi = Vector2.Angle(-ua, ub) * Mathf.Deg2Rad;     // X から見た 2 本の縁の開き
                if (t > 0f && phi > 0.05f && phi < Mathf.PI - 0.05f)
                {
                    float a = Mathf.Min(radius / Mathf.Tan(phi * 0.5f), da, db);
                    float rr = a * Mathf.Tan(phi * 0.5f);
                    Vector2 T1 = X - ua * a, T2 = X + ub * a;
                    if (rr > 0.05f)
                    {
                        Vector2 bis = (-ua + ub).normalized;
                        Vector2 O = X + bis * (rr / Mathf.Sin(phi * 0.5f));
                        Vector2 e1 = T1 - O, e2 = T2 - O;
                        float ang = Vector2.SignedAngle(e1, e2);
                        int steps = Mathf.Max(3, Mathf.CeilToInt(Mathf.Abs(ang) / 12f));
                        for (int k = 0; k <= steps; k++) { Vector2 e = Rot(e1, ang * k / steps); pts.Add(new Vector3(O.x + e.x, 0f, O.y + e.y)); }
                    }
                    else pts.Add(new Vector3(X.x, 0f, X.y));
                }
            }
            pts.Add(PB);
        }

        /// <summary>
        /// 角の歩道の縁石の線（ストリップ）の高さを、その真下の路面（区間の路面・交差点の面）の縁の高さにする。
        /// 縁石は路面の縁に沿う物なので、直線の部分も角の円弧も同じ高さ・同じ断面で路面に載り、高さの違う 2 本の道の間では交差点の面に沿って
        /// なめらかに移る（両端は直線の歩道の端と同じ路面の縁なので段にならない）。sgn: right * sgn が歩道の側。路面が見つからなければ元の高さ。
        /// </summary>
        static void SnapToRoad(List<Sample> strip, int sgn)
        {
            if (Cover == null) return;
            for (int k = 0; k < strip.Count; k++)
            {
                var s = strip[k];
                Vector3 toRoad = -s.right * sgn; toRoad.y = 0f;
                if (toRoad.sqrMagnitude < 1e-8f) continue;
                float y = Cover.Height(s.pos + toRoad.normalized * 0.05f, Level);   // 縁のわずかに内側（縁ちょうどは三角形の外れになりやすい）
                if (float.IsNaN(y)) continue;
                s.pos.y = y; strip[k] = s;
            }
        }

        /// <summary>外縁の角 q の真正面（内縁で q に最も近い点）に分割点を足す（無いと q の手前と先の点を直線で結んで、外縁の角が欠ける）。</summary>
        static void InsertFacing(List<Sample> strip, Vector2 q)
        {
            int bestK = -1; float bestT = 0f, bestD = float.MaxValue;
            for (int k = 0; k + 1 < strip.Count; k++)
            {
                Vector2 a0 = XZ(strip[k].pos), a1 = XZ(strip[k + 1].pos), ab = a1 - a0;
                float tt = ab.sqrMagnitude > 1e-8f ? Mathf.Clamp01(Vector2.Dot(q - a0, ab) / ab.sqrMagnitude) : 0f;
                float dd = (a0 + ab * tt - q).sqrMagnitude;
                if (dd < bestD) { bestD = dd; bestK = k; bestT = tt; }
            }
            if (bestK < 0) return;
            float d0 = strip[bestK].distance, d1 = strip[bestK + 1].distance, dq = Mathf.Lerp(d0, d1, bestT);
            if (dq <= d0 + 0.02f || dq >= d1 - 0.02f) return;
            Vector3 seg = strip[bestK + 1].pos - strip[bestK].pos; seg.y = 0f; seg.Normalize();
            strip.Insert(bestK + 1, new Sample { pos = Vector3.Lerp(strip[bestK].pos, strip[bestK + 1].pos, bestT), forward = seg, right = Vector3.Cross(Vector3.up, seg), up = Vector3.up, distance = dq });
        }

        /// <summary>線分 a0-a1 と b0-b1 が端以外で交わるか（平面）。</summary>
        static bool SegCross(Vector2 a0, Vector2 a1, Vector2 b0, Vector2 b1)
        {
            float C(Vector2 o, Vector2 p, Vector2 q) => (p.x - o.x) * (q.y - o.y) - (p.y - o.y) * (q.x - o.x);
            float d1 = C(b0, b1, a0), d2 = C(b0, b1, a1), d3 = C(a0, a1, b0), d4 = C(a0, a1, b1);
            const float e = 1e-6f;
            return ((d1 > e && d2 < -e) || (d1 < -e && d2 > e)) && ((d3 > e && d4 < -e) || (d3 < -e && d4 > e));
        }

        /// <summary>2 本の直線 p + u*s と q + v*t の交点（平行なら false）。</summary>
        static bool IntersectXZ(Vector2 p, Vector2 u, Vector2 q, Vector2 v, out Vector2 x)
        {
            float cr = u.x * v.y - u.y * v.x;
            x = p;
            if (Mathf.Abs(cr) < 1e-3f) return false;
            Vector2 w = q - p;
            x = p + u * ((w.x * v.y - w.y * v.x) / cr);
            return true;
        }

        /// <summary>
        /// 片方の枝だけに歩道がある角:その歩道を、車道側の縁は隅切りの曲線に沿わせて、相手の枝の車道の縁を交差点側へ延ばした線まで伸ばす
        /// （相手の道へは回り込まない）。曲線が相手の縁の線に着いたら、その線に沿って外縁まで縁石を通す（横断歩道に面した端）。
        /// 曲線が先に外縁に着いたらそこが先端。外縁は自分の歩道の外縁の線のまま。
        /// </summary>
        static void HalfCorner(KaidoNetwork net, KaidoNodes.Geometry g, KaidoNodes.Approach A, KaidoNodes.Approach B, KaidoNetwork.SideLine SA, KaidoNetwork.SideLine SB, Builder b, List<Material> mats)
        {
            bool onA = SA != null;
            var r = onA ? SA : SB;
            var fr = CornerFrame(net, A, B, SA, SB, false);
            float radius = g.node.cornerRadius >= 0f ? g.node.cornerRadius : net.cornerRadius;
            Vector2 ua = XZ(fr.dA).normalized, ub = XZ(fr.dB).normalized;
            var curve = new List<Vector3>();
            CurvePoints(g, A, fr.PA, fr.PB, ua, ub, radius, curve);
            // 高さ: A の端から B の端へ距離で補間
            {
                float total = 0f; for (int k = 1; k < curve.Count; k++) total += Vector2.Distance(XZ(curve[k - 1]), XZ(curve[k]));
                float acc = 0f, y0 = fr.PA.y, y1 = fr.PB.y;
                for (int k = 0; k < curve.Count; k++)
                {
                    if (k > 0) acc += Vector2.Distance(XZ(curve[k - 1]), XZ(curve[k]));
                    var p = curve[k]; p.y = Mathf.Lerp(y0, y1, total > 1e-3f ? acc / total : 0f); curve[k] = p;
                }
            }
            if (!onA) curve.Reverse();
            // 塗った枝の縁の点 P0、交差点へ向かう向き u、外向き（歩道の側）nOut、外縁の距離 w。相手の縁の線は Po を通る向き v
            Vector3 P0 = onA ? fr.PA : fr.PB, Po = onA ? fr.PB : fr.PA;
            Vector3 d3 = onA ? fr.dA : -fr.dB; d3.y = 0f; d3.Normalize();
            Vector3 nOut3 = onA ? Vector3.Cross(Vector3.up, fr.dA) : Vector3.Cross(Vector3.up, fr.dB); nOut3.y = 0f; nOut3.Normalize();
            Vector2 u = XZ(d3), nOut = XZ(nOut3), v = onA ? ub : ua, p0 = XZ(P0), po = XZ(Po);
            float w = onA ? fr.wA : fr.wB;
            float Side(Vector2 p) { Vector2 q = p - po; return q.x * v.y - q.y * v.x; }   // 相手の縁の線からの符号付き距離
            float Up(Vector2 p) => Vector2.Dot(p - p0, nOut);                            // 自分の縁からの外向きの距離
            float s0 = Side(p0);
            if (Mathf.Abs(s0) < 0.05f) return;
            float den = u.x * v.y - u.y * v.x;
            if (Mathf.Abs(den) < 1e-3f) return;
            Vector2 o0 = p0 + nOut * w;
            // 歩道の帯 = 自分の帯（縁から外縁まで）＋相手の縁に沿う帯（相手の縁の線から同じ幅、相手の切り口から lb まで）。
            // lb は相手の枝に横断歩道があればその奥の端 +0.5m（歩く人の着く所まで歩道）、無ければ 0（相手の縁の線で止める）。
            // 内縁（縁石の線）= 帯が車道に面する縁: 曲線を相手の縁の線に着くまで、そこから相手の縁の線に沿って帯の終わり tEnd まで。
            // 曲線が相手の縁の線より先に帯の外（相手の帯が無いときの外縁）へ出たら、そこが先端
            var other = onA ? B : A;
            Vector2 vOut = onA ? ub : -ua;                                        // 相手の縁の線の、交差点から外への向き
            Vector2 nB = new Vector2(-vOut.y, vOut.x); if (Side(po + nB) * Mathf.Sign(s0) < 0f) nB = -nB;   // 相手の縁の線から歩道の側
            float lb = HalfBand(net, g, other);
            bool cw = lb > 0f;
            float reach = w - r.offset;   // 内縁が自分の外縁に着く、縁からの距離
            float dv = Vector2.Dot(vOut, nOut);
            // 相手の縁（切り口から外へ t）: 切り口より先は相手の道の実際の縁（曲がる道なら曲がる。直線で延ばすと相手の車道に乗る）、手前は切り口での向きの直線。
            // n は縁から歩道の側への向き
            float oS = onA ? fr.sB : fr.sA;   // 相手の縁の Po の距離
            float tMaxO = Mathf.Max(0f, net.splineContainer.Splines[other.arm.spline].GetLength() * 0.5f - oS);
            lb = Mathf.Min(lb, tMaxO);   // 相手の縁に沿う帯は、相手の区間で取れる長さ（半分）まで（その先は隣の交差点の面。延ばすと面の上に出て沈められ、裏返る）
            (Vector2 p, Vector2 n) OEdge(float t)
            {
                if (t <= 0f || tMaxO <= 0f) return (po + vOut * t, nB);
                EdgePoint(net, other, !onA, oS + Mathf.Min(t, tMaxO), out Vector3 q, out Vector3 o);
                Vector2 o2 = XZ(o).normalized, n2 = new Vector2(-o2.y, o2.x); if (Vector2.Dot(n2, nB) < 0f) n2 = -n2;
                return (XZ(q), n2);
            }
            var ots = new List<float>();
            {
                float tLim = Mathf.Min(tMaxO, Mathf.Max(lb, dv > 0.05f ? (reach - Up(po)) / dv + 2f : 0f));
                for (float t = 0f; t < tLim; t += 0.5f) ots.Add(t);
                ots.Add(tLim);
            }
            // 相手の縁が自分の外縁に着く所 tE0（着かなければ無し）
            float tE0 = 0f; bool e0 = false;
            for (int k = 1; k < ots.Count && !e0; k++)
            {
                float ha = Up(OEdge(ots[k - 1]).p), hc = Up(OEdge(ots[k]).p);
                if (ha < reach && hc >= reach) { tE0 = Mathf.Lerp(ots[k - 1], ots[k], (reach - ha) / Mathf.Max(1e-6f, hc - ha)); e0 = true; }
                else if (k == 1 && ha >= reach) { e0 = true; }
            }
            bool along = lb > tE0 + 0.02f;                                         // 相手の縁に沿う帯が自分の外縁より先まである
            float tEnd = along ? lb : tE0;
            var inner = new List<Vector3> { curve[0] };
            for (int k = 1; k < curve.Count; k++)
            {
                Vector2 a = XZ(curve[k - 1]), c = XZ(curve[k]);
                float sa = Side(a) * Mathf.Sign(s0), sc = Side(c) * Mathf.Sign(s0), ha = Up(a), hc = Up(c);
                float tS = sc <= 0.001f ? Mathf.Clamp01(sa / Mathf.Max(1e-6f, sa - sc)) : 2f;
                float tH = !along && hc >= reach ? Mathf.Clamp01((reach - ha) / Mathf.Max(1e-6f, hc - ha)) : 2f;
                float t = Mathf.Min(tS, tH);
                if (t > 1f) { inner.Add(curve[k]); continue; }
                var x = Vector3.Lerp(curve[k - 1], curve[k], t);
                if (t > 0.01f) inner.Add(x);
                if (tS <= tH)
                {
                    // 相手の縁に沿って tEnd まで
                    float tx = Vector2.Dot(XZ(x) - po, vOut);
                    if ((e0 || along) && tEnd - tx > 0.02f)
                    {
                        foreach (float ot in ots) if (ot > tx + 0.02f && ot < tEnd - 0.02f) { var q = OEdge(ot).p; inner.Add(new Vector3(q.x, x.y, q.y)); }
                        var e = OEdge(tEnd).p; inner.Add(new Vector3(e.x, x.y, e.y));
                    }
                }
                break;
            }
            if (inner.Count < 2) return;
            // 相手の縁に沿う帯へ回る角で、直線の歩道を街区の角 Q まで切ってある（ComputeWalkCuts。鋭角）: 切った分は車道の縁の折れ線に沿って受け持つ（Corner と同じ）。
            // 始まりの断面・自分の外縁の線は、切った所の縁の点と向き
            {
                float sOwn = onA ? fr.sA : fr.sB, cutOwn = onA ? fr.cutA : fr.cutB;
                if (cw && cutOwn > sOwn + 0.02f)
                {
                    var own = onA ? A : B;
                    var pre = new List<Vector3>();
                    EdgePoint(net, own, onA, cutOwn, out Vector3 pc, out Vector3 dc);
                    pre.Add(pc);
                    foreach (float st in EdgeStations(net, own, cutOwn, sOwn)) { EdgePoint(net, own, onA, st, out Vector3 q, out _); pre.Add(q); }
                    inner.InsertRange(0, pre);
                    d3 = -dc; d3.y = 0f; d3.Normalize();
                    nOut3 = onA ? Vector3.Cross(Vector3.up, d3) : Vector3.Cross(Vector3.up, -d3); nOut3.y = 0f; nOut3.Normalize();
                    P0 = pc; u = XZ(d3); nOut = XZ(nOut3); p0 = XZ(P0); o0 = p0 + nOut * w;
                }
            }
            var strip = new List<Sample>();
            float acc2 = 0f;
            for (int k = 0; k < inner.Count; k++)
            {
                if (k > 0) acc2 += Vector2.Distance(XZ(inner[k - 1]), XZ(inner[k]));
                if (k > 0 && acc2 - strip[strip.Count - 1].distance < 0.02f) continue;
                strip.Add(new Sample { pos = inner[k], up = Vector3.up, distance = acc2 });
            }
            if (strip.Count < 2) return;
            int sgn = onA ? 1 : -1;   // 進む向き（塗った枝から交差点へ）に対して歩道の側
            for (int k = 0; k < strip.Count; k++)
            {
                Vector3 fin = k > 0 ? strip[k].pos - strip[k - 1].pos : strip[k + 1].pos - strip[k].pos;
                Vector3 fout = k + 1 < strip.Count ? strip[k + 1].pos - strip[k].pos : fin;
                fin.y = 0f; fout.y = 0f; fin.Normalize(); fout.Normalize();
                Vector3 f = fin + fout; f = f.sqrMagnitude > 1e-6f ? f.normalized : fout;
                float c = Mathf.Max(0.5f, Vector3.Dot(f, fout));
                var smp = strip[k]; smp.forward = f; smp.right = Vector3.Cross(Vector3.up, f) / c; strip[k] = smp;
            }
            bool curb = CurbNear(net, onA ? A : B, r);
            var ds = new List<float>(); var xs = new List<Vector2>();
            List<float> halfS = null; float halfTotal = 0f;   // 相手の縁に沿う帯へ回る角: 内縁の各点が当たる外縁の位置（外縁の折れ線に沿った長さ）と、外縁の全長
            var low = new List<(float a, float b, float top)>();
            int last = strip.Count - 1;
            // 始まりの断面は直線の歩道の端と同じ向き
            { var s = strip[0]; s.forward = d3; s.right = Vector3.Cross(Vector3.up, d3); strip[0] = s; }
            // 相手の帯の外縁（相手の縁を歩道の幅だけずらした折れ線。切り口の手前は直線で延ばす）と、自分の外縁の線との角 qc
            var oo = new List<Vector2> { po + vOut * -(w * 3f + 5f) + nB * w };
            foreach (float ot in ots) if (ot <= tEnd + 1e-4f) { var (q, n) = OEdge(ot); oo.Add(q + n * w); }
            { var (q, n) = OEdge(tEnd); oo.Add(q + n * w); }
            Vector2 qc = default; int qi = -1;
            for (int k = 0; k + 1 < oo.Count && qi < 0; k++)
                if (IntersectXZ(o0, u, oo[k], oo[k + 1] - oo[k], out var hx))
                {
                    Vector2 e = oo[k + 1] - oo[k]; float f = Vector2.Dot(hx - oo[k], e) / Mathf.Max(1e-8f, e.sqrMagnitude);
                    if (f >= -1e-3f && f <= 1f + 1e-3f && Vector2.Dot(hx - o0, u) >= -0.01f) { qc = hx; qi = k; }
                }
            if (along && qi < 0)
            {
                // 直線の歩道を街区の角 Q まで切った角: 始まりの外縁の点がもう Q の上（自分の外縁の線は長さ 0。前で当たる所は無い）
                float bd = 0.3f * 0.3f; int bk = -1;
                for (int k = 0; k + 1 < oo.Count; k++)
                {
                    Vector2 e = oo[k + 1] - oo[k];
                    float f = e.sqrMagnitude > 1e-8f ? Mathf.Clamp01(Vector2.Dot(o0 - oo[k], e) / e.sqrMagnitude) : 0f;
                    Vector2 h = oo[k] + e * f; float dd = (h - o0).sqrMagnitude;
                    if (dd < bd) { bd = dd; bk = k; }
                }
                if (bk >= 0) { qc = o0; qi = bk; }   // 角は始まりの外縁の点そのもの（別の点にすると、間に細い三角形ができる）
            }
            if (along && qi >= 0)
            {
                // 相手の縁に沿う帯の終わり: 断面は相手の縁に直角（直線の歩道の端と同じ）。外縁は 自分の外縁 → 2 本の外縁の角 → 相手の帯の外縁。
                // 内縁の各点はその点の横向きの先で外縁の折れ線に当てる（Corner と同じ）。角の真正面に分割点を足す（無いと角が欠ける）
                var poly = new List<Vector2> { o0, qc };
                for (int k = qi + 1; k < oo.Count; k++) poly.Add(oo[k]);
                Vector2 fo = oo[oo.Count - 1];
                if ((qc - o0).sqrMagnitude < 0.3f * 0.3f) { qc = o0; poly[1] = o0; }   // 角が始まりの外縁の点のすぐそば（直線の歩道を Q まで切った）: 同じ点（別の点にすると、間に細い三角形ができる）
                InsertFacing(strip, qc);
                halfS = new List<float>(); halfTotal = PolyParam(fo, poly);
                last = strip.Count - 1;
                { Vector2 nE = OEdge(tEnd).n; Vector3 nb3 = new Vector3(nE.x, 0f, nE.y); var s = strip[last]; s.right = nb3 * sgn; s.forward = Vector3.Cross(s.right, Vector3.up).normalized; strip[last] = s; }
                float lastP = 0f;
                for (int k = 0; k < strip.Count; k++)
                {
                    Vector2 p = XZ(strip[k].pos), dir = (XZ(strip[k].right) * sgn).normalized;
                    Vector2 hit = k == 0 ? o0 : k == last ? fo : RayHit(p, dir, poly, w * XZ(strip[k].right).magnitude + RayPast) ?? PolyPoint(PolyParam(p + dir * w, poly), poly);
                    hit = SnapVertex(hit, poly);
                    float s = PolyParam(hit, poly);
                    if (k > 0 && s < lastP) { s = lastP; hit = PolyPoint(s, poly); }
                    lastP = s;
                    ds.Add(strip[k].distance); xs.Add(hit); halfS.Add(k == last ? halfTotal : s);
                }
                // 横断歩道の所は縁石を下げる（直線の歩道の横断歩道の接続部と同じ）。相手の縁の線の上の距離 t → ストリップの距離 L - (tEnd - t)
                float L = strip[last].distance, ci = net.intersection.crosswalkInset;
                low.Add((L - tEnd + ci, L - tEnd + ci + net.intersection.crosswalkLength, CrossingCurbTop));
            }
            else
            {
                // 終わり（外縁の上の点 E）の断面は外縁に沿って戻る向き（縁石の端が外縁に揃い、歩道面は幅 0）。
                // 横の長さは最後の辺に直角に測って縁石の幅になるよう伸ばす
                {
                    Vector3 fl = strip[last].pos - strip[last - 1].pos; fl.y = 0f; fl.Normalize();
                    float c = Mathf.Max(0.5f, Mathf.Abs(fl.x * d3.z - fl.z * d3.x));
                    var s = strip[last]; s.right = -d3 / c * sgn; s.forward = Vector3.Cross(s.right, Vector3.up).normalized; strip[last] = s;
                }
                // 外縁: 自分の歩道の外縁の線の上で、内縁の点を道に直角に写した所（前にしか進めず、E の断面の外の端を越えない）
                Vector3 eOut = strip[last].pos + strip[last].right * sgn * (r.offset + (curb ? 0.18f : 0f));
                float sEnd = Vector2.Dot(XZ(eOut) - o0, u);
                float lastS = 0f;
                for (int k = 0; k < strip.Count; k++)
                {
                    float s = k == last ? sEnd : Mathf.Clamp(Vector2.Dot(XZ(strip[k].pos) - p0, u), lastS, sEnd);
                    lastS = s;
                    Vector2 o = k == last ? XZ(eOut) : o0 + u * s;
                    // 内縁から外縁への断面は、相手の縁の線を越えない（越えた分は相手の車道の上に出て、沈められて裏返る）。越えるなら線の上で止める
                    float si = Side(XZ(strip[k].pos)) * Mathf.Sign(s0), so = Side(o) * Mathf.Sign(s0);
                    if (k < last && si > 0f && so < 0f) o = Vector2.Lerp(XZ(strip[k].pos), o, si / (si - so));
                    ds.Add(strip[k].distance); xs.Add(o);
                }
            }
            SnapToRoad(strip, sgn);
            // 床版の縁（BridgeFace）: 歩道の外縁（A の側から B の側へ）
            {
                var edge = new List<Vector3>();
                for (int k = 0; k < xs.Count && k < strip.Count; k++) edge.Add(new Vector3(xs[k].x, strip[k].pos.y, xs[k].y));
                if (!onA) edge.Reverse();
                walkCorners[A] = edge;
            }
            walkOuterXZ = d =>
            {
                if (d <= ds[0]) return xs[0];
                for (int k = 0; k + 1 < ds.Count; k++)
                    if (d <= ds[k + 1]) return Vector2.Lerp(xs[k], xs[k + 1], ds[k + 1] - ds[k] > 1e-5f ? (d - ds[k]) / (ds[k + 1] - ds[k]) : 1f);
                return xs[xs.Count - 1];
            };
            int csub = SubOf(mats, MaterialOf(r));
            noCurb = !curb;
            walkOuterDY = halfS != null ? OuterDY(strip, halfS, halfTotal, false, 0f, 0f) : null;   // 外縁の高さは外縁に沿った長さの関数（街区の角に集まる行は同じ高さ。Corner と同じ）
            try { SidewalkRanges(b, strip, 0f, strip[strip.Count - 1].distance, sgn * r.offset, sgn, SidewalkWidth(r), csub, WalkSub(mats, r, csub), low); }
            finally { noCurb = false; walkOuterXZ = null; walkOuterDY = null; }
        }

        /// <summary>
        /// 角の歩道の外縁の高さの補正（ストリップの距離 → 内縁の高さに足す量）。strip: 内縁（縁石の線）、outerS: 内縁の各点が当たる外縁の位置（外縁の折れ線に沿った長さ）、
        /// outerTotal: 外縁の全長。joined: 両端の外縁を相手と突き合わせてある（dyA / dyB = 両端の外縁の高さの補正）。Corner と HalfCorner で同じ決まり。
        /// </summary>
        static System.Func<float, float> OuterDY(List<Sample> strip, List<float> outerS, float outerTotal, bool joined, float dyA, float dyB)
        {
            System.Func<float, float> outerDY = null;
            if (outerS != null && (outerTotal > 1e-3f || joined) && outerS.Count == strip.Count)
            {
                int n = strip.Count;
                float y0 = strip[0].pos.y, y1 = strip[n - 1].pos.y;
                var h = new float[n];
                if (joined)
                {
                    // 両端はつながる直線の歩道の端と同じ高さ（両側の車道の縁の平均）。間は外縁に沿って（外縁が 1 点なら内縁に沿って）すりつける
                    float ya = y0 + dyA, yb = y1 + dyB, L = strip[n - 1].distance;
                    for (int k = 0; k < n; k++) h[k] = Mathf.Lerp(ya, yb, outerTotal > 1e-3f ? outerS[k] / outerTotal : L > 1e-4f ? strip[k].distance / L : 0f);
                }
                else if (Mathf.Abs(y1 - y0) < WalkOuterGrade * outerTotal)
                {
                    for (int k = 0; k < n;)
                    {
                        int j = k; float sum = 0f;
                        while (j < n && outerS[j] - outerS[k] < 1e-4f) sum += strip[j++].pos.y;
                        for (int q = k; q < j; q++) h[q] = sum / (j - k);
                        k = j;
                    }
                    // 両端は直線の歩道の端と同じ高さ。端と同じ外縁の点に集まる行（端を街区の角 Q まで切り詰めた扇）も同じ高さにする
                    // （平均のままだと Q に高さの違う点が重なり、外縁に段・とがりが出る）
                    for (int k = 0; k < n && outerS[k] - outerS[0] < 1e-4f; k++) h[k] = y0;
                    for (int k = n - 1; k >= 0 && outerS[n - 1] - outerS[k] < 1e-4f; k--) h[k] = y1;
                    for (int it = 0; it < 4; it++)
                    {
                        for (int k = 1; k < n - 1; k++) { float gl = WalkOuterGrade * (outerS[k] - outerS[k - 1]); h[k] = Mathf.Clamp(h[k], h[k - 1] - gl, h[k - 1] + gl); }
                        for (int k = n - 2; k > 0; k--) { float gl = WalkOuterGrade * (outerS[k + 1] - outerS[k]); h[k] = Mathf.Clamp(h[k], h[k + 1] - gl, h[k + 1] + gl); }
                    }
                }
                else for (int k = 0; k < n; k++) h[k] = Mathf.Lerp(y0, y1, outerS[k] / outerTotal);
                var dds = new List<float>(); var dys = new List<float>();
                for (int k = 0; k < n; k++) { dds.Add(strip[k].distance); dys.Add(h[k] - strip[k].pos.y); }
                outerDY = d =>
                {
                    if (d <= dds[0]) return dys[0];
                    for (int k = 0; k + 1 < dds.Count; k++)
                        if (d <= dds[k + 1]) return Mathf.Lerp(dys[k], dys[k + 1], dds[k + 1] - dds[k] > 1e-5f ? (d - dds[k]) / (dds[k + 1] - dds[k]) : 1f);
                    return dys[dys.Count - 1];
                };
            }
            return outerDY;
        }

        /// <summary>
        /// 角の歩道: A の左縁（区画線の切れ目の位置）から B の右縁まで、2 本の縁の直線を隅切りの弧でつないだ線を内側の縁にして押し出す。
        /// 道路の隅切りと同じ半径なので、路面の角に沿う。
        /// </summary>
        static void Corner(KaidoNetwork net, KaidoNodes.Geometry g, KaidoNodes.Approach A, KaidoNodes.Approach B, KaidoNetwork.SideLine SA, KaidoNetwork.SideLine SB, Builder b, List<Material> mats)
        {
            var r = SA ?? SB;
            bool seam = Seam(g, A, B);
            var fr = CornerFrame(net, A, B, SA, SB, seam);
            Vector3 PA = fr.PA, dA = fr.dA, PB = fr.PB, dB = fr.dB;   // dA: 交差点へ向かう向き、dB: 交差点から外へ向かう向き
            float radius = g.node.cornerRadius >= 0f ? g.node.cornerRadius : net.cornerRadius;
            var pts = new List<Vector3>();
            var armOf = new List<float>();   // 切り詰めた分の点の、枝の距離（交差点から。曲線の点は NaN）
            // 直線の歩道を切り口より手前で切った枝（鋭角）: その分は角の歩道が縁石線に沿ってまっすぐ受け持つ（街区の角 Q で相手と出会う）。
            // 両端の断面の向き（dA, dB）はその切り詰めの位置の接線
            float straightA = fr.cutA - fr.sA, straightB = fr.cutB - fr.sB;
            Vector2 ua = XZ(dA).normalized, ub = XZ(dB).normalized;
            // 切り詰めた分は車道の縁の折れ線に沿う: 車道の帯の分割点で折り、間が長ければ 1m ごとの点（EdgeStations）
            if (straightA > 0.02f)
            {
                EdgePoint(net, A, true, fr.cutA, out Vector3 p, out Vector3 d); pts.Add(p); dA = -d; armOf.Add(fr.cutA);
                foreach (float st in EdgeStations(net, A, fr.cutA, fr.sA)) { EdgePoint(net, A, true, st, out Vector3 q, out _); pts.Add(q); armOf.Add(st); }
            }
            int iA = pts.Count;
            CurvePoints(g, A, PA, PB, ua, ub, radius, pts);
            int iB = pts.Count - 1;
            while (armOf.Count < pts.Count) armOf.Add(float.NaN);
            if (iA < armOf.Count) armOf[iA] = fr.sA;
            if (iB >= 0 && iB < armOf.Count) armOf[iB] = fr.sB;
            if (straightB > 0.02f)
            {
                foreach (float st in EdgeStations(net, B, fr.sB, fr.cutB)) { EdgePoint(net, B, false, st, out Vector3 q, out _); pts.Add(q); armOf.Add(st); }
                EdgePoint(net, B, false, fr.cutB, out Vector3 p, out Vector3 d); pts.Add(p); dB = d; armOf.Add(fr.cutB);
            }
            // 高さ（SnapToRoad が路面を探す目安）: 切り詰めた分の点は車道の縁の高さのまま、曲線の点は PA から PB へ距離で補間
            float accA = 0f, accB = 0f, run = 0f;
            for (int k = 1; k < pts.Count; k++) { run += Vector2.Distance(XZ(pts[k - 1]), XZ(pts[k])); if (k == iA) accA = run; if (k == iB) accB = run; }
            float acc = 0f;
            var strip = new List<Sample>();
            var accOf = new float[pts.Count];   // 点ごとの、角のストリップの距離
            for (int k = 0; k < pts.Count; k++)
            {
                if (k > 0) acc += Vector2.Distance(XZ(pts[k - 1]), XZ(pts[k]));
                accOf[k] = acc;
                if (k > 0 && acc - strip[strip.Count - 1].distance < 0.02f) continue;   // 重なった点は捨てる
                var p = pts[k]; if (k > iA && k < iB) p.y = Mathf.Lerp(pts[iA].y, pts[iB].y, accB - accA > 1e-3f ? (acc - accA) / (accB - accA) : 0f);
                strip.Add(new Sample { pos = p, up = Vector3.up, distance = acc });
            }
            // 横向きは前後の辺の向きの中間（留め継ぎ）。折れ目で外側の縁がずれないよう、横方向の長さを 1/cos(半角) に伸ばす
            for (int k = 0; k < strip.Count; k++)
            {
                Vector3 fin = k > 0 ? strip[k].pos - strip[k - 1].pos : strip[k + 1].pos - strip[k].pos;
                Vector3 fout = k + 1 < strip.Count ? strip[k + 1].pos - strip[k].pos : fin;
                fin.y = 0f; fout.y = 0f; fin.Normalize(); fout.Normalize();
                Vector3 f = (fin + fout); f = f.sqrMagnitude > 1e-6f ? f.normalized : fout;
                float c = Mathf.Max(0.5f, Vector3.Dot(f, fout));
                var smp = strip[k];
                smp.forward = f;
                smp.right = Vector3.Cross(Vector3.up, f) / c;
                strip[k] = smp;
            }
            if (strip.Count < 2) return;
            // 両端の断面は、つながる直線の歩道の端（道路に直角）とぴったり同じ向きにする（ずれると継ぎ目に細い切れ目が出る）
            {
                Vector3 fa = dA; fa.y = 0f; fa.Normalize();
                Vector3 fb = dB; fb.y = 0f; fb.Normalize();
                var s0 = strip[0]; s0.forward = fa; s0.right = Vector3.Cross(Vector3.up, fa); strip[0] = s0;
                var s1 = strip[strip.Count - 1]; s1.forward = fb; s1.right = Vector3.Cross(Vector3.up, fb); strip[strip.Count - 1] = s1;
            }
            // 進む向き（A から B へ角を回る）の右が交差点の外 = 歩道の側
            int csub = SubOf(mats, MaterialOf(r));
            bool split = false;   // 鋭角の島を両側の歩道の幅の比で分けた（外縁の線が無い）
            bool clamped = false; // 外縁の点をほかの車道の縁で止めた（外縁の線が車道の縁に沿う）
            // 歩道の外縁: 縁石の弧をずらしただけだと街区の角が欠けるので、両側の直線の歩道の外縁が交わる角 Q まで伸ばす（PAo → Q → PBo）。
            // 内縁の各点は、その点の横向き（法線）の先で外縁の折れ線に当てる。長さの比で対応させると、鋭角の角（隅切りが長い）で
            // 外縁が行き戻りして面が裏返る。
            // 鋭角で両方の帯を Q まで切り詰めたときは PAo = PBo = Q で、外縁は 1 点に集まる（内縁から Q への扇）。
            // 枝 2 本の道なりの継ぎ目（seam）は街区の角が無いので、内縁の曲線を横向き（留め継ぎの法線）に外縁幅だけずらした曲線
            // （両側の幅が違えば道のりで補間）。断面の途中の点も同じ向きにずれる（Extrude が縁石の外と外縁を結ぶ線上に置く）
            List<float> outerS = null; float outerTotal = 0f;   // 内縁の各点が当たる外縁の位置（外縁の折れ線に沿った長さ）と、外縁の全長
            if (seam)
            {
                float L = strip[strip.Count - 1].distance;
                var ds = new List<float>(); var xs = new List<Vector2>();
                foreach (var s in strip)
                {
                    float w = Mathf.Lerp(fr.wA, fr.wB, L > 1e-4f ? s.distance / L : 0f);
                    ds.Add(s.distance); xs.Add(XZ(s.pos + s.right * w));
                }
                walkOuterXZ = d =>
                {
                    if (d <= ds[0]) return xs[0];
                    for (int k = 0; k + 1 < ds.Count; k++)
                        if (d <= ds[k + 1]) return Vector2.Lerp(xs[k], xs[k + 1], ds[k + 1] - ds[k] > 1e-5f ? (d - ds[k]) / (ds[k + 1] - ds[k]) : 1f);
                    return xs[xs.Count - 1];
                };
            }
            else
            {
                float wOut = r.offset + 0.18f + SidewalkWidth(r);
                Vector3 fa = dA; fa.y = 0f; fa.Normalize(); Vector3 fb = dB; fb.y = 0f; fb.Normalize();
                Vector2 pao = XZ(strip[0].pos + Vector3.Cross(Vector3.up, fa) * fr.wA), pbo = XZ(strip[strip.Count - 1].pos + Vector3.Cross(Vector3.up, fb) * fr.wB);
                Vector2 u = XZ(fa), v = XZ(fb);
                float cr = u.x * v.y - u.y * v.x;
                var poly = new List<Vector2> { pao, pbo };
                // 両端を相手と突き合わせてある角（fr.joined。鼻先だけの角）: 両端の外縁の点はもう 2 本の縁の中間線の上にあるので、その 2 点を結ぶ短い線が外縁
                // （鼻先の弧の中心のあたり。街区の角は無い）。外縁の線どうしの交点で場合を分けると、両端の点が近い鼻先では向きが当てにならない
                if (fr.joined) split = true;
                else if (Mathf.Abs(cr) > 1e-3f)
                {
                    Vector2 w = pbo - pao;
                    float tA = (w.x * v.y - w.y * v.x) / cr, tB = (w.x * u.y - w.y * u.x) / cr;
                    if (tA > 0f && tB < 0f)
                    {
                        Vector2 q = pao + u * tA;
                        poly.Insert(1, q);
                        InsertFacing(strip, q);
                    }
                    // 端を Q まで切り詰めた側（qA / qB）は Q がその端にある（曲がった道で数 cm ずれて先に見えても、島が歩道より細いのではない）
                    else if (tA < 0f && tB > 0f && !fr.qA && !fr.qB && IntersectXZ(XZ(strip[0].pos), u, XZ(strip[strip.Count - 1].pos), v, out Vector2 X))
                    {
                        // 鋭角の島: 両側の外縁の線が両端より先で交わる（島が両方の歩道の幅より細い）。外縁は両側の歩道を幅の比で分ける線
                        // （縁の線の交点 X と外縁の線の交点 Q を通る）。外縁を pao→pbo の直線にすると、島の奥の点が遠くの外縁へ結ばれ、扇が重なって裏返る
                        Vector2 q = pao + u * tA, m = q - X;
                        if (m.sqrMagnitude > 1e-6f)
                        {
                            Vector2 MidOn(Vector2 p0, Vector2 o, float wmax) => IntersectXZ(p0, (o - p0).normalized, X, m.normalized, out Vector2 h) && Vector2.Dot(h - p0, o - p0) > 0f && Vector2.Distance(p0, h) < wmax ? h : o;
                            pao = MidOn(XZ(strip[0].pos), pao, fr.wA);
                            pbo = MidOn(XZ(strip[strip.Count - 1].pos), pbo, fr.wB);
                            poly = new List<Vector2> { pao, X, pbo }; split = true;
                        }
                    }
                }
                var ds = new List<float>(); var xs = new List<Vector2>();
                outerS = new List<float>(); outerTotal = PolyParam(pbo, poly);
                // 外縁の点は外縁の折れ線に沿って前にしか進ませない（Q の近くで隣どうしの当たる点が入れ替わると、四角がねじれて三角が裏返り、穴になる）
                float lastS = 0f;
                for (int k = 0; k < strip.Count; k++)
                {
                    Vector2 p = XZ(strip[k].pos), dir = XZ(strip[k].right).normalized;
                    // 法線の先に外縁が無ければ（外縁が Q の 1 点に集まった扇など）、法線の先の点にいちばん近い外縁の点
                    // 法線の先の外縁は、歩道の幅（留め継ぎの点は 1/cos だけ長い）より遠くには無い。それより先で当たるのは、角の先の辺に浅い角度でかすった所
                    // （外縁の短い辺が法線とほぼ平行な角。そこへ結ぶと細く急な三角ができ、後ろの行も全部その点に引きずられる）なので、当たらなかったのと同じに扱う
                    Vector2 hit = k == 0 ? pao : k == strip.Count - 1 ? pbo : RayHit(p, dir, poly, wOut * XZ(strip[k].right).magnitude + RayPast) ?? PolyPoint(PolyParam(p + dir * wOut, poly), poly);
                    hit = SnapVertex(hit, poly);
                    float s = PolyParam(hit, poly);
                    if (k > 0 && s < lastS) { s = lastS; hit = PolyPoint(s, poly); }
                    // 内縁から外縁への線が前の点の線と交わるなら（鋭角の U の底で法線が外縁の手前で交差する）、前の点と同じ外縁の点へ（扇）。
                    // 交わったままだと四角がねじれて半分が裏返り、内縁の高さが角に沿って変わると歩道の上に裏の面が出る
                    if (k > 0 && k < strip.Count - 1 && SegCross(XZ(strip[k - 1].pos), xs[k - 1], p, hit)) { s = lastS; hit = xs[k - 1]; }
                    // 前の点の 2cm 以内なら同じ点に（扇で外縁の点がほぼ集まる所。数 mm だけずれると間の四角が幅数 mm の細い三角形になる。SnapVertex と同じ距離）
                    if (k > 0 && k < strip.Count - 1 && (hit - xs[k - 1]).sqrMagnitude < 0.02f * 0.02f) { s = lastS; hit = xs[k - 1]; }
                    // 外縁の点はほかの車道に入れない: 内縁（縁石の外 0.2m）から外縁の点へ進んで車道に当たれば、その縁から縁石の幅だけ手前まで
                    // （近い交差点の角どうし・強く曲がった短い枝で外縁が島の外へ出る所。車道の縁には、その道の縁石が立つ: 歩道面は 2 本の縁石の裏の間だけ。
                    // 車道の縁ちょうどまで出すと、縁が内へ曲がる所で、行と行を結ぶ直線が車道の上を横切って、歩道面が車道の縁に細く出る）。
                    // 両端も同じ（つながる直線の歩道の端も車道に出た分は切られる）
                    if (Cover != null)
                    {
                        Vector2 hv = hit - p; float dv = hv.magnitude;
                        if (dv > CornerReach0 + 0.01f)
                        {
                            Vector3 u3 = new Vector3(hv.x / dv, 0f, hv.y / dv);
                            float reach = Cover.Reach(strip[k].pos + u3 * CornerReach0, u3, dv - CornerReach0);
                            if (reach < dv - CornerReach0 - 1e-3f) { hit = p + hv / dv * Mathf.Max(CornerReach0 + reach - (r.offset + 0.18f), 0f); clamped = true; KaidoDiag.Hit("corner.outerClamp", strip[k].pos); }
                        }
                    }
                    // 外縁は自分の縁石の裏より車道の側に置かない: そこは幅 0（外縁 = 縁石の外の点）。相手の車道が縁石 2 本分より近い所・
                    // 外縁の折れ線が自分の縁石の線と交わる細い島で、歩道面が自分の縁石の中へ裏返って入るのを防ぐ
                    {
                        Vector2 back = XZ(strip[k].pos + strip[k].right * (r.offset + 0.18f));
                        if (Vector2.Dot(hit - back, dir) < 1e-3f) hit = back;
                    }
                    lastS = s;
                    ds.Add(strip[k].distance); xs.Add(hit); outerS.Add(s);
                }
                // 終わりの端（pbo）の 2cm 以内の点も pbo に（両端を Q まで切り詰めて pao と pbo が数 mm 離れただけの角で、最後の四角が細い三角形になる）
                for (int k = xs.Count - 2; k > 0 && (xs[k] - xs[xs.Count - 1]).sqrMagnitude < 0.02f * 0.02f; k--) { xs[k] = xs[xs.Count - 1]; outerS[k] = outerS[outerS.Count - 1]; }
                walkOuterXZ = d =>
                {
                    if (d <= ds[0]) return xs[0];
                    for (int k = 0; k + 1 < ds.Count; k++)
                        if (d <= ds[k + 1]) return Vector2.Lerp(xs[k], xs[k + 1], ds[k + 1] - ds[k] > 1e-5f ? (d - ds[k]) / (ds[k + 1] - ds[k]) : 1f);
                    return xs[xs.Count - 1];
                };
            }
            SnapToRoad(strip, +1);
            // 外縁の高さ: 外縁の点ごとに、そこへ結ぶ内縁（縁石＝路面の縁）の高さ（直線の歩道と同じ水平の断面）。ただし外縁は外縁に沿った長さの関数にする:
            // 扇で同じ外縁の点に集まる行はその平均（高さの違う断面が街区の角で重なると急な折れになる）、外縁の勾配は WalkOuterGrade まで（前後から均す）。
            // 両端は直線の歩道の端と同じ高さ。両端の差が外縁の長さで均せないとき（切り詰めが区間の長さで止まった）は両端を外縁に沿った長さで補間する
            System.Func<float, float> outerDY = OuterDY(strip, outerS, outerTotal, fr.joined, fr.dyA, fr.dyB);
            // 縁石: どちらかの枝の歩道に縁石があれば縁石付きで回す。縁石の無い枝の側の端は天端を歩道面の高さに下げて（Ramp ですりつけ）、
            // 相手の段の無い歩道に段を出さずに入る
            bool curbA = CurbNear(net, A, SA), curbB = CurbNear(net, B, SB);
            noCurb = !curbA && !curbB;
            {
                // 縁石を下げる範囲（横断歩道の接続部・乗入れ部）のうち、直線の歩道を切り詰めて角の歩道に移った分を、角のストリップの距離に写す。
                // 弧の部分は今まで通り下げない
                float L = strip[strip.Count - 1].distance;
                var low = new List<(float a, float b, float top)>();
                // 枝の距離 → ストリップの距離は、縁に沿って置いた点の対応で補間する（曲がった枝・坂で長く切り詰めた枝では、縁の長さが
                // 中心線の距離と違い、差のまま写すと下げる所が横断歩道からずれる）
                System.Func<float, float> ToStrip(int k0, int k1)
                {
                    return s =>
                    {
                        int lo = -1, hi = -1;
                        for (int k = k0; k <= k1; k++) { if (float.IsNaN(armOf[k])) continue; if (lo < 0) lo = k; hi = k; }
                        if (lo < 0) return 0f;
                        for (int k = lo; k < hi; k++)
                        {
                            float a0 = armOf[k], a1 = armOf[k + 1];
                            if ((s - a0) * (s - a1) <= 0f) return Mathf.Lerp(accOf[k], accOf[k + 1], Mathf.Abs(a1 - a0) > 1e-5f ? (s - a0) / (a1 - a0) : 0f);
                        }
                        return Mathf.Abs(s - armOf[lo]) < Mathf.Abs(s - armOf[hi]) ? accOf[lo] : accOf[hi];
                    };
                }
                if (SA != null && straightA > 0.02f) MapLow(net, A, SA, fr.sA, fr.cutA, ToStrip(0, iA), low);
                if (SB != null && straightB > 0.02f) MapLow(net, B, SB, fr.sB, fr.cutB, ToStrip(iB, pts.Count - 1), low);
                if (!noCurb && !curbA) low.Add((0f, 0.06f, WalkTop));
                if (!noCurb && !curbB) low.Add((L - 0.06f, L, WalkTop));
                walkOuterDY = outerDY;
                try { SidewalkRanges(b, strip, 0f, L, r.offset, +1, SidewalkWidth(r), csub, WalkSub(mats, r, csub), low); }
                finally { walkOuterDY = null; }
            }
            noCurb = false;
            // 歩道の外の層（縁石・柵・壁など）も、歩道の外縁に沿って角を回す（両方の枝に同じ物があるとき）。
            // 端の外縁を相手と突き合わせた角（fr.joined）と、島を両側の歩道で分けた角（split）は、外縁の線が無いので回さない
            if (!fr.joined && !split && !clamped)
            {
                float wOut = r.offset + 0.18f + SidewalkWidth(r);
                var outer = new List<Sample>();
                foreach (var s in strip)
                {
                    Vector3 p = s.pos + s.right * wOut;
                    if (walkOuterXZ != null) { var xz = walkOuterXZ(s.distance); if (xz.HasValue) { p.x = xz.Value.x; p.z = xz.Value.y; } }
                    if (outerDY != null) p.y += outerDY(s.distance);   // 歩道の外縁と同じ高さ
                    outer.Add(new Sample { pos = p, up = Vector3.up, distance = s.distance });
                }
                // 外縁の折れ線に沿って向きと距離を付け直す
                float acc2 = 0f;
                for (int k = 0; k < outer.Count; k++)
                {
                    if (k > 0) acc2 += Vector2.Distance(XZ(outer[k - 1].pos), XZ(outer[k].pos));
                    Vector3 f = k + 1 < outer.Count ? outer[k + 1].pos - outer[k].pos : outer[k].pos - outer[k - 1].pos; f.y = 0f;
                    f = f.sqrMagnitude > 1e-8f ? f.normalized : strip[k].forward;
                    var o = outer[k]; o.forward = f; o.right = Vector3.Cross(Vector3.up, f); o.distance = acc2; outer[k] = o;
                }
                // 重なった点を捨てる
                for (int k = outer.Count - 1; k > 0; k--) if (outer[k].distance - outer[k - 1].distance < 0.02f) outer.RemoveAt(k);
                walkCorners[A] = outer.ConvertAll(o => o.pos);   // 床版の縁（BridgeFace）
                if (outer.Count >= 2)
                {
                    var onB = AtNode(net, B, false, 1);
                    foreach (var o in AtNode(net, A, true, 1))
                    {
                        if (KaidoSideLines.Footprint(o) < 0f) continue;   // 柱・標識・プレハブは角に足さない（線の物だけ）
                        bool both = false; foreach (var q in onB) if (q.type == o.type) both = true;
                        if (!both) continue;
                        int osub = SubOf(mats, MaterialOf(o));
                        float L = outer[outer.Count - 1].distance;
                        AddType(b, outer, 0f, L, o.offset, +1, o, osub, false, mats);
                        ColliderFor(o, outer, 0f, L, o.offset, +1, false);
                    }
                }
            }
            walkOuterXZ = null;
        }

        /// <summary>
        /// 枝 A の、直線の歩道を切り詰めた分（交差点からの距離 s0..s1、s0 = 区画線の切れ目）に重なる縁石を下げる範囲を、
        /// 角のストリップの距離に写して dst に足す。toStrip は交差点からの距離 → ストリップ距離。
        /// </summary>
        static void MapLow(KaidoNetwork net, KaidoNodes.Approach A, KaidoNetwork.SideLine r, float s0, float s1, System.Func<float, float> toStrip, List<(float a, float b, float top)> dst)
        {
            float len = net.splineContainer.Splines[A.arm.spline].GetLength();
            foreach (var l in LowRanges(net, r, len))
            {
                // 区間の距離 → 交差点からの距離
                float a = A.arm.end ? len - l.b : l.a, c = A.arm.end ? len - l.a : l.b;
                a = Mathf.Max(a, s0); c = Mathf.Min(c, s1);
                if (c - a < 0.05f) continue;
                float da = toStrip(a), dc = toStrip(c);
                dst.Add((Mathf.Min(da, dc), Mathf.Max(da, dc), l.top));
            }
        }

        /// <summary>枝の、区画線の切れ目の位置の縁の点と、そこでの枝の外向き（交差点から離れる向き）。leftOfArm は枝の向きに対して左の縁。</summary>
        static void EdgePoint(KaidoNetwork net, KaidoNodes.Approach A, bool leftOfArm, out Vector3 p, out Vector3 outward)
            => EdgePoint(net, A, leftOfArm, A.markTrim, out p, out outward);

        /// <summary>枝の、端から dist の位置の縁の点と、そこでの枝の外向き。</summary>
        static void EdgePoint(KaidoNetwork net, KaidoNodes.Approach A, bool leftOfArm, float dist, out Vector3 p, out Vector3 outward)
        {
            var sp = net.splineContainer.Splines[A.arm.spline];
            float len = sp.GetLength();
            float d = A.arm.end ? len - dist : dist;
            Vector3 pos, f; bool onEdge = false;
            var cs = CenterStrips != null && A.arm.spline < CenterStrips.Length ? CenterStrips[A.arm.spline] : null;
            if (cs != null && cs.Count >= 2)
            {
                // 直線の歩道と同じストリップの補間（スプラインの接線は分割点の間の補間と 1〜2° ずれ、継ぎ目に隙間が出る）
                // 縁の点は帯の縁の折れ線の上（分割点の間は前後の縁の点を結ぶ直線の上。直線の歩道の押し出しと同じ所）
                int keep = KaidoMeshBuilder.ShiftSide; KaidoMeshBuilder.ShiftSide = 0;
                KaidoMeshBuilder.Interpolate(cs, Mathf.Clamp(d, 0f, len), out pos, out f, out _, out _, (leftOfArm != A.arm.end ? -1f : 1f) * A.half);   // 枝の向きの左右 → 区間の向きの左右
                KaidoMeshBuilder.ShiftSide = keep;
                onEdge = true;
            }
            else
            {
                float t = sp.ConvertIndexUnit(Mathf.Clamp(d, 0f, len), UnityEngine.Splines.PathIndexUnit.Distance, UnityEngine.Splines.PathIndexUnit.Normalized);
                sp.Evaluate(t, out Unity.Mathematics.float3 pp, out Unity.Mathematics.float3 tan, out Unity.Mathematics.float3 _);
                pos = (Vector3)pp; f = (Vector3)tan;
            }
            f.y = 0f; f = f.normalized;
            outward = A.arm.end ? -f : f;
            Vector3 rightOfArm = Vector3.Cross(Vector3.up, outward);
            p = onEdge ? pos : (Vector3)pos + (leftOfArm ? -rightOfArm : rightOfArm) * A.half;   // 右左折車線の枝は広がった幅
        }

        static Vector2 XZ(Vector3 v) => new Vector2(v.x, v.z);
        static Vector2 Rot(Vector2 v, float deg) { float r = deg * Mathf.Deg2Rad, c = Mathf.Cos(r), s = Mathf.Sin(r); return new Vector2(v.x * c - v.y * s, v.x * s + v.y * c); }

        /// <summary>折れ線 poly の上でいちばん近い所の、始めからの長さ。</summary>
        /// <summary>
        /// 外縁の折れ線の途中の頂点（街区の角 Q など。両端は直線の歩道の端なので寄せない）の 2cm 以内の点は、その頂点そのものにする。扇で隣どうしの外縁の点が数 mm だけずれると、
        /// 四角の片方が幅数 mm の細い三角形になって残る（同じ点なら潰れて作られない）。
        /// </summary>
        static Vector2 SnapVertex(Vector2 hit, List<Vector2> poly)
        {
            for (int i = 1; i + 1 < poly.Count; i++) if ((hit - poly[i]).sqrMagnitude < 0.02f * 0.02f) return poly[i];
            return hit;
        }

        static float PolyParam(Vector2 p, List<Vector2> poly)
        {
            float best = float.MaxValue, at = 0f, acc = 0f;
            for (int i = 0; i + 1 < poly.Count; i++)
            {
                Vector2 a = poly[i], e = poly[i + 1] - a; float l = e.magnitude;
                float t = l > 1e-6f ? Mathf.Clamp01(Vector2.Dot(p - a, e) / (l * l)) : 0f;
                float d = (a + e * t - p).sqrMagnitude;
                if (d < best) { best = d; at = acc + t * l; }
                acc += l;
            }
            return at;
        }

        /// <summary>折れ線 poly の、始めから長さ s の所の点。</summary>
        static Vector2 PolyPoint(float s, List<Vector2> poly)
        {
            for (int i = 0; i + 1 < poly.Count; i++)
            {
                float l = Vector2.Distance(poly[i], poly[i + 1]);
                if (s <= l || i + 2 == poly.Count) return Vector2.Lerp(poly[i], poly[i + 1], l > 1e-6f ? Mathf.Clamp01(s / l) : 0f);
                s -= l;
            }
            return poly[poly.Count - 1];
        }

        /// <summary>角の歩道の内縁の点から外縁へ引く線が、歩道の幅をこの長さ (m) まで越えて当たるのは許す（数え方の誤差の分）。</summary>
        const float RayPast = 0.02f;

        /// <summary>点 p から向き dir へ伸ばした半直線が折れ線 poly に最初に当たる点（max より手前で当たらなければ null）。</summary>
        static Vector2? RayHit(Vector2 p, Vector2 dir, List<Vector2> poly, float max = float.MaxValue)
        {
            Vector2? best = null; float bestT = max;
            for (int i = 0; i + 1 < poly.Count; i++)
            {
                Vector2 a = poly[i], e = poly[i + 1] - a;
                float den = dir.x * e.y - dir.y * e.x;
                if (Mathf.Abs(den) < 1e-6f) continue;
                Vector2 w = a - p;
                float t = (w.x * e.y - w.y * e.x) / den, s = (w.x * dir.y - w.y * dir.x) / den;
                if (t > -0.01f && s >= -1e-3f && s <= 1f + 1e-3f && t < bestT) { bestT = t; best = p + dir * t; }
            }
            return best;
        }

        /// <summary>中央に置くとき左右に鏡写しで 2 回描く種類（ConcreteWall は左右対称の断面を 1 回）。</summary>
        static bool Mirrored(RT t) => t != RT.ConcreteWall;

        /// <summary>線で続く柵・壁（横断歩道の歩く帯の所で切る物）。</summary>
        static bool Fence(RT t) => t == RT.Guardrail || t == RT.GuardPipe || t == RT.GuardCable || t == RT.ConcreteWall || t == RT.PedestrianFence || t == RT.Delineator
            || t == RT.SoundWall || t == RT.BoxBeam || t == RT.WoodRail || t == RT.BridgeRail || t == RT.Hedge || t == RT.MeshFence;

        /// <summary>Build の間だけ: 横断歩道の歩く帯を見る道路網。</summary>
        static KaidoNetwork walkNet;

        /// <summary>道に沿って立つ点の距離を、横断歩道の歩く帯の外へずらす（帯に当たった物だけ。置けない物は抜く）。lat は柱の横の位置。
        /// 根元の面まで帯の外（KaidoWalkBands.Free、半径は沿道の柱でいちばん太い電柱の根元 WalkPoleR。標識・信号の柱と同じ確かめ）。</summary>
        static List<float> OffWalk(List<Sample> strip, List<float> ds, float lat, float from, float to)
            => walkNet == null ? ds : KaidoWalkBands.Along(walkNet, KaidoWalkBands.OnStrip(strip, lat), ds, from, to, WalkPoleR);

        static float OffWalk(List<Sample> strip, float d, float lat, float from, float to)
            => walkNet == null ? d : KaidoWalkBands.Along(walkNet, KaidoWalkBands.OnStrip(strip, lat), d, from, to, WalkPoleR);

        const float WalkPoleR = 0.18f;   // 沿道の柱の根元の半径の最大（電柱 φ352。StandsAt）

        static void AddType(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, KaidoNetwork.SideLine r, int sub, bool center, List<Material> mats = null)
        {
            // 車の当たる面の向き: 路肩は -x（車道側）、分離帯（center）は +x（その側の車道）
            int face = center ? 1 : -1;
            bool posts = !center || sgn > 0;   // 分離帯は支柱を 1 回だけ
            int ConcreteSub()
            {
                if (mats == null) return sub;
                var c = KaidoPresets.FindPreset("Concrete", CurrentStyle);
                return SubOf(mats, c != null ? c : MaterialFor(new Color(0.55f, 0.55f, 0.53f)));
            }
            switch (r.type)
            {
                case RT.Guardrail:
                {
                    // Gr-C: W 形ビーム（高さ 0.35、波の深さ 0.083、中心 0.60）を丸い支柱 φ114（頭 0.70、4m 間隔）にブラケットで留める。
                    // ビームの端は柵の裏へ巻き込む（袖）。分離帯は支柱の両側にビーム
                    float post = center ? 0f : 0.10f, pr = 0.057f;
                    float rear = post + face * (pr + 0.04f);   // ビームの裏（支柱の前のブラケットの先）
                    WBeam(b, strip, from, to, lat, sgn, rear, face, 0.425f, 0.35f, 0.083f, sub);
                    // 端の袖（巻き込んだ部分）は最後の支柱から張り出す
                    float fl = Mathf.Min(WBeamFlare, (to - from) * 0.3f);
                    foreach (float d in PostDs(strip, lat, from + fl, to - fl, PostSpacing(r, 4f)))
                    {
                        if (posts) Pole(b, strip, d, lat, sgn, post, pr, Base, 0.70f, 6, sub, true);
                        // ブラケット（支柱とビームの間の金具）
                        float bx0 = post + face * pr * 0.7f, bx1 = rear;
                        Extrude(b, strip, d - 0.04f, d + 0.04f, lat, sgn, Rect(Mathf.Min(bx0, bx1), Mathf.Max(bx0, bx1), 0.53f, 0.67f), sub, true, false);
                    }
                    if ((r.variant & 1) != 0) RailExtras(b, strip, PostDs(strip, lat, from + fl, to - fl, PostSpacing(r, 4f)), lat, sgn, rear, face, 0.775f, sub, mats);
                    break;
                }
                case RT.GuardPipe:
                {
                    // Gp: φ48.6 のパイプ 3 本（中心 0.31 / 0.50 / 0.69）を丸い支柱 φ89（頭 0.75、2m 間隔）の車道側に
                    float post = center ? 0f : 0.06f, pr = 0.045f, rr = 0.0243f;
                    float px = post + face * (pr + rr);
                    foreach (float y in new[] { 0.31f, 0.50f, 0.69f }) RoundRail(b, strip, from, to, lat, sgn, px, y, rr, 6, sub);
                    if (posts) foreach (float d in PostDs(strip, lat, from, to, PostSpacing(r, 2f))) Pole(b, strip, d, lat, sgn, post, pr, Base, 0.75f, 6, sub, true);
                    break;
                }
                case RT.GuardCable:
                {
                    // Gc: φ18 のケーブル 3〜5 本（変種。12cm 間隔で中心 0.57 のまわり）を、主の支柱 φ114（頭は上のケーブルの 5cm 上、既定 7m 間隔）と、
                    // その間の小さい柱 φ48.6（主の支柱の間を 3.5m 以下に分ける。1 つは必ず）の車道側に張る。柱はどれも地面から立てる（控えもアンカーも無し）
                    int nc = CableCount(r);
                    float post = center ? 0f : 0.06f, pr = 0.057f, rr = 0.009f, sr = 0.0243f;
                    float cx = post + face * (pr + rr), top = CableTop(nc);
                    for (int k = 0; k < nc; k++) RoundRail(b, strip, from, to, lat, sgn, cx, 0.57f + (k - (nc - 1) * 0.5f) * 0.12f, rr, 6, sub);
                    if (posts)
                    {
                        var main = PostDs(strip, lat, from, to, PostSpacing(r, 7f));
                        foreach (float d in main) Pole(b, strip, d, lat, sgn, post, pr, Base, top + 0.05f, 8, sub, true);
                        float sx = cx - face * (rr + sr);   // 小さい柱もケーブルの裏に付ける
                        for (int k = 0; k + 1 < main.Count; k++)
                        {
                            int parts = Mathf.Max(2, Mathf.CeilToInt((main[k + 1] - main[k]) / 3.5f));
                            for (int j = 1; j < parts; j++) Pole(b, strip, Mathf.Lerp(main[k], main[k + 1], j / (float)parts), lat, sgn, sx, sr, Base, top + 0.03f, 6, sub, true);
                        }
                    }
                    break;
                }
                case RT.BoxBeam:
                {
                    // Bm: 角形ビーム（幅 0.18 × 高さ 0.25、天端 0.80、角を丸める）を 1 本、真下の丸い支柱（3m 間隔）で支える。分離帯向き
                    float cx = center ? 0f : 0.09f;
                    if (!posts) break;
                    Extrude(b, strip, from, to, lat, sgn, RoundRect(cx - 0.09f, cx + 0.09f, 0.55f, 0.80f, 0.03f), sub, true, true, 4f, 50f);
                    foreach (float d in PostDs(strip, lat, from, to, PostSpacing(r, 3f))) Pole(b, strip, d, lat, sgn, cx, 0.05f, Base, 0.56f, 8, sub, false);
                    break;
                }
                case RT.WoodRail:
                {
                    // 木製防護柵: 丸太の柱 φ160（頭 0.85、2m 間隔）、車道側に丸太のレール φ120 を 2 段（0.45 / 0.72）
                    // 丸太はスパン（柱から柱）ごとに 1 本で、柱の所で 1cm 空けて切り口（年輪）を見せる。側面は長さ方向の木目（日に焼けた灰色の木）
                    float post = center ? 0f : 0.08f, pr = 0.08f, rr = 0.06f;
                    float rx = post + face * (pr + rr - 0.02f);
                    int side = mats != null ? SubOf(mats, FileMaterial("WoodRailSide", "WoodRailSide.png", "WoodRailSide_Normal.png", false)) : sub;
                    int end = mats != null ? SubOf(mats, DetailMaterial("WoodRailEnd", Color.white, false, WoodEndTexture)) : sub;
                    var wds = PostDs(strip, lat, from, to, PostSpacing(r, 2f));
                    for (int k = 0; k + 1 < wds.Count; k++)
                        foreach (float y in new[] { 0.45f, 0.72f }) LogRail(b, strip, wds[k] + (k == 0 ? 0f : 0.005f), wds[k + 1] - (k + 2 == wds.Count ? 0f : 0.005f), lat, sgn, rx, y, rr, side, end);
                    if (posts) foreach (float d in wds) LogPost(b, strip, d, lat, sgn, post, pr, Base, 0.85f, side, end);
                    break;
                }
                case RT.BridgeRail:
                {
                    // 橋梁用防護柵: コンクリートの壁（幅 0.30、高さ 0.60、車道側に傾斜）の上に、角の支柱（横 0.12 × 道路に沿って 0.10、頭 1.12、2m 間隔、
                    // 壁の天端の真ん中）と、支柱の真ん中を貫く丸い手すり φ90 を 2 本（0.85 / 1.05）。端の支柱の外の面を壁の端にそろえ、手すりはその中で止める
                    float w0 = center ? -0.15f : 0f, w1 = w0 + 0.30f;
                    float px = center ? 0f : (w0 + 0.08f + w1) * 0.5f, hx = 0.06f, hz = 0.05f;
                    int csub = ConcreteSub();
                    var wall = BridgeWall(center);
                    if (posts)
                    {
                        // 支柱は壁がある所（Extrude が実際に残した範囲。急カーブの内側で潰れた所を除く）にだけ立てる
                        var wallKept = new List<(float a, float b)>();
                        Extrude(b, strip, from, to, lat, sgn, wall, csub, true, kept: wallKept);
                        float a = from + hz, c = Mathf.Max(a, to - hz);
                        foreach (float y in new[] { 0.85f, 1.05f }) RoundRail(b, strip, a, c, lat, sgn, px, y, 0.045f, 8, sub);
                        foreach (float d in PostDs(strip, lat, a, c, PostSpacing(r, 2f)))
                            if (wallKept.Exists(w => d - hz >= w.a - 1e-3f && d + hz <= w.b + 1e-3f))
                            Extrude(b, strip, d - hz, d + hz, lat, sgn, Rect(px - hx, px + hx, 0.59f, 1.12f), sub, true, false);   // 壁の天端へ 1cm 差し込む
                    }
                    break;
                }
                case RT.ConcreteWall:
                {
                    // 単スロープ型: 下幅 0.50、上幅 0.25、車道側 80°。中央は左右対称
                    float h = r.size > 0f ? r.size : 0.9f, slope = h * 0.176f;
                    var poly = center
                        ? new[] { new Vector2(-0.25f, Base), new Vector2(0.25f, Base), new Vector2(0.125f, h), new Vector2(-0.125f, h) }
                        : new[] { new Vector2(-0.25f, Base), new Vector2(0.25f, Base), new Vector2(0.25f, h), new Vector2(-0.25f + slope, h) };
                    Extrude(b, strip, from, to, lat, sgn, poly, sub, true);
                    break;
                }
                case RT.Curb:
                    // 歩車道境界ブロック A 種相当: 幅 0.18、高さ 0.15、車道側の上端を面取り
                    Slab(b, strip, from, to, lat, sgn, CurbPoly(), sub, true, true, 4f, CurbSmooth);
                    break;
                case RT.Sidewalk:
                    Sidewalk(b, strip, from, to, lat, sgn, SidewalkWidth(r), CurbTop, sub);
                    break;
                case RT.PedestrianFence:
                {
                    // 横断防止柵: 丸い笠木 φ48.6（上端 0.8）と横桟 φ34（0.42）、丸い支柱 φ48.6 を 2m 間隔
                    RoundRail(b, strip, from, to, lat, sgn, 0f, 0.776f, 0.0243f, 8, sub);
                    RoundRail(b, strip, from, to, lat, sgn, 0f, 0.42f, 0.017f, 6, sub);
                    foreach (float d in PostDs(strip, lat, from, to, PostSpacing(r, 2f))) Pole(b, strip, d, lat, sgn, 0f, 0.0243f, Base, 0.78f, 6, sub, false);
                    break;
                }
                case RT.Delineator:
                {
                    // 視線誘導標: 白い丸い支柱 φ60（反射体中心 1.2 / 分離帯 0.9）を 40〜50m 間隔、頭に橙の丸い反射体 φ100 を車道へ向ける
                    float spacing = r.size > 0f ? r.size : 40f, h = center ? 0.95f : 1.25f;
                    int rsub = mats != null ? SubOf(mats, MaterialFor(new Color(1f, 0.55f, 0.1f))) : sub;
                    foreach (float d in PostDs(strip, lat, from, to, spacing))
                    {
                        Pole(b, strip, d, lat, sgn, 0f, 0.03f, Base, h, 8, sub, true);
                        Reflector(b, strip, d, lat, sgn, face * 0.035f, h - 0.06f, 0.05f, face, rsub);
                    }
                    break;
                }
                case RT.SoundWall:
                {
                    // 遮音壁: コンクリートの基礎（高さ 0.6）の上にパネル（厚 0.10）、0.5m ごとにパネルの継ぎ目（横の段）、
                    // 道路の反対側に H 形鋼の支柱（フランジ 0.15 × ウェブ 0.15）を 2m 間隔、天端に笠木
                    float h = r.size > 0f ? r.size : 3f;
                    int csub = ConcreteSub();
                    Extrude(b, strip, from, to, lat, sgn, Rect(-0.02f, 0.14f, Base, 0.6f), csub, true);
                    Extrude(b, strip, from, to, lat, sgn, Rect(0f, 0.10f, 0.6f, h), sub, true);
                    // パネルのリブと継ぎ目は形ではなくテクスチャで（両面、2mm 浮かせる）
                    if (mats != null)
                    {
                        int psub = SubOf(mats, DetailMaterial("SoundWallPanel", r.color, false, SoundWallTexture));
                        Panel(b, strip, from, to, lat, sgn, -0.002f, 0.6f, h, -1, psub, 2f);
                        Panel(b, strip, from, to, lat, sgn, 0.102f, 0.6f, h, +1, psub, 2f);
                    }
                    Extrude(b, strip, from, to, lat, sgn, RoundRect(-0.02f, 0.12f, h, h + 0.06f, 0.015f), sub, true, true, 4f, 50f);
                    foreach (float d in PostDs(strip, lat, from, to, 2f))
                    {
                        Extrude(b, strip, d - 0.075f, d + 0.075f, lat, sgn, Rect(0.10f, 0.115f, Base, h), sub, true, false);   // 手前のフランジ
                        Extrude(b, strip, d - 0.004f, d + 0.004f, lat, sgn, Rect(0.115f, 0.235f, Base, h), sub, true, false);  // ウェブ
                        Extrude(b, strip, d - 0.075f, d + 0.075f, lat, sgn, Rect(0.235f, 0.25f, Base, h), sub, true, false);   // 奥のフランジ
                    }
                    break;
                }
                case RT.StreetLight:
                {
                    // 道路照明: 丸い柱（高さ 8m、φ165 から φ114 へ細く）、頭から車道側へ 1.8m の腕、先に薄い灯具（下面が明るい）。既定 30m 間隔。
                    // 光らせる（variant）: 0 = 光らせない、1 = 焼き込み（下面を発光にし、灯具ごとに下向きの Baked のスポットライト）、2 = 光の輪（下の路面に加算の輪）
                    float spacing = r.size > 0f ? r.size : 30f;
                    int mode = LightMode(r);
                    int lsub = mats == null ? sub : SubOf(mats, mode != LightOff ? LampMaterial() : MaterialFor(new Color(1f, 0.96f, 0.82f)));
                    foreach (float d in OffWalk(strip, MidDs(from, to, spacing), lat, from, to))   // 横断歩道の帯に当たった柱はずらす
                    {
                        KaidoMeshBuilder.Interpolate(strip, d, out var pos, out var fwd, out var right, out var up3);
                        Vector3 rt = right; rt.y = 0f; rt.Normalize();
                        Vector3 fw = fwd; fw.y = 0f; fw.Normalize();
                        Vector3 toRoad = rt * (sgn * face);
                        Vector3 baseP = pos + right * lat;
                        Tube(b, baseP + Vector3.up * Base, baseP + Vector3.up * 7.6f, 0.0825f, 0.057f, 8, sub);
                        // 腕: 柱の頭から上へ曲がって車道側へ（2 本の折れ線）
                        Vector3 a0 = baseP + Vector3.up * 7.6f, a1 = a0 + Vector3.up * 0.35f + toRoad * 0.5f, a2 = a1 + toRoad * 1.3f + Vector3.up * 0.1f;
                        Tube(b, a0, a1, 0.057f, 0.05f, 8, sub);
                        Tube(b, a1, a2, 0.05f, 0.045f, 8, sub);
                        // 灯具: 0.62 × 0.28 × 0.12 の箱、下面に明るい板
                        Vector3 lc = a2 + toRoad * 0.25f + Vector3.down * 0.02f;
                        BoxAt(b, lc, toRoad, Vector3.up, fw, new Vector3(0.31f, 0.06f, 0.14f), sub);
                        Vector3 lb = lc + Vector3.down * 0.0605f;
                        b.Quad(lb - toRoad * 0.27f - fw * 0.11f, lb + toRoad * 0.27f - fw * 0.11f, lb + toRoad * 0.27f + fw * 0.11f, lb - toRoad * 0.27f + fw * 0.11f, Vector3.down, lsub);
                        if (mode == LightBaked)
                            LampsOf(b).lights.Add((lb + Vector3.down * 0.03f, (Vector3.down * Mathf.Cos(10f * Mathf.Deg2Rad) + toRoad * Mathf.Sin(10f * Mathf.Deg2Rad)).normalized, fw));   // 少し車道の中へ向ける
                        else if (mode == LightPool)
                        {
                            // 灯具の真下の路面（道路の傾きに沿う）
                            float across = Vector3.Dot(lc - baseP, rt);
                            Vector3 f3 = fwd.normalized, r3 = right.normalized * (sgn * face);   // r3: 車道の中へ
                            LampsOf(b).pools.Add((pos + right * (lat + across) + up3 * PoolLift, f3, r3, up3));
                        }
                    }
                    break;
                }
                case RT.UtilityPole:
                {
                    // 電柱: コンクリート柱（JIS A 5373 程度: 高さ 12m、頭 φ190、テーパー 1/75 で路面の下 φ352）を既定 35m 間隔。10.6m に腕金と碍子 3 つ。
                    // 6m に通信線の金具。3 本に 1 本は柱上変圧器。電線は Build の最後に道路網全体の柱どうしで張る（Wires）
                    float spacing = r.size > 0f ? r.size : 35f;
                    int csub = ConcreteSub();
                    int tsub = mats != null ? SubOf(mats, MaterialFor(new Color(0.55f, 0.58f, 0.58f))) : sub;
                    int hsub = mats != null ? SubOf(mats, MaterialFor(new Color(0.35f, 0.36f, 0.36f))) : sub;
                    float PoleR(float y) => (0.19f + (12f - y) / 75f) * 0.5f;
                    var ds = OffWalk(strip, PoleDs(from, to, spacing), lat + sgn * 0.3f, from, to);   // 横断歩道の帯に当たった柱はずらす（PoleTops と同じ式）
                    for (int k = 0; k < ds.Count; k++)
                    {
                        KaidoMeshBuilder.Interpolate(strip, ds[k], out var pos, out var fwd, out var right, out _);
                        Vector3 rt = right; rt.y = 0f; rt.Normalize();
                        Vector3 fw = fwd; fw.y = 0f; fw.Normalize();
                        Vector3 baseP = pos + right * (lat + sgn * 0.3f);
                        float foot = Base;   // 根元: 路面より少し下。地面（テレイン）がそれより低ければ地面の少し下まで（柱が宙に浮かない）
                        if (walkNet != null)
                        {
                            Vector3 w = walkNet.transform.TransformPoint(baseP);
                            float ty = KaidoTerrainTool.TerrainY(w);
                            if (!float.IsNaN(ty)) foot = Mathf.Max(-3f, Mathf.Min(foot, walkNet.transform.InverseTransformPoint(new Vector3(w.x, ty, w.z)).y - baseP.y + Base));
                        }
                        Tube(b, baseP + Vector3.up * foot, baseP + Vector3.up * 12f, PoleR(foot), PoleR(12f), 10, csub);
                        CapAt(b, baseP + Vector3.up * 12f, 0.095f, 10, csub);
                        // 腕金（道路と直角、柱の両側に 0.9m）と碍子
                        Vector3 arm = baseP + Vector3.up * 10.6f;
                        BoxAt(b, arm, rt, Vector3.up, fw, new Vector3(0.9f, 0.045f, 0.045f), tsub);
                        foreach (float o in Insulators)
                        {
                            Vector3 ins = arm + rt * o + Vector3.up * (o == MidInsulator ? 0.12f : 0.045f);
                            Tube(b, ins, ins + Vector3.up * 0.14f, 0.05f, 0.035f, 6, mats != null ? SubOf(mats, MaterialFor(new Color(0.85f, 0.85f, 0.82f))) : sub);
                        }
                        if (k % 3 == 1)
                        {
                            // 柱上変圧器（φ450 × 高さ 0.8、道路の反対側）。柱を抱くバンド 2 本から腕を出し、変圧器の背の板に留める（柱との間 7cm）
                            const float TrR = 0.225f, TrH = 0.4f, Gap = 0.07f, Yc = 8.4f;
                            Vector3 away = -rt * (sgn * face);
                            Vector3 tc = baseP + away * (PoleR(Yc) + Gap + TrR) + Vector3.up * Yc;
                            Tube(b, tc + Vector3.down * TrH, tc + Vector3.up * TrH, TrR, TrR, 12, tsub);
                            CapAt(b, tc + Vector3.up * TrH, TrR, 12, tsub);
                            Disc(b, tc + Vector3.down * TrH, Vector3.down, TrR, 12, tsub);   // 底のふた
                            Vector3 plate = tc - away * (TrR + 0.006f);
                            BoxAt(b, plate, away, Vector3.up, fw, new Vector3(0.008f, 0.33f, 0.07f), hsub);   // 背の板
                            foreach (float yy in new[] { Yc - 0.25f, Yc + 0.25f })
                            {
                                float br = PoleR(yy) + 0.008f;
                                Vector3 at = baseP + Vector3.up * yy;
                                Tube(b, at + Vector3.down * 0.03f, at + Vector3.up * 0.03f, br, br, 12, hsub);   // バンド
                                Vector3 m0 = at + away * (br - 0.01f), m1 = plate - away * 0.008f;
                                m1.y = at.y;
                                float hl = Vector3.Distance(m0, m1) * 0.5f;
                                BoxAt(b, (m0 + m1) * 0.5f, away, Vector3.up, fw, new Vector3(hl, 0.025f, 0.035f), hsub);   // 腕
                            }
                        }
                        BoxAt(b, baseP + Vector3.up * 6f + rt * (sgn * face) * 0.2f, rt, Vector3.up, fw, new Vector3(0.06f, 0.06f, 0.06f), tsub);   // 通信線の金具
                    }
                    break;
                }
                case RT.BusStop:
                    BusStop(b, strip, from, to, lat, sgn, r, sub, mats);
                    break;
                case RT.CurveMirror:
                    CurveMirrors(b, strip, from, to, lat, sgn, r, sub, mats);
                    break;
                case RT.CircuitKerb:
                {
                    // サーキットの縁石（ゼブラ縁石）: 路面の縁から外へ幅 1.0m（アスファルトの面とは重ねない）、赤と白を 1.0m ずつ交互に。
                    // 路面の縁で 4mm、外へ向かって 5cm まで盛り上がる
                    float w = r.size > 0.2f ? r.size : 1f, block = 1f;
                    int red = mats != null ? SubOf(mats, MaterialFor(new Color(0.8f, 0.08f, 0.07f))) : sub;
                    int white = mats != null ? SubOf(mats, MaterialFor(new Color(0.94f, 0.94f, 0.92f))) : sub;
                    var poly = new[] { new Vector2(0f, Base), new Vector2(w, Base), new Vector2(w, 0.05f), new Vector2(0f, 0.004f) };
                    int k = 0;
                    for (float d = from; d < to - 0.01f; d += block, k++)
                        Extrude(b, strip, d, Mathf.Min(to, d + block), lat, sgn, poly, k % 2 == 0 ? red : white, true);
                    break;
                }
                case RT.Hedge:
                {
                    // 植え込み（生け垣）: コンクリートの縁取り（高さ 0.1）の中に土、その上に刈り込んだ低木（高さ 0.8、角を丸める）
                    float w = r.size > 0.2f ? r.size : 0.8f;
                    int curb = ConcreteSub();
                    int soil = mats != null ? SubOf(mats, MaterialFor(new Color(0.24f, 0.18f, 0.12f))) : sub;
                    Extrude(b, strip, from, to, lat, sgn, Rect(0f, 0.08f, Base, 0.12f), curb, true);
                    Extrude(b, strip, from, to, lat, sgn, Rect(w - 0.08f, w, Base, 0.12f), curb, true);
                    Extrude(b, strip, from, to, lat, sgn, Rect(0.08f, w - 0.08f, -0.1f, 0.08f), soil, true);   // 土は縁石の間を地面の下まで詰めた塊
                    // 層: 外から 明るい葉 → 少し暗い葉 → 暗い葉（どれも葉だけの抜き）、いちばん中は暗い緑の詰まった箱
                    int leaf = mats != null ? SubOf(mats, MaterialFor(new Color(0.07f, 0.14f, 0.05f))) : sub;
                    var shells = new int[3];
                    var cuts = new[] { 0.70f, 0.40f, 0.10f };   // 葉の見える割合 30 / 60 / 90%（HedgeFringe.png のアルファは葉の順で 0〜1 に一様）
                    for (int s = 0; s < shells.Length; s++)
                    {
                        if (mats == null) { shells[s] = sub; continue; }
                        float t = 1f - s * 0.28f;
                        var hm = FileMaterial("HedgeShell" + s, "HedgeFringe.png", null, true, new Color(t, t, t));
                        if (hm.HasProperty("_Cutoff") && !Mathf.Approximately(hm.GetFloat("_Cutoff"), cuts[s])) { hm.SetFloat("_Cutoff", cuts[s]); EditorUtility.SetDirty(hm); }
                        shells[s] = SubOf(mats, hm);
                    }

                    Hedge(b, strip, from + 0.15f, to - 0.15f, lat, sgn, w, leaf, shells);
                    break;
                }
                case RT.MeshFence:
                {
                    // 金網フェンス: 丸い支柱 φ48.6（高さ 1.8、2.5m 間隔）、上の横桟、ひし形の金網（抜きのテクスチャ）
                    // 網目 50mm のひし形（JIS G 3552 の菱形金網相当、線径 4mm）。テクスチャは縦横の格子だけで、UV を 45° 回してひし形にする。網は半透明（遠くで消えない）
                    int mesh = mats != null ? SubOf(mats, MeshFenceMaterial(r.color)) : sub;
                    RoundRail(b, strip, from, to, lat, sgn, 0f, 1.78f, 0.0243f, 8, sub);
                    foreach (float d in PostDs(strip, lat, from, to, PostSpacing(r, 2.5f))) Pole(b, strip, d, lat, sgn, 0f, 0.0243f, Base, 1.8f, 8, sub, true);
                    // 網は支柱の車道側の面に張る（支柱の中を通さない）。両面（抜きの面は片面なので 2 枚）
                    DiagPanel(b, strip, from, to, lat, sgn, -0.0243f - 0.009f, 0.05f, 1.75f, -1, mesh, 0.4f);
                    DiagPanel(b, strip, from, to, lat, sgn, -0.0243f - 0.003f, 0.05f, 1.75f, 1, mesh, 0.4f);
                    break;
                }
                case RT.Gutter:
                {
                    // 側溝（JIS A 5372 の鉄筋コンクリート U 形 300 相当）: 外幅 0.42、内幅 0.30（底で 0.27）、内のりの深さ 0.36、底版 0.07。
                    // 内の底の隅は R30、外の天端の角は 1cm 面取り。天端は路面と同じ高さ。種類（variant）:
                    // 0 = 落ちぶた式のコンクリートの蓋（幅 0.33 × 長さ 0.5 × 厚 0.06、壁の天端の蓋かかりに載せる。継ぎ目 1cm と手掛けの穴）と 10m ごとにグレーチング（1.0m）
                    // 1 = 全部グレーチング（1.0m ごと）、2 = 蓋なし（開いた U 字溝、蓋かかりなし）、3 = L 形側溝（縁石の手前の車道の上、0.6m ごとの製品と 20m ごとの集水桝）。
                    // 溝の内側は暗いコンクリートなので、蓋の継ぎ目やグレーチングのすき間から暗い溝の底と壁が見える
                    int csub = ConcreteSub();
                    int gsub = mats != null ? SubOf(mats, MaterialFor(new Color(0.30f, 0.30f, 0.29f))) : sub;
                    int dsub = mats != null ? SubOf(mats, MaterialFor(new Color(0.07f, 0.07f, 0.065f))) : sub;
                    int tsub = mats != null ? SubOf(mats, DetailMaterial("GutterGrate", new Color(0.55f, 0.55f, 0.54f), true, GratingTexture)) : gsub;
                    if (r.variant == 3) { LGutter(b, strip, from, to, lat, sgn, csub, dsub, gsub, tsub); break; }
                    bool open = r.variant == 2;
                    int isub = mats != null ? SubOf(mats, TintedConcrete(open ? 0.72f : 0.42f)) : sub;   // 溝の内側
                    const float W = 0.42f, Fy = -0.36f, By = -0.43f, Grate = 1.0f, Every = 10f, LidL = 0.5f;
                    // 断面（反時計回り、x は外向き）: 底 → 外の壁 → 天端 → 内側（壁・隅の R・底）→ 反対の天端 → 外の壁
                    float c45 = 0.03f * (1f - 0.7071f);
                    var inner = new List<Vector2> { new Vector2(W - 0.06f, open ? -0.01f : -0.06f), new Vector2(W - 0.075f, Fy + 0.03f), new Vector2(W - 0.075f - c45, Fy + c45), new Vector2(W - 0.105f, Fy),
                        new Vector2(0.105f, Fy), new Vector2(0.075f + c45, Fy + c45), new Vector2(0.075f, Fy + 0.03f), new Vector2(0.06f, open ? -0.01f : -0.06f) };
                    // 点と、その点から次の点への辺のマテリアル
                    var pts = new List<Vector2>(); var subs = new List<int>();
                    void P(float x, float y, int s) { pts.Add(new Vector2(x, y)); subs.Add(s); }
                    P(0f, By, -1); P(W, By, csub); P(W, -0.01f, csub); P(W - 0.01f, 0f, csub);   // 底（最初の辺）は土の中なので作らない
                    if (open) P(W - 0.05f, 0f, csub);                                     // 内の角も 1cm 面取り
                    else { P(W - 0.04f, 0f, isub); P(W - 0.04f, -0.06f, isub); }          // 蓋かかり（幅 2cm × 深さ 6cm）
                    for (int k = 0; k < inner.Count; k++) P(inner[k].x, inner[k].y, open && k == inner.Count - 1 ? csub : isub);
                    if (open) P(0.05f, 0f, csub);
                    else { P(0.04f, -0.06f, isub); P(0.04f, 0f, csub); }
                    P(0.01f, 0f, csub); P(0f, -0.01f, csub);
                    Shape(b, strip, from, to, lat, sgn, pts.ToArray(), subs.ToArray(), true, true, 1f, 50f);
                    if (open)
                    {
                        // 蓋なし: 当たり判定も見た目と同じ断面（溝に足が入る）。蓋のある側溝は蓋の上面の箱（ColliderFor）
                        if (ColliderOut != null) Shape(ColliderOut, strip, from, to, lat, sgn, pts.ToArray(), subs.ConvertAll(s => s < 0 ? -1 : 0).ToArray(), true, true, 1f, 0f);
                        break;
                    }
                    // 蓋とグレーチングの並び（グレーチングは 10m ごと、または全部）
                    var grates = new List<(float a, float c)>();
                    if (r.variant == 1) grates.Add((from, to));
                    else for (float g = from + Every * 0.5f; g + Grate < to - 0.5f; g += Every) grates.Add((g, g + Grate));
                    float lid = from;
                    foreach (var g in grates)
                    {
                        GutterLids(b, strip, lid, g.a, lat, sgn, LidL, csub, dsub);
                        Grating(b, strip, g.a, g.c, lat, sgn, 0.045f, W - 0.045f, -0.003f, 0.032f, Grate, gsub, tsub);
                        lid = g.c;
                    }
                    GutterLids(b, strip, lid, to, lat, sgn, LidL, csub, dsub);
                    break;
                }
            }
        }

        /// <summary>
        /// 上向きの帯 1 枚（模様のテクスチャ用）。断面の x0..x1、高さ y。UV は道路に沿った距離と横の距離を tile m で割った値
        /// （u は区間の距離そのものなので、帯が分かれても模様がつながる）。
        /// </summary>
        static void Ribbon(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, float x0, float x1, float y, int sub, float tile)
        {
            if (to - from < 0.005f) return;
            var ds = new List<float> { from };
            foreach (var s in strip) if (s.distance > from + 0.05f && s.distance < to - 0.05f) ds.Add(s.distance);
            ds.Add(to);
            int pa = -1, pb = -1;
            foreach (float d in ds)
            {
                KaidoMeshBuilder.Interpolate(strip, d, out var pos, out _, out var right, out var up);
                int a = b.Add(pos + right * (lat + sgn * x0) + Vector3.up * y, up, new Vector2(d / tile, 0f));
                int c = b.Add(pos + right * (lat + sgn * x1) + Vector3.up * y, up, new Vector2(d / tile, (x1 - x0) / tile));
                if (pa >= 0) b.Quad(pa, a, c, pb, up, sub);
                pa = a; pb = c;
            }
        }

        /// <summary>縦の帯 1 枚（模様のテクスチャ用）。断面の x、高さ y0..y1。facing = -1 で車道側を向く、+1 で外を向く。</summary>
        static void Panel(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, float x, float y0, float y1, int facing, int sub, float tile)
        {
            if (to - from < 0.005f) return;
            var ds = new List<float> { from };
            foreach (var s in strip) if (s.distance > from + 0.05f && s.distance < to - 0.05f) ds.Add(s.distance);
            ds.Add(to);
            int pa = -1, pb = -1;
            foreach (float d in ds)
            {
                KaidoMeshBuilder.Interpolate(strip, d, out var pos, out _, out var right, out _);
                Vector3 rt = right; rt.y = 0f; rt.Normalize();
                Vector3 n = rt * (sgn * facing);
                Vector3 p = pos + right * (lat + sgn * x);
                int a = b.Add(p + Vector3.up * y0, n, new Vector2(d / tile, y0 / tile));
                int c = b.Add(p + Vector3.up * y1, n, new Vector2(d / tile, y1 / tile));
                if (pa >= 0) b.Quad(pa, a, c, pb, n, sub);
                pa = a; pb = c;
            }
        }

        /// <summary>縦の帯 1 枚（Panel と同じ）の UV を 45° 回した版。u = (沿った距離 + 高さ) / √2 / tile、v = (沿った距離 - 高さ) / √2 / tile。縦横の格子のテクスチャがひし形の網目になる。</summary>
        static void DiagPanel(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, float x, float y0, float y1, int facing, int sub, float tile)
        {
            if (to - from < 0.005f) return;
            var ds = new List<float> { from };
            foreach (var s in strip) if (s.distance > from + 0.05f && s.distance < to - 0.05f) ds.Add(s.distance);
            ds.Add(to);
            float k = 0.70710678f / tile;
            int pa = -1, pb = -1;
            foreach (float d in ds)
            {
                KaidoMeshBuilder.Interpolate(strip, d, out var pos, out _, out var right, out _);
                Vector3 rt = right; rt.y = 0f; rt.Normalize();
                Vector3 n = rt * (sgn * facing);
                Vector3 p = pos + right * (lat + sgn * x);
                float dd = d - from;   // 区間の始めから（UV の値を小さく保つ）
                int a = b.Add(p + Vector3.up * y0, n, new Vector2((dd + y0) * k, (dd - y0) * k));
                int c = b.Add(p + Vector3.up * y1, n, new Vector2((dd + y1) * k, (dd - y1) * k));
                if (pa >= 0) b.Quad(pa, a, c, pb, n, sub);
                pa = a; pb = c;
            }
        }

        /// <summary>
        /// 閉じた断面 poly（反時計回り、へこみがあってよい）を [from, to] で道路に沿って押し出す。subs[k] は辺 poly[k]→poly[k+1] のマテリアル（負なら隠れる辺なので作らない）。
        /// 法線は巻き方向から出す（Extrude は重心から出すので凸の断面向け）。蓋は耳切りで三角形に分け、最初の作る辺のマテリアルで塗る。
        /// UV は (道路に沿った距離, 断面の周長) / uvLen。follow=false なら区間内で折らない（短い製品を並べる）。
        /// </summary>
        static void Shape(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, Vector2[] poly, int[] subs, bool caps, bool follow, float uvLen, float smoothAngle)
        {
            if (to - from < 0.005f) return;
            var ds = new List<float> { from };
            if (follow) foreach (var s in strip) if (s.distance > from + 0.05f && s.distance < to - 0.05f) ds.Add(s.distance);
            ds.Add(to);
            if (follow) ds = KaidoMeshBuilder.JoinedDs(strip, ds, out _);   // 切らずに通す継ぎ目の先までつないだ 1 本の線で折り返しを切る
            int m = ds.Count, pn = poly.Length;
            var P = new Vector3[m, pn]; var F = new Vector3[m]; var R = new Vector3[m];
            for (int i = 0; i < m; i++)
            {
                KaidoMeshBuilder.Interpolate(strip, ds[i], out var pos, out var fwd, out var right, out _);
                F[i] = fwd; R[i] = right;
                for (int k = 0; k < pn; k++) P[i, k] = pos + right * (lat + sgn * poly[k].x) + Vector3.up * poly[k].y;
            }
            if (m > 2)
            {
                UnfoldColumns(strip, ds, F, lat, follow, P, poly);
                // 断面の中でも、となりの点から MinStep 未満の点は重ねる（外縁を詰めた所・角の歩道で点が寄った所。間の帯が細長い三角形の列になる）
                for (int i = 0; i < m; i++)
                    for (int k = 1; k < pn; k++)
                        if ((P[i, k] - P[i, k - 1]).sqrMagnitude < KaidoMeshBuilder.MinStep * KaidoMeshBuilder.MinStep) P[i, k] = P[i, k - 1];
            }
            if (OwnRows(ds, from, to, out int r0, out m)) { ds = ds.GetRange(r0, m); P = Take(P, r0, m); F = Take(F, r0, m); R = Take(R, r0, m); }
            var en = new Vector2[pn];
            for (int k = 0; k < pn; k++) { Vector2 e = poly[(k + 1) % pn] - poly[k]; en[k] = e.sqrMagnitude > 1e-12f ? new Vector2(e.y, -e.x).normalized : Vector2.up; }
            Vector2 Corner(int edge, int other) => smoothAngle > 0f && Vector2.Angle(en[edge], en[other]) < smoothAngle ? (en[edge] + en[other]).normalized : en[edge];
            Vector3 To3(Vector2 n2, int i) => (R[i] * (sgn * n2.x) + Vector3.up * n2.y).normalized;
            float perim = 0f;
            for (int k = 0; k < pn; k++)
            {
                int k2 = (k + 1) % pn;
                float elen = (poly[k2] - poly[k]).magnitude;
                if (elen < 1e-5f) continue;
                if (subs[k] < 0) { perim += elen; continue; }
                Vector2 nA = Corner(k, (k - 1 + pn) % pn), nB = Corner(k, k2);
                int pa = -1, pb = -1;
                for (int i = 0; i < m; i++)
                {
                    float u = ds[i] / uvLen;
                    int a = b.Add(P[i, k], To3(nA, i), new Vector2(u, perim / uvLen));
                    int c = b.Add(P[i, k2], To3(nB, i), new Vector2(u, (perim + elen) / uvLen));
                    if (i > 0)
                    {
                        if (Turned(P[i - 1, k], P[i, k], P[i, k2], P[i - 1, k2], en[k], sgn, To3(en[k], i), out var real))
                            b.Quad(b.Add(P[i - 1, k], real, b.uv[pa]), b.Add(P[i, k], real, b.uv[a]), b.Add(P[i, k2], real, b.uv[c]), b.Add(P[i - 1, k2], real, b.uv[pb]), real, subs[k]);
                        else b.Quad(pa, a, c, pb, To3(en[k], i), subs[k]);
                    }
                    pa = a; pb = c;
                }
                perim += elen;
            }
            if (!caps) return;
            var tris = EarClip(poly);
            int capSub = subs[0]; foreach (int q in subs) if (q >= 0) { capSub = q; break; }
            for (int end = 0; end < 2; end++)
            {
                int i = end == 0 ? 0 : m - 1;
                Vector3 nrm = end == 0 ? -F[i] : F[i];
                if (CapFlipped(P, i, poly, R[i] * sgn)) nrm = -nrm;
                int start = b.v.Count;
                for (int k = 0; k < pn; k++) b.Add(P[i, k], nrm, poly[k] / uvLen);
                for (int t = 0; t + 2 < tris.Count; t += 3) b.Tri(start + tris[t], start + tris[t + 1], start + tris[t + 2], nrm, capSub);
            }
        }

        /// <summary>反時計回りの単純な多角形を耳切りで三角形に分ける（頂点の番号を 3 つずつ）。</summary>
        static List<int> EarClip(Vector2[] p)
        {
            var res = new List<int>(); var idx = new List<int>();
            for (int i = 0; i < p.Length; i++) idx.Add(i);
            float Cross(Vector2 a, Vector2 c, Vector2 e) => (c.x - a.x) * (e.y - a.y) - (c.y - a.y) * (e.x - a.x);
            for (int guard = 0; idx.Count > 3 && guard < 4 * p.Length; guard++)
            {
                bool cut = false;
                for (int j = 0; j < idx.Count && !cut; j++)
                {
                    int ia = idx[(j - 1 + idx.Count) % idx.Count], ib = idx[j], ic = idx[(j + 1) % idx.Count];
                    if (Cross(p[ia], p[ib], p[ic]) <= 1e-9f) continue;
                    bool inside = false;
                    foreach (int q in idx)
                    {
                        if (q == ia || q == ib || q == ic) continue;
                        if (Cross(p[ia], p[ib], p[q]) >= 0f && Cross(p[ib], p[ic], p[q]) >= 0f && Cross(p[ic], p[ia], p[q]) >= 0f) { inside = true; break; }
                    }
                    if (inside) continue;
                    res.Add(ia); res.Add(ib); res.Add(ic); idx.RemoveAt(j); cut = true;
                }
                if (!cut) break;
            }
            if (idx.Count == 3) { res.Add(idx[0]); res.Add(idx[1]); res.Add(idx[2]); }
            return res;
        }

        /// <summary>
        /// 側溝の蓋（落ちぶた式のコンクリート蓋、幅 0.33 × 厚 0.06、上の縁を 6mm 面取り）を a..c に長さ約 len ごとに並べる。
        /// 蓋どうしは 1cm 空け（下の暗い溝が線になって見える）、継ぎ目には手掛けの穴（6×3cm の暗い穴）。
        /// </summary>
        static void GutterLids(Builder b, List<Sample> strip, float a, float c, float lat, int sgn, float len, int csub, int dsub)
        {
            if (c - a < 0.05f) return;
            int n = Mathf.Max(1, Mathf.RoundToInt((c - a) / len));
            float step = (c - a) / n;
            var lid = new[] { new Vector2(0.045f, -0.06f), new Vector2(0.375f, -0.06f), new Vector2(0.375f, -0.006f), new Vector2(0.369f, 0f), new Vector2(0.051f, 0f), new Vector2(0.045f, -0.006f) };
            var ls = new[] { -1, csub, csub, csub, csub, csub };   // 下面と両端の切り口は見えないので作らない（継ぎ目からは下の暗い溝が見える）
            for (int k = 0; k < n; k++)
            {
                float d0 = a + step * k;
                Shape(b, strip, d0 + 0.005f, d0 + step - 0.005f, lat, sgn, lid, ls, false, false, 1f, 50f);
                if (k > 0) Ribbon(b, strip, d0 - 0.015f, d0 + 0.015f, lat, sgn, 0.18f, 0.24f, 0.0015f, dsub, 1f);
            }
        }

        /// <summary>
        /// グレーチング（a..c に長さ約 unit の板を並べる。断面の x0..x1、上面の高さ top、桟の深さ depth）: 両脇の鋼の受け枠（1cm）と板の継ぎ目ごとの端の枠（6mm）、
        /// 受け枠の上端に面一の抜きの面 1 枚（すき間から下の暗い溝が見える）。模様は 0.3m 四方。
        /// </summary>
        static void Grating(Builder b, List<Sample> strip, float a, float c, float lat, int sgn, float x0, float x1, float top, float depth, float unit, int gsub, int tsub)
        {
            if (c - a < 0.03f) return;
            Extrude(b, strip, a, c, lat, sgn, Rect(x0, x0 + 0.01f, top - depth, top), gsub, true);
            Extrude(b, strip, a, c, lat, sgn, Rect(x1 - 0.01f, x1, top - depth, top), gsub, true);
            int n = Mathf.Max(1, Mathf.RoundToInt((c - a) / unit));
            for (int k = 0; k <= n; k++)
            {
                // 桟の幅 6mm は曲がりの内側の縁でも保つ（帯に沿って押し出すと急カーブの内側で縮み、細長い面になる）
                float d = a + (c - a) * k / n, hl = 0.003f;
                KaidoMeshBuilder.Interpolate(strip, d - hl, out var p0, out _, out var r0, out _);
                KaidoMeshBuilder.Interpolate(strip, d + hl, out var p1, out _, out var r1, out _);
                float inner = Mathf.Min(Vector3.Distance(p0 + r0 * (lat + sgn * x0), p1 + r1 * (lat + sgn * x0)), Vector3.Distance(p0 + r0 * (lat + sgn * x1), p1 + r1 * (lat + sgn * x1)));
                if (inner > 1e-5f) hl = Mathf.Min(0.012f, hl * 2f * hl / inner);
                d = Mathf.Clamp(d, a + hl, c - hl);
                Extrude(b, strip, d - hl, d + hl, lat, sgn, Rect(x0 + 0.01f, x1 - 0.01f, top - depth, top), gsub, false, false);
            }
            Ribbon(b, strip, a + 0.006f, c - 0.006f, lat, sgn, x0 + 0.01f, x1 - 0.01f, top, tsub, 0.3f);
        }

        /// <summary>
        /// L 形側溝（車道の上、路面の縁から内へ 0.45）: 車道側の縁は路面 +1.5cm（路面と重なる面は 1cm 以上離す。近いとちらつく）、縁石側へ約 5% で上がって +2.5cm（車道側へ下がる勾配）、
        /// 縁石側の立ち上がり（幅 6cm、高さ 8cm、角を 1cm 面取り、付け根は斜めにすりつけ）。製品 0.6m ごとの継ぎ目は、
        /// 本体を続けて押し出した上に幅 6mm の暗い目地の帯（表面から 1.5mm 浮かせる）で描く（製品ごとに切ると頂点が 3 倍になる）。
        /// 20m ごとの製品は集水桝（0.30 × 0.5 のグレーチング、下は暗い穴）。
        /// </summary>
        static void LGutter(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, int csub, int dsub, int gsub, int tsub)
        {
            const float Unit = 0.6f, Every = 20f;
            float H(float x) => Mathf.Lerp(0.022f, 0.015f, Mathf.InverseLerp(-0.44f, -0.085f, x));   // 縁石側が低い（水を縁石の際へ集める）
            var full = new[] { new Vector2(-0.45f, -0.03f), new Vector2(0f, -0.03f), new Vector2(0f, 0.08f), new Vector2(-0.05f, 0.08f), new Vector2(-0.06f, 0.07f),
                new Vector2(-0.06f, 0.045f), new Vector2(-0.085f, 0.015f), new Vector2(-0.44f, 0.022f), new Vector2(-0.45f, 0.015f) };
            var lip = new[] { new Vector2(-0.10f, -0.03f), new Vector2(0f, -0.03f), new Vector2(0f, 0.08f), new Vector2(-0.05f, 0.08f), new Vector2(-0.06f, 0.07f),
                new Vector2(-0.06f, 0.045f), new Vector2(-0.085f, 0.015f), new Vector2(-0.10f, H(-0.10f)) };
            var edge = new[] { new Vector2(-0.45f, -0.03f), new Vector2(-0.40f, -0.03f), new Vector2(-0.40f, H(-0.40f)), new Vector2(-0.44f, 0.022f), new Vector2(-0.45f, 0.015f) };
            int[] S(int n) { var s = new int[n]; for (int i = 1; i < n; i++) s[i] = csub; s[0] = -1; return s; }   // 底（最初の辺）は路面の下
            // 目地の帯: 断面の見える面（立ち上がりの外から車道側の縁まで）を表面から 1.5mm 外へ
            var jp = new Vector2[full.Length - 2]; var jn = new Vector2[jp.Length];
            for (int k = 0; k < jp.Length; k++)
            {
                Vector2 p0 = full[k + 1], p1 = full[k + 2], p2 = full[(k + 3) % full.Length];
                Vector2 e0 = p1 - p0, e1 = p2 - p1;
                jn[k] = (new Vector2(e0.y, -e0.x).normalized + new Vector2(e1.y, -e1.x).normalized).normalized;
                jp[k] = p1 + jn[k] * 0.0015f;
            }
            void Joint(float d)
            {
                KaidoMeshBuilder.Interpolate(strip, d, out var pos, out var fwd, out var right, out _);
                Vector3 f = fwd; f.y = 0f; f.Normalize();
                int start = b.v.Count;
                for (int k = 0; k < jp.Length; k++)
                {
                    Vector3 p = pos + right * (lat + sgn * jp[k].x) + Vector3.up * jp[k].y, n = (right * (sgn * jn[k].x) + Vector3.up * jn[k].y).normalized;
                    b.Add(p - f * 0.003f, n, Vector2.zero); b.Add(p + f * 0.003f, n, Vector2.zero);
                }
                for (int k = 0; k + 1 < jp.Length; k++)
                {
                    int a0 = start + k * 2, a1 = a0 + 2;
                    b.Quad(a0, a0 + 1, a1 + 1, a1, (b.n[a0] + b.n[a1]).normalized, gsub);
                }
            }
            int units = Mathf.Max(1, Mathf.RoundToInt((to - from) / Unit));
            float step = (to - from) / units;
            int per = Mathf.Max(1, Mathf.RoundToInt(Every / step));
            float cur = from;
            for (int k = 0; k < units; k++)
            {
                float a = from + step * k, c = a + step;
                bool box = units > per && k % per == per / 2 && k > 0 && k < units - 1;
                if (!box) { if (k > 0 && a > cur + 0.01f) Joint(a); continue; }
                Shape(b, strip, cur, a, lat, sgn, full, S(full.Length), true, true, 1f, 50f);
                // 集水桝の製品: 両端 5cm の枠、縁石側と車道側の縁、その間にグレーチングと暗い穴
                Shape(b, strip, a + 0.003f, a + 0.05f, lat, sgn, full, S(full.Length), true, true, 1f, 50f);
                Shape(b, strip, c - 0.05f, c - 0.003f, lat, sgn, full, S(full.Length), true, true, 1f, 50f);
                Shape(b, strip, a + 0.05f, c - 0.05f, lat, sgn, lip, S(lip.Length), true, true, 1f, 50f);
                Shape(b, strip, a + 0.05f, c - 0.05f, lat, sgn, edge, S(edge.Length), true, true, 1f, 50f);
                Ribbon(b, strip, a + 0.05f, c - 0.05f, lat, sgn, -0.40f, -0.10f, 0.015f, dsub, 1f);
                Ribbon(b, strip, a + 0.05f, c - 0.05f, lat, sgn, -0.40f, -0.10f, 0.028f, tsub, 0.3f);
                cur = c;
            }
            Shape(b, strip, cur, to, lat, sgn, full, S(full.Length), true, true, 1f, 50f);
            if (ColliderOut != null) { var cs = new int[full.Length]; cs[0] = -1; Shape(ColliderOut, strip, from, to, lat, sgn, full, cs, true, true, 1f, 0f); }   // 当たり判定も見た目と同じ断面（目地・桝の 1cm 程度の凹みは除く）
        }

        /// <summary>同梱のコンクリートを k 倍に暗くした版（側溝の内側。Decals/Concrete[_Toon]_Dark{k}.mat）。プリセットが無ければ色で塗る。</summary>
        static Material TintedConcrete(float k)
        {
            var c = KaidoPresets.FindPreset("Concrete", CurrentStyle);
            if (c == null) return MaterialFor(new Color(0.55f * k, 0.55f * k, 0.53f * k));
            string path = KaidoDecals.DecalFolder + "/" + c.name + "_Dark" + Mathf.RoundToInt(k * 100f) + ".mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat != null) return mat;
            Directory.CreateDirectory(KaidoDecals.DecalFolder);
            mat = new Material(c);
            if (mat.HasProperty("_Color")) { var col = c.color; mat.color = new Color(col.r * k, col.g * k, col.b * k, col.a); }
            AssetDatabase.CreateAsset(mat, path);
            return mat;
        }

        /// <summary>
        /// 同梱のテクスチャ（ツールのフォルダ/Textures/Roadside）を道路に沿った UV で貼るマテリアル（Standard、Decals/name.mat）。
        /// normal は法線マップ（無ければ null）。cutout ならアルファで抜く。
        /// </summary>
        static Material FileMaterial(string name, string tex, string normal, bool cutout, Color? tint = null)
        {
            string matPath = KaidoDecals.DecalFolder + "/" + name + ".mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(matPath);
            if (mat != null && mat.mainTexture != null) return mat;
            string dir = KaidoPaths.Root + "/Textures/Roadside/";
            if (mat == null) { Directory.CreateDirectory(KaidoDecals.DecalFolder); mat = new Material(Shader.Find("Standard")); AssetDatabase.CreateAsset(mat, matPath); }
            mat.mainTexture = AssetDatabase.LoadAssetAtPath<Texture2D>(dir + tex);
            if (tint.HasValue) mat.color = tint.Value;
            var nt = normal != null ? AssetDatabase.LoadAssetAtPath<Texture2D>(dir + normal) : null;
            if (nt != null) { mat.SetTexture("_BumpMap", nt); mat.EnableKeyword("_NORMALMAP"); }
            mat.SetFloat("_Glossiness", 0.1f);
            if (cutout)
            {
                mat.SetFloat("_Mode", 1f);
                mat.SetOverrideTag("RenderType", "TransparentCutout");
                mat.EnableKeyword("_ALPHATEST_ON");
                mat.SetFloat("_Cutoff", 0.5f);
                mat.renderQueue = 2450;
            }
            EditorUtility.SetDirty(mat);
            return mat;
        }

        /// <summary>
        /// 生け垣（刈り込んだ四角）: 植え込みの中（幅 w）に、四角い葉の層を外から内へ重ねる。外の層ほど明るく疎らな葉だけの抜きのテクスチャ、
        /// 内の層ほど暗く密な葉、いちばん中は暗い緑の詰まった箱（すき間から向こうが透けない）。層ごとにテクスチャの倍率と位置を変えて葉が重ならないように。
        /// 葉の層の側面と天端は決まった乱数で外向きに凸凹させる（同じ所は全部の層で同じだけ動かすので層の間隔は保つ）。
        /// 端の蓋はどの層も外の層の輪郭いっぱい（端から見たとき、外の層の縁の内側は必ず芯の蓋に当たる）。
        /// leaf: 詰まった箱、shells: 外から順の抜きの層のサブメッシュ。
        /// </summary>
        static void Hedge(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, float w, int leaf, int[] shells)
        {
            if (to - from < 0.2f) return;
            const float Step = 0.06f;
            int seed = 0;
            if (strip.Count > 0) { var p = strip[0].pos; unchecked { seed = Mathf.RoundToInt(p.x * 10f) * 73856093 ^ Mathf.RoundToInt(p.z * 10f) * 19349663 ^ Mathf.RoundToInt(lat * 100f) * 83492791 ^ sgn; } }
            float x0 = 0.1f, x1 = w - 0.1f;
            for (int s = 0; s <= shells.Length; s++)
            {
                float inset = s * Step;
                bool core = s == shells.Length;
                if (x1 - x0 - inset * 2f < 0.05f) break;
                HedgeBox(b, strip, from, to, lat, sgn, x0, x1, inset, core ? leaf : shells[s], s, !core, seed);
            }
        }

        const float HedgeTop = 0.85f, HedgeBottom = 0.08f, HedgeBump = 0.035f, HedgeRing = 0.25f, HedgeGrid = 0.15f;

        /// <summary>生け垣の凸凹（-1〜1）。face（0 = 外の側面、1 = 天端、2 = 道路側の側面）、沿った距離 d と面の中の位置 t（側面は高さ、天端は横）の格子の乱数を直線でつなぐ。</summary>
        static float HedgeJitter(int seed, int face, float d, float t)
        {
            float fd = d / HedgeRing, ft = t / HedgeGrid;
            int id = Mathf.FloorToInt(fd), it = Mathf.FloorToInt(ft);
            float a = fd - id, c = ft - it;
            float H(int i, int j) { unchecked { uint h = (uint)(i * 374761393 + j * 668265263 + face * 1442695041 + seed); h = (h ^ (h >> 13)) * 1274126177u; h ^= h >> 16; return (h & 0xffff) / 32767.5f - 1f; } }
            float h0 = Mathf.Lerp(H(id, it), H(id + 1, it), a), h1 = Mathf.Lerp(H(id, it + 1), H(id + 1, it + 1), a);
            return Mathf.Lerp(h0, h1, c);
        }

        struct HedgePt { public Vector2 p, n; public int face; public float t; public bool jit; }

        /// <summary>
        /// 生け垣の 1 層の断面（外から見て: 外側の根元 → 天端 → 道路側の根元）。外の箱 x0..x1 から inset 内へ。上の 2 つの角は半径 r の円弧。
        /// 側面は高さ HedgeGrid ごと、天端は横 HedgeGrid ごとの格子の点で分ける（凸凹を付ける点）。円弧の点は動かさない。
        /// arcR / arcL: 円弧の中点（面の境目）の番号。
        /// </summary>
        static List<HedgePt> HedgeProfile(float x0, float x1, float inset, out int arcR, out int arcL)
        {
            float xa = x0 + inset, xb = x1 - inset, y0 = HedgeBottom, y1 = HedgeTop - inset;
            float r = Mathf.Min(0.1f, Mathf.Min(xb - xa, y1 - y0) * 0.25f), c45 = 0.7071f;
            var L = new List<HedgePt>();
            void P(float x, float y, Vector2 n, int face, float t, bool jit) => L.Add(new HedgePt { p = new Vector2(x, y), n = n, face = face, t = t, jit = jit });
            // 外側の側面（下から）
            P(xb, y0, Vector2.right, 0, y0, true);
            for (float g = Mathf.Floor(y0 / HedgeGrid + 1f) * HedgeGrid; g < y1 - r - 0.05f; g += HedgeGrid) P(xb, g, Vector2.right, 0, g, true);
            P(xb, y1 - r, Vector2.right, 0, y1 - r, false);
            arcR = L.Count; P(xb - r + r * c45, y1 - r + r * c45, new Vector2(c45, c45), 0, 0f, false);
            // 天端（外側から道路側へ）
            P(xb - r, y1, Vector2.up, 1, xb - r, false);
            for (float g = Mathf.Ceil((xb - r - 0.05f) / HedgeGrid - 1f) * HedgeGrid; g > xa + r + 0.05f; g -= HedgeGrid) if (g < xb - r - 0.05f) P(g, y1, Vector2.up, 1, g, true);
            P(xa + r, y1, Vector2.up, 1, xa + r, false);
            arcL = L.Count; P(xa + r - r * c45, y1 - r + r * c45, new Vector2(-c45, c45), 2, 0f, false);
            // 道路側の側面（上から）
            P(xa, y1 - r, Vector2.left, 2, y1 - r, false);
            for (float g = Mathf.Ceil((y1 - r - 0.05f) / HedgeGrid - 1f) * HedgeGrid; g > y0; g -= HedgeGrid) if (g < y1 - r - 0.05f) P(xa, g, Vector2.left, 2, g, true);
            P(xa, y0, Vector2.left, 2, y0, true);
            return L;
        }

        /// <summary>
        /// 生け垣の 1 層（layer 0 が外）: 箱の外面（外の側面・天端・道路側の側面）を、沿った向き HedgeRing ごと（全部の層で同じ距離の格子）の輪で。
        /// bump なら側面と天端を HedgeJitter で外向きに凸凹させる。法線は凸凹を付けた面から求める（スムース）。
        /// UV: 層ごとに倍率（1 / 0.83 / 0.71）、層と面ごとにずらし、左右の側面で u を逆向き。両端の蓋は外の層の輪郭いっぱい。
        /// </summary>
        static void HedgeBox(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, float x0, float x1, float inset, int sub, int layer, bool bump, int seed)
        {
            float a = from + inset, z = to - inset;
            if (z - a < 0.05f) return;
            var prof = HedgeProfile(x0, x1, inset, out int arcR, out int arcL);
            int np = prof.Count;
            var ds = new List<float> { a };
            for (float g = Mathf.Floor(a / HedgeRing + 1f) * HedgeRing; g < z - 0.05f; g += HedgeRing) if (g > a + 0.05f) ds.Add(g);
            ds.Add(z);
            int m = ds.Count;
            float sc = layer == 0 ? 1f : layer == 1 ? 0.83f : layer == 2 ? 0.71f : 1f;
            float vTile = bump ? 0.25f : 0.5f;
            // 断面の点を世界へ（d での枠）。jitter は凸凹の量
            Vector3 World(List<HedgePt> pr, int k, Vector3 pos, Vector3 right, float d, bool bj)
            {
                var q = pr[k];
                float j = bj && q.jit ? HedgeBump * HedgeJitter(seed, q.face, d, q.t) : 0f;
                Vector2 v = q.p + q.n * j;
                return pos + right * (lat + sgn * v.x) + Vector3.up * v.y;
            }
            var P = new Vector3[m, np]; var R = new Vector3[m]; var F = new Vector3[m];
            for (int i = 0; i < m; i++)
            {
                KaidoMeshBuilder.Interpolate(strip, ds[i], out var pos, out var fwd, out var right, out _);
                R[i] = right; F[i] = fwd;
                for (int k = 0; k < np; k++) P[i, k] = World(prof, k, pos, right, ds[i], bump);
            }
            // 頂点の法線: 凸凹を付けた面の前後・上下の差から。向きは断面の外向きに合わせる
            var N = new Vector3[m, np];
            for (int i = 0; i < m; i++)
                for (int k = 0; k < np; k++)
                {
                    Vector3 ti = P[Mathf.Min(i + 1, m - 1), k] - P[Mathf.Max(i - 1, 0), k], tk = P[i, Mathf.Min(k + 1, np - 1)] - P[i, Mathf.Max(k - 1, 0)];
                    Vector3 o = (R[i] * (sgn * prof[k].n.x) + Vector3.up * prof[k].n.y).normalized;
                    Vector3 n = Vector3.Cross(ti, tk).normalized;
                    if (Vector3.Dot(n, o) < 0f) n = -n;
                    N[i, k] = n.sqrMagnitude > 0.5f ? n : o;
                }
            // 面ごと（外の側面・天端・道路側の側面）に頂点を分けて UV を変える。境目は円弧の中点
            int[] fa = { 0, arcR, arcL }, fb = { arcR, arcL, np - 1 };
            float[] vlen = new float[np];
            for (int k = 1; k < np; k++) vlen[k] = vlen[k - 1] + Vector2.Distance(prof[k - 1].p, prof[k].p);
            for (int f = 0; f < 3; f++)
            {
                int key = layer * 4 + f;
                float uOff = Mathf.Repeat(0.37f + 0.618f * key, 1f), vOff = Mathf.Repeat(0.21f + 0.382f * key, 1f), dir = f == 2 ? -1f : 1f;
                int cols = fb[f] - fa[f] + 1;
                var idx = new int[m, cols];
                for (int i = 0; i < m; i++)
                    for (int k = fa[f]; k <= fb[f]; k++)
                        idx[i, k - fa[f]] = b.Add(P[i, k], N[i, k], new Vector2(dir * ds[i] / 0.5f * sc + uOff, (vlen[k] - vlen[fa[f]]) / vTile * sc + vOff));
                for (int i = 1; i < m; i++)
                    for (int k = 0; k + 1 < cols; k++)
                        b.Quad(idx[i - 1, k], idx[i, k], idx[i, k + 1], idx[i - 1, k + 1], N[i, k + fa[f]] + N[i - 1, k + 1 + fa[f]], sub);
            }
            // 両端の蓋: 外の層（inset 0）の輪郭をこの層の端の位置に置く。凸凹があるので重心からの扇で
            var outer = HedgeProfile(x0, x1, 0f, out _, out _);
            for (int end = 0; end < 2; end++)
            {
                float d = end == 0 ? a : z;
                KaidoMeshBuilder.Interpolate(strip, d, out var pos, out var fwd, out var right, out _);
                Vector3 n = end == 0 ? -fwd : fwd;
                int key = layer * 4 + 3;
                float uOff = Mathf.Repeat(0.37f + 0.618f * key, 1f), vOff = Mathf.Repeat(0.21f + 0.382f * key, 1f);
                Vector3 ctr = Vector3.zero; Vector2 c2 = Vector2.zero;
                var pts = new Vector3[outer.Count];
                for (int k = 0; k < outer.Count; k++) { pts[k] = World(outer, k, pos, right, d, true); ctr += pts[k]; c2 += outer[k].p; }
                ctr /= outer.Count; c2 /= outer.Count;
                int ci = b.Add(ctr, n, new Vector2(c2.x / 0.5f * sc + uOff, c2.y / vTile * sc + vOff)), start = b.v.Count;
                for (int k = 0; k < outer.Count; k++) b.Add(pts[k], n, new Vector2(outer[k].p.x / 0.5f * sc + uOff, outer[k].p.y / vTile * sc + vOff));
                for (int k = 0; k < outer.Count; k++) b.Tri(ci, start + k, start + (k + 1) % outer.Count, n, sub);   // 最後の辺（根元）も閉じる
            }
        }

        const float WoodTile = 0.6f;   // 木目のテクスチャ 1 枚の大きさ (m)

        /// <summary>丸太のレール（8 角形、スムース）を a..c に 1 本。側面は長さ方向の木目（u = 沿った距離 / WoodTile）、両端は切り口（年輪）。</summary>
        static void LogRail(Builder b, List<Sample> strip, float a, float c, float lat, int sgn, float x, float y, float rad, int side, int end)
        {
            if (c - a < 0.05f) return;
            const int N = 8;
            var poly = new Vector2[N];
            for (int k = 0; k < N; k++) { float t = (k + 0.5f) * Mathf.PI * 2f / N; poly[k] = new Vector2(x + Mathf.Cos(t) * rad, y + Mathf.Sin(t) * rad); }
            Extrude(b, strip, a, c, lat, sgn, poly, side, false, true, WoodTile, 360f / N + 10f, planar: false);
            foreach (float d in new[] { a, c })
            {
                KaidoMeshBuilder.Interpolate(strip, d, out var pos, out var fwd, out var right, out _);
                Vector3 n = Vector3.Cross(right, Vector3.up).normalized;
                if (Vector3.Dot(n, fwd) < 0f) n = -n;
                if (d == a) n = -n;
                Disc(b, pos + right * (lat + sgn * x) + Vector3.up * y, n, rad * 0.98f, N, end);
            }
        }

        /// <summary>丸太の柱（8 角形、スムース）。側面の木目は縦（テクスチャの u を高さに）、頭は縁を 1.2cm 面取りした切り口（年輪）。</summary>
        static void LogPost(Builder b, List<Sample> strip, float d, float lat, int sgn, float x, float rad, float y0, float y1, int side, int end)
        {
            KaidoMeshBuilder.Interpolate(strip, d, out var pos, out var fwd, out var right, out _);
            Vector3 f = fwd; f.y = 0f; f.Normalize();
            Vector3 rt = right; rt.y = 0f; rt.Normalize();
            Vector3 c = pos + right * (lat + sgn * x);
            const int N = 8; const float Ch = 0.012f;
            int bot = b.v.Count;
            for (int k = 0; k <= N; k++)
            {
                float a = k * Mathf.PI * 2f / N;
                Vector3 dir = rt * Mathf.Cos(a) + f * Mathf.Sin(a);
                float v = k * rad * Mathf.PI * 2f / N / WoodTile;
                b.Add(c + dir * rad + Vector3.up * y0, dir, new Vector2(y0 / WoodTile, v));
                b.Add(c + dir * rad + Vector3.up * (y1 - Ch), dir, new Vector2((y1 - Ch) / WoodTile, v));
                b.Add(c + dir * rad + Vector3.up * (y1 - Ch), (dir + Vector3.up).normalized, new Vector2((y1 - Ch) / WoodTile, v));
                b.Add(c + dir * (rad - Ch) + Vector3.up * y1, (dir + Vector3.up).normalized, new Vector2(y1 / WoodTile, v));
            }
            for (int k = 0; k < N; k++)
            {
                int i0 = bot + k * 4, i1 = i0 + 4;
                b.Quad(i0, i1, i1 + 1, i0 + 1, (b.n[i0] + b.n[i1]).normalized, side);
                b.Quad(i0 + 2, i1 + 2, i1 + 3, i0 + 3, (b.n[i0 + 2] + b.n[i1 + 2]).normalized, side);
            }
            Disc(b, c + Vector3.up * y1, Vector3.up, rad - Ch, N, end);
        }

        // 縁石: 幅 0.18、高さ 0.15、車道側の天端を 5cm・歩道側を 2cm 面取り（普通縁石）。面取りの前後はスムースシェードで丸く見せる
        static Vector2[] CurbPoly() => new[] { new Vector2(0f, Base), new Vector2(0.18f, Base), new Vector2(0.18f, 0.13f), new Vector2(0.16f, 0.15f), new Vector2(0.05f, 0.15f), new Vector2(0f, 0.10f) };
        const float CurbSmooth = 50f;   // 面取りの前後（45°）はならす。直角の角は立てたまま

        static Vector2[] Rect(float x0, float x1, float y0, float y1) => new[] { new Vector2(x0, y0), new Vector2(x1, y0), new Vector2(x1, y1), new Vector2(x0, y1) };

        // ---- 丸い部材・W 形ビーム ----

        /// <summary>角を半径 rad で丸めた四角（角ごとに 2 分割）。</summary>
        static Vector2[] RoundRect(float x0, float x1, float y0, float y1, float rad)
        {
            var pts = new List<Vector2>();
            var cs = new[] { (new Vector2(x1 - rad, y0 + rad), -90f), (new Vector2(x1 - rad, y1 - rad), 0f), (new Vector2(x0 + rad, y1 - rad), 90f), (new Vector2(x0 + rad, y0 + rad), 180f) };
            foreach (var (c, a0) in cs)
                for (int k = 0; k <= 2; k++) { float a = (a0 + 45f * k) * Mathf.Deg2Rad; pts.Add(c + new Vector2(Mathf.Cos(a), Mathf.Sin(a)) * rad); }
            return pts.ToArray();
        }

        /// <summary>道路に沿った丸い棒（パイプ・ケーブル・丸太）。断面は n 角形で、スムースシェード。</summary>
        static void RoundRail(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, float x, float y, float rad, int n, int sub)
        {
            var poly = new Vector2[n];
            for (int k = 0; k < n; k++) { float a = (k + 0.5f) * Mathf.PI * 2f / n; poly[k] = new Vector2(x + Mathf.Cos(a) * rad, y + Mathf.Sin(a) * rad); }
            Extrude(b, strip, from, to, lat, sgn, poly, sub, true, true, 4f, 360f / n + 10f);
        }

        /// <summary>a から c への丸い管（半径を ra から rc へ細くできる）。n 角形、スムースシェード、蓋なし。</summary>
        static void Tube(Builder b, Vector3 a, Vector3 c, float ra, float rc, int n, int sub)
        {
            Vector3 ax = c - a; float len = ax.magnitude; if (len < 1e-4f) return; ax /= len;
            Vector3 p = Vector3.Cross(ax, Mathf.Abs(ax.y) < 0.9f ? Vector3.up : Vector3.right).normalized, q = Vector3.Cross(ax, p);
            int start = b.v.Count;
            for (int k = 0; k <= n; k++)
            {
                float t = k * Mathf.PI * 2f / n;
                Vector3 d = p * Mathf.Cos(t) + q * Mathf.Sin(t);
                b.Add(a + d * ra, d, new Vector2((float)k / n, 0f));
                b.Add(c + d * rc, d, new Vector2((float)k / n, len / 2f));
            }
            for (int k = 0; k < n; k++)
            {
                int i0 = start + k * 2, i1 = i0 + 2;
                b.Quad(i0, i1, i1 + 1, i0 + 1, (b.n[i0] + b.n[i1]).normalized, sub);
            }
        }

        /// <summary>鉛直の管の上の蓋（低いドーム）。</summary>
        static void CapAt(Builder b, Vector3 c, float r, int n, int sub)
        {
            int ring = b.v.Count;
            for (int k = 0; k < n; k++)
            {
                float t = k * Mathf.PI * 2f / n;
                Vector3 d = new Vector3(Mathf.Cos(t), 0f, Mathf.Sin(t));
                b.Add(c + d * r, (d + Vector3.up).normalized, new Vector2(d.x, d.z) * r);
            }
            int top = b.Add(c + Vector3.up * r * 0.4f, Vector3.up, Vector2.zero);
            for (int k = 0; k < n; k++) b.Tri(ring + k, ring + (k + 1) % n, top, Vector3.up, sub);
        }

        /// <summary>
        /// ガードレールの反射材（variant の 1）。ds は支柱の距離、rear はビームの裏の横位置、face は車道側の向き、top はビームの上端の高さ（路面から）。
        /// 支柱 2 本ごとに、支柱の真上でビームの裏（ブラケットの所）に細い板を留めて上へ伸ばし、ビームの上端の 3.5cm 上に丸い反射板（φ0.1、道路に沿った両向き）。
        /// </summary>
        static void RailExtras(Builder b, List<Sample> strip, List<float> ds, float lat, int sgn, float rear, int face, float top, int sub, List<Material> mats)
        {
            int rsub = mats != null ? SubOf(mats, MaterialFor(new Color(0.96f, 0.96f, 0.94f))) : sub;
            int bsub = mats != null ? SubOf(mats, MaterialFor(new Color(0.35f, 0.35f, 0.36f))) : sub;
            const float Rad = 0.05f, StayLow = 0.53f;   // 反射板の半径、留め板の下端（ブラケットの下端）
            for (int k = 0; k < ds.Count; k += 2)
            {
                float d = ds[k];
                KaidoMeshBuilder.Interpolate(strip, d, out var pos, out var fwd, out var right, out _);
                Vector3 f = fwd; f.y = 0f; f.Normalize();
                Vector3 rt = right; rt.y = 0f; rt.Normalize();
                Vector3 back = pos + right * (lat + sgn * (rear - face * 0.004f));   // ビームの裏に沿わせる（支柱側へ 4mm）
                Vector3 c = back + Vector3.up * (top + 0.035f + Rad);
                float stayTop = top + 0.04f;
                BoxAt(b, back + Vector3.up * ((StayLow + stayTop) * 0.5f), rt, Vector3.up, f, new Vector3(0.003f, (stayTop - StayLow) * 0.5f, 0.02f), sub);   // 留め板
                Tube(b, c - f * 0.01f, c + f * 0.01f, Rad, Rad, 12, bsub);
                Disc(b, c + f * 0.011f, f, Rad - 0.005f, 12, rsub);
                Disc(b, c - f * 0.011f, -f, Rad - 0.005f, 12, rsub);
            }
        }

        /// <summary>
        /// バス停（ブラシの沿道など、区間の歩道を持たない線）: 道に沿った位置は KaidoBusBays.SignAlong、横は線の位置から offset（0 以下なら縁石の 0.18 ＋ 0.45）。
        /// 道路網の線は Build が KaidoBusBays.SignSpot で位置を決めて BusSign を呼ぶ。
        /// </summary>
        static void BusStop(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, KaidoNetwork.SideLine r, int sub, List<Material> mats)
        {
            float x0 = r.offset > 0f ? 0f : 0.18f + 0.45f;
            float d = OffWalk(strip, KaidoBusBays.SignAlong(r, strip, from, to), lat + sgn * x0, from, to);   // 横断歩道の歩く帯の外へ
            if (!float.IsNaN(d)) BusSign(b, strip, d, lat + sgn * x0, r.left ? +1 : -1, sub, mats);
        }

        /// <summary>
        /// バス停の標識（丸い板、中心の高さ 2.15m）を、ストリップ距離 d・横 lat（区間の中心から、符号付き）に立てる。dir はバスの進む向き（距離の増減）。
        /// 待合所のプレハブは KaidoAttachments が標識の後ろに置く。
        /// </summary>
        static void BusSign(Builder b, List<Sample> strip, float dSign, float lat, int dir, int sub, List<Material> mats)
        {
            int Mat(Color c) => mats != null ? SubOf(mats, MaterialFor(c)) : sub;
            int pole = Mat(new Color(0.6f, 0.62f, 0.62f));
            int plate = mats != null ? SubOf(mats, DetailMaterial("BusStopPlate", Color.white, true, BusPlateTexture)) : sub;
            {
                // 柱の頭は板の丸の上端（テクスチャの半径 124/128）より 0.03m 下で止める（板の上に出さない）
                const float PoleR = 0.035f, PlateCenterY = 2.15f, PlateHalf = 0.3f, PlateRound = PlateHalf * 124f / 128f;
                float poleTop = PlateCenterY + PlateRound - 0.03f;
                KaidoMeshBuilder.Interpolate(strip, dSign, out var pos, out var f, out var right, out _);
                f.y = 0f; f.Normalize(); right.y = 0f; right.Normalize();
                Vector3 fw = f * dir;
                Vector3 bottom = pos + right * lat + Vector3.up * Base;
                if (Cover != null && Cover.Buries(bottom)) return;   // 別の道の車道の下に埋まる所には立てない
                Tube(b, bottom, bottom + Vector3.up * poleTop, PoleR, PoleR, 8, pole);
                CapAt(b, bottom + Vector3.up * poleTop, PoleR, 8, pole);
                Vector3 c = bottom + Vector3.up * PlateCenterY, U = Vector3.up * PlateHalf;
                // 板は道路に沿った両向き（来るバスと歩道の両方から読める）。テクスチャの右が見る人の右。板は柱の見る人の側の表面に付ける
                foreach (int s2 in new[] { -1, 1 })
                {
                    Vector3 n = fw * -s2;                          // 見る人へ向く法線
                    Vector3 Rv = Vector3.Cross(Vector3.up, -n).normalized * PlateHalf;
                    Vector3 cc = c + n * PoleR;
                    b.Quad(cc - Rv - U, cc - Rv + U, cc + Rv + U, cc + Rv - U, n, plate);
                }
            }
        }

        // カーブミラー（m）。鏡は φ800（凸面は中心が 4cm ふくらむ）、中心の高さ 2.4m。枠は鏡の縁を囲む幅 4cm・前へ 2cm の丸い縁と、側面 2cm、裏は後ろへ 6cm の浅いドーム。
        // 鏡の裏（ドームの頂）と柱の表面の間 0.12m、腕は 5cm 角。庇は枠の外周の上半分で前へ 12cm。
        const float MirrorGlassR = 0.40f, MirrorBowl = 0.04f, MirrorRimW = 0.04f, MirrorRimOut = 0.02f, MirrorSide = 0.02f, MirrorBack = 0.06f;
        const float MirrorH = 2.4f, MirrorTilt = 5f, MirrorTurn = 35f, MirrorSpread = 0.5f, MirrorGap = 0.12f, MirrorHood = 0.12f, MirrorArmW = 0.05f;

        /// <summary>
        /// カーブミラー: 塗った範囲の真ん中に 1 本。柱（φ76.3、道路の縁から外へ 0.3m、鏡の上端 +0.15m まで、頭は半球）の道路側に鏡を付ける。
        /// 柱から鏡の裏の中心へ角パイプの腕、柱には腕の高さに帯（柱より 1cm 太く高さ 8cm）。鏡の中心の高さ 2.4m、5° 下向き。
        /// 1 面は道路の中心へ向く（道路に直角）。2 面は前後 ±0.5m に並べ、道路に直角から左右 ±35° 振る（腕はそれぞれ柱から）。
        /// 鏡の面（凸面・近くだけ VRChat の鏡）は PlaceMirrors が別の GameObject にする。ここでは位置と向きを覚えるだけ。
        /// </summary>
        static void CurveMirrors(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, KaidoNetwork.SideLine r, int sub, List<Material> mats)
        {
            const float PoleX = 0.3f, PoleR = 0.0763f * 0.5f;
            int orange = mats != null ? SubOf(mats, MaterialFor(r.color)) : sub;
            bool two = r.variant == 1;
            float m = MirrorD(strip, from, to, lat, sgn);
            if (float.IsNaN(m)) return;
            float size = r.size > 0f ? r.size : 15f;
            KaidoMeshBuilder.Interpolate(strip, m, out _, out var fwd, out var right, out _);
            Vector3 f = fwd; f.y = 0f; f.Normalize();
            Vector3 rt = right; rt.y = 0f; rt.Normalize();
            Vector3 toRoad = -rt * sgn;                       // 道路の中心へ向く（道路に直角）
            // 道路の縁から外へ x、高さ y の点
            Vector3 At(float d, float x, float y)
            {
                KaidoMeshBuilder.Interpolate(strip, d, out var p, out _, out var rr, out _);
                rr.y = 0f; rr.Normalize();
                return p + rr * (lat + sgn * x) + Vector3.up * y;
            }
            Vector3 axis = At(m, PoleX, 0f);                  // 柱の中心（路面の高さ）
            float rimR = MirrorGlassR + MirrorRimW;           // 枠の外周の半径
            float back = MirrorSide + MirrorBack;             // 鏡の縁の面から裏の頂まで
            // 柱: 地面から鏡の上端 +0.15m、頭は同じ径の半球
            float poleTop = MirrorH + MirrorGlassR + 0.15f;
            var pole = new List<Vector2>();
            for (int j = 0; j <= 4; j++) { float t = j * Mathf.PI * 0.125f; pole.Add(new Vector2(PoleR * Mathf.Sin(t), poleTop + PoleR * Mathf.Cos(t))); }
            pole.Add(new Vector2(PoleR, Base));
            Revolve(b, axis, Vector3.up, rt, f, pole, null, 16, orange);
            // 枠（丸い縁と側面）と裏のドーム。側面とドームの境だけ角
            var shell = new List<Vector2> { new Vector2(MirrorGlassR, -0.01f) };
            for (int j = 0; j <= 6; j++) { float t = Mathf.PI * (1f - j / 6f); shell.Add(new Vector2(MirrorGlassR + MirrorRimW * 0.5f * (1f + Mathf.Cos(t)), MirrorRimOut * Mathf.Sin(t))); }
            shell.Add(new Vector2(rimR, -MirrorSide));
            float rs = (rimR * rimR + MirrorBack * MirrorBack) / (2f * MirrorBack);
            for (int j = 0; j <= 4; j++) { float rho = rimR * (4 - j) / 4f; shell.Add(new Vector2(rho, -back + rs - Mathf.Sqrt(rs * rs - rho * rho))); }
            float turn = MirrorTurn * Mathf.Deg2Rad, tilt = MirrorTilt * Mathf.Deg2Rad;
            for (int i = 0; i < (two ? 2 : 1); i++)
            {
                float s = two ? (i == 0 ? -1f : 1f) : 0f;
                Vector3 nh = two ? (toRoad * Mathf.Cos(turn) + f * (s * Mathf.Sin(turn))).normalized : toRoad;
                Vector3 n = (nh * Mathf.Cos(tilt) - Vector3.up * Mathf.Sin(tilt)).normalized;   // 鏡の面の向き（道路の側、5° 下向き）
                Vector3 a = Vector3.Cross(Vector3.up, n).normalized, u = Vector3.Cross(n, a).normalized;
                Vector3 c = axis + Vector3.up * MirrorH + f * (s * MirrorSpread) + nh * (PoleR + MirrorGap + back);   // 鏡の縁の面の中心
                Revolve(b, c, n, a, u, shell, null, 24, orange);
                MirrorHoodArc(b, c, n, a, u, rimR, orange);
                // 腕: 柱の中心から鏡の裏の中心へ（先はドームの中に隠す）。柱を抱く帯は腕の高さ
                Vector3 tip = c - n * (back - 0.02f);
                Vector3 root = new Vector3(axis.x, tip.y, axis.z);
                SquareBar(b, root, tip, MirrorArmW * 0.5f, orange);
                if (i == 0)
                {
                    float rb = PoleR + 0.01f;
                    var band = new List<Vector2> { new Vector2(PoleR, 0.04f), new Vector2(rb, 0.04f), new Vector2(rb, 0.04f), new Vector2(rb, -0.04f), new Vector2(rb, -0.04f), new Vector2(PoleR, -0.04f) };
                    Revolve(b, root, Vector3.up, rt, f, band, null, 16, orange);
                }
                LampsOf(b).mirrors.Add((c, n, a, u, size));
            }
        }

        /// <summary>
        /// 回転体: 断面（x = 軸からの距離、y = 軸 w に沿った位置）を軸のまわりに count 分割で回す。頂点を共有してなめらか、同じ点を 2 つ続けるとそこで角になる。
        /// 断面は法線 (-dy, dx) が外を向く順に並べる。nrm を渡せば断面の各点の法線（x = 外向き、y = w 向き）をそれにする。
        /// </summary>
        static void Revolve(Builder b, Vector3 c, Vector3 w, Vector3 a, Vector3 u, List<Vector2> prof, List<Vector2> nrm, int count, int sub)
        {
            int rows = prof.Count, start = b.v.Count;
            for (int i = 0; i < rows; i++)
            {
                Vector2 nr;
                if (nrm != null) nr = nrm[i];
                else
                {
                    Vector2 tg = Vector2.zero;
                    if (i > 0 && (prof[i] - prof[i - 1]).sqrMagnitude > 1e-10f) tg += (prof[i] - prof[i - 1]).normalized;
                    if (i < rows - 1 && (prof[i + 1] - prof[i]).sqrMagnitude > 1e-10f) tg += (prof[i + 1] - prof[i]).normalized;
                    nr = new Vector2(-tg.y, tg.x).normalized;
                }
                for (int k = 0; k <= count; k++)
                {
                    float t = k * Mathf.PI * 2f / count;
                    Vector3 d = a * Mathf.Cos(t) + u * Mathf.Sin(t);
                    b.Add(c + d * prof[i].x + w * prof[i].y, (d * nr.x + w * nr.y).normalized, new Vector2((float)k / count, i / (float)(rows - 1)));
                }
            }
            for (int i = 0; i < rows - 1; i++)
            {
                if ((prof[i + 1] - prof[i]).sqrMagnitude <= 1e-10f) continue;
                for (int k = 0; k < count; k++)
                {
                    int i0 = start + i * (count + 1) + k, i1 = i0 + 1, j0 = i0 + count + 1, j1 = j0 + 1;
                    Vector3 hint = (b.n[i0] + b.n[i1] + b.n[j0] + b.n[j1]).normalized;
                    if (prof[i].x < 1e-6f) b.Tri(i0, j0, j1, hint, sub);
                    else if (prof[i + 1].x < 1e-6f) b.Tri(i0, i1, j0, hint, sub);
                    else b.Quad(i0, i1, j1, j0, hint, sub);
                }
            }
        }

        /// <summary>カーブミラーの庇: 枠の外周（半径 r）の上半分に沿う円弧の板（厚み 5mm）。枠の側面の後ろの端から前へ MirrorHood。面ごとに頂点を分けて角を立てる。</summary>
        static void MirrorHoodArc(Builder b, Vector3 c, Vector3 n, Vector3 a, Vector3 u, float r, int sub)
        {
            const int N = 12;
            float z0 = -MirrorSide, z1 = MirrorHood, ri = r + 0.001f, ro = ri + 0.005f;
            Vector3 D(int k) { float t = Mathf.PI * k / N; return a * Mathf.Cos(t) + u * Mathf.Sin(t); }
            for (int side = 0; side < 3; side++)   // 外側・内側・前の縁
            {
                int s0 = b.v.Count;
                for (int k = 0; k <= N; k++)
                {
                    Vector3 d = D(k);
                    float v = (float)k / N;
                    if (side == 0) { b.Add(c + d * ro + n * z0, d, new Vector2(v, 0f)); b.Add(c + d * ro + n * z1, d, new Vector2(v, 1f)); }
                    else if (side == 1) { b.Add(c + d * ri + n * z0, -d, new Vector2(v, 0f)); b.Add(c + d * ri + n * z1, -d, new Vector2(v, 1f)); }
                    else { b.Add(c + d * ri + n * z1, n, new Vector2(v, 0f)); b.Add(c + d * ro + n * z1, n, new Vector2(v, 1f)); }
                }
                for (int k = 0; k < N; k++) { int i0 = s0 + k * 2; b.Quad(i0, i0 + 2, i0 + 3, i0 + 1, (b.n[i0] + b.n[i0 + 2]).normalized, sub); }
            }
            foreach (int k in new[] { 0, N })   // 両端の切り口（下向き）
            {
                Vector3 d = D(k);
                b.Quad(c + d * ri + n * z0, c + d * ri + n * z1, c + d * ro + n * z1, c + d * ro + n * z0, -u, sub);
            }
        }

        /// <summary>角パイプ（半幅 h）を p0 から p1 へ。側面 4 枚だけ（両端は柱とドームの中に隠れる）。面ごとに頂点を分けて角を立てる。</summary>
        static void SquareBar(Builder b, Vector3 p0, Vector3 p1, float h, int sub)
        {
            Vector3 ax = p1 - p0; if (ax.sqrMagnitude < 1e-8f) return; ax.Normalize();
            Vector3 p = Vector3.Cross(Mathf.Abs(ax.y) < 0.9f ? Vector3.up : Vector3.right, ax).normalized, q = Vector3.Cross(ax, p);
            foreach (var nn in new[] { p, q, -p, -q })
            {
                Vector3 e = Vector3.Cross(ax, nn) * h, o = nn * h;
                b.Quad(p0 + o - e, p0 + o + e, p1 + o + e, p1 + o - e, nn, sub);
            }
        }

        /// <summary>カーブミラーの柱の距離: 塗った範囲の真ん中を、横断歩道の歩く帯の外へ（柱は縁から 0.3m 外）。置けなければ NaN。</summary>
        static float MirrorD(List<Sample> strip, float from, float to, float lat, int sgn) => OffWalk(strip, (from + to) * 0.5f, lat + sgn * 0.3f, from, to);

        /// <summary>平たいリング（内径 r0 から外径 r1）。法線 n 側を向く。</summary>
        static void Ring(Builder b, Vector3 c, Vector3 n, Vector3 a, Vector3 u, float r0, float r1, int count, int sub)
        {
            int s = b.v.Count;
            for (int k = 0; k <= count; k++)
            {
                float t = k * Mathf.PI * 2f / count;
                Vector3 d = a * Mathf.Cos(t) + u * Mathf.Sin(t);
                b.Add(c + d * r0, n, new Vector2(0f, k / (float)count));
                b.Add(c + d * r1, n, new Vector2(1f, k / (float)count));
            }
            for (int k = 0; k < count; k++)
            {
                int i0 = s + k * 2;
                b.Quad(i0, i0 + 2, i0 + 3, i0 + 1, n, sub);
            }
        }

        /// <summary>
        /// 中央線のポール（ラバーポール）: 中央線の上（offset で左右にずらせる）に、高さ 0.8m・φ80 の橙のポールを間隔（size、0 で 3m）で。
        /// 上の方に白い反射帯 2 本、足元に台座。当たり判定は作らない（車が当たると倒れるもの）
        /// </summary>
        static void CenterPoles(Builder b, KaidoNetwork net, List<Sample> strip, KaidoNetwork.SideLine r, float from, float to, int sub, List<Material> mats)
            => PaintPoles(b, net, strip, r.spline, from, to, r.size > 0.5f ? r.size : 3f, sub, mats);

        /// <summary>
        /// 路面の塗りの中央線のポール（区間 spline の [from, to] に間隔 spacing）。横位置は中央線と同じ写し方（KaidoMarkings.CenterLat）。
        /// 中央線の無い所（一方通行・1 車線の狭い道）には置かない。CenterPoles（沿道の旧データ）と共有する。
        /// </summary>
        static void PaintPoles(Builder b, KaidoNetwork net, List<Sample> strip, int spline, float from, float to, float spacing, int sub, List<Material> mats)
        {
            int white = mats != null ? SubOf(mats, MaterialFor(new Color(0.95f, 0.95f, 0.95f))) : sub;
            int dark = mats != null ? SubOf(mats, MaterialFor(new Color(0.15f, 0.15f, 0.15f))) : sub;
            foreach (float d in MidDs(from, to, spacing))
            {
                float lat = KaidoMarkings.CenterLat(net, spline, strip, d);
                if (float.IsNaN(lat)) continue;
                if (!KaidoWalkBands.Free(net, KaidoWalkBands.OnStrip(strip, lat)(d), 0.13f)) continue;   // 横断歩道の歩く帯の中には立てない（並びの柵と同じく切る。台座の半径まで）
                Pole(b, strip, d, lat, 1, 0f, 0.13f, -0.01f, 0.04f, 10, dark, false);   // 台座
                if (ColliderOut != null) Pole(ColliderOut, strip, d, lat, 1, 0f, 0.13f, -0.01f, 0.04f, 10, 0, false);   // 台座は踏める（当たり判定も見た目と同じ形）。ポールは倒れる物なので無し
                Pole(b, strip, d, lat, 1, 0f, 0.04f, 0.04f, 0.8f, 8, sub, true);
                Pole(b, strip, d, lat, 1, 0f, 0.042f, 0.6f, 0.66f, 8, white, false);
                Pole(b, strip, d, lat, 1, 0f, 0.042f, 0.7f, 0.76f, 8, white, false);
            }
        }

        /// <summary>
        /// 金網のテクスチャ（512px 四方に 8×8 目、1 目 64px = 網目 50mm、線径 4mm ≈ 5px、縁は 1px でなめらかに、線の中ほど明るく丸く）。
        /// 斜めの線を画素に描くと波打つので、縦横だけを描いて UV を 45° 回して貼る（DiagPanel）。交点は下をくぐる線を暗くして編み目に見せる。
        /// 網の外は透明。抜き（アルファテスト）だと遠くのミップマップで線が消えるか塗りつぶしになるので、半透明で描く（遠くは網の透け具合 約 15% の薄い膜になる）。
        /// </summary>
        static Texture2D MeshFenceTexture()
        {
            const int N = 512; const float Cell = 64f, Half = 2.6f;
            var t = new Texture2D(N, N, TextureFormat.RGBA32, true);
            for (int y = 0; y < N; y++)
                for (int x = 0; x < N; x++)
                {
                    float fx = Mathf.Repeat(x + 0.5f, Cell), fy = Mathf.Repeat(y + 0.5f, Cell);
                    float dx = Mathf.Min(fx, Cell - fx), dy = Mathf.Min(fy, Cell - fy);   // 目の縁の線からの距離
                    float ax = Mathf.Clamp01(Half + 0.5f - dx), ay = Mathf.Clamp01(Half + 0.5f - dy);
                    float sx = Mathf.Sqrt(Mathf.Clamp01(1f - (dx / Half) * (dx / Half))), sy = Mathf.Sqrt(Mathf.Clamp01(1f - (dy / Half) * (dy / Half)));
                    bool onX = ax >= ay;
                    float lum = 0.45f + 0.55f * (onX ? sx : sy);
                    if (ax > 0f && ay > 0f && !onX) lum *= 0.7f;   // 交点: 下をくぐる線は暗く
                    t.SetPixel(x, y, new Color(lum, lum, lum, Mathf.Max(ax, ay)));
                }
            t.Apply(true);
            return t;
        }

        /// <summary>金網のマテリアル（Standard の半透明、Decals/MeshFenceGrid_RRGGBB.mat、テクスチャは Decals/MeshFenceGrid.asset）。</summary>
        static Material MeshFenceMaterial(Color color)
        {
            string texPath = KaidoDecals.DecalFolder + "/MeshFenceGrid.asset";
            string matPath = KaidoDecals.DecalFolder + "/MeshFenceGrid_" + ColorUtility.ToHtmlStringRGB(color) + ".mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(matPath);
            if (mat != null && mat.mainTexture != null) return mat;
            var tex = AssetDatabase.LoadAssetAtPath<Texture2D>(texPath);
            if (tex == null)
            {
                Directory.CreateDirectory(KaidoDecals.DecalFolder);
                tex = MeshFenceTexture();
                tex.wrapMode = TextureWrapMode.Repeat; tex.filterMode = FilterMode.Trilinear; tex.anisoLevel = 8;
                EditorUtility.CompressTexture(tex, TextureFormat.DXT5, TextureCompressionQuality.Normal);
                AssetDatabase.CreateAsset(tex, texPath);
            }
            if (mat == null) { mat = new Material(Shader.Find("Standard")); AssetDatabase.CreateAsset(mat, matPath); }
            mat.mainTexture = tex;
            mat.color = color;
            mat.SetFloat("_Glossiness", 0.3f);
            mat.SetFloat("_Mode", 2f);   // Fade
            mat.SetOverrideTag("RenderType", "Transparent");
            mat.SetInt("_SrcBlend", (int)UnityEngine.Rendering.BlendMode.SrcAlpha);
            mat.SetInt("_DstBlend", (int)UnityEngine.Rendering.BlendMode.OneMinusSrcAlpha);
            mat.SetInt("_ZWrite", 0);
            mat.EnableKeyword("_ALPHABLEND_ON");
            mat.renderQueue = 3000;
            EditorUtility.SetDirty(mat);
            return mat;
        }

        /// <summary>丸太の切り口（円が 256px いっぱい）: 揺らいだ年輪約 14 本、暗い髄、放射状の干割れ 3 本、外周の暗い縁。日に焼けた灰色寄りの木。</summary>
        static Texture2D WoodEndTexture()
        {
            const int N = 256;
            var t = new Texture2D(N, N, TextureFormat.RGBA32, true);
            float c = (N - 1) * 0.5f;
            var cracks = new[] { (0.4f, 0.75f), (2.5f, 0.55f), (4.4f, 0.9f) };   // （角度、長さ）
            for (int y = 0; y < N; y++)
                for (int x = 0; x < N; x++)
                {
                    float dx = (x - c) / c, dy = (y - c) / c, r = Mathf.Sqrt(dx * dx + dy * dy), ang = Mathf.Atan2(dy, dx);
                    float rr = r * (1f + 0.04f * Mathf.Sin(ang * 3f + 1.3f) + 0.025f * Mathf.Sin(ang * 7f + 0.4f)) + 0.012f * (Noise(x / 6, y / 6) - 0.5f);
                    float ring = Mathf.Sin(rr * Mathf.PI * 2f * 14f) * 0.5f + 0.5f;
                    float late = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(0.55f, 1f, ring));   // 暗い晩材の線
                    float g = 0.58f - 0.2f * late + 0.06f * (Noise(x, y) - 0.5f);
                    g -= 0.18f * Mathf.Clamp01(1f - r / 0.07f);                                  // 髄
                    foreach (var (ca, cl) in cracks)
                    {
                        float da = Mathf.Abs(Mathf.DeltaAngle(ang * Mathf.Rad2Deg, ca * Mathf.Rad2Deg)) * Mathf.Deg2Rad * r;
                        if (r > 0.05f && r < cl && da < 0.012f * (1f - r / cl) + 0.003f) g *= 0.35f;
                    }
                    if (r > 0.9f) g *= Mathf.Lerp(1f, 0.55f, Mathf.InverseLerp(0.9f, 1f, r));     // 外周（樹皮側）
                    t.SetPixel(x, y, new Color(g * 1.02f, g * 0.96f, g * 0.87f, 1f));
                }
            t.Apply();
            return t;
        }

        /// <summary>バス停の標識の板（丸、外は抜き）: 白地に赤い縁と、黒の「バス」。</summary>
        static Texture2D BusPlateTexture()
        {
            const int N = 256;
            var t = new Texture2D(N, N, TextureFormat.RGBA32, true);
            var text = KaidoDecals.RenderText("バス", 200, 120, 1f, true, Color.white);
            float c = (N - 1) * 0.5f;
            for (int y = 0; y < N; y++)
                for (int x = 0; x < N; x++)
                {
                    float r = Mathf.Sqrt((x - c) * (x - c) + (y - c) * (y - c));
                    Color col;
                    if (r > 124f) col = new Color(0, 0, 0, 0);
                    else if (r > 106f) col = new Color(0.82f, 0.1f, 0.1f, 1f);
                    else
                    {
                        col = Color.white;
                        int tx = x - 28, ty = y - 68;
                        if (tx >= 0 && tx < 200 && ty >= 0 && ty < 120 && text.GetPixel(tx, ty).a > 0.5f) col = new Color(0.08f, 0.08f, 0.08f, 1f);
                    }
                    t.SetPixel(x, y, col);
                }
            t.Apply();
            Object.DestroyImmediate(text);
            return t;
        }

        /// <summary>軸 n を向いた円板（片面）。</summary>
        static void Disc(Builder b, Vector3 c, Vector3 n, float r, int count, int sub)
        {
            Vector3 p = Vector3.Cross(n, Mathf.Abs(n.y) < 0.9f ? Vector3.up : Vector3.right).normalized, q = Vector3.Cross(n, p);
            int ctr = b.Add(c, n, new Vector2(0.5f, 0.5f));
            int ring = b.v.Count;
            for (int k = 0; k < count; k++)
            {
                float t = k * Mathf.PI * 2f / count;
                b.Add(c + (p * Mathf.Cos(t) + q * Mathf.Sin(t)) * r, n, new Vector2(0.5f + 0.5f * Mathf.Cos(t), 0.5f + 0.5f * Mathf.Sin(t)));
            }
            for (int k = 0; k < count; k++) b.Tri(ctr, ring + k, ring + (k + 1) % count, n, sub);
        }

        /// <summary>
        /// 線形誘導標の板（2:3）: 地の色に「>」を 1 つ（右向き = u の正）。kind: 0 = 黒地に黄緑、1 = 黄緑地に赤、2 = 黄色地に黒。
        /// </summary>
        static Texture2D ChevronTexture(int kind)
        {
            const int W = 128, H = 192;
            var t = new Texture2D(W, H, TextureFormat.RGBA32, true);
            var black = new Color(0.05f, 0.05f, 0.05f); var green = new Color(0.72f, 0.92f, 0.1f);
            var red = new Color(0.82f, 0.08f, 0.06f); var yellow = new Color(1f, 0.8f, 0.05f);
            Color bg = kind == 1 ? green : kind == 2 ? yellow : black, fg = kind == 1 ? red : kind == 2 ? black : green;
            // 「>」: 先 (0.78W, H/2) から上下の端 (0.24W, H/2 ± 0.36H) へ、横の太さ 0.3W
            float tip = W * 0.78f, slope = (W * 0.54f) / (H * 0.36f), thick = W * 0.3f;
            for (int y = 0; y < H; y++)
                for (int x = 0; x < W; x++)
                {
                    float cy = Mathf.Abs(y + 0.5f - H * 0.5f);
                    float edge = tip - slope * cy;   // 「>」の外側の線
                    bool on = cy <= H * 0.36f && x + 0.5f <= edge && x + 0.5f >= edge - thick;
                    t.SetPixel(x, y, on ? fg : bg);
                }
            t.Apply();
            return t;
        }

        /// <summary>中心 c、軸 r/u/f、半分の大きさ h の箱。</summary>
        static void BoxAt(Builder b, Vector3 c, Vector3 r, Vector3 u, Vector3 f, Vector3 h, int sub)
        {
            Vector3 X = r * h.x, Y = u * h.y, Z = f * h.z;
            void Face(Vector3 nn, Vector3 a, Vector3 bb) { Vector3 o = c + nn; b.Quad(o - a - bb, o - a + bb, o + a + bb, o + a - bb, nn.normalized, sub); }
            Face(Z, X, Y); Face(-Z, X, Y); Face(X, Z, Y); Face(-X, Z, Y); Face(Y, X, Z); Face(-Y, X, Z);
        }

        /// <summary>柱から柱へたるませて張る電線（放物線 8 分割、4 角形の細い管）。</summary>
        static void Wire(Builder b, Vector3 a, Vector3 c, float sag, float r, int sub)
        {
            const int Seg = 8;
            Vector3 prev = a;
            for (int k = 1; k <= Seg; k++)
            {
                float t = (float)k / Seg;
                Vector3 p = Vector3.Lerp(a, c, t) + Vector3.down * (sag * 4f * t * (1f - t));
                Tube(b, prev, p, r, r, 4, sub);
                prev = p;
            }
        }

        /// <summary>柱を立てる距離（両端に立てず、spacing 以下の等間隔の区切りの真ん中）。照明・電柱が交差点の角に集まらないように。</summary>
        const float PoleEnd = 10f;   // 電柱の線の端から端の柱までの距離 (m)。交差点をはさむ柱どうしが 1 径間（MaxSpan）で届き、端の支線の根元（StayRun 先）も横断歩道の帯（端から 1〜5m）にかからないように

        /// <summary>
        /// 電柱を立てる距離: 線の両端から PoleEnd（間隔の半分より短ければそれ）の所に柱を立て、その間を spacing 以下の等間隔に。
        /// 真ん中に並べる（MidDs）と端の柱が間隔の半分（35m なら 17.5m）奥に入り、交差点をはさむ線どうしの柱が MaxSpan を超えて電線が切れる。
        /// </summary>
        static List<float> PoleDs(float from, float to, float spacing)
        {
            spacing = Mathf.Max(1f, spacing);
            float L = to - from, e = Mathf.Min(spacing * 0.5f, PoleEnd);
            if (L <= 2f * e) return new List<float> { (from + to) * 0.5f };
            int n = Mathf.Max(1, Mathf.CeilToInt((L - 2f * e) / spacing));
            var res = new List<float>(n + 1);
            for (int k = 0; k <= n; k++) res.Add(from + e + (L - 2f * e) * k / n);
            return res;
        }

        static List<float> MidDs(float from, float to, float spacing)
        {
            spacing = Mathf.Max(1f, spacing);
            int n = Mathf.Max(1, Mathf.RoundToInt((to - from) / spacing));
            var res = new List<float>(n);
            for (int k = 0; k < n; k++) res.Add(from + (to - from) * (k + 0.5f) / n);
            return res;
        }

        /// <summary>支柱を立てる距離（両端を含めて spacing 以下の等間隔）。</summary>
        /// <summary>柵の支柱の間隔。大きさ（size）が入っていればその値、0 なら種類の既定。</summary>
        static float PostSpacing(KaidoNetwork.SideLine r, float def) => r.size > 0.3f ? r.size : def;

        /// <summary>ガードケーブルのケーブルの本数（変種 0 / 1 / 2 = 3 / 4 / 5 本）と、上のケーブルの高さ。</summary>
        static int CableCount(KaidoNetwork.SideLine r) => 3 + Mathf.Clamp(r.variant, 0, 2);
        static float CableTop(int nc) => 0.57f + (nc - 1) * 0.06f;

        /// <summary>柵の支柱の距離（from..to を spacing 以下に等分）。根元が横断歩道の歩く帯に入る柱は帯の外へずらし、出せなければ抜く（OffWalk。標識・信号・沿道の柱と同じ確かめ）。
        /// 柵の線は帯で切ってあるが、線の外の柱の根元（柱の太さ・柵からの張り出し）が帯の縁に掛かる所がある</summary>
        static List<float> PostDs(List<Sample> strip, float lat, float from, float to, float spacing)
        {
            spacing = Mathf.Max(0.5f, spacing);
            int n = Mathf.Max(1, Mathf.FloorToInt((to - from) / spacing));
            var res = new List<float>(n + 1);
            for (int k = 0; k <= n; k++) res.Add(from + (to - from) * k / n);
            // ずらした柱が隣の柱（帯の同じ縁へずらした柱）と柱の間の半分より近くなったら 1 本にする
            var off = OffWalk(strip, res, lat, from, to);
            off.Sort();
            float step = (to - from) / n;
            for (int k = off.Count - 1; k > 0; k--) if (off[k] - off[k - 1] < step * 0.5f) off.RemoveAt(k);
            return off;
        }

        /// <summary>鉛直の丸い支柱（n 角形、スムースシェード）。cap なら頭を低いドームで閉じる（鋼管のキャップ）、そうでなければ平らに閉じる。</summary>
        static void Pole(Builder b, List<Sample> strip, float d, float lat, int sgn, float x, float rad, float y0, float y1, int n, int sub, bool cap)
        {
            KaidoMeshBuilder.Interpolate(strip, d, out var pos, out var fwd, out var right, out _);
            Vector3 f = fwd; f.y = 0f; f.Normalize();
            Vector3 rt = right; rt.y = 0f; rt.Normalize();
            Vector3 c = pos + right * (lat + sgn * x);
            int bot = b.v.Count;
            for (int k = 0; k <= n; k++)
            {
                float a = k * Mathf.PI * 2f / n;
                Vector3 dir = rt * Mathf.Cos(a) + f * Mathf.Sin(a);
                float u = (float)k / n * rad * Mathf.PI * 2f / 0.25f;
                b.Add(c + dir * rad + Vector3.up * y0, dir, new Vector2(u, y0 / 0.25f));
                b.Add(c + dir * rad + Vector3.up * y1, dir, new Vector2(u, y1 / 0.25f));
            }
            for (int k = 0; k < n; k++)
            {
                int i0 = bot + k * 2, i1 = i0 + 2;
                Vector3 dir = (b.n[i0] + b.n[i1]).normalized;
                b.Quad(i0, i1, i1 + 1, i0 + 1, dir, sub);
            }
            // 頭: ドームなら縁を少し下げた輪から頂点へ、平らなら同じ高さの扇
            int ring = b.v.Count;
            for (int k = 0; k < n; k++)
            {
                float a = k * Mathf.PI * 2f / n;
                Vector3 dir = rt * Mathf.Cos(a) + f * Mathf.Sin(a);
                b.Add(c + dir * rad + Vector3.up * y1, cap ? (dir + Vector3.up).normalized : Vector3.up, new Vector2(dir.x, dir.z) * rad);
            }
            int top = b.Add(c + Vector3.up * (y1 + (cap ? rad * 0.5f : 0f)), Vector3.up, Vector2.zero);
            for (int k = 0; k < n; k++) b.Tri(ring + k, ring + (k + 1) % n, top, Vector3.up, sub);
        }

        /// <summary>支柱の頭の丸い反射体（車道へ向けた円盤、n=8）。</summary>
        static void Reflector(Builder b, List<Sample> strip, float d, float lat, int sgn, float x, float y, float rad, int face, int sub)
        {
            KaidoMeshBuilder.Interpolate(strip, d, out var pos, out var fwd, out var right, out _);
            Vector3 f = fwd; f.y = 0f; f.Normalize();
            Vector3 rt = right; rt.y = 0f; rt.Normalize();
            Vector3 nrm = rt * (sgn * face);   // 車道側
            Vector3 c = pos + right * (lat + sgn * x) + Vector3.up * y;
            foreach (int side in new[] { 1, -1 })   // 表と裏（裏は支柱側、薄い板）
            {
                Vector3 nn = nrm * side;
                Vector3 cc = c + nrm * (side > 0 ? 0.006f : 0f);
                int ci = b.Add(cc, nn, new Vector2(0.5f, 0.5f));
                int first = b.v.Count;
                for (int k = 0; k < 8; k++)
                {
                    float a = k * Mathf.PI * 2f / 8f;
                    Vector3 p = cc + f * (Mathf.Cos(a) * rad) + Vector3.up * (Mathf.Sin(a) * rad);
                    b.Add(p, nn, new Vector2(0.5f + Mathf.Cos(a) * 0.5f, 0.5f + Mathf.Sin(a) * 0.5f));
                }
                for (int k = 0; k < 8; k++) b.Tri(ci, first + k, first + (k + 1) % 8, nn, sub);
            }
        }

        /// <summary>
        /// W 形ビーム（ガードレールの波板）。裏の面 x = rear から face 側へ、高さ y0〜y0+h、深さ depth の 2 山。
        /// 板厚 4mm の表裏 2 枚と上下の縁と両端の切り口。両端は袖ビーム: 最後の支柱から SodeOver 先で道路に沿う部分を終え、
        /// 車道から離れる側（柵の裏）へ半径 SodeR（板の中心）で 180° 巻き込み、柵と平行に逆向きへ SodeBack 伸ばして終わる。断面は巻き込みの間も保つ。
        /// </summary>
        const float SodeOver = 0.3f, SodeR = 0.15f, SodeBack = 0.1f;
        const float WBeamFlare = SodeOver + SodeR;   // 端の支柱から先の長さ (m)。袖ビームはこの中で巻く

        static void WBeam(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, float rear, int face, float y0, float h, float depth, int sub)
        {
            if (to - from < 0.05f) return;
            // 断面は 2 山を 9 点（山・谷・その中間）だけ。丸みは頂点の法線（波の式の微分）で出す（点を増やすより軽い）
            const int N = 9;
            const float Thick = 0.004f;
            var prof = new Vector2[N];   // (x の face 方向への出, y)
            var pn = new Vector2[N];     // 断面の法線（2D、face 方向が正）
            for (int j = 0; j < N; j++)
            {
                float t = (float)j / (N - 1), w = 4f * Mathf.PI * t;
                prof[j] = new Vector2(depth * (0.5f - 0.5f * Mathf.Cos(w)), y0 + h * t);
                pn[j] = new Vector2(h, -2f * Mathf.PI * depth * Mathf.Sin(w)).normalized;
            }
            float yc = y0 + h * 0.5f;
            float len = to - from, fl = Mathf.Min(WBeamFlare, len * 0.3f), ks = fl / WBeamFlare;   // 短い柵は袖を縮める
            float sr = SodeR * ks, sb = SodeBack * ks, hc = depth * 0.5f;   // hc: 裏の線から板の中心まで
            float a0 = from + sr, a1 = to - sr;   // 道路に沿う部分（端の支柱から SodeOver 先まで）
            // 断面を置く枠: Q = ビームの裏の線（高さ 0）、L = 断面の x が増える向き（長さは道路の right と同じ）、
            // LH = その水平の単位、U = UV の距離、S = 先の丸め（1 = そのまま、0 = 1 点）、T = 先の向き（丸めた所の法線に混ぜる）
            var Q = new List<Vector3>(); var Lx = new List<Vector3>(); var LH = new List<Vector3>(); var U = new List<float>(); var S = new List<float>(); var T = new List<Vector3>();
            void Frame(Vector3 q, Vector3 l, Vector3 lh, float u, float s, Vector3 tip) { Q.Add(q); Lx.Add(l); LH.Add(lh); U.Add(u); S.Add(s); T.Add(tip); }
            // 袖: 道路に沿う部分の端 d から dir（-1 = 始点側、+1 = 終点側）へ。順に並べた枠を返す（道路に沿う部分の端の枠は含まない）
            List<int> Sode(float d, int dir)
            {
                int first = Q.Count;
                KaidoMeshBuilder.Interpolate(strip, d, out var pos, out var fwd, out var right, out _);
                Vector3 q0 = pos + right * (lat + sgn * rear);
                Vector3 lh = right * sgn; lh.y = 0f; lh.Normalize();
                Vector3 t = fwd * dir; t.y = 0f; t.Normalize();
                Vector3 o = lh * -face;   // 車道から離れる向き（柵の裏）
                // 巻き込みの中心: 板の中心から裏へ sr。radial = 中心から板への向き（断面の face 側 = 外）
                Vector3 c = q0 + lh * (face * hc) + o * sr;
                const int Arc = 12, Tail = 2;
                float u = d;
                for (int k = 1; k <= Arc; k++)
                {
                    float th = k * Mathf.PI / Arc;
                    Vector3 radial = -o * Mathf.Cos(th) + t * Mathf.Sin(th), l = radial * face;
                    u += dir * sr * Mathf.PI / Arc;
                    Frame(c + radial * (sr - hc), l, l, u, 1f, Vector3.zero);
                }
                for (int k = 1; k <= Tail; k++)   // 巻いた後は柵と平行に逆向き
                {
                    u += dir * sb / Tail;
                    Frame(c + o * (sr - hc) - t * (sb * k / Tail), o * face, o * face, u, 1f, Vector3.zero);
                }
                var idx = new List<int>();
                for (int i = first; i < Q.Count; i++) idx.Add(i);
                return idx;
            }
            void Straight(float d)
            {
                KaidoMeshBuilder.Interpolate(strip, d, out var pos, out _, out var right, out _);
                Vector3 lh = right * sgn; lh.y = 0f; lh.Normalize();
                Frame(pos + right * (lat + sgn * rear), right * sgn, lh, d, 1f, Vector3.zero);
            }
            // 枠の並び: 始点側の袖（先から）→ 道路に沿う部分 → 終点側の袖
            var order = new List<int>();
            var head = Sode(a0, -1); head.Reverse(); order.AddRange(head);
            var ds = new List<float> { a0 };
            foreach (var s in strip) if (s.distance > a0 + 0.05f && s.distance < a1 - 0.05f) ds.Add(s.distance);
            ds.Add(a1);
            foreach (float d in ds) { order.Add(Q.Count); Straight(d); }
            order.AddRange(Sode(a1, +1));
            int m = order.Count;
            // 表（face 側）と裏の 2 枚
            foreach (int side in new[] { 1, -1 })
            {
                int start = b.v.Count;
                for (int ii = 0; ii < m; ii++)
                {
                    int i = order[ii];
                    float s = S[i];
                    for (int j = 0; j < N; j++)
                    {
                        float x = (face * prof[j].x + (side < 0 ? -face * Thick : 0f)) * s;
                        Vector3 p = Q[i] + Lx[i] * x + Vector3.up * (yc + (prof[j].y - yc) * s);
                        Vector3 nrm = (LH[i] * (face * pn[j].x) + Vector3.up * pn[j].y).normalized * side;
                        if (s < 1f) nrm = (nrm * s + T[i] * (1f - s)).normalized;   // 丸めた先は先の向きへ
                        b.Add(p, nrm, new Vector2(U[i] / 4f, prof[j].y / 0.35f));
                    }
                }
                for (int i = 0; i + 1 < m; i++)
                    for (int j = 0; j + 1 < N; j++)
                    {
                        int a = start + i * N + j, c = start + (i + 1) * N + j;
                        b.Quad(a, c, c + 1, a + 1, b.n[a], sub);
                    }
            }
            // 上下の縁と両端の切り口（細い帯）
            int front = b.v.Count - 2 * m * N, back = front + m * N;
            for (int i = 0; i + 1 < m; i++)
                foreach (int j in new[] { 0, N - 1 })
                {
                    Vector3 nrm = j == 0 ? Vector3.down : Vector3.up;
                    int f0 = b.Add(b.v[front + i * N + j], nrm, Vector2.zero), f1 = b.Add(b.v[front + (i + 1) * N + j], nrm, Vector2.zero);
                    int k0 = b.Add(b.v[back + i * N + j], nrm, Vector2.zero), k1 = b.Add(b.v[back + (i + 1) * N + j], nrm, Vector2.zero);
                    b.Quad(f0, f1, k1, k0, nrm, sub);
                }
            foreach (int i in new[] { 0, m - 1 })
            {
                int i2 = i == 0 ? 1 : m - 2;
                Vector3 nrm = (b.v[front + i * N + N / 2] - b.v[front + i2 * N + N / 2]).normalized;
                for (int j = 0; j + 1 < N; j++)
                {
                    int f0 = b.Add(b.v[front + i * N + j], nrm, Vector2.zero), f1 = b.Add(b.v[front + i * N + j + 1], nrm, Vector2.zero);
                    int k0 = b.Add(b.v[back + i * N + j], nrm, Vector2.zero), k1 = b.Add(b.v[back + i * N + j + 1], nrm, Vector2.zero);
                    b.Quad(f0, f1, k1, k0, nrm, sub);
                }
            }
        }

        /// <summary>間隔ごとに支柱（短い押し出し）を立てる。</summary>
        static void Posts(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, float spacing, Vector2[] poly, float depth, int sub)
        {
            spacing = Mathf.Max(0.5f, spacing);
            int n = Mathf.Max(1, Mathf.FloorToInt((to - from) / spacing));
            float step = (to - from) / n;
            for (int k = 0; k <= n; k++)
            {
                float d = from + k * step;
                Extrude(b, strip, d - depth * 0.5f, d + depth * 0.5f, lat, sgn, poly, sub, true, false);
            }
        }

        /// <summary>
        /// 断面 poly（凸多角形、x は外向き）を [from, to] の範囲で道路に沿って押し出す。曲がる所は道路メッシュと同じ分割点で折る。
        /// 断面は水平（道路と同じく常に鉛直の up を使う）。caps で両端に蓋。follow=false なら区間内で折らない（支柱）。
        /// </summary>
        /// <summary>true なら上を向いた面（歩道面・天端）の UV を真上からの投影（ワールド XZ / uvLen）にする。路面と同じ貼り方で、角や区間の境目で模様が切れない。</summary>
        public static bool PlanarTop = true;

        /// <summary>smoothAngle > 0 なら、断面の角でとなりの面との角度がこれ未満の所は法線をならす（スムースシェード）。頂点数は変わらない。</summary>
        static void Extrude(Builder b, List<Sample> strip, float from, float to, float lat, int sgn, Vector2[] poly, int sub, bool caps, bool follow = true, float uvLen = 4f, float smoothAngle = 0f, Vector2[] polyEnd = null,
            System.Func<float, Outer> outer = null, System.Func<float, Vector2?> outerXZ = null, bool planar = true, List<(float a, float b)> kept = null, bool shiftAll = false)
        {
            // shiftAll: outer で外縁を動かすとき、外縁の点だけでなく断面全体を同じだけ横へずらす（外縁に沿う縁石。OuterCurbs）
            if (to - from < 0.005f) return;
            if (polyEnd != null && polyEnd.Length != poly.Length) polyEnd = null;
            var polyStart = poly;
            if (polyEnd != null)
            {
                // 法線の計算は中間の断面で（すりつけは緩やかなので十分）
                poly = new Vector2[polyStart.Length];
                for (int k = 0; k < poly.Length; k++) poly[k] = Vector2.Lerp(polyStart[k], polyEnd[k], 0.5f);
            }
            var ds = new List<float> { from };
            if (follow) foreach (var s in strip) if (s.distance > from + 0.05f && s.distance < to - 0.05f) ds.Add(s.distance);
            ds.Add(to);
            if (follow) ds = KaidoMeshBuilder.JoinedDs(strip, ds, out _);   // 切らずに通す継ぎ目の先までつないだ 1 本の線で外縁の上限・折り返しを決める
            float maxX = float.MinValue, minX = float.MaxValue; foreach (var q in poly) { maxX = Mathf.Max(maxX, q.x); minX = Mathf.Min(minX, q.x); }
            if (outer != null)
            {
                // 同じ距離の上限は 1 回だけ求める（行の追加と断面で同じ距離を何度も引く。上限は縁の格子を引くので重い）
                var rawOuter = outer; var memo = new Dictionary<float, Outer>();
                outer = x => { if (!memo.TryGetValue(x, out var o)) memo[x] = o = rawOuter(x); return o; };
                // 外縁を詰める所は 1.5m ごとに分割点を足す（突き合わせの線をなめらかに）
                ds = FineRows(ds, outer, maxX);
                ds = JoinRows(ds, outer);
                ds = SwitchRows(ds, outer);
                // 突き合わせの始まりと終わり・段の始まりと終わり（となりの行と状態が違う所）は、変わり目ちょうどにも行を置く。変わり目は中間線の上の決まった点
                // （すき間を埋める限界の幅になる点・高さの差が Level になる点）なので、両側の歩道が同じ点で突き合わせを終え、同じ点から段を始める。
                // 行の位置のままだと変わり目が両側で最大 1 行ずれ、片方だけ突き合わせた（外側の壁が無く、受けが外に出た）所や、高さの合わない所が残る
                int State(Outer o) => !o.joined ? 0 : o.step < -StepEps ? 2 : o.step > StepEps ? 3 : 1;   // 0 突き合わせなし、1 同じ高さ、2 自分が高い段、3 自分が低い段
                var exact = new List<float>();
                for (int i = 0; i < ds.Count; i++)
                {
                    exact.Add(ds[i]);
                    if (i + 1 >= ds.Count) break;
                    int s0 = State(outer(ds[i])), s1 = State(outer(ds[i + 1]));
                    float from0 = ds[i], last = ds[i];
                    for (int guard = 0; guard < 4 && s0 != s1; guard++)   // 行の間に変わり目が続けてあれば順に
                    {
                        float lo = from0, hi = ds[i + 1];
                        for (int it = 0; it < 20 && hi - lo > 1e-3f; it++) { float mid = (lo + hi) * 0.5f; if (State(rawOuter(mid)) == s0) lo = mid; else hi = mid; }
                        int sh = hi >= ds[i + 1] ? s1 : State(rawOuter(hi));
                        // 行は、突き合わせている側の端・段の無い側の端に置く
                        float dj = s0 == 0 ? hi : sh == 0 ? lo : s0 == 1 ? lo : sh == 1 ? hi : lo;
                        if (dj - last > 0.01f && ds[i + 1] - dj > 0.01f) { exact.Add(dj); last = dj; }
                        from0 = hi; s0 = sh;
                    }
                }
                ds = exact;
            }
            int m = ds.Count, pn = poly.Length;
            var P = new Vector3[m, pn];
            var F = new Vector3[m];
            var J = new bool[m];   // 相手の歩道と突き合わせている（同じ高さか自分が低ければ、外側の壁を作らない）
            var Sf = new bool[m];  // 折り返した自分の列と突き合わせている（継ぎ目の行。列の輪を切るとき、継ぎ目の線の行きと帰りを輪とみなさない）
            var S = new float[m];  // 外縁の先の相手の歩道面 − 自分の外縁の高さ（負なら自分が高い段: 外側の壁を相手の面の下まで下げる）
            int kSkirt = -1;       // 断面の外縁の下の点（段の所で下げる点）
            if (outer != null && !shiftAll)
            {
                int kTop = -1;
                for (int k = 0; k < pn; k++)
                    if (poly[k].x >= maxX - 1e-3f) { if (kSkirt < 0 || poly[k].y < poly[kSkirt].y) kSkirt = k; if (kTop < 0 || poly[k].y > poly[kTop].y) kTop = k; }
                if (kSkirt >= 0 && poly[kTop].y - poly[kSkirt].y < 1e-3f) kSkirt = -1;   // 外縁に壁の無い断面
            }
            for (int i = 0; i < m; i++)
            {
                // pos は横へ lat の線の上（分割点の間は前後を結ぶ直線の上。車道の縁に沿う物が車道の縁の折れ線から離れない）。断面はそこから横へ
                KaidoMeshBuilder.Interpolate(strip, ds[i], out var pos, out var fwd, out var right, out _, lat);
                F[i] = fwd;
                float tt = polyEnd != null ? Mathf.InverseLerp(from, to, ds[i]) : 0f;
                float cap = float.MaxValue, dy = 0f;
                if (outer != null)
                {
                    var o = outer(ds[i]);
                    // 突き合わせた行は、中間線までの幅がたまたま決まった幅と同じでも突き合わせ（高さの補正・外側の壁なし）として扱う
                    if (o.joined || o.dy != 0f || o.step != 0f || Mathf.Abs(0.18f + o.w - maxX) > 0.01f) { cap = 0.18f + o.w; dy = o.dy; J[i] = o.joined; S[i] = o.step; Sf[i] = o.joined && o.self; }
                }
                // 外縁の位置を直接指定されたら（角の歩道の外側を街区の角まで）、外縁だけでなく縁石の外から外縁までの途中の点（すりつけ）も、
                // 縁石の外の点と外縁を結ぶ線の上に置く。横向きのままだと、外縁が横向きの先に無い所（鋭角の角の扇）で途中の点が相手の車道にはみ出す
                Vector2? oxz = outerXZ != null ? outerXZ(ds[i]) : null;
                for (int k = 0; k < pn; k++)
                {
                    Vector2 q = polyEnd != null ? Vector2.Lerp(polyStart[k], polyEnd[k], tt) : poly[k];
                    bool outerV = q.x >= maxX - 1e-3f;
                    if (shiftAll) { if (cap < float.MaxValue) q.x += cap - maxX; q.y += dy; }
                    else
                    {
                        // 外縁: 相手との中間線・平均の高さへ（広げることもある）。外縁より外に出る途中の点（すりつけの点）は外縁に重ねる。
                        // 高さの補正は、断面の付け根から外縁へ比例して配る（角の歩道と同じ配り方。外縁の点だけ上げ下げすると、すりつけの点が外縁に重なる細い島で
                        // 外縁に縦の段ができ、角の歩道との継ぎ目でも断面が合わない）
                        if (outerV ? cap < float.MaxValue : q.x > cap) q.x = cap;
                        float span = (cap < float.MaxValue ? cap : maxX) - minX;
                        q.y += dy * (span > 1e-4f ? Mathf.Clamp01((q.x - minX) / span) : 1f);
                        if (k == kSkirt && S[i] < 0f) q.y += S[i];   // 段の高い側: 外側の壁の下端を、相手の歩道面から自分の壁と同じ深さまで下げる
                    }
                    P[i, k] = pos + right * (sgn * q.x) + Vector3.up * q.y;
                    if (oxz.HasValue && q.x > minX + 1e-3f)
                    {
                        Vector3 c = pos + right * (sgn * minX);
                        float f = maxX - minX < 1e-4f ? 1f : Mathf.Clamp01((q.x - minX) / (maxX - minX));   // 外縁を詰めた（cap）分も同じ線の上で縮む
                        P[i, k].x = Mathf.Lerp(c.x, oxz.Value.x, f); P[i, k].z = Mathf.Lerp(c.z, oxz.Value.y, f);
                    }
                    if (walkOuterDY != null && outerXZ != null && q.x > minX + 1e-3f) P[i, k].y += (maxX - minX < 1e-4f ? 1f : Mathf.Clamp01((q.x - minX) / (maxX - minX))) * walkOuterDY(ds[i]);
                }
            }
            // 急カーブの内側で断面の点の列が折り返してできた輪を切り落とす（路面の縁と同じ）
            {
                UnfoldColumns(strip, ds, F, lat, follow, P, poly, Sf);
                // 断面の中でも、となりの点から MinStep 未満の点は重ねる（外縁を詰めた所・角の歩道で点が寄った所。間の帯が細長い三角形の列になる）
                for (int i = 0; i < m; i++)
                    for (int k = 1; k < pn; k++)
                        if ((P[i, k] - P[i, k - 1]).sqrMagnitude < KaidoMeshBuilder.MinStep * KaidoMeshBuilder.MinStep) P[i, k] = P[i, k - 1];
            }
            if (OwnRows(ds, from, to, out int r0, out m)) { ds = ds.GetRange(r0, m); P = Take(P, r0, m); F = Take(F, r0, m); J = Take(J, r0, m); S = Take(S, r0, m); }
            // 実際に残った範囲（kept があれば）: 断面のいちばん上の点が全部、前の行から進んでいる行の間（急カーブの内側で潰れた所は除く）
            if (kept != null)
            {
                float topY = float.MinValue; foreach (var q in poly) topY = Mathf.Max(topY, q.y);
                for (int i = 0; i + 1 < m; i++)
                {
                    bool ok = true;
                    for (int k = 0; k < pn && ok; k++)
                        if (poly[k].y >= topY - 1e-4f) { Vector3 e = P[i + 1, k] - P[i, k]; e.y = 0f; ok = e.sqrMagnitude >= KaidoMeshBuilder.MinStep * KaidoMeshBuilder.MinStep; }
                    if (!ok) continue;
                    if (kept.Count > 0 && Mathf.Abs(kept[kept.Count - 1].b - ds[i]) < 1e-4f) kept[kept.Count - 1] = (kept[kept.Count - 1].a, ds[i + 1]);
                    else kept.Add((ds[i], ds[i + 1]));
                }
            }
            // 断面の辺ごとの外向き法線（2D）
            var en = new Vector2[pn];
            Vector2 cen = Centroid(poly);
            for (int k = 0; k < pn; k++)
            {
                Vector2 e = poly[(k + 1) % pn] - poly[k];
                Vector2 n2 = e.sqrMagnitude > 1e-10f ? new Vector2(e.y, -e.x).normalized : Vector2.up;
                if (Vector2.Dot(n2, (poly[k] + poly[(k + 1) % pn]) * 0.5f - cen) < 0f) n2 = -n2;
                en[k] = n2;
            }
            // 角の法線: となりの辺との角度が smoothAngle 未満なら平均（丸く見せる）、それ以外はその辺の法線（角を立てる）
            Vector2 CornerNormal(int edge, int other)
            {
                if (smoothAngle > 0f && Vector2.Angle(en[edge], en[other]) < smoothAngle) return (en[edge] + en[other]).normalized;
                return en[edge];
            }
            // 突き合わせの端（この範囲のすぐ外が突き合わせでない）かどうか
            bool jPrev = true, jNext = true;
            if (outer != null && m > 0) { jPrev = outer(ds[0] - 0.01f).joined; jNext = outer(ds[m - 1] + 0.01f).joined; }
            // 側面: 断面の辺ごとに帯
            float perim = 0f;
            for (int k = 0; k < pn; k++)
            {
                int k2 = (k + 1) % pn;
                Vector2 e = poly[k2] - poly[k];
                float elen = e.magnitude;
                if (elen < 1e-5f) continue;
                Vector2 n2 = en[k];
                Vector2 nA = CornerNormal(k, (k - 1 + pn) % pn), nB = CornerNormal(k, k2);
                bool outerFace = poly[k].x >= maxX - 1e-3f && poly[k2].x >= maxX - 1e-3f;
                int prevA = -1, prevB = -1;
                for (int i = 0; i < m; i++)
                {
                    KaidoMeshBuilder.Interpolate(strip, ds[i], out _, out _, out var right, out _);
                    Vector3 nrm = (right * (sgn * n2.x) + Vector3.up * n2.y).normalized;
                    Vector3 na = (right * (sgn * nA.x) + Vector3.up * nA.y).normalized;
                    Vector3 nb = (right * (sgn * nB.x) + Vector3.up * nB.y).normalized;
                    float u = (ds[i] - from) / uvLen;
                    bool top = planar && PlanarTop && nrm.y > 0.7f;   // 上を向いた面は真上から投影（planar = false なら道路に沿った UV）
                    float va = perim / uvLen, vc = (perim + elen) / uvLen;
                    if (outerFace && S[i] < 0f) { if (k == kSkirt) va += S[i] / uvLen; else if (k2 == kSkirt) vc -= S[i] / uvLen; }   // 下げた壁は下げた分だけ模様を続ける
                    int a = b.Add(P[i, k], na, top ? new Vector2(P[i, k].x, P[i, k].z) / uvLen : new Vector2(u, va));
                    int c = b.Add(P[i, k2], nb, top ? new Vector2(P[i, k2].x, P[i, k2].z) / uvLen : new Vector2(u, vc));
                    // 突き合わせた所の外側の壁は作らない。ただし突き合わせの端の 1 区間（となりの区間が突き合わせでない）は作る: 突き合わせを終える点は
                    // 両側の歩道がそれぞれ求めるので、相手がわずかに手前で離れると、壁の無い所から歩道の中が見える。段の高い側（どちらかの行で自分が高い）も作る
                    bool hidden = outerFace && J[i] && i > 0 && J[i - 1] && (i >= 2 ? J[i - 2] : jPrev) && (i + 1 < m ? J[i + 1] : jNext) && S[i] > -StepEps && S[i - 1] > -StepEps;
                    if (i > 0 && !hidden)
                    {
                        // 巻き方向は面の法線で決める。列が横へ回り込んだ所は、面の向きを列の進む向きから立て直し、その面だけの頂点で作る（陰影も面の向き）
                        if (Turned(P[i - 1, k], P[i, k], P[i, k2], P[i - 1, k2], n2, sgn, nrm, out var real))
                            b.Quad(b.Add(P[i - 1, k], real, b.uv[prevA]), b.Add(P[i, k], real, b.uv[a]), b.Add(P[i, k2], real, b.uv[c]), b.Add(P[i - 1, k2], real, b.uv[prevB]), real, sub);
                        else b.Quad(prevA, a, c, prevB, nrm, sub);
                    }
                    prevA = a; prevB = c;
                }
                perim += elen;
            }
            // 相手の歩道と突き合わせた外縁（同じ高さか自分が低い所）には、相手の歩道面（段なら相手の壁）の下へもぐる受けを付ける。突き合わせの線（中間線）は曲がった道では曲線で、
            // 両側の歩道がそれぞれの分割点で折れ線にするので、間に幅数 mm の隙間ができて真上から下が透ける。受けは外縁から LipDrop 下がって、
            // 自分の歩道面と同じ傾きで LipWidth 先へ延ばした面（相手の面の下。同じ材質なので、隙間からは同じ舗装が見える）。
            // 手前へも LipInset だけ延ばして、内側の縁を自分の面の下に入れる: 縁が外縁の真下にあると、隙間の底に面の切れ目（縁）が見える
            if (outer != null && !shiftAll)
            {
                int kt = -1, kp = -1;   // 外縁の上の点と、その手前の上の点
                for (int k = 0; k < pn; k++) if (poly[k].x >= maxX - 1e-3f && (kt < 0 || poly[k].y > poly[kt].y)) kt = k;
                if (kt >= 0) foreach (int k in new[] { (kt + 1) % pn, (kt - 1 + pn) % pn }) if (poly[k].x < maxX - 1e-3f && (kp < 0 || poly[k].y > poly[kp].y)) kp = k;
                int kr = -1;            // 付け根の上の点
                for (int k = 0; k < pn; k++) if (poly[k].x <= minX + 1e-3f && (kr < 0 || poly[k].y > poly[kr].y)) kr = k;
                // 受けを付ける行: 行の横向き（外縁の手前の上の点から外縁へ）と、その向きの面の傾き
                var lipOn = new bool[m]; var lipLat = new Vector3[m]; var lipSlope = new float[m];
                for (int i = 0; i < m && kp >= 0; i++)
                {
                    if (!J[i] || S[i] < -StepEps) continue;   // 段の高い側は壁（受けを付けると壁から出っ張る）
                    Vector3 hv = P[i, kt] - P[i, kp];
                    float rise = hv.y; hv.y = 0f; float hl = hv.magnitude;
                    if (hl < 0.01f) { KaidoMeshBuilder.Interpolate(strip, ds[i], out _, out _, out var rt, out _); hv = rt * sgn; hv.y = 0f; hl = hv.magnitude; rise = 0f; }
                    if (hl < 1e-4f) continue;
                    lipOn[i] = true; lipLat[i] = hv / hl; lipSlope[i] = rise / hl;
                }
                // 受けは、外縁の折れ線を外へ LipWidth ずらした帯: 延ばす向きは外縁の線に直角（前後の線分の平均）で、行の横向きの側。
                // 行の横向きに延ばすと、継ぎ目が行に斜めの所（車道の縁の角の二等分線に沿う継ぎ目）で、受けの端が鋭くとがる
                float minStep2 = KaidoMeshBuilder.MinStep * KaidoMeshBuilder.MinStep;
                Vector3 SegN(Vector3 a2, Vector3 c2, Vector3 la)
                {
                    Vector3 t = c2 - a2; t.y = 0f;
                    if (t.sqrMagnitude < minStep2) return Vector3.zero;
                    Vector3 n = new Vector3(-t.z, 0f, t.x).normalized;
                    return Vector3.Dot(n, la) < 0f ? -n : n;
                }
                int prevA = -1, prevB = -1, prevW0 = -1, prevW1 = -1; Vector3 prevSide = default, prevO = default; bool prevWide = false;
                for (int i = 0; i < m; i++)
                {
                    if (!lipOn[i]) { prevA = prevB = -1; continue; }
                    Vector3 o = P[i, kt];
                    Vector3 nP = Vector3.zero, nN = Vector3.zero;
                    for (int j = i - 1; j >= 0 && lipOn[j]; j--) { Vector3 n1 = SegN(P[j, kt], o, lipLat[j] + lipLat[i]); if (n1 != Vector3.zero) { nP = n1; break; } }
                    for (int j = i + 1; j < m && lipOn[j]; j++) { Vector3 n1 = SegN(o, P[j, kt], lipLat[j] + lipLat[i]); if (n1 != Vector3.zero) { nN = n1; break; } }
                    // 外縁の線がこの行で折り返す所（折り返した自分の列との継ぎ目の先端: 手前の足の線が来て、先の足の線が同じ所を戻る）は、前後の線分で
                    // 延ばす向きが逆になる。平均すると向きが決まらず、受けが線に沿ってねじれるので、前の区間はここで終え、次の区間を後の線分の向きで始める
                    bool turn = nP != Vector3.zero && nN != Vector3.zero && Vector3.Dot(nP, nN) < 0f;
                    Vector3 side = turn ? nP : nP + nN;
                    if (side.sqrMagnitude < 1e-6f) side = lipLat[i]; else side.Normalize();
                    // 面の幅が 0 の行（面が外縁の 1 点に集まる所。継ぎ目が車道の縁の角で終わる所）も、ほかの行と同じ帯のまま終える（端は縁石の下）。
                    // 外縁の点へ集めると、受けがその点へ向かって細り、縁が継ぎ目の線どうしの間の細い隙間の中に出る
                    Vector3 o2 = o + Vector3.down * LipDrop;
                    bool top = planar && PlanarTop;
                    float u = (ds[i] - from) / uvLen;
                    int w0, w1, a, c;
                    void Row()
                    {
                        Vector3 reach = side + Vector3.up * (lipSlope[i] * Mathf.Max(0f, Vector3.Dot(side, lipLat[i])));
                        Vector3 q = o2 + reach * LipWidth, q0 = o2 - reach * LipInset;
                        w0 = b.Add(o, side, new Vector2(u, 0f)); w1 = b.Add(o2, side, new Vector2(u, LipDrop / uvLen));
                        a = b.Add(q0, Vector3.up, top ? new Vector2(q0.x, q0.z) / uvLen : new Vector2(u, -LipInset / uvLen));
                        c = b.Add(q, Vector3.up, top ? new Vector2(q.x, q.z) / uvLen : new Vector2(u, LipWidth / uvLen));
                    }
                    Row();
                    // 外縁が進んでいない所（急カーブの内側で行が 1 点に集まった所）には付けない: 外縁の線が無いので隙間も無く、付けると、その 1 点のまわりに
                    // 行の向きごとの受けが扇になって、相手の面の無い側にも出る
                    bool moved = prevA >= 0 && new Vector2(o.x - prevO.x, o.z - prevO.z).sqrMagnitude >= minStep2;
                    // 面のある区間にだけ付ける: 前の行もこの行も幅 0（歩道面が無く、縁石どうしが接している所）には、隠す隙間も、かぶさる相手の面も無い
                    bool wide = kr >= 0 && new Vector2(o.x - P[i, kr].x, o.z - P[i, kr].z).sqrMagnitude >= minStep2;
                    if (moved && (wide || prevWide)) { b.Quad(prevW0, w0, w1, prevW1, (side + prevSide).normalized, sub); b.Quad(prevA, a, c, prevB, Vector3.up, sub); }
                    if (turn) { side = nN; Row(); }
                    prevA = a; prevB = c; prevW0 = w0; prevW1 = w1; prevSide = side; prevO = o; prevWide = wide;
                }
            }
            if (!caps) return;
            // 蓋: 凸多角形を扇で
            for (int end = 0; end < 2; end++)
            {
                int i = end == 0 ? 0 : m - 1;
                Vector3 nrm = end == 0 ? -F[i] : F[i];
                KaidoMeshBuilder.Interpolate(strip, ds[i], out _, out _, out var capRight, out _);
                if (CapFlipped(P, i, poly, capRight * sgn)) nrm = -nrm;
                int c0 = b.Add(P[i, 0], nrm, Vector2.zero);
                int prev = b.Add(P[i, 1], nrm, Vector2.zero);
                for (int k = 2; k < pn; k++)
                {
                    int cur = b.Add(P[i, k], nrm, Vector2.zero);
                    b.Tri(c0, prev, cur, nrm, sub);
                    prev = cur;
                }
            }
        }

        /// <summary>
        /// 折り返した自分の列との継ぎ目で、相手の足が跳ぶ所（中間線の枝の分かれ目: 3 本の縁から等距離の点）にも行を置く。
        /// 行の間で相手が替わると、外縁の折れ線が分かれ目を通らずに近道して、分かれ目の角が三角に抜ける。押し出しと、外縁の高さの均しが同じ行を使う。
        /// </summary>
        static List<float> SwitchRows(List<float> ds, System.Func<float, Outer> outer)
        {
            var res = new List<float>(ds);
            for (int i = 0; i + 1 < res.Count; i++)
                for (int pass = 0; pass < 8; pass++)   // 行の間に跳ぶ所がいくつあっても全部に行を置く: 置いたら、その手前の間をもう一度調べる
                {
                    Outer a = outer(res[i]), c = outer(res[i + 1]);
                    if (!(a.joined && a.self && c.joined && c.self)) break;
                    if (Mathf.Abs(a.pd - c.pd) < (res[i + 1] - res[i]) * 3f + 1f) break;
                    float lo = res[i], hi = res[i + 1];
                    for (int it = 0; it < 16 && hi - lo > 2e-3f; it++)
                    {
                        float mid = (lo + hi) * 0.5f; var o = outer(mid);
                        if (o.joined && o.self && Mathf.Abs(o.pd - a.pd) <= Mathf.Abs(o.pd - c.pd)) lo = mid; else hi = mid;
                    }
                    if (!(lo - res[i] > 0.01f && res[i + 1] - lo > 0.01f)) break;
                    res.Insert(i + 1, lo);
                }
            return res;
        }

        /// <summary>
        /// 突き合わせの始まりと終わり（となりの行と、突き合わせているかどうかが違う所）は、変わり目ちょうど（突き合わせている側の端）にも行を置く。
        /// 変わり目は中間線の上の決まった点（残す穴の縁が中間線と出会う点）なので、両側の歩道が同じ点で突き合わせを終える。
        /// 押し出しと、外縁の高さの均しが同じ行を使う（均しの表に無いと、その点の高さが両側でそれぞれ前後の行の間の値になり、同じ点なのに高さがずれる）。
        /// </summary>
        static List<float> JoinRows(List<float> ds, System.Func<float, Outer> outer)
        {
            var res = new List<float>();
            for (int i = 0; i < ds.Count; i++)
            {
                res.Add(ds[i]);
                if (i + 1 >= ds.Count) break;
                bool j0 = outer(ds[i]).joined;
                if (j0 == outer(ds[i + 1]).joined) continue;
                float lo = ds[i], hi = ds[i + 1];
                for (int it = 0; it < 20 && hi - lo > 1e-3f; it++) { float mid = (lo + hi) * 0.5f; if (outer(mid).joined == j0) lo = mid; else hi = mid; }
                float dj = j0 ? lo : hi;
                if (dj - ds[i] > 0.01f && ds[i + 1] - dj > 0.01f) res.Add(dj);
            }
            return res;
        }

        /// <summary>行の並び ds に、外縁を詰める所（決まった幅 maxX でない・突き合わせている）だけ 1.5m ごとの分割点を足す。押し出しと、外縁の高さの均し（LevelOuter）が同じ行を使う。</summary>
        static List<float> FineRows(List<float> ds, System.Func<float, Outer> outer, float maxX)
        {
            var fine = new List<float>();
            bool Same(float x) { var o = outer(x); return !o.joined && Mathf.Abs(0.18f + o.w - maxX) <= 0.01f; }
            for (int i = 0; i < ds.Count; i++)
            {
                fine.Add(ds[i]);
                if (i + 1 >= ds.Count) break;
                float a = ds[i], c = ds[i + 1];
                if (Same(a) && Same(c) && Same((a + c) * 0.5f)) continue;
                int n = Mathf.CeilToInt((c - a) / 1.5f);
                for (int j = 1; j < n; j++) fine.Add(a + (c - a) * j / n);
            }
            return fine;
        }

        /// <summary>突き合わせた歩道の外縁の受け（相手の面の下へもぐる分）の幅と、相手の面からの下がり (m)。下がりは、上にかぶさる面で隠れた面とみなす 3cm より大きくする。</summary>
        const float LipWidth = 0.02f, LipDrop = 0.04f;
        /// <summary>受けを自分の歩道面の下へ入れる幅 (m)。受けの全体の幅（LipWidth と合わせて 3cm）は変えない: 継ぎ目の線の上にある相手の面の辺が、受けの帯の中を深く通らない幅。</summary>
        const float LipInset = 0.01f;

        /// <summary>
        /// 列の輪切り（KaidoMeshBuilder.Unfold）に渡す、帯の本当の端の切り口。行の並び ds の端が帯の端（行き止まり・交差点の切り口）なら、
        /// far = 付け根の線（横へ lat）を中心線で折り返した点（道路の反対側の縁の上）、near = 付け根の線がその端で着く点（付け根の線も同じ規則で輪を切ったあと）。
        /// 範囲が帯の途中で終わる端・切らずに通す継ぎ目の先へ延ばした端は null（その切り口は帯の境界ではない）。F = 行ごとの進行方向。
        /// </summary>
        static void EndCuts(List<Sample> strip, List<float> ds, Vector3[] F, float lat, out Vector3? farA, out Vector3? farB, out Vector3? nearA, out Vector3? nearB)
        {
            farA = farB = nearA = nearB = null;
            int m = ds.Count;
            if (m < 4 || Mathf.Abs(lat) < 1e-3f) return;
            bool a = Mathf.Abs(ds[0] - strip[0].distance) < 0.05f, b = Mathf.Abs(ds[m - 1] - strip[strip.Count - 1].distance) < 0.05f;
            if (!a && !b) return;
            var root = new Vector3[m];
            for (int i = 0; i < m; i++) KaidoMeshBuilder.Interpolate(strip, ds[i], out root[i], out _, out _, out _, lat);
            Vector3 Far(int i) { KaidoMeshBuilder.Interpolate(strip, ds[i], out var cen, out _, out _, out _); return cen * 2f - root[i]; }
            if (a) farA = Far(0);
            if (b) farB = Far(m - 1);
            KaidoMeshBuilder.Unfold(root, F, farA, farB);
            if (a) nearA = root[0];
            if (b) nearB = root[m - 1];
        }

        /// <summary>
        /// 端の切り口を帯の境界として扱うのは、断面のいちばん外の列 outerCol が、切り口のうち相手の足の車道に面した所（付け根の線の終点 near より道路の側）を
        /// 横切って帯の中へ入るときだけ（折り返した先の足の行き止まりが、自分の歩道の中に口を開けている）。そうでない端は far / near を null にする。
        /// いちばん外の列が相手の歩道の側しか横切らないのは、並んで走る 2 本の足の片方が先に終わっているだけ（列は入れ替わったまま並ぶ。
        /// 中間線で分け合う側の受け持ちで、ここで切ると帯の全部が 1 点に寄る）。
        /// </summary>
        static void RoadEndCuts(Vector3[] outerCol, Vector3[] F, ref Vector3? farA, ref Vector3? farB, ref Vector3? nearA, ref Vector3? nearB)
        {
            if (!farA.HasValue && !farB.HasValue) return;
            var col = (Vector3[])outerCol.Clone();
            var loops = new List<(float from, float to)>();
            KaidoMeshBuilder.Unfold(col, F, farA, farB, loops);
            bool OnRoad(Vector3 h, Vector3 near, Vector3 far)
            {
                Vector3 c = far - near; c.y = 0f;
                float len = c.magnitude;
                return len > 1e-4f && ((h.x - near.x) * c.x + (h.z - near.z) * c.z) / len > 1e-3f;
            }
            bool a = false, b = false;
            foreach (var (from, to) in loops)
            {
                if (float.IsNegativeInfinity(from)) a = OnRoad(col[0], nearA.Value, farA.Value);
                if (float.IsPositiveInfinity(to)) b = OnRoad(col[col.Length - 1], nearB.Value, farB.Value);
            }
            if (!a) { farA = null; nearA = null; }
            if (!b) { farB = null; nearB = null; }
        }

        /// <summary>
        /// 断面の点の列（P[行, 断面の点]）ごとに、折り返してできた輪を切る（路面の縁と同じ KaidoMeshBuilder.Unfold）。
        /// 帯の本当の端（行き止まり・交差点の切り口）の切り口も帯の境界: 折り返した先の足が短くて、列どうしが交わる前に足が端で終わっている所は、端の切り口で切る。
        /// </summary>
        static void UnfoldColumns(List<Sample> strip, List<float> ds, Vector3[] F, float lat, bool follow, Vector3[,] P, Vector2[] poly, bool[] seam = null)
        {
            int m = ds.Count, pn = poly.Length;
            var col = new Vector3[m];
            Vector3? farA = null, farB = null, nearA = null, nearB = null;
            if (follow) EndCuts(strip, ds, F, lat, out farA, out farB, out nearA, out nearB);
            if (farA.HasValue || farB.HasValue)
            {
                // いちばん外の列: 歩道（縁石と歩道面）は歩道の決まった幅の外縁（縁石も歩道面も同じ答えにする。外縁の上限の Loops と同じ列）、ほかは断面の外の端
                if (endCutReach > 0f)
                    for (int i = 0; i < m; i++)
                    {
                        KaidoMeshBuilder.Interpolate(strip, ds[i], out var pos, out _, out var right, out _, lat);
                        col[i] = pos + right * (Mathf.Sign(lat) * endCutReach);
                    }
                else
                {
                    int kOut = 0;
                    for (int k = 1; k < pn; k++) if (poly[k].x > poly[kOut].x) kOut = k;
                    for (int i = 0; i < m; i++) col[i] = P[i, kOut];
                }
                RoadEndCuts(col, F, ref farA, ref farB, ref nearA, ref nearB);
            }
            // 鼻先の行（車道の縁で決めた丸い鼻先）: その行の車道の縁の点と、沿道の側への向き
            KaidoMeshBuilder.EdgeNose[] rowNose = null; Vector3[] edge = null, lt = null;
            if (follow && noseHalf >= 0f && Mathf.Abs(lat) > 1e-3f)
            {
                int side = lat < 0f ? -1 : 1;
                var noses = KaidoMeshBuilder.EdgeNoses(strip, side, noseHalf);
                if (noses.Count > 0)
                    for (int i = 0; i < m; i++)
                        foreach (var q in noses)
                        {
                            if (!q.Has(ds[i])) continue;
                            rowNose ??= new KaidoMeshBuilder.EdgeNose[m]; edge ??= new Vector3[m]; lt ??= new Vector3[m];
                            rowNose[i] = q;
                            KaidoMeshBuilder.Interpolate(strip, ds[i], out edge[i], out _, out var right, out _, side * noseHalf);
                            right.y = 0f; lt[i] = right.normalized * side;
                            break;
                        }
            }
            // 継ぎ目の行がある帯: 列ごとに、継ぎ目の上にある点（その行の外縁と同じ位置の点）だけを継ぎ目として扱う（付け根の側の列の輪は今まで通り切る）。
            // 付け根の列と同じ位置の点（幅 0 の行は全部の列がそう）は、付け根の列を切った結果と同じ所へ置く: 列ごとに切ると、継ぎ目につながる列だけ輪が閉じない
            bool anySeam = false;
            if (seam != null) for (int i = 0; i < m && !anySeam; i++) anySeam = seam[i];
            int kRoot = 0, kOuter = 0;
            for (int k = 1; k < pn; k++) { if (poly[k].x < poly[kRoot].x - 1e-4f) kRoot = k; if (poly[k].x > poly[kOuter].x + 1e-4f) kOuter = k; }
            Vector3[] rawRoot = null, rawOut = null, rootU = null; bool[] seamK = null, same = null;
            int rootHitA = -1, rootHitB = -1;   // 付け根の列を端の切り口で切った行
            if (anySeam)
            {
                rawRoot = new Vector3[m]; rawOut = new Vector3[m]; seamK = new bool[m]; same = new bool[m];
                for (int i = 0; i < m; i++) { rawRoot[i] = P[i, kRoot]; rawOut[i] = P[i, kOuter]; }
            }
            bool SameXZ(Vector3 a, Vector3 b) => Mathf.Abs(a.x - b.x) < 1e-4f && Mathf.Abs(a.z - b.z) < 1e-4f;
            bool[] deep = rowNose != null ? new bool[m] : null;
            float[] ins = rowNose != null ? new float[m] : null;
            var loops = farA.HasValue || farB.HasValue || rowNose != null ? new List<(float from, float to)>() : null;
            int[] hitA = null, hitB = null;   // 端の切り口で切った列: 切った点のある行（切っていなければ -1）
            int[] NoHits() { var r = new int[pn]; for (int k = 0; k < pn; k++) r[k] = -1; return r; }
            for (int kk = 0; kk < pn; kk++)
            {
                int k = !anySeam ? kk : kk == 0 ? kRoot : kk <= kRoot ? kk - 1 : kk;   // 継ぎ目のある帯は、付け根の列を先に
                for (int i = 0; i < m; i++) col[i] = P[i, k];
                if (anySeam)
                {
                    bool all = rootU != null;
                    for (int i = 0; i < m; i++)
                    {
                        seamK[i] = seam[i] && SameXZ(col[i], rawOut[i]);
                        same[i] = rootU != null && SameXZ(col[i], rawRoot[i]);
                        if (same[i]) col[i] = new Vector3(rootU[i].x, col[i].y + (rootU[i].y - rawRoot[i].y), rootU[i].z); else all = false;
                    }
                    if (all)
                    {
                        // 全部の行で付け根の列と同じ位置の列（断面の付け根の上下の点）: 付け根の列の結果そのまま。もう一度、鼻先の弧へ移して輪を切ると、
                        // 付け根の列と違う所に寄る（鼻先の弧の上の点から測り直した奥行きは元と違い、端の切り口で閉じる輪は、寄せたあとの列では輪に見えない）
                        for (int i = 0; i < m; i++) P[i, k] = col[i];
                        if (rootHitA >= 0) (hitA ??= NoHits())[k] = rootHitA;
                        if (rootHitB >= 0) (hitB ??= NoHits())[k] = rootHitB;
                        continue;
                    }
                }
                // 鼻先の行: 列を鼻先と同じ中心の弧の上へ（車道の縁から x の列は半径 r − x。断面の高さはそのまま足す）。中心より奥の列（deep）は下で決める
                bool anyDeep = false;
                if (rowNose != null)
                    for (int i = 0; i < m; i++)
                    {
                        deep[i] = false;
                        var q = rowNose[i];
                        if (q == null) continue;
                        if (same != null && same[i]) continue;   // 付け根の列の結果を写した点（もう弧の上にある）
                        ins[i] = (col[i].x - edge[i].x) * lt[i].x + (col[i].z - edge[i].z) * lt[i].z;
                        if (q.Deep(ins[i])) { deep[i] = anyDeep = true; continue; }
                        Vector3 v = KaidoMeshBuilder.NoseColumn(q, ds[i], ins[i]);
                        col[i] = new Vector3(v.x, v.y + (col[i].y - edge[i].y), v.z);
                    }
                Vector3[] keep = anyDeep ? (Vector3[])col.Clone() : null;
                loops?.Clear();
                KaidoMeshBuilder.Unfold(col, F, farA, farB, loops, null, seamK);
                if (anyDeep)
                {
                    // 鼻先の中心より奥の列: その列の輪が鼻先の行を含んで閉じていれば輪の角（今まで通り）。閉じていなければ鼻先の中心に集める
                    bool open = false;
                    for (int i = 0; i < m && !open; i++)
                    {
                        if (!deep[i]) continue;
                        bool inside = false;
                        foreach (var (from, to) in loops) if (i >= from - 1e-4f && i <= to + 1e-4f) { inside = true; break; }
                        open = !inside;
                    }
                    if (open)
                    {
                        for (int i = 0; i < m; i++)
                        {
                            col[i] = keep[i];
                            if (!deep[i]) continue;
                            Vector3 v = KaidoMeshBuilder.NoseColumn(rowNose[i], ds[i], ins[i]);
                            col[i] = new Vector3(v.x, v.y + (keep[i].y - edge[i].y), v.z);
                        }
                        loops.Clear();
                        KaidoMeshBuilder.Unfold(col, F, farA, farB, loops, null, seamK);
                    }
                }
                for (int i = 0; i < m; i++) P[i, k] = col[i];
                if (anySeam && k == kRoot) rootU = (Vector3[])col.Clone();
                if (loops == null) continue;
                foreach (var (from, to) in loops)
                {
                    if (float.IsNegativeInfinity(from)) (hitA ??= NoHits())[k] = Mathf.FloorToInt(to);
                    if (float.IsPositiveInfinity(to)) (hitB ??= NoHits())[k] = Mathf.FloorToInt(from) + 1;
                }
                if (anySeam && k == kRoot) { rootHitA = hitA != null ? hitA[k] : -1; rootHitB = hitB != null ? hitB[k] : -1; }
            }
            if (hitA != null) AroundEnd(P, poly, hitA, false, nearA.Value, farA.Value, -F[0]);
            if (hitB != null) AroundEnd(P, poly, hitB, true, nearB.Value, farB.Value, F[m - 1]);
        }

        /// <summary>
        /// 端の切り口で切った列（hit[k] = 切った点のある行）の、切った点から端までの行の置き場所。
        /// - 同じ断面に、切られずに端まで続く列（切った列より内側でいちばん外の列）があれば、その列の終点へ回り込む。切り口に沿って、相手の足の端の角を回る
        ///   （切った点に留めると、続く列との間の面が、相手の足の車道の角に掛かる）。回り込んだ所の側面が、断面の端の面になる
        /// - 無ければ切った点に留まる（端の行の断面が切り口の上に並び、蓋が端の面になる）
        /// - 縁石付きの歩道面（endCutInset > 0）: 切り口のうち相手の足の車道に面した所（付け根の線の終点 near より道路の側）で切った列は、切り口の手前
        ///   endCutInset で止める。続く列があれば near へ回し、無ければ止めた点に留める。空けた帯には、切り口に沿って縁石を置く（EndCurbs。止めた列を endCutSeen に足す）
        /// near = 付け根の線の終点、far = 切り口の向こうの端、outward = 帯の端の先への向き。
        /// </summary>
        static void AroundEnd(Vector3[,] P, Vector2[] poly, int[] hit, bool endB, Vector3 near, Vector3 far, Vector3 outward)
        {
            int m = P.GetLength(0), pn = poly.Length, last = endB ? m - 1 : 0, step = endB ? 1 : -1;
            Vector3 c = far - near; c.y = 0f;
            if (c.sqrMagnitude < 1e-8f) return;
            c.Normalize();                                   // 切り口に沿って、付け根の線の終点から道路の反対側へ
            Vector3 g = new Vector3(-c.z, 0f, c.x); outward.y = 0f;
            if (Vector3.Dot(g, outward) < 0f) g = -g;        // 切り口に直角で、帯の端の先へ
            float G(Vector3 q) => (q.x - near.x) * g.x + (q.z - near.z) * g.z;
            float inset = endCutInset;
            for (int k = 0; k < pn; k++)
            {
                int h = hit[k];
                if (h < 0) continue;
                Vector3 at = P[h, k];
                if (inset > 0f && (at.x - near.x) * c.x + (at.z - near.z) * c.z > 1e-3f)
                {
                    // 残した側の列をさかのぼって、切り口から inset 離れた線を横切る所で止める
                    int i = h - step;
                    while (i >= 0 && i < m && G(P[i, k]) < inset) i -= step;
                    if (i < 0 || i >= m) continue;   // 列の全部が切り口のそば（帯が短い）: そのまま
                    Vector3 a = P[i, k], b2 = P[i + step, k];
                    float ga = G(a), gb = G(b2);
                    Vector3 hp = Vector3.Lerp(a, b2, ga - gb > 1e-6f ? (ga - inset) / (ga - gb) : 0f);
                    // 切られずに端まで続く内側の列があれば、near へ回り込む（相手の足の端の角を回る）。無ければ止めた点に留まる
                    // （端の行の断面が、切り口の手前の線の上に並ぶ。蓋が端の面になり、切り口に沿う縁石の裏に付く）
                    bool around = false;
                    for (int q = 0; q < pn && !around; q++) around = hit[q] < 0 && poly[q].x <= poly[k].x + 1e-4f;
                    for (int j = i + step; j >= 0 && j < m; j += step) P[j, k] = j == i + step || !around ? hp : new Vector3(near.x, hp.y, near.z);
                    if (endCutSeen != null)
                    {
                        var e = endCutSeen[endB ? 1 : 0] ??= new EndCut();
                        e.near = near; e.c = c; e.g = g;
                        float sp = (hp.x - near.x) * c.x + (hp.z - near.z) * c.z, bs = hp.y - poly[k].y;
                        if (sp < e.sLo) { e.sLo = sp; e.loAt = hp; e.loDir = b2 - a; e.loBase = bs; }
                        if (sp > e.sHi) { e.sHi = sp; e.hiAt = hp; e.hiDir = b2 - a; e.hiBase = bs; }
                        e.xLo = Mathf.Min(e.xLo, poly[k].x);
                    }
                    continue;
                }
                int kw = -1;
                for (int q = 0; q < pn; q++) if (hit[q] < 0 && poly[q].x <= poly[k].x + 1e-4f && (kw < 0 || poly[q].x > poly[kw].x)) kw = q;
                if (kw < 0) continue;
                Vector3 T = P[last, kw];
                for (int j = h + step; j >= 0 && j < m; j += step) P[j, k] = new Vector3(T.x, P[j, k].y, T.z);
            }
        }

        /// <summary>歩道面の列を端の切り口の手前で止めた所（AroundEnd が足す）。</summary>
        sealed class EndCut
        {
            public Vector3 near, c, g;   // 付け根の線の終点、切り口に沿う向き（near から道路の反対側へ）、切り口に直角で帯の端の先へ
            public float sLo = float.MaxValue, sHi = float.MinValue;   // 止めた列の、切り口に沿った位置の範囲
            public float xLo = float.MaxValue;                         // 止めた列のうち、いちばん内側の列の断面の x
            public Vector3 loAt, loDir, hiAt, hiDir;                   // 両端の列を止めた点と、そこでの列の向き（切り口へ向かう）
            public float loBase, hiBase;                               // 両端の列の所の、断面の y = 0 の高さ
        }
        /// <summary>いま作っている歩道の、止めた列の集め先。[0] 帯の始まりの端、[1] 終わりの端。null なら集めない（止めない）。SidewalkRanges が設定する。</summary>
        /// <summary>作っている歩道の決まった幅の外縁（付け根の線から横へ。0 = 歩道の外）。端の切り口を帯の境界として扱うかを、縁石と歩道面で同じ列で決める。</summary>
        static float endCutReach;
        /// <summary>作っている沿道の線の区間の、道幅の半分（車道の縁の位置。区間の線を作っていない間は負）。鼻先（KaidoMeshBuilder.EdgeNoses）を引くのに使う。</summary>
        static float noseHalf = -1f;
        static EndCut[] endCutSeen;
        /// <summary>端の切り口で相手の足の車道に面した列を止める、切り口からの手前の距離 (m)。0 なら止めない。SidewalkMorph が歩道面の押し出しの間だけ設定する。</summary>
        static float endCutInset;

        /// <summary>
        /// 歩道面が、帯の端の切り口（折り返した先の足の行き止まりなど）で相手の足の車道に面する所に、切り口に沿って縁石を置く
        /// （縁石付きの歩道は、どの車道に接する所でも縁石で接する。外縁が車道に届く所の OuterCurbs と同じ決まり）。
        /// 歩道面はそこで縁石の分だけ手前で止めてある（AroundEnd）。縁石は、止めた列のいちばん内側からいちばん外側まで。
        /// 歩道面のいちばん内側の列（道路に沿う縁石の裏）も止めていれば、その列に沿った面から始める（道路に沿う縁石の裏の面にぴったり付く）。
        /// そうでなければ（歩道面の内側は相手の足の車道に面していない）、相手の足の道路に沿う縁石の裏の線から
        /// （相手の足の車道の角を回り込む。道路に沿う縁石の端の面が、この縁石の横の面に突き当たる）。
        /// 終わりは、いちばん外側の列に沿った面（歩道面の外側の壁とそろう）。
        /// </summary>
        static void EndCurbs(Builder b, int sub)
        {
            const float W = 0.18f;
            foreach (var e in endCutSeen)
            {
                if (e == null || e.sHi == float.MinValue) continue;
                // 止めた点から、列の向きに切り口まで進んだ点
                Vector3 OnCut(Vector3 at, Vector3 dir)
                {
                    dir.y = 0f;
                    float toward = dir.sqrMagnitude > 1e-10f ? -Vector3.Dot(dir.normalized, e.g) : 0f;   // 切り口へ近づく割合
                    if (toward < 0.3f) return at - e.g * W;   // 列が切り口にほぼ沿っている: まっすぐ下ろす
                    return at + dir.normalized * (W / toward);
                }
                bool inner = e.xLo <= W + 1e-3f;
                Vector3 s0 = inner ? OnCut(e.loAt, e.loDir) : e.near - e.c * W, s1 = inner ? e.loAt : e.near - e.c * W + e.g * W;
                Vector3 e0 = OnCut(e.hiAt, e.hiDir), e1 = e.hiAt;
                float sBase = inner ? e.loBase : e.near.y, eBase = e.hiBase;
                Vector3 along = e0 - s0; along.y = 0f;
                float len = along.magnitude;
                if (len < 0.05f || Vector3.Dot(along, e.c) <= 0f) continue;
                Vector3 dirA = along / len;
                var poly = CurbPolyAt(CurbTop);
                int pn = poly.Length;
                Vector2 cen = Centroid(poly);
                // 断面の x = 0（車道の側）が切り口の上、x = W が歩道面を止めた線の上
                Vector3 At(bool end, Vector2 q)
                {
                    Vector3 p = Vector3.Lerp(end ? e0 : s0, end ? e1 : s1, q.x / W);
                    p.y = (end ? eBase : sBase) + q.y;
                    return p;
                }
                void Prism(Builder pb, int psub)
                {
                    // 断面の辺ごとの外向き法線と、角の法線（道路に沿う縁石の押し出しと同じ: となりの辺との角度が CurbSmooth 未満なら平均して丸く見せる）
                    var en = new Vector2[pn];
                    for (int k = 0; k < pn; k++)
                    {
                        Vector2 ed = poly[(k + 1) % pn] - poly[k];
                        Vector2 n2 = ed.sqrMagnitude > 1e-10f ? new Vector2(ed.y, -ed.x).normalized : Vector2.up;
                        if (Vector2.Dot(n2, (poly[k] + poly[(k + 1) % pn]) * 0.5f - cen) < 0f) n2 = -n2;
                        en[k] = n2;
                    }
                    Vector3 Face(Vector2 v) => (e.g * v.x + Vector3.up * v.y).normalized;
                    Vector3 Corner(int edge, int other) => Face(Vector2.Angle(en[edge], en[other]) < CurbSmooth ? (en[edge] + en[other]).normalized : en[edge]);
                    float perim = 0f;
                    for (int k = 0; k < pn; k++)
                    {
                        int k2 = (k + 1) % pn;
                        float elen = (poly[k2] - poly[k]).magnitude;
                        if (elen < 1e-5f) continue;
                        if (en[k].y < -0.9f) { perim += elen; continue; }   // 底は見えない
                        Vector3 nrm = Face(en[k]), na = Corner(k, (k - 1 + pn) % pn), nb = Corner(k, k2);
                        bool top = PlanarTop && nrm.y > 0.7f;
                        Vector3 a0 = At(false, poly[k]), a1 = At(true, poly[k]), c1 = At(true, poly[k2]), c0 = At(false, poly[k2]);
                        float va = perim / 4f, vc = (perim + elen) / 4f, u1 = len / 4f;
                        int i0 = pb.Add(a0, na, top ? new Vector2(a0.x, a0.z) / 4f : new Vector2(0f, va));
                        int i1 = pb.Add(a1, na, top ? new Vector2(a1.x, a1.z) / 4f : new Vector2(u1, va));
                        int i2 = pb.Add(c1, nb, top ? new Vector2(c1.x, c1.z) / 4f : new Vector2(u1, vc));
                        int i3 = pb.Add(c0, nb, top ? new Vector2(c0.x, c0.z) / 4f : new Vector2(0f, vc));
                        pb.Quad(i0, i1, i2, i3, nrm, psub);
                        perim += elen;
                    }
                    for (int end = 0; end < 2; end++)
                    {
                        Vector3 nrm = end == 0 ? -dirA : dirA;
                        int f0 = pb.Add(At(end == 1, poly[0]), nrm, Vector2.zero), prev = pb.Add(At(end == 1, poly[1]), nrm, Vector2.zero);
                        for (int k = 2; k < pn; k++)
                        {
                            int cur = pb.Add(At(end == 1, poly[k]), nrm, Vector2.zero);
                            pb.Tri(f0, prev, cur, nrm, psub);
                            prev = cur;
                        }
                    }
                }
                Prism(b, sub);
                if (ColliderOut != null) Prism(ColliderOut, 0);
                KaidoDiag.Hit("walk.endCurb", s0);
            }
        }

        /// <summary>
        /// 側面の四角形（行 i-1 と i の間、断面の辺 k → k2）の面の向き。ふつうは断面の辺の法線 n2 を、その行の横向きで立てた nrm。
        /// 列が横へ回り込んだ所（端の切り口に沿って相手の足の角を回る所・外縁が行の間で大きく動く所）は、面が nrm とほぼ直角になって、
        /// nrm では巻き方向が当てにならない。列の進む向きから横向きを出して立て直す（列の進む向きの右 × sgn が外向き。列は帯の境界を一定の側に見て進む）。
        /// 立て直した向きが nrm から 60° 以上離れていれば true（real を使う）。
        /// </summary>
        static bool Turned(Vector3 pa, Vector3 a, Vector3 c, Vector3 pc, Vector2 n2, int sgn, Vector3 nrm, out Vector3 real)
        {
            real = nrm;
            if (Mathf.Abs(n2.x) < 0.3f) return false;   // 上・下を向いた面は、回り込んでも向きが変わらない
            Vector3 r = a + c - pa - pc; r.y = 0f;
            if (r.sqrMagnitude < 1e-8f) return false;
            Vector3 lateral = Vector3.Cross(Vector3.up, r.normalized) * sgn;
            real = (lateral * n2.x + Vector3.up * n2.y).normalized;
            return Vector3.Dot(real, nrm) < 0.5f;
        }

        /// <summary>
        /// 端の行 i の断面が裏返っているか（外縁の点が、付け根の点より道路の側にある）。端の切り口で輪を切った端（Unfold の far）は、切り口の向こうから来た帯が
        /// そこで終わるので、断面が切り口の上に裏返って並ぶ。蓋は帯の外を向く = 端の進行方向と逆。outward = その行の外向き。
        /// </summary>
        static bool CapFlipped(Vector3[,] P, int i, Vector2[] poly, Vector3 outward)
        {
            int kLo = 0, kHi = 0;
            for (int k = 1; k < poly.Length; k++) { if (poly[k].x < poly[kLo].x) kLo = k; if (poly[k].x > poly[kHi].x) kHi = k; }
            Vector3 span = P[i, kHi] - P[i, kLo];
            return span.x * outward.x + span.z * outward.z < -1e-4f;
        }

        /// <summary>
        /// 点 B が、縁 e の車道の側（縁石 2 本分より深く）にあるか。q = e の上の点。向かいの歩道は、相手の縁の外側（歩道の側）から向かい合うときだけ相手にする。
        /// 車道の側から見えている縁は、間に相手の車道がある（相手の道の向こう側の歩道・折り返した自分の足の向こう側の歩道）。
        /// </summary>
        static bool RoadSide(Edge e, Vector3 q, Vector3 B)
        {
            Vector3 f = (e.b - e.a) * Mathf.Sign(e.d1 - e.d0); f.y = 0f;
            if (f.sqrMagnitude < 1e-10f) return false;
            f.Normalize();
            // 外向き = 右（Cross(up, f) = (f.z, 0, -f.x)）× side
            return ((B.x - q.x) * f.z - (B.z - q.z) * f.x) * e.side < -0.36f;
        }

        /// <summary>継ぎ目の先へ延ばした行（JoinedDs）を除いた [from, to] の行の範囲。延ばしていなければ false。</summary>
        static bool OwnRows(List<float> ds, float from, float to, out int r0, out int n)
        {
            int a0 = 0, a1 = ds.Count - 1;
            while (a0 < a1 && ds[a0] < from - 1e-4f) a0++;
            while (a1 > a0 && ds[a1] > to + 1e-4f) a1--;
            r0 = a0; n = a1 - a0 + 1;
            return n != ds.Count;
        }
        static T[] Take<T>(T[] a, int r0, int n) { var r = new T[n]; System.Array.Copy(a, r0, r, 0, n); return r; }
        static Vector3[,] Take(Vector3[,] a, int r0, int n)
        {
            int pn = a.GetLength(1); var r = new Vector3[n, pn];
            for (int i = 0; i < n; i++) for (int k = 0; k < pn; k++) r[i, k] = a[r0 + i, k];
            return r;
        }

        static Vector2 Centroid(Vector2[] p) { Vector2 s = Vector2.zero; foreach (var q in p) s += q; return s / p.Length; }

        static int SubOf(List<Material> mats, Material m)
        {
            int i = mats.IndexOf(m);
            if (i < 0) { mats.Add(m); i = mats.Count - 1; }
            return i;
        }

        /// <summary>今生成しているネットワークの見た目（色マテリアルの版を選ぶ）。</summary>
        public static KaidoNetwork.Style CurrentStyle = KaidoNetwork.Style.Realistic;

        // ---- 模様のテクスチャ（形で作ると頂点が増えて見えにくい物を、道路に沿った UV で貼る）----

        /// <summary>
        /// 模様のマテリアル（Standard、道路に沿った UV）。色はテクスチャに掛ける。
        /// cutout ならアルファで抜く（グレーチングのすき間から下の溝が見える）。テクスチャは無ければ make で作って保存する。
        /// </summary>
        static Material DetailMaterial(string name, Color color, bool cutout, System.Func<Texture2D> make)
        {
            string texPath = KaidoDecals.DecalFolder + "/" + name + ".png";
            string matPath = KaidoDecals.DecalFolder + "/" + name + "_" + ColorUtility.ToHtmlStringRGB(color) + ".mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(matPath);
            if (mat != null && mat.mainTexture != null) return mat;
            var tex = AssetDatabase.LoadAssetAtPath<Texture2D>(texPath);
            if (tex == null)
            {
                Directory.CreateDirectory(KaidoDecals.DecalFolder);
                var t = make();
                File.WriteAllBytes(texPath, t.EncodeToPNG());
                Object.DestroyImmediate(t);
                AssetDatabase.ImportAsset(texPath);
                var imp = (TextureImporter)AssetImporter.GetAtPath(texPath);
                imp.alphaIsTransparency = cutout;
                imp.wrapMode = TextureWrapMode.Repeat;
                imp.mipmapEnabled = true;
                imp.mipMapsPreserveCoverage = cutout;   // 抜きの模様が遠くで細って消えない
                imp.alphaTestReferenceValue = 0.5f;
                imp.anisoLevel = 4;
                imp.textureCompression = TextureImporterCompression.Compressed;
                imp.SaveAndReimport();
                tex = AssetDatabase.LoadAssetAtPath<Texture2D>(texPath);
            }
            if (mat == null) { mat = new Material(Shader.Find("Standard")); AssetDatabase.CreateAsset(mat, matPath); }
            mat.mainTexture = tex;
            mat.color = color;
            mat.SetFloat("_Glossiness", 0.15f);
            if (cutout)
            {
                mat.SetFloat("_Mode", 1f);
                mat.SetOverrideTag("RenderType", "TransparentCutout");
                mat.EnableKeyword("_ALPHATEST_ON");
                mat.SetFloat("_Cutoff", 0.5f);
                mat.renderQueue = 2450;
            }
            EditorUtility.SetDirty(mat);
            return mat;
        }

        static float Noise(int x, int y) { unchecked { uint h = (uint)(x * 374761393 + y * 668265263); h = (h ^ (h >> 13)) * 1274126177u; return (h & 0xffff) / 65535f; } }

        /// <summary>
        /// グレーチング（0.3m 四方、1.25mm/px）: 道路に直角な主部材（ピッチ 30mm、厚 5mm、上面は明るい）と、
        /// 100mm ごとに道路に沿ったねじり棒（太さ 5mm、ねじれの明暗）。間は抜き。
        /// </summary>
        static Texture2D GratingTexture()
        {
            const int N = 240;
            var t = new Texture2D(N, N, TextureFormat.RGBA32, true);
            for (int y = 0; y < N; y++)
                for (int x = 0; x < N; x++)
                {
                    int bx = x % 24, ry = y % 80;
                    bool bar = bx < 4, rod = ry < 4;
                    float g = bar ? (bx == 0 || bx == 3 ? 0.7f : 0.9f) : 0.55f + 0.3f * Mathf.Abs(Mathf.Sin(x * 0.55f));
                    g *= 0.88f + 0.12f * Noise(x / 3, y / 3);
                    t.SetPixel(x, y, new Color(g, g, g, bar || rod ? 1f : 0f));
                }
            t.Apply();
            return t;
        }

        /// <summary>遮音壁のパネル（2m 四方）: 0.5m ごとの横のリブ（谷の影と、すぐ上の明るい縁）と、2m ごとの縦の継ぎ目。</summary>
        static Texture2D SoundWallTexture()
        {
            const int N = 256;
            var t = new Texture2D(N, N, TextureFormat.RGBA32, true);
            for (int y = 0; y < N; y++)
                for (int x = 0; x < N; x++)
                {
                    float r = (y % 64) / 64f;
                    float g = 0.78f + 0.09f * Mathf.Sin(r * Mathf.PI * 2f);
                    if (r < 0.05f) g = 0.42f; else if (r < 0.1f) g = 0.95f;
                    if (x < 2 || x > N - 3) g *= 0.4f;
                    g *= 0.95f + 0.05f * Noise(x, y);
                    t.SetPixel(x, y, new Color(g, g, g, 1f));
                }
            t.Apply();
            return t;
        }

        // ---- 道路照明の光 ----

        public const int LightOff = 0, LightBaked = 1, LightPool = 2;   // 道路照明の「光らせる」（variant）
        public static int LightMode(KaidoNetwork.SideLine r) => Mathf.Clamp(r.variant, LightOff, LightPool);
        const float PoolLift = 0.03f;                 // 光の輪を路面から浮かせる高さ
        const float PoolAlong = 9f, PoolToward = 6f, PoolAway = 3f;   // 光の輪の半径（道路に沿って、車道の中へ、柱の側へ。灯具は車道側へ配光するので横は片寄る）
        public const string LightsChildName = "Road Lights";

        /// <summary>沿道の組み立て台 1 つ（区間 1 本）が持つ、焼き込みのライトと光の輪の位置（道路網のローカル）。</summary>
        public class LampSet
        {
            public readonly List<(Vector3 pos, Vector3 dir, Vector3 fw)> lights = new List<(Vector3, Vector3, Vector3)>();
            public readonly List<(Vector3 c, Vector3 fw, Vector3 rt, Vector3 up)> pools = new List<(Vector3, Vector3, Vector3, Vector3)>();
            public readonly List<(Vector3 g, Vector3 n, Vector3 a, Vector3 u, float size)> mirrors = new List<(Vector3, Vector3, Vector3, Vector3, float)>();   // カーブミラーの鏡（ガラスの中心、向き、面の横・縦の軸、大きさ）
        }
        static readonly System.Runtime.CompilerServices.ConditionalWeakTable<Builder, LampSet> lamps = new System.Runtime.CompilerServices.ConditionalWeakTable<Builder, LampSet>();
        static LampSet LampsOf(Builder b) => lamps.GetOrCreateValue(b);

        /// <summary>組み立て台 b の沿道を作り直す前に、覚えている光を捨てる（Generator が沿道を消すときに呼ぶ）。</summary>
        public static void ForgetLamps(Builder b) { if (b != null) lamps.Remove(b); }

        /// <summary>
        /// 道路網の子「Road Lights」に、焼き込みのスポットライト（灯具ごと、Mode = Baked）と、光の輪のメッシュ（1 つ、静的にしない・影なし）を置き直す。
        /// parts は区間ごとの沿道の組み立て台（作り直さなかった区間の分も覚えている）。どちらも無ければ子を消す。
        /// </summary>
        public static void PlaceLights(KaidoNetwork net, List<Builder> parts)
        {
            var lights = new List<(Vector3 pos, Vector3 dir, Vector3 fw)>();
            var pools = new Builder();
            foreach (var p in parts)
            {
                if (p == null || !lamps.TryGetValue(p, out var set)) continue;
                lights.AddRange(set.lights);
                foreach (var q in set.pools) PoolMesh(pools, q.c, q.fw, q.rt, q.up);
            }
            var t = net.transform.Find(LightsChildName);
            if (t != null)
            {
                foreach (var mf in t.GetComponentsInChildren<MeshFilter>(true))
                    if (mf.sharedMesh != null && !AssetDatabase.Contains(mf.sharedMesh)) Object.DestroyImmediate(mf.sharedMesh);
                if (lights.Count == 0 && pools.v.Count == 0) { Object.DestroyImmediate(t.gameObject); return; }
                for (int i = t.childCount - 1; i >= 0; i--) Object.DestroyImmediate(t.GetChild(i).gameObject);
            }
            else
            {
                if (lights.Count == 0 && pools.v.Count == 0) return;
                t = new GameObject(LightsChildName).transform;
                t.SetParent(net.transform, false);
            }
            for (int i = 0; i < lights.Count; i++)
            {
                var go = new GameObject("Light " + i);
                go.transform.SetParent(t, false);
                go.transform.localPosition = lights[i].pos;
                go.transform.localRotation = Quaternion.LookRotation(lights[i].dir, lights[i].fw);
                var l = go.AddComponent<Light>();
                l.type = LightType.Spot;
                l.lightmapBakeType = LightmapBakeType.Baked;
                l.spotAngle = 125f; l.innerSpotAngle = 70f;   // 灯具の高さ 8m から道幅（片側 6m 程度）を照らす
                l.range = 25f;
                l.intensity = 6f;    // 焼いて確かめた値（灯具の高さ 8m で路面がほどよく明るい）
                l.color = new Color(1f, 0.9f, 0.76f);
                l.shadows = LightShadows.Soft;
            }
            if (pools.v.Count > 0)
            {
                var go = new GameObject("Light Pools");
                go.transform.SetParent(t, false);
                var mesh = pools.ToMesh(net.netId + "_lightpools", true);
                mesh.RecalculateBounds();
                mesh = KaidoGenerator.SaveMesh(net.gameObject.scene, mesh, net.netId + "_lightpools");   // シーンを開き直しても残るようアセットに
                mesh.RecalculateBounds();
                go.AddComponent<MeshFilter>().sharedMesh = mesh;
                var mr = go.AddComponent<MeshRenderer>();
                mr.sharedMaterial = PoolMaterial();
                mr.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
                mr.receiveShadows = false;
                mr.lightProbeUsage = UnityEngine.Rendering.LightProbeUsage.Off;
                mr.reflectionProbeUsage = UnityEngine.Rendering.ReflectionProbeUsage.Off;
            }
        }

        /// <summary>光の輪 1 つ: 中心 c（路面の上）の楕円（道路に沿って PoolAlong、rt（車道の中へ）の向きに PoolToward、逆に PoolAway）の扇。明るさはテクスチャ（中心が明るく外へ減る）。</summary>
        static void PoolMesh(Builder b, Vector3 c, Vector3 fw, Vector3 rt, Vector3 up)
        {
            const int N = 32;
            int ci = b.Add(c, up, new Vector2(0.5f, 0.5f));
            int ring = b.v.Count;
            for (int k = 0; k < N; k++)
            {
                float a = k * Mathf.PI * 2f / N, cs = Mathf.Cos(a), sn = Mathf.Sin(a);
                b.Add(c + fw * (cs * PoolAlong) + rt * (sn * (sn > 0f ? PoolToward : PoolAway)), up, new Vector2(0.5f + 0.5f * cs, 0.5f + 0.5f * sn));
            }
            for (int k = 0; k < N; k++) b.Tri(ci, ring + k, ring + (k + 1) % N, up, 0);
        }

        /// <summary>灯具の下面の発光マテリアル（Standard、Emission。焼き込みでは光を出す: BakedEmissive）。</summary>
        static Material LampMaterial()
        {
            string path = KaidoDecals.DecalFolder + "/Roadside_LampEmission.mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat != null) return mat;
            Directory.CreateDirectory(KaidoDecals.DecalFolder);
            mat = new Material(Shader.Find("Standard")) { color = new Color(1f, 0.96f, 0.86f) };
            mat.EnableKeyword("_EMISSION");
            mat.SetColor("_EmissionColor", new Color(1f, 0.9f, 0.72f) * 4f);
            mat.globalIlluminationFlags = MaterialGlobalIlluminationFlags.BakedEmissive;
            AssetDatabase.CreateAsset(mat, path);
            return mat;
        }

        /// <summary>光の輪のマテリアル（Kaido/Shaders/KaidoLightPool: 加算、ZWrite なし、霧で消える）と、その明るさのテクスチャ。</summary>
        static Material PoolMaterial()
        {
            string path = KaidoDecals.DecalFolder + "/Roadside_LightPool.mat", texPath = KaidoDecals.DecalFolder + "/LightPool.png";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat != null && mat.mainTexture != null) return mat;
            var tex = AssetDatabase.LoadAssetAtPath<Texture2D>(texPath);
            if (tex == null)
            {
                Directory.CreateDirectory(KaidoDecals.DecalFolder);
                // 灯具の真下が明るく外へ減る（点光源の路面照度 ∝ cos³ を、縁で 0 になるように）
                const int N = 128;
                var t = new Texture2D(N, N, TextureFormat.RGBA32, false);
                for (int y = 0; y < N; y++)
                    for (int x = 0; x < N; x++)
                    {
                        float u = (x + 0.5f) / N * 2f - 1f, v = (y + 0.5f) / N * 2f - 1f, rr = Mathf.Sqrt(u * u + v * v);
                        float k = 1f / Mathf.Pow(1f + rr * rr * 1.6f, 1.5f);
                        float g = Mathf.Clamp01((k - 0.2f) / 0.8f) * Mathf.Clamp01((1f - rr) * 6f);
                        t.SetPixel(x, y, new Color(g, g, g, 1f));
                    }
                t.Apply();
                File.WriteAllBytes(texPath, t.EncodeToPNG());
                Object.DestroyImmediate(t);
                AssetDatabase.ImportAsset(texPath);
                var imp = (TextureImporter)AssetImporter.GetAtPath(texPath);
                imp.wrapMode = TextureWrapMode.Clamp;
                imp.sRGBTexture = false;
                imp.SaveAndReimport();
                tex = AssetDatabase.LoadAssetAtPath<Texture2D>(texPath);
            }
            if (mat == null)
            {
                mat = new Material(Shader.Find("KaidoFX/Light Pool"));
                AssetDatabase.CreateAsset(mat, path);
            }
            mat.mainTexture = tex;
            EditorUtility.SetDirty(mat);
            return mat;
        }

        // ---- カーブミラーの鏡（道路網の子「Curve Mirrors」に、鏡 1 枚ごとに GameObject「Mirror」） ----

        public const string MirrorsChildName = "Curve Mirrors";

        /// <summary>
        /// 道路網の子「Curve Mirrors」に、鏡 1 枚ごとに「Mirror」を置き直す（静的にしない・影なし）。
        /// LODGroup: 近い所（LOD0、画面の高さの比が下の値より大きい）は平らな円板（VRChat の鏡のコンポーネントが付く、SDK が無ければ何も付けない）、
        /// 遠い所（LOD1）は凸面、0.002 より遠くは描かない。LOD0 の切り替えは 0.8m の鏡が size m 先に見える割合。
        /// </summary>
        public static void PlaceMirrors(KaidoNetwork net, List<Builder> parts)
        {
            var spots = new List<(Vector3 g, Vector3 n, Vector3 a, Vector3 u, float size)>();
            foreach (var p in parts)
                if (p != null && lamps.TryGetValue(p, out var set)) spots.AddRange(set.mirrors);
            var t = net.transform.Find(MirrorsChildName);
            if (t != null)
            {
                foreach (var mf in t.GetComponentsInChildren<MeshFilter>(true))
                    if (mf.sharedMesh != null && !AssetDatabase.Contains(mf.sharedMesh)) Object.DestroyImmediate(mf.sharedMesh);
                if (spots.Count == 0) { Object.DestroyImmediate(t.gameObject); return; }
                for (int i = t.childCount - 1; i >= 0; i--) Object.DestroyImmediate(t.GetChild(i).gameObject);
            }
            else
            {
                if (spots.Count == 0) return;
                t = new GameObject(MirrorsChildName).transform;
                t.SetParent(net.transform, false);
            }
            var mat = MirrorMaterial();
            var vrc = System.Type.GetType("VRC.SDK3.Components.VRCMirrorReflection, VRC.SDK3");   // SDK が無ければ null（何も足さない）
            int mi = 0;
            foreach (var s in spots)
            {
                var go = new GameObject("Mirror");
                go.transform.SetParent(t, false);
                var flatB = new Builder();
                Disc(flatB, s.g, s.n, MirrorGlassR, 24, 0);
                var convB = new Builder();
                ConvexGlass(convB, s.g, s.n, s.a, s.u, MirrorGlassR, MirrorBowl, 24);
                var flat = MirrorPart(go.transform, "Flat", Saved(net, flatB.ToMesh(net.netId + "_mirror_flat_" + mi, true)), mat);
                var convex = MirrorPart(go.transform, "Convex", Saved(net, convB.ToMesh(net.netId + "_mirror_convex_" + mi, true)), mat);
                mi++;
                if (vrc != null) flat.gameObject.AddComponent(vrc);
                float lod0 = Mathf.Clamp(2f * MirrorGlassR / (2f * s.size * Mathf.Tan(30f * Mathf.Deg2Rad)), 0.003f, 1f);
                var lg = go.AddComponent<LODGroup>();
                lg.SetLODs(new[] { new LOD(lod0, new Renderer[] { flat }), new LOD(0.002f, new Renderer[] { convex }) });
                lg.RecalculateBounds();
            }
        }

        /// <summary>シーンを開き直しても残るよう、鏡のメッシュをアセットにする（道路本体と同じ置き場所）。</summary>
        static Mesh Saved(KaidoNetwork net, Mesh mesh) { mesh.RecalculateBounds(); return KaidoGenerator.SaveMesh(net.gameObject.scene, mesh, mesh.name); }

        static MeshRenderer MirrorPart(Transform parent, string name, Mesh mesh, Material mat)
        {
            mesh.RecalculateBounds();
            var go = new GameObject(name);
            go.transform.SetParent(parent, false);
            go.AddComponent<MeshFilter>().sharedMesh = mesh;
            var mr = go.AddComponent<MeshRenderer>();
            mr.sharedMaterial = mat;
            mr.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            mr.receiveShadows = false;
            return mr;
        }

        /// <summary>凸面の鏡: 縁（半径 R、面 g）から中心が bowl だけ n 側へふくらむ球面の一部。count 分割、輪は 4 つ。法線は球の法線（頂点共有）。</summary>
        static void ConvexGlass(Builder b, Vector3 g, Vector3 n, Vector3 a, Vector3 u, float R, float bowl, int count)
        {
            const int Rings = 4;
            float Rs = (R * R + bowl * bowl) / (2f * bowl);   // 球の半径
            Vector3 sc = g + n * (bowl - Rs);                 // 球の中心（鏡の裏側）
            int ci = b.Add(g + n * bowl, n, new Vector2(0.5f, 0.5f));
            int first = b.v.Count;
            for (int ring = 1; ring <= Rings; ring++)
            {
                float rho = R * ring / Rings;
                for (int k = 0; k < count; k++)
                {
                    float t = k * Mathf.PI * 2f / count;
                    Vector3 d = a * Mathf.Cos(t) + u * Mathf.Sin(t);
                    Vector3 p = g + n * (bowl - (Rs - Mathf.Sqrt(Rs * Rs - rho * rho))) + d * rho;
                    float ur = 0.5f * ring / Rings;
                    b.Add(p, (p - sc).normalized, new Vector2(0.5f + ur * Mathf.Cos(t), 0.5f + ur * Mathf.Sin(t)));
                }
            }
            for (int k = 0; k < count; k++)
            {
                int k1 = (k + 1) % count;
                b.Tri(ci, first + k, first + k1, n);
                for (int ring = 1; ring < Rings; ring++)
                {
                    int r1 = first + (ring - 1) * count, r2 = r1 + count;
                    b.Quad(r1 + k, r2 + k, r2 + k1, r1 + k1, n);
                }
            }
        }

        /// <summary>鏡の面のマテリアル（Standard、金属 1・滑らかさ 0.97、少し暗い銀）。KaidoData に 1 つだけ作り、全部の鏡で共有する。</summary>
        static Material MirrorMaterial()
        {
            string path = KaidoDecals.DecalFolder + "/CurveMirror.mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat != null) return mat;
            Directory.CreateDirectory(KaidoDecals.DecalFolder);
            mat = new Material(Shader.Find("Standard")) { color = new Color(0.78f, 0.8f, 0.82f) };
            mat.SetFloat("_Metallic", 0.85f);   // 1 だと映り込みの無いワールドで真っ黒になる
            mat.SetFloat("_Glossiness", 0.97f);
            AssetDatabase.CreateAsset(mat, path);
            return mat;
        }

        // ---- 線形誘導標 ----

        /// <summary>
        /// 線形誘導標: 急カーブの外側に、縦長の板（幅 0.4 × 高さ 0.6、下端 0.9m）に「>」を 1 つ描いたものを 1 本の柱（φ60.5）に付けて、
        /// カーブに沿って等間隔に並べる。急カーブ = 曲率半径が区間の速度の最小曲線半径の 1.5 倍より小さく、外側がこの線の側の所
        /// （前後 3m の 3 点の外接円、2m おき。長さ 4m 以上・曲がる角度 15° 以上）。間隔 = 2.1√R（5〜30m。R40 で 13m、運転席から 3〜4 枚見える）、
        /// 1 か所に 3 枚以上。「>」は隣の車線の車の進む向き（左側通行。一方通行はその向き）＝カーブの曲がる向き。
        /// 同じ側・同じ層に防護柵があれば、柱は柵の裏（外）に立て、板の下端を柵の上端より 12cm 上にする。色は変種（ChevronTexture）。
        /// </summary>
        static void Chevrons(Builder b, KaidoNetwork net, List<Sample> strip, KaidoNetwork.SideLine r, float from, float to, float lat, int sgn, int sub, List<Material> mats)
        {
            var sp = net.splineContainer.Splines[r.spline];
            float len = sp.GetLength();
            float rMax = ChevronRadius(KaidoSpeed.Resolve(net, r.spline));
            const float Step = 2f, Half = 3f;
            Vector2 At(float d)
            {
                float t = sp.ConvertIndexUnit(Mathf.Clamp(d, 0f, len), PathIndexUnit.Distance, PathIndexUnit.Normalized);
                Vector3 p = (Vector3)sp.EvaluatePosition(t);
                return new Vector2(p.x, p.z);
            }
            // 急カーブの外側の範囲（距離、半径の和と数、曲がる角度）
            var secs = new List<(float a, float b, float rSum, int n, float turn)>();
            float sa = -1f, rs = 0f, turn = 0f; int cnt = 0;
            for (float d = from; ; d += Step)
            {
                bool end = d > to + 1e-3f;
                bool hit = false; float rad = 0f;
                if (!end)
                {
                    Vector2 p0 = At(d - Half), p1 = At(d), p2 = At(d + Half);
                    Vector2 u = p1 - p0, v = p2 - p1;
                    float ang = Vector2.Angle(u, v) * Mathf.Deg2Rad;
                    if (ang > 1e-4f)
                    {
                        rad = (u.magnitude + v.magnitude) * 0.5f / ang;
                        bool right = u.x * v.y - u.y * v.x < 0f;   // XZ（左手系）で右に曲がる
                        hit = rad < rMax && right == r.left;        // 右に曲がるなら外側は左
                    }
                }
                if (hit) { if (sa < 0f) { sa = d; rs = 0f; cnt = 0; turn = 0f; } rs += rad; cnt++; turn += Step / rad; }
                else if (sa >= 0f)
                {
                    float e = Mathf.Min(d - Step, to);
                    if (e - sa >= 4f && turn >= 15f * Mathf.Deg2Rad) secs.Add((sa, e, rs, cnt, turn));
                    sa = -1f;
                }
                if (end) break;
            }
            if (secs.Count == 0) return;
            int pole = sub;
            int back = mats != null ? SubOf(mats, MaterialFor(new Color(0.45f, 0.46f, 0.46f))) : sub;
            int kind = Mathf.Clamp(r.variant, 0, 2);
            int psub = mats != null ? SubOf(mats, DetailMaterial("Chevron" + kind, Color.white, false, () => ChevronTexture(kind))) : sub;
            int ow = KaidoMarkings.OneWayDir(net.SegmentOneWay(r.spline));
            float dir = ow != 0 ? ow : (r.left ? 1f : -1f);
            const float W = 0.2f, H = 0.3f, PoleR = 0.03f;
            foreach (var s in secs)
            {
                float R = s.rSum / Mathf.Max(1, s.n);
                float gap = Mathf.Clamp(2.1f * Mathf.Sqrt(R), 5f, 30f);
                int n = Mathf.Max(3, Mathf.FloorToInt((s.b - s.a) / gap) + 1);
                for (int k = 0; k < n; k++)
                {
                    float d = Mathf.Lerp(s.a, s.b, k / (float)(n - 1));
                    // 同じ側・同じ層の防護柵の裏に立て、板を柵より上に
                    float x = 0.35f, bottom = 0.9f;
                    foreach (var o in net.sideLines)
                    {
                        if (o == null || o.spline != r.spline || o.left != r.left || o.layer != r.layer) continue;
                        float top = BarrierTop(o);
                        if (top <= 0f || d < Mathf.Min(o.from, o.to) * len - 0.5f || d > Mathf.Max(o.from, o.to) * len + 0.5f) continue;
                        x = Mathf.Max(x, o.offset - r.offset + Mathf.Max(0f, KaidoSideLines.Footprint(o)) + 0.2f);
                        bottom = Mathf.Max(bottom, top + 0.12f);
                    }
                    KaidoMeshBuilder.Interpolate(strip, d, out var pos, out var fwd, out var right, out _);
                    Vector3 f = fwd; f.y = 0f; f.Normalize();
                    Vector3 rt = right; rt.y = 0f; rt.Normalize();
                    Vector3 outw = rt * sgn;
                    Vector3 foot = pos + right * (lat + sgn * x);
                    Pole(b, strip, d, lat, sgn, x, PoleR, Base, bottom + 2f * H + 0.03f, 8, pole, true);
                    // 板: 柱の車道側。表 = 車道へ向け、u = 「>」の向き
                    Vector3 arrow = f * dir;
                    Vector3 c = foot + Vector3.up * (bottom + H) - outw * (PoleR + 0.012f);
                    b.Quad(c - arrow * W - Vector3.up * H, c - arrow * W + Vector3.up * H, c + arrow * W + Vector3.up * H, c + arrow * W - Vector3.up * H, -outw, psub);
                    Vector3 cb = c + outw * 0.004f;
                    b.Quad(cb - arrow * W - Vector3.up * H, cb - arrow * W + Vector3.up * H, cb + arrow * W + Vector3.up * H, cb + arrow * W - Vector3.up * H, outw, back);
                    // 柱に留める金具（上下 2 つ）
                    foreach (float yy in new[] { bottom + 0.12f, bottom + 2f * H - 0.12f })
                        BoxAt(b, foot + Vector3.up * yy - outw * (PoleR * 0.5f + 0.004f), outw, Vector3.up, f, new Vector3(PoleR * 0.5f + 0.004f, 0.02f, 0.045f), back);
                }
            }
        }

        /// <summary>線形誘導標を置く曲率半径の上限: 区間の速度の最小曲線半径（道路構造令）の 1.5 倍。</summary>
        static float ChevronRadius(int kmh)
        {
            var v = new[] { 20f, 30f, 40f, 50f, 60f, 80f, 100f, 120f };
            var rr = new[] { 15f, 30f, 60f, 100f, 150f, 280f, 460f, 710f };
            float r = rr[rr.Length - 1];
            if (kmh <= v[0]) r = rr[0];
            else for (int i = 0; i + 1 < v.Length; i++) if (kmh <= v[i + 1]) { r = Mathf.Lerp(rr[i], rr[i + 1], (kmh - v[i]) / (v[i + 1] - v[i])); break; }
            return r * 1.5f;
        }

        /// <summary>防護柵の上端の高さ（路面から）。防護柵でなければ 0。</summary>
        static float BarrierTop(KaidoNetwork.SideLine o)
        {
            switch (o.type)
            {
                case RT.Guardrail: return 0.775f;
                case RT.GuardPipe: return 0.75f;
                case RT.GuardCable: return CableTop(CableCount(o)) + 0.05f;
                case RT.BoxBeam: return 0.8f;
                case RT.WoodRail: return 0.85f;
                case RT.BridgeRail: return 1.12f;
                case RT.ConcreteWall: return o.size > 0f ? o.size : 0.9f;
                default: return 0f;
            }
        }

        /// <summary>色ごとの単色マテリアル（Decals/Roadside_RRGGBB[_Toon].mat、Kaido のシェーダー）。テクスチャを使わないのでビルド容量はほぼ増えない。</summary>
        public static Material MaterialFor(Color c)
        {
            bool toon = CurrentStyle == KaidoNetwork.Style.Toon;
            string hex = ColorUtility.ToHtmlStringRGB(c);
            string path = KaidoDecals.DecalFolder + "/Roadside_" + hex + (toon ? "_Toon" : "") + ".mat";
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            var shader = KaidoPresets.StyleShader(CurrentStyle);
            if (mat != null)
            {
                if (mat.shader != shader) { mat.shader = shader; mat.color = c; EditorUtility.SetDirty(mat); }
                return mat;
            }
            Directory.CreateDirectory(KaidoDecals.DecalFolder);
            mat = new Material(shader) { color = c };
            mat.SetFloat("_Glossiness", 0.25f);
            mat.SetFloat("_Variation", 0.1f);
            AssetDatabase.CreateAsset(mat, path);
            return mat;
        }
    }
}
