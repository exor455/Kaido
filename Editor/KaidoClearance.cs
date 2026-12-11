using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Splines;
using Sample = KaidoTool.Editor.KaidoMeshBuilder.Sample;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 近すぎて帯が重なる 2 本の道: 重なりの中間の線で両方の車道の帯を切る（間が仕切りの幅 Gap より狭いだけの所も、中間の線まで広げて突き合わせる）。
    /// 相手にするのは、自分の帯（両端の切り詰め＝交差点の口の間）に、ほかの区間の帯（中心線は端から端まで。口の先は交差点の面）が
    /// 同じ高さ（上下 GradeSep.Clearance/2 未満）で向きの差 Cross 未満で横から重なる所だけ（交差点でつながる枝どうしは切り詰めで重ならない。
    /// 継ぎ目の向こうの続きは中心線が自分の中心線と交わる所で外れる。立体交差は高さで外れる）。
    /// 縁はバスベイと同じ Sample.bayL / bayR に負の値（内へ）で書くので、路面・当たり判定・外側線・沿道・欄干が同じ縁に付いて動く。
    /// 2 本とも互いの元の半幅から同じ中間の線を求めるので、切った縁どうしが突き合う。交差点の面のある口では、停止線・横断歩道の先から Fade で全幅に戻す（面・標示は全幅で作る）。
    /// 縁を切った所の、その側の沿道は作らない（Open。縁の向こうは相手の車道）。代わりに切った縁に沿って中央の仕切り（橋の中央の壁と同じ断面）を
    /// 1 本置き（Divider。番号の小さい方の区間が置く）、段と継ぎ目を覆う。橋の桁も切った側は縁で止める。
    /// 仕切りは口で全幅に戻す前の中間の線（Middle）に沿わせ、標示の無い枝 2 本の継ぎ目の面の上も切り口から継ぎ目まで続ける（面は全幅なので、2 本の面の段を覆う）。
    /// </summary>
    public static class KaidoClearance
    {
        const float Step = 2f;                     // 区間に沿って調べる間隔
        const float Cross = 35f;                   // 向きの差がこれ以上なら相手にしない（交差点の枝どうし。切り詰めで重ならない）
        const float MinHalf = 1f;                  // 切った半幅の下限（ほぼ同じ所に引いた 2 本で帯が消えない）
        const float Eps = 0.01f;
        const float Gap = 0.3f;                    // 2 本の帯の間がこれ（中央の仕切りの幅）より狭ければ、縁を中間の線へ広げて突き合わせる
        const float Fade = 6f;                     // 交差点の面のある口の停止線・横断歩道の手前で全幅に戻す長さ

        class Line { public float[] d, half; public Vector3[] p, f; public Bounds box; }
        class Profile { public float[] d, l, r, mL, mR, oL, oR, wL, wR; public bool extStart, extEnd; public Vector3[] joint = { Nan, Nan, Nan, Nan }; }   // l / r: 左・右の縁を内へ寄せる量（負なら外へ広げる）。mL / mR: 口で戻す前（中間の線）。extStart / extEnd: 仕切りをその端の継ぎ目の面の上へ延ばす。joint: その先の継ぎ目の点（左の始点・左の終点・右の始点・右の終点。無ければ NaN）oL / oR: 1 = 帯が重なるか間が Gap 未満（沿道を作らない所。口で戻す前）。wL / wR: 1 = 中央の仕切りをこの区間が置く

        static readonly Vector3 Nan = new Vector3(float.NaN, float.NaN, float.NaN);
        static readonly Dictionary<KaidoNetwork, Profile[]> profiles = new Dictionary<KaidoNetwork, Profile[]>();

        /// <summary>確認用: true にすると何もしない（直す前と比べるため）。</summary>
        public static bool Off;

        /// <summary>生成の初め（切り詰めが決まった後）: 全区間の縁を寄せる量を求める。</summary>
        public static void Set(KaidoNetwork net, List<KaidoNodes.Geometry> geoms, KaidoGenerator.SplineInfo[] infos)
        {
            profiles.Remove(net);
            var gone = new List<KaidoNetwork>();
            foreach (var k in profiles.Keys) if (k == null) gone.Add(k);
            foreach (var k in gone) profiles.Remove(k);
            if (Off) return;
            var sps = net.splineContainer.Splines;
            int count = sps.Count;
            var lines = new Line[count];   // 自分: 切り詰めの間（帯のある所）
            var whole = new Line[count];   // 相手: 端から端まで（交差点の面の中も。口の近くでも相手の中心線との中間で切る）
            float maxHalf = 0f;
            Line Make(KaidoNetwork nt, Spline sp, int i, float len, float a, float b)
            {
                int n = Mathf.Max(1, Mathf.CeilToInt((b - a) / Step));
                var ln = new Line { d = new float[n + 1], half = new float[n + 1], p = new Vector3[n + 1], f = new Vector3[n + 1] };
                for (int k = 0; k <= n; k++)
                {
                    float d = Mathf.Lerp(a, b, k / (float)n);
                    float t = sp.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Normalized);
                    sp.Evaluate(t, out var p, out var tg, out _);
                    Vector3 f = (Vector3)tg; f.y = 0f;
                    ln.d[k] = d; ln.p[k] = (Vector3)p; ln.f[k] = f.sqrMagnitude > 1e-8f ? f.normalized : Vector3.forward;
                    ln.half[k] = nt.SegmentWidthAt(i, len > 0f ? d / len : 0f) * 0.5f;
                    maxHalf = Mathf.Max(maxHalf, ln.half[k]);
                }
                var box = new Bounds(ln.p[0], Vector3.zero);
                foreach (var p in ln.p) box.Encapsulate(p);
                ln.box = box;
                return ln;
            }
            for (int i = 0; i < count; i++)
            {
                var sp = sps[i];
                if (sp.Count < 2 || i >= infos.Length || infos[i] == null) continue;
                float len = sp.GetLength(), a = infos[i].startTrim, b = len - infos[i].endTrim;
                if (len < 0.5f) continue;
                whole[i] = Make(net, sp, i, len, 0f, len);
                if (b - a >= 0.5f) lines[i] = Make(net, sp, i, len, a, b);
            }
            var res = new Profile[count];
            float vert = KaidoGradeSep.Clearance * 0.5f;
            for (int i = 0; i < count; i++)
            {
                var A = lines[i];
                if (A == null) continue;
                int n = A.d.Length;
                float[] L = null, R = null, NL = null, NR = null, WL = null, WR = null;   // NL / NR: 帯が重なるか間が Gap 未満の所（1。沿道を作らない）。WL / WR: 仕切りを置く側（番号の小さい方の区間が置く）
                for (int j = 0; j < count; j++)
                {
                    var B = whole[j];
                    if (j == i || B == null) continue;
                    float reach = maxHalf * 2f;
                    if (A.box.min.x - reach > B.box.max.x || B.box.min.x - reach > A.box.max.x || A.box.min.z - reach > B.box.max.z || B.box.min.z - reach > A.box.max.z) continue;
                    for (int k = 0; k < n; k++)
                    {
                        Vector3 p = A.p[k], f = A.f[k], r = Vector3.Cross(Vector3.up, f);
                        float hi = A.half[k];
                        for (int m = 0; m + 1 < B.p.Length; m++)
                        {
                            Vector3 q0 = B.p[m], q1 = B.p[m + 1];
                            // 横の線 p + r*t と相手の中心線の線分 q0 + e*s の交点（水平）
                            Vector2 e = new Vector2(q1.x - q0.x, q1.z - q0.z), rr = new Vector2(r.x, r.z), w = new Vector2(q0.x - p.x, q0.z - p.z);
                            float den = rr.x * e.y - rr.y * e.x;
                            if (Mathf.Abs(den) < 1e-6f) continue;
                            float t = (w.x * e.y - w.y * e.x) / den, s = (w.x * rr.y - w.y * rr.x) / den;
                            if (s < 0f || s > 1f || Mathf.Abs(t) > hi + maxHalf) continue;
                            Vector3 q = Vector3.Lerp(q0, q1, s);
                            if (Mathf.Abs(q.y - p.y) >= vert) continue;   // 立体交差（上下に離れた道）
                            float cos = Mathf.Abs(Vector2.Dot(new Vector2(f.x, f.z), e.normalized));
                            if (Mathf.Acos(Mathf.Clamp01(cos)) * Mathf.Rad2Deg >= Cross) continue;
                            float hj = Mathf.Lerp(B.half[m], B.half[m + 1], s), T = Mathf.Abs(t);
                            if (T * cos < MinHalf) continue;   // 相手の中心線が自分の中心線のすぐそば（継ぎ目の向こうの続き・同じ所に引いた道）は横の相手ではない
                            float over = hi + hj / cos - T;   // 横の線の上での 2 本の帯の重なりの幅（負なら間の隙間。相手の中心線が自分の帯の中でも同じ）
                            if (over <= -Gap) continue;
                            // 重なる・隙間が仕切りの幅より狭い: 両方の縁を、2 本の縁から同じだけ離れた線（自分の中心線から u の所。u - hi = (T - u)·cos - hj）へ
                            // （向きの差があっても相手から見た同じ線と一致する。平行なら重なりの真ん中。隙間なら外へ広げて突き合わせる）
                            float cut = Mathf.Min((cos * (hi - T) + hj) / (1f + cos), hi - Mathf.Min(hi, MinHalf));
                            ref float[] C = ref (t > 0f ? ref R : ref L);
                            ref float[] N = ref (t > 0f ? ref NR : ref NL);
                            ref float[] W = ref (t > 0f ? ref WR : ref WL);
                            if (C == null) { C = new float[n]; for (int z = 0; z < n; z++) C[z] = float.NegativeInfinity; }
                            if (N == null) N = new float[n];
                            C[k] = Mathf.Max(C[k], cut); N[k] = 1f;
                            if (i < j) { if (W == null) W = new float[n]; W[k] = 1f; }
                        }
                    }
                }
                if (L == null && R == null) continue;
                foreach (var C in new[] { L, R }) if (C != null) for (int z = 0; z < n; z++) if (float.IsNegativeInfinity(C[z])) C[z] = 0f;
                // 交差点の面のある口（切り詰めのある端）・横断歩道や停止線のある端では全幅に戻して渡す（面は枝の全幅の端から作るので、寄せたままだと口で面と段・隙間になる）
                float[] OL = NL ?? new float[n], OR = NR ?? new float[n];
                float[] ML = L != null ? (float[])L.Clone() : new float[n], MR = R != null ? (float[])R.Clone() : new float[n];
                // 戻し終わるのは口から停止線・横断歩道の先まで（その標示と交差点の面は全幅で作る）
                var x = net.intersection;
                float Hold(KaidoMarkings.EndMarks e, float markTrim) => markTrim + (e.crosswalk ? x.crosswalkInset + x.crosswalkLength : 0f) + (e.stopLine ? x.stopLineGap + x.stopLineWidth : 0f);
                // 枝 2 本の継ぎ目でも、横断歩道・停止線のある端は同じ（仕切りが横断歩道を横切らない）
                bool HasFace(float trim, KaidoMarkings.EndMarks e) => trim > 0.01f || e.crosswalk || e.stopLine;
                float a0 = HasFace(infos[i].startTrim, infos[i].start) ? Hold(infos[i].start, infos[i].startMarkTrim) : float.NegativeInfinity;
                float b0 = HasFace(infos[i].endTrim, infos[i].end) ? sps[i].GetLength() - Hold(infos[i].end, infos[i].endMarkTrim) : float.PositiveInfinity;
                // 中央の仕切りが止まるのは横断歩道・停止線の所だけ（標示の無い継ぎ目・口では縁が全幅に戻っても続ける）
                float a1 = infos[i].start.crosswalk || infos[i].start.stopLine ? a0 : float.NegativeInfinity;
                float b1 = infos[i].end.crosswalk || infos[i].end.stopLine ? b0 : float.PositiveInfinity;
                for (int k = 0; k < n; k++)
                {
                    float u = Mathf.Clamp01(Mathf.Min(A.d[k] - a0, b0 - A.d[k]) / Fade), g = u * u * (3f - 2f * u);
                    if (L != null) L[k] *= g;
                    if (R != null) R[k] *= g;
                    if (A.d[k] <= a1 || A.d[k] >= b1) { if (WL != null) WL[k] = 0f; if (WR != null) WR[k] = 0f; }
                }
                // 標示の無い枝 2 本の継ぎ目の面（切り詰めのある端）: 面は全幅で作るので、2 本の面の間の段は仕切りを面の上へ延ばして覆う
                bool Ext(float trim, KaidoMarkings.EndMarks e) => trim > 0.01f && !e.junction && !e.crosswalk && !e.stopLine;
                res[i] = new Profile { d = A.d, l = L ?? new float[n], r = R ?? new float[n], mL = ML, mR = MR, oL = OL, oR = OR, wL = WL ?? new float[n], wR = WR ?? new float[n],
                    extStart = Ext(infos[i].startTrim, infos[i].start), extEnd = Ext(infos[i].endTrim, infos[i].end) };
                int at = 0; float most = 0f;
                for (int k = 0; k < n; k++) { float c = Mathf.Max(L != null ? Mathf.Abs(L[k]) : 0f, R != null ? Mathf.Abs(R[k]) : 0f); if (c > most) { most = c; at = k; } }
                KaidoDiag.Hit("road.clearance", A.p[at]);   // いちばん寄せた所
            }
            // 標示の無い枝 2 本の継ぎ目の面: 両方の枝の仕切りが面の上で落ち合う点（それぞれの端の中間の線の点の真ん中）
            if (geoms != null)
                foreach (var g in geoms)
                {
                    if (g == null || g.approaches.Count != 2 || !g.throughMode) continue;
                    var A = g.approaches[0]; var B = g.approaches[1];
                    foreach (bool left in new[] { true, false })
                    {
                        if (!EndMid(net, res, A.arm.spline, A.arm.end, left, true, out var ea)) continue;
                        // 相手の枝の、ea に近い側の中間の線の点（向きが逆なら左右も逆）
                        Vector3 eb = Nan; bool bl = false; float best = float.MaxValue;
                        foreach (bool l2 in new[] { true, false })
                            if (EndMid(net, res, B.arm.spline, B.arm.end, l2, false, out var q) && (q - ea).sqrMagnitude < best) { best = (q - ea).sqrMagnitude; eb = q; bl = l2; }
                        bool hasB = !float.IsNaN(eb.x) && best < 1f;
                        Vector3 j = hasB ? (ea + eb) * 0.5f : ea;
                        res[A.arm.spline].joint[(left ? 0 : 2) + (A.arm.end ? 1 : 0)] = j;
                        if (hasB && res[B.arm.spline] != null && (B.arm.end ? res[B.arm.spline].extEnd : res[B.arm.spline].extStart)) res[B.arm.spline].joint[(bl ? 0 : 2) + (B.arm.end ? 1 : 0)] = j;
                    }
                    // B だけが置く側
                    foreach (bool left in new[] { true, false })
                    {
                        var pb = res[B.arm.spline];
                        if (pb == null || !float.IsNaN(pb.joint[(left ? 0 : 2) + (B.arm.end ? 1 : 0)].x)) continue;
                        if (EndMid(net, res, B.arm.spline, B.arm.end, left, true, out var eb2)) pb.joint[(left ? 0 : 2) + (B.arm.end ? 1 : 0)] = eb2;
                    }
                }
            profiles[net] = res;
        }

        // 区間 spline の端（end）の、left の側の中間の線の点（スプラインの端の点から横へ）。need なら仕切りを面の上へ延ばす端で、端の点で仕切りを置く側だけ
        static bool EndMid(KaidoNetwork net, Profile[] res, int spline, bool end, bool left, bool need, out Vector3 p)
        {
            p = Nan;
            var pr = spline >= 0 && spline < res.Length ? res[spline] : null;
            if (pr == null) return false;
            int k = end ? pr.d.Length - 1 : 0;
            if (need && (!(end ? pr.extEnd : pr.extStart) || (left ? pr.wL : pr.wR)[k] <= 0f)) return false;
            float c = (left ? pr.mL : pr.mR)[k];
            if (!need && Mathf.Abs(c) <= Eps && (left ? pr.oL : pr.oR)[k] <= 0f) return false;
            var sp = net.splineContainer.Splines[spline];
            sp.Evaluate(end ? 1f : 0f, out var pos, out var tg, out _);
            Vector3 f = (Vector3)tg; f.y = 0f; f = f.sqrMagnitude > 1e-8f ? f.normalized : Vector3.forward;
            float half = net.SegmentWidthAt(spline, end ? 1f : 0f) * 0.5f - c;
            p = (Vector3)pos + Vector3.Cross(Vector3.up, f) * (left ? -half : half);
            return true;
        }

        /// <summary>
        /// 区間 spline の端（end）が標示の無い枝 2 本の継ぎ目の面で、left の側の仕切りを面の上へ延ばすなら、その先の落ち合う点（区間のローカル）。
        /// 切り口の仕切りの端からこの点まで真っ直ぐに置く（相手の枝の仕切りも同じ点へ来る）。
        /// </summary>
        public static bool Joint(KaidoNetwork net, int spline, bool left, bool end, out Vector3 j)
        {
            var p = Get(net, spline);
            j = p != null ? p.joint[(left ? 0 : 2) + (end ? 1 : 0)] : Nan;
            return !float.IsNaN(j.x);
        }

        static Profile Get(KaidoNetwork net, int spline)
            => net != null && profiles.TryGetValue(net, out var ps) && ps != null && spline >= 0 && spline < ps.Length ? ps[spline] : null;

        /// <summary>作り直しの判定用: 区間の縁を寄せる量（相手の区間が動けばこれが変わる）。</summary>
        public static string Sig(KaidoNetwork net, int spline)
        {
            var p = Get(net, spline);
            if (p == null) return "";
            var sb = new System.Text.StringBuilder("|C");
            for (int k = 0; k < p.d.Length; k++)
                if (p.oL[k] > 0f || p.oR[k] > 0f) sb.Append(k).Append(':').Append(Mathf.RoundToInt(p.l[k] * 1000f)).Append(',').Append(Mathf.RoundToInt(p.r[k] * 1000f)).Append(',').Append(Mathf.RoundToInt(p.oL[k] * 1000f)).Append(',').Append(Mathf.RoundToInt(p.oR[k] * 1000f)).Append(';');
            return sb.ToString();
        }

        /// <summary>区間 spline のストリップの縁を寄せる（寄せる所には調べた間隔で分割点を足す）。middle なら口で全幅に戻す前の中間の線へ（中央の仕切り用）。</summary>
        public static void Apply(KaidoNetwork net, int spline, List<Sample> strip, bool middle = false)
        {
            var p = Get(net, spline);
            if (p == null || strip == null || strip.Count < 2) return;
            int n = p.d.Length;
            for (int k = 0; k < n; k++)
            {
                bool near = false;
                for (int m = Mathf.Max(0, k - 1); m <= Mathf.Min(n - 1, k + 1); m++) near |= middle ? p.mL[m] != 0f || p.mR[m] != 0f : p.l[m] != 0f || p.r[m] != 0f;
                if (near) KaidoBusBays.Insert(strip, p.d[k]);
            }
            for (int k = 0; k < strip.Count; k++)
            {
                var s = strip[k];
                At(p.d, middle ? p.mL : p.l, middle ? p.mR : p.r, s.distance, out float l, out float r);
                s.bayL -= l; s.bayR -= r;
                strip[k] = s;
            }
        }

        /// <summary>区間の距離 d で縁を内へ寄せる量（左・右）。middle なら口で全幅に戻す前の中間の線まで。</summary>
        public static void Cut(KaidoNetwork net, int spline, float d, bool middle, out float l, out float r)
        {
            var p = Get(net, spline);
            if (p == null) { l = r = 0f; return; }
            At(p.d, middle ? p.mL : p.l, middle ? p.mR : p.r, d, out l, out r);
        }

        /// <summary>
        /// 区間 spline の距離 d の所の、この区間の取り分（近すぎる道との中間の線。口で全幅に戻す前）の横位置の範囲（中心から。左が負）。
        /// 切っていない側は ±∞。len は区間の長さ。近すぎる道が無い区間は false。路面の標示（文字・矢印・◇・横断歩道・停止線）はこの中にだけ置く。
        /// </summary>
        public static bool Share(KaidoNetwork net, int spline, float len, float d, out float lo, out float hi)
        {
            lo = float.NegativeInfinity; hi = float.PositiveInfinity;
            var p = Get(net, spline);
            if (p == null) return false;
            At(p.d, p.mL, p.mR, d, out float l, out float r);
            float half = net.SegmentWidthAt(spline, len > 0f ? Mathf.Clamp01(d / len) : 0f) * 0.5f;
            if (l > 0f) lo = -half + l;
            if (r > 0f) hi = half - r;
            return true;
        }

        /// <summary>
        /// 区間 spline の left の側の from..to（区間の距離）のうち、縁を切っていない範囲（沿道を作ってよい所）。
        /// 切った所の前後は調べた間隔 1 つ分まで広げて外す（縁が相手の縁に触れ始める所から、縁の向こうは相手の車道）。両端の先へ続く切った所は端の先まで。
        /// </summary>
        public static List<(float a, float b)> Open(KaidoNetwork net, int spline, bool left, float from, float to)
        {
            var p = Get(net, spline);
            if (p == null) return new List<(float a, float b)> { (from, to) };
            return Outside(p, left ? p.oL : p.oR, from, to, true);
        }

        /// <summary>
        /// 区間 spline の left の側で、中央の仕切りを置く範囲（縁を切った所のうち、この区間が受け持つ所。区間の距離）。
        /// 仕切りは重なりの中間の線（Apply の middle）に沿って置き、2 本の高さの段と継ぎ目を覆う。横断歩道・停止線のある端では止め、
        /// 標示の無い枝 2 本の継ぎ目の面のある端では区間の端（継ぎ目）まで延ばす（区間の距離。面の上は切り詰めない帯で）。
        /// </summary>
        public static List<(float a, float b)> Divider(KaidoNetwork net, int spline, bool left)
        {
            var res = new List<(float a, float b)>();
            var p = Get(net, spline);
            if (p == null) return res;
            var c = left ? p.l : p.r; var w = left ? p.wL : p.wR;
            var on = new float[c.Length];
            for (int k = 0; k < c.Length; k++) on[k] = w[k] > 0f ? 1f : 0f;
            // on の続く所 = Outside の補集合（両端は調べた所まで）
            float a = p.d[0], b = p.d[p.d.Length - 1];
            float prev = a;
            foreach (var (x, y) in Outside(p, on, a, b, false)) { if (x > prev) res.Add((prev, x)); prev = y; }
            if (b > prev) res.Add((prev, b));
            res.RemoveAll(q => q.b - q.a < 0.5f);
            return res;
        }

        // c の値が Eps を超える所を除いた from..to。wide なら除く所を前後に調べた間隔 1 つ分まで広げ、両端の先へ続く所は端の先まで
        static List<(float a, float b)> Outside(Profile p, float[] c, float from, float to, bool wide)
        {
            var res = new List<(float a, float b)>();
            int n = p.d.Length;
            float a = from;
            for (int k = 0; k < n; k++)
            {
                if (c[k] <= Eps) continue;
                int m = k;
                while (m + 1 < n && c[m + 1] > Eps) m++;
                float ca = wide ? (k > 0 ? p.d[k - 1] : float.NegativeInfinity) : p.d[k], cb = wide ? (m + 1 < n ? p.d[m + 1] : float.PositiveInfinity) : p.d[m];
                if (cb > a && ca < to)
                {
                    if (ca > a) res.Add((a, ca));
                    a = cb;
                }
                k = m;
            }
            if (to > a) res.Add((a, to));
            return res;
        }

        static void At(float[] ds, float[] cl, float[] cr, float d, out float l, out float r)
        {
            int n = ds.Length;
            if (d <= ds[0]) { l = cl[0]; r = cr[0]; return; }
            if (d >= ds[n - 1]) { l = cl[n - 1]; r = cr[n - 1]; return; }
            int lo = 0, hi = n - 1;
            while (hi - lo > 1) { int mid = (lo + hi) / 2; if (ds[mid] <= d) lo = mid; else hi = mid; }
            float u = Mathf.InverseLerp(ds[lo], ds[hi], d);
            l = Mathf.Lerp(cl[lo], cl[hi], u); r = Mathf.Lerp(cr[lo], cr[hi], u);
        }
    }
}
