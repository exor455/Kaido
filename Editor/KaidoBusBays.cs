using System.Collections.Generic;
using UnityEngine;
using Sample = KaidoTool.Editor.KaidoMeshBuilder.Sample;
using Builder = KaidoTool.Editor.KaidoMeshBuilder.Builder;

namespace KaidoTool.Editor
{
    /// <summary>
    /// バスベイ: 沿道の「バス停」（バスベイ ON）を塗った範囲を停車部にして、その側の車道の縁を外へふくらませる。
    /// 広がりはストリップの Sample.bayL / bayR に書く。路面・当たり判定（EdgePoints）、沿道・付属物（Interpolate の ShiftSide）、
    /// 外側線（区画線の edgeMode）がそれに沿うので、歩道・縁石などは同じ側だけ外へ押し出される。
    /// 形（日本の一般的なバスベイ）: 停車部 15m（塗った範囲が長ければその長さ。バスの進む向きの先の端＝標識の所にそろえる）、幅 3.0m、
    /// 手前の流入部（減速）15m（すり付け 1:5）、先の流出部（加速）10m（約 1:3）。すり付けは S 字（縁が折れずに曲がり始めて戻る）。
    /// 交差点の手前（横断歩道・停止線の外 5m まで）・右左折車線の広がり・橋の上には作らない。入らなければすり付けを 9m / 6m まで縮め、
    /// それでも足りなければ停車部を縮める。停車部が 11m（大型バス 1 台）を切るなら作らない。
    /// </summary>
    public static class KaidoBusBays
    {
        public const float Width = 3.0f, StopLength = 15f, EntryLength = 15f, ExitLength = 10f;
        const float MinStop = 11f, MinEntry = 9f, MinExit = 6f;
        const float Clear = 5f;     // 横断歩道・停止線の外からこれだけ離す（道路交通法 44 条: 横断歩道の前後 5m は停車禁止）
        const float Step = 1f;      // すり付けの分割の間隔
        const float TextLength = 4.0f, TextWidth = 1.5f;   // 停車部の「バス」の文字

        public static bool Wants(KaidoNetwork.SideLine r) => r != null && r.type == KaidoNetwork.RoadsideType.BusStop && r.variant == 0;

        public static bool Any(KaidoNetwork net, int spline)
        {
            foreach (var r in net.sideLines) if (Wants(r) && r.spline == spline) return true;
            return false;
        }

        const float SignBack = 3f;   // バス停の標識: バスが止まる所の進む向きの前の端から手前へ (m)

        /// <summary>
        /// バス停の標識の道に沿った位置（ストリップ距離）。from..to は塗った範囲。バスの進む向き（左側通行: 区間の左側なら始点→終点）で、
        /// バスが止まる所の前の端から 3m 手前。バスが止まる所 = バスベイの平らな部分（すり付けを除く。ストリップの広がりで決める）、
        /// バスベイが無ければ塗った範囲。
        /// </summary>
        public static float SignAlong(KaidoNetwork.SideLine r, List<Sample> strip, float from, float to)
        {
            int dir = r.left ? +1 : -1, side = r.left ? -1 : +1;
            float head = dir > 0 ? to : from;
            if (Wants(r) && strip != null)
            {
                // 広がりきった所の続く範囲のうち、塗った範囲（と前へ縮めた停車部）に重なり、前の端が head に近いもの
                float best = float.NaN, a = float.NaN, prev = float.NaN;
                for (int k = 0; k <= strip.Count; k++)
                {
                    bool full = k < strip.Count && KaidoMeshBuilder.Bay(strip[k], side) >= Width - 1e-3f;
                    if (full && float.IsNaN(a)) a = strip[k].distance;
                    if (full) prev = strip[k].distance;
                    if (!full && !float.IsNaN(a))
                    {
                        float lo = a, hi = prev, front = dir > 0 ? hi : lo;
                        if (hi >= from - StopLength && lo <= to + StopLength && (float.IsNaN(best) || Mathf.Abs(front - head) < Mathf.Abs(best - head))) best = front;
                        a = float.NaN;
                    }
                }
                if (!float.IsNaN(best)) head = best;
            }
            return head - dir * SignBack;
        }

        /// <summary>
        /// 道路網のバス停 r の標識と待合所の位置。d はストリップ距離、x / shelter は道路の縁（ふくらんだ縁）から外への距離、onWalk は歩道の上か。
        /// 道に沿った位置は SignAlong、横は KaidoSideLines.BusSignX。横断歩道の歩く帯に当たればずらし、ずらせなければ false。
        /// </summary>
        public static bool SignSpot(KaidoNetwork net, KaidoNetwork.SideLine r, List<Sample> strip, float len, float half, out float d, out float x, out float shelter, out bool onWalk)
        {
            x = shelter = 0f; onWalk = false;
            float from = Mathf.Max(Mathf.Min(r.from, r.to) * len, strip[0].distance), to = Mathf.Min(Mathf.Max(r.from, r.to) * len, strip[strip.Count - 1].distance);
            d = Mathf.Clamp(SignAlong(r, strip, from, to), from, to);
            int sgn = r.left ? -1 : 1;
            x = KaidoSideLines.BusSignX(net, r, d / len, out shelter, out onWalk);
            int keep = KaidoMeshBuilder.ShiftSide; KaidoMeshBuilder.ShiftSide = sgn;   // 縁が動いた分（バスベイ・右左折車線）も込みの位置で
            try { d = KaidoWalkBands.Along(net, KaidoWalkBands.OnStrip(strip, sgn * (half + x)), d, from, to); }   // 横断歩道の歩く帯の外へ
            finally { KaidoMeshBuilder.ShiftSide = keep; }
            if (float.IsNaN(d)) return false;
            x = KaidoSideLines.BusSignX(net, r, d / len, out shelter, out onWalk);
            return true;
        }

        /// <summary>区間の片側がふくらむ幅の最大（テレインを合わせる幅など、区間全体の目安用）。</summary>
        public static float MaxWidth(KaidoNetwork net, int spline) => Any(net, spline) ? Width : 0f;

        /// <summary>作り直しの判定用: 区間のバスベイの元になる値。</summary>
        public static string Sig(KaidoNetwork net, int spline)
        {
            var sb = new System.Text.StringBuilder();
            foreach (var r in net.sideLines) if (Wants(r) && r.spline == spline) sb.Append(r.left ? 'L' : 'R').Append(r.from.ToString("F5")).Append(',').Append(r.to.ToString("F5")).Append(';');
            return sb.ToString();
        }

        /// <summary>区間の端の交差点の標示（横断歩道・停止線）の外から Clear までの長さ（区画線の切り詰めから測る）。</summary>
        public static float Reserve(KaidoMarkings.EndMarks e, KaidoNetwork.IntersectionSettings x)
            => (e.crosswalk ? x.crosswalkInset + x.crosswalkLength : 0f) + (e.stopLine ? x.stopLineGap + x.stopLineWidth : 0f) + Clear;

        static float S(float t) { t = Mathf.Clamp01(t); return t * t * (3f - 2f * t); }

        /// <summary>
        /// 区間 spline のストリップにバスベイの広がりを書き込む（すり付けに分割点を足す）。lo..hi はバスベイを置いてよい範囲（ストリップ距離）。
        /// </summary>
        public static void Apply(KaidoNetwork net, int spline, List<Sample> strip, float len, float lo, float hi)
        {
            if (strip == null || strip.Count < 2 || !Any(net, spline)) return;
            lo = Mathf.Max(lo, strip[0].distance); hi = Mathf.Min(hi, strip[strip.Count - 1].distance);
            // 右左折車線で広がる所（交差点の手前）には入れない
            float mid = (lo + hi) * 0.5f;
            foreach (var s in strip)
                if (s.extra > 1e-4f) { if (s.distance < mid) lo = Mathf.Max(lo, s.distance + 1f); else hi = Mathf.Min(hi, s.distance - 1f); }
            var bays = new List<(int side, int dir, float e0, float s0, float s1, float x1)>();   // バスの進む向きの座標 u = d * dir
            foreach (var r in net.sideLines)
            {
                if (!Wants(r) || r.spline != spline) continue;
                int dir = r.left ? +1 : -1;   // 左側通行: 区間の左側のバス停は始点→終点へ走るバス
                float a = Mathf.Min(r.from, r.to) * len * dir, b = Mathf.Max(r.from, r.to) * len * dir;
                float head = Mathf.Max(a, b), tail = Mathf.Min(a, b);
                float U0 = dir > 0 ? lo : -hi, U1 = dir > 0 ? hi : -lo;
                float s1 = head, s0 = Mathf.Min(tail, head - StopLength), entry = EntryLength, exit = ExitLength;
                bool shrunk = false;
                if (s1 + exit > U1) { shrunk = true; exit = Mathf.Max(MinExit, U1 - s1); if (s1 + exit > U1) s1 = U1 - exit; }
                if (s0 - entry < U0) { shrunk = true; entry = Mathf.Max(MinEntry, s0 - U0); if (s0 - entry < U0) s0 = U0 + entry; }
                KaidoMeshBuilder.Interpolate(strip, Mathf.Clamp((s0 + s1) * 0.5f * dir, strip[0].distance, strip[strip.Count - 1].distance), out var at, out _, out _, out _);
                if (s1 - s0 < MinStop) { KaidoDiag.Hit("busbay.skipped", at); continue; }
                bool bridge = false;
                for (float u = s0 - entry; u <= s1 + exit && !bridge; u += 2f) bridge = KaidoGradeSep.OnBridge(net, spline, u * dir, len, 1f);
                if (bridge) { KaidoDiag.Hit("busbay.skipped", at); continue; }
                KaidoDiag.Hit("busbay", at);
                if (shrunk) KaidoDiag.Hit("busbay.shrunk", at);
                bays.Add((r.left ? -1 : +1, dir, s0 - entry, s0, s1, s1 + exit));
            }
            if (bays.Count == 0) return;
            // 路面の塗りの変わり目: すり付けの端と停車部の両端
            foreach (var y in bays) foreach (float q in new[] { y.e0, y.s0, y.s1, y.x1 }) KaidoMarkings.AddChangePoint(spline, q * y.dir);
            // すり付けを細かく分ける（縁が滑らかに曲がるように）。停車部の両端にも点
            foreach (var y in bays)
            {
                for (float u = y.e0; u < y.s0; u += Step) Insert(strip, u * y.dir);
                for (float u = y.x1; u > y.s1; u -= Step) Insert(strip, u * y.dir);
                Insert(strip, y.s0 * y.dir); Insert(strip, y.s1 * y.dir);
            }
            for (int k = 0; k < strip.Count; k++)
            {
                var s = strip[k];
                float wl = 0f, wr = 0f;
                foreach (var y in bays)
                {
                    float u = s.distance * y.dir;
                    float w = u <= y.e0 || u >= y.x1 ? 0f : u < y.s0 ? S((u - y.e0) / (y.s0 - y.e0)) : u > y.s1 ? S((y.x1 - u) / (y.x1 - y.s1)) : 1f;
                    w *= Width;
                    if (y.side < 0) wl = Mathf.Max(wl, w); else wr = Mathf.Max(wr, w);
                }
                s.bayL += wl; s.bayR += wr;   // 近すぎる道で縁を内へ寄せた所（KaidoClearance。負の値）からふくらませる
                strip[k] = s;
            }
        }

        /// <summary>d に分割点を足す（近くに点があれば足さない）。値は前後の点から補間。</summary>
        internal static void Insert(List<Sample> strip, float d)
        {
            int n = strip.Count;
            if (d <= strip[0].distance + 0.05f || d >= strip[n - 1].distance - 0.05f) return;
            int lo = 0, hi = n - 1;
            while (hi - lo > 1) { int m = (lo + hi) / 2; if (strip[m].distance <= d) lo = m; else hi = m; }
            if (d - strip[lo].distance < 0.05f || strip[hi].distance - d < 0.05f) return;
            int keep = KaidoMeshBuilder.ShiftSide; KaidoMeshBuilder.ShiftSide = 0;
            KaidoMeshBuilder.Interpolate(strip, d, out var p, out var f, out var r, out var u);
            KaidoMeshBuilder.ShiftSide = keep;
            KaidoMeshBuilder.WidenAt(strip, d, out float ex, out float sh, out int side);
            KaidoMeshBuilder.TaperAt(strip, d, out float tp, out float hf, out float fr);
            KaidoMeshBuilder.BayAt(strip, d, out float bl, out float br);
            strip.Insert(hi, new Sample { pos = p, forward = f, right = r, up = u, distance = d, extra = ex, inShift = sh, inSide = side, taper = tp, half = hf, frac = fr, bayL = bl, bayR = br });
        }

        /// <summary>ストリップにバスベイがあるか。</summary>
        public static bool Has(List<Sample> strip)
        {
            if (strip == null) return false;
            foreach (var s in strip) if (s.bayL > 1e-4f || s.bayR > 1e-4f) return true;
            return false;
        }

        /// <summary>
        /// 区画線: 停車部の中ほどに「バス」の文字（白、バスの進む向きに読む）。外側線はふくらみに沿って区画線の本体が引く。
        /// half は区間の半幅、lift は区画線の浮かせ量、sub は文字のマテリアルのサブメッシュ、ow は一方通行の向き（KaidoMarkings.OneWayDir）。
        /// </summary>
        public static void Marks(Builder b, List<Sample> strip, float half, float lift, int sub, int ow = 0)
        {
            foreach (int side in new[] { -1, 1 })
            {
                // 広がりきった所（停車部）の続く範囲ごと
                float a = float.NaN;
                for (int k = 0; k <= strip.Count; k++)
                {
                    bool full = k < strip.Count && KaidoMeshBuilder.Bay(strip[k], side) >= Width - 1e-3f;
                    if (full && float.IsNaN(a)) a = strip[k].distance;
                    if (!full && !float.IsNaN(a))
                    {
                        float e = strip[k - 1].distance;
                        if (e - a >= TextLength + 2f) Text(b, strip, (a + e) * 0.5f, side, half, lift, sub, ow);
                        a = float.NaN;
                    }
                }
            }
        }

        static void Text(Builder b, List<Sample> strip, float center, int side, float half, float lift, int sub, int ow)
        {
            int toward = ow != 0 ? ow : side < 0 ? +1 : -1;      // バスの進む向き（距離の増減）: 一方通行はその向き、両側通行は左側通行の向き
            float near = center - toward * TextLength * 0.5f, far = center + toward * TextLength * 0.5f;
            float lo = Mathf.Min(near, far), hi = Mathf.Max(near, far);
            // 路面の分割点ごとに折る（坂で文字が路面に潜らない）。V は近 0 → 遠 1
            var ds = new List<float> { near };
            foreach (var s in strip) if (s.distance > lo + 0.01f && s.distance < hi - 0.01f) ds.Add(s.distance);
            ds.Add(far);
            ds.Sort(); if (toward < 0) ds.Reverse();
            float hw = TextWidth * 0.5f;
            int pl = -1, pr = -1;
            foreach (float d in ds)
            {
                KaidoMeshBuilder.Interpolate(strip, d, out var p, out _, out var r, out var u);
                KaidoMeshBuilder.BayAt(strip, d, out float bl, out float br);
                float lat = side * (half + (side < 0 ? bl : br) * 0.5f);   // ふくらんだ所の中ほど
                float v = Mathf.Abs(d - near) / Mathf.Max(1e-4f, Mathf.Abs(far - near));
                int l = b.Add(p + r * (lat - toward * hw) + u * lift, u, new Vector2(0f, v));
                int rr = b.Add(p + r * (lat + toward * hw) + u * lift, u, new Vector2(1f, v));
                if (pl >= 0) b.Quad(pl, l, rr, pr, Vector3.up, sub);
                pl = l; pr = rr;
            }
        }
    }
}
