using System.Collections.Generic;
using UnityEngine;
using Sample = KaidoTool.Editor.KaidoMeshBuilder.Sample;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 生成のたびに調べる「描き方の注意」。急すぎるカーブ（最小カーブ半径未満）と急すぎる坂。
    /// 形は直さず、シーンビューに赤い印を出すだけ（直すのはユーザーが点を動かして）。
    /// </summary>
    public static class KaidoWarnings
    {
        public enum Kind { Curve, Slope }

        public struct Spot
        {
            public Kind kind;
            public int spline;
            public Vector3 pos;     // ネットワークのローカル座標
            public float value;     // 半径 (m) か勾配 (%)
            public float limit;
        }

        static readonly Dictionary<KaidoNetwork, List<Spot>> spots = new Dictionary<KaidoNetwork, List<Spot>>();
        static readonly List<Spot> none = new List<Spot>();

        public static List<Spot> Get(KaidoNetwork net) => net != null && spots.TryGetValue(net, out var l) ? l : none;
        public static void Clear(KaidoNetwork net) { if (net != null) spots.Remove(net); }
        /// <summary>区間 1 本分の印だけ消す（部分再生成用）。</summary>
        public static void ClearSpline(KaidoNetwork net, int spline) { if (net != null && spots.TryGetValue(net, out var l)) l.RemoveAll(s => s.spline == spline); }

        static void Add(KaidoNetwork net, Spot s)
        {
            if (!spots.TryGetValue(net, out var l)) spots[net] = l = new List<Spot>();
            foreach (var o in l) if (o.kind == s.kind && (o.pos - s.pos).sqrMagnitude < 9f) return;   // 3m 以内は 1 つに
            l.Add(s);
        }

        const float SlopeWindow = 10f;   // 勾配はこの長さ (m) の平均で測る（分割点ごとの細かい揺れを拾わない）

        /// <summary>
        /// 縦断勾配の上限 (%)。道路構造令の特例値（設計速度ごと）。これを超えたら警告。
        /// 30 km/h 未満の値は 20 km/h の特例値。
        /// </summary>
        public static float MaxGrade(int kmh)
        {
            if (kmh >= 100) return 6f;
            if (kmh >= 80) return 7f;
            if (kmh >= 60) return 8f;
            if (kmh >= 50) return 9f;
            if (kmh >= 40) return 10f;
            if (kmh >= 30) return 11f;
            return 12f;
        }

        /// <summary>区間 1 本分を調べる。tight は丸めきれなかった角（SampleSpline が返す）。</summary>
        public static void Check(KaidoNetwork net, int spline, List<Sample> strip, float minRadius, List<Vector3> tight)
        {
            if (strip == null || strip.Count < 2) return;
            if (minRadius > 0f)
            {
                foreach (var p in tight) Add(net, new Spot { kind = Kind.Curve, spline = spline, pos = p, value = 0f, limit = minRadius });
                // なめらかな区間: 前後の分割点の向きの差から半径を見積もる。続けて足りない所は 1 つにまとめ、いちばん小さい所に印
                int best = -1; float bestR = float.MaxValue;
                for (int k = 1; k <= strip.Count - 1; k++)
                {
                    float r = float.MaxValue;
                    if (k < strip.Count - 1)
                    {
                        Vector3 a = strip[k - 1].forward, b = strip[k + 1].forward; a.y = 0f; b.y = 0f;
                        float ang = Vector3.Angle(a, b) * Mathf.Deg2Rad;
                        float ds = strip[k + 1].distance - strip[k - 1].distance;
                        if (ang > 1e-3f) r = ds / ang;
                    }
                    if (r < minRadius * 0.95f) { if (r < bestR) { bestR = r; best = k; } continue; }
                    if (best >= 0) Add(net, new Spot { kind = Kind.Curve, spline = spline, pos = strip[best].pos, value = bestR, limit = minRadius });
                    best = -1; bestR = float.MaxValue;
                }
            }
            {
                float limit = MaxGrade(KaidoSpeed.Resolve(net, spline));
                int best = -1; float bestG = 0f;
                for (int k = 0; k < strip.Count; k++)
                {
                    float g = 0f;
                    int j = k;
                    while (j < strip.Count - 1 && strip[j].distance - strip[k].distance < SlopeWindow) j++;
                    Vector3 d = strip[j].pos - strip[k].pos;
                    float run = new Vector2(d.x, d.z).magnitude;
                    if (j > k && run > SlopeWindow * 0.5f) g = Mathf.Abs(d.y) / run * 100f;
                    if (g > limit) { if (g > bestG) { bestG = g; best = (k + j) / 2; } continue; }
                    if (best >= 0) Add(net, new Spot { kind = Kind.Slope, spline = spline, pos = strip[best].pos, value = bestG, limit = limit });
                    best = -1; bestG = 0f;
                }
                if (best >= 0) Add(net, new Spot { kind = Kind.Slope, spline = spline, pos = strip[best].pos, value = bestG, limit = limit });
            }
        }

        public static string Label(Spot s)
        {
            bool ja = L10n.Japanese;
            if (s.kind == Kind.Slope)
                return ja ? $"急な坂 {s.value:F0}%（上限 {s.limit:F0}%）" : $"Steep {s.value:F0}% (max {s.limit:F0}%)";
            if (s.value <= 0f)
                return ja ? $"角が近すぎて R{s.limit:F1}m で丸められない" : $"Corners too close for R{s.limit:F1}m";
            return ja ? $"急カーブ R{s.value:F1}m（最小 {s.limit:F1}m）" : $"Tight curve R{s.value:F1}m (min {s.limit:F1}m)";
        }
    }
}
