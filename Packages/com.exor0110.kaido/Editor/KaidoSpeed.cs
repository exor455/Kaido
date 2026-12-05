using System.Collections.Generic;
using Unity.Mathematics;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 区間の速度（幅・車線数・曲がり・土道から自動判定）と、警戒標識の対象になる地形の特徴（急カーブ・急勾配）。
    /// スプラインを一定間隔で評価して曲率半径と勾配を取る。
    /// </summary>
    public static class KaidoSpeed
    {
        public const float SampleStep = 2f;

        public struct Feature
        {
            public float start, end;   // スプライン距離（カーブや坂の範囲）
            public bool curve;         // true: カーブ、false: 坂
            public bool sharp;         // カーブ: 半径が小さい（屈折）。坂: 未使用
            public bool right;         // カーブ: 始点→終点向きで右に曲がる（全体で多い方）
            public bool firstRight, lastRight;   // カーブ: 始点→終点向きで、最初・最後に曲がる向き（向きが変わる S 字なら違う）
            public float minRadius;    // カーブ
            public float grade;        // 坂: 始点→終点向きの勾配（+ 上り）
        }

        public struct Analysis
        {
            public float length, minRadius, maxGrade;
            public List<Feature> features;
        }

        /// <summary>区間の速度 (km/h)。seg.speed が 0 なら自動判定。</summary>
        public static int Resolve(KaidoNetwork net, int i)
        {
            var seg = net.Segment(i);
            if (seg != null && seg.speed > 0) return seg.speed;
            return Auto(net, i);
        }

        public static int Auto(KaidoNetwork net, int i)
        {
            if (net.splineContainer == null || i >= net.splineContainer.Splines.Count) return 40;
            var a = Analyze(net.splineContainer.Splines[i]);
            float width = net.SegmentWidth(i);
            int lanes = Mathf.Max(2, net.SegmentMarkings(i).lanes / 2 * 2);
            var mat = net.SegmentMaterial(i);
            bool dirt = mat != null && mat.name.IndexOf("dirt", System.StringComparison.OrdinalIgnoreCase) >= 0;
            if (dirt || width <= 4f || a.minRadius < 15f) return 30;
            if (lanes >= 4 || (a.minRadius >= 100f && width >= 6f)) return 50;
            return 40;
        }

        /// <summary>曲率半径と勾配を一定間隔で取り、急カーブ（半径 60m 未満）と急勾配（7% 以上）の範囲を列挙する。</summary>
        public static Analysis Analyze(Spline spline)
        {
            var res = new Analysis { minRadius = float.MaxValue, features = new List<Feature>() };
            if (spline == null || spline.Count < 2) return res;
            float len = spline.GetLength();
            res.length = len;
            int n = Mathf.Max(2, Mathf.CeilToInt(len / SampleStep));
            var pos = new Vector3[n + 1];
            for (int k = 0; k <= n; k++)
            {
                float d = len * k / n;
                float t = spline.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Normalized);
                pos[k] = (Vector3)spline.EvaluatePosition(t);
            }
            float step = len / n;
            // 曲率: 連続 3 点の外接円の半径（水平面）。符号は左右
            var radius = new float[n + 1]; var turnRight = new bool[n + 1];
            for (int k = 0; k <= n; k++)
            {
                radius[k] = float.MaxValue;
                if (k == 0 || k == n) continue;
                Vector2 p0 = XZ(pos[k - 1]), p1 = XZ(pos[k]), p2 = XZ(pos[k + 1]);
                Vector2 u = p1 - p0, v = p2 - p1;
                float cross = u.x * v.y - u.y * v.x;
                float ang = Vector2.Angle(u, v) * Mathf.Deg2Rad;
                if (ang < 1e-4f) continue;
                radius[k] = step / ang;                 // 曲率 ≈ 角度変化 / 距離
                turnRight[k] = cross < 0f;              // Unity の XZ（左手系）では cross < 0 が右回り
                res.minRadius = Mathf.Min(res.minRadius, radius[k]);
            }
            // 急カーブの範囲（半径 60m 未満が続く所）
            const float curveR = 60f, sharpR = 30f;
            // 曲がる角度の合計が 15° 未満の所（交差点につないだ端の小さな折れなど）はカーブにしない
            int s = -1; float minR = float.MaxValue, turn = 0f; int rightVotes = 0, votes = 0;
            // 向きごとの曲がりの続き（5° 未満の短い揺れは数えない）。最初と最後の向きを決める
            const float bendMin = 5f * Mathf.Deg2Rad;
            int firstDir = 0, lastDir = 0, runDir = 0; float runTurn = 0f;
            void CloseRun() { if (runDir != 0 && runTurn >= bendMin) { if (firstDir == 0) firstDir = runDir; lastDir = runDir; } }
            for (int k = 0; k <= n + 1; k++)
            {
                bool inCurve = k <= n && radius[k] < curveR;
                if (inCurve)
                {
                    if (s < 0) { s = k; minR = float.MaxValue; rightVotes = votes = 0; turn = 0f; firstDir = lastDir = runDir = 0; runTurn = 0f; }
                    minR = Mathf.Min(minR, radius[k]); votes++; if (turnRight[k]) rightVotes++;
                    turn += step / Mathf.Max(0.01f, radius[k]);
                    int dir = turnRight[k] ? 1 : -1;
                    if (dir != runDir) { CloseRun(); runDir = dir; runTurn = 0f; }
                    runTurn += step / Mathf.Max(0.01f, radius[k]);
                }
                else if (s >= 0)
                {
                    float a = s * step, b = (k - 1) * step;
                    CloseRun();
                    bool major = rightVotes * 2 > votes;
                    if (b - a >= 4f && turn >= 15f * Mathf.Deg2Rad)
                        res.features.Add(new Feature { start = a, end = b, curve = true, sharp = minR < sharpR, right = major, minRadius = minR,
                            firstRight = firstDir != 0 ? firstDir > 0 : major, lastRight = lastDir != 0 ? lastDir > 0 : major });
                    s = -1;
                }
            }
            // 急勾配の範囲（|勾配| 7% 以上が 15m 以上続く所）
            const float steep = 0.07f;
            s = -1; float gsum = 0f; int gcount = 0;
            for (int k = 0; k <= n; k++)
            {
                float g = k < n ? (pos[k + 1].y - pos[k].y) / Mathf.Max(0.01f, step) : 0f;
                res.maxGrade = Mathf.Max(res.maxGrade, Mathf.Abs(g));
                bool inSlope = k < n && Mathf.Abs(g) >= steep && (s < 0 || Mathf.Sign(g) == Mathf.Sign(gsum));
                if (inSlope)
                {
                    if (s < 0) { s = k; gsum = 0f; gcount = 0; }
                    gsum += g; gcount++;
                }
                else if (s >= 0)
                {
                    float a = s * step, b = k * step;
                    if (b - a >= 15f)
                        res.features.Add(new Feature { start = a, end = b, curve = false, grade = gsum / Mathf.Max(1, gcount) });
                    s = -1;
                    if (k < n && Mathf.Abs(g) >= steep) { s = k; gsum = g; gcount = 1; }
                }
            }
            return res;
        }

        /// <summary>
        /// 範囲 f（カーブ・坂）の手前に置く物（警戒標識は span 0、路面文字は長さ span）の範囲 [lo, hi]（スプライン距離）。forward = 始点→終点へ走る車の手前。
        /// 既定は f の入口から gap 手前まで。そこがほかのカーブ（曲がりの途中: 標識は路肩が車道に掛かり、文字は車線から外れる）に掛かるなら、
        /// そのカーブの出口まで f の方へ寄せる。寄せて f に掛かるなら置かない（false）。
        /// </summary>
        public static bool Before(List<Feature> features, Feature f, bool forward, float gap, float span, out float lo, out float hi)
        {
            if (forward) { hi = f.start - gap; lo = hi - span; }
            else { lo = f.end + gap; hi = lo + span; }
            for (int round = 0; round <= features.Count; round++)
            {
                bool moved = false;
                foreach (var g in features)
                {
                    if (!g.curve || (g.start == f.start && g.end == f.end) || !(lo < g.end && hi > g.start)) continue;
                    if (forward) { if (g.start >= f.start) continue; lo = g.end; hi = lo + span; }
                    else { if (g.end <= f.end) continue; hi = g.start; lo = hi - span; }
                    moved = true;
                }
                if (!moved) break;
            }
            return forward ? hi <= f.start : lo >= f.end;
        }

        static Vector2 XZ(Vector3 v) => new Vector2(v.x, v.z);
    }
}
