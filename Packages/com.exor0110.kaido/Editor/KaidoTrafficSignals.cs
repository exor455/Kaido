using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Splines;
using Approach = KaidoTool.Editor.KaidoNodes.Approach;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 交差点の信号機（車用・歩行者用）を 1 枚のメッシュにまとめて作る。灯火の点灯は「Kaido/Signal Lamp」シェーダーが
    /// 頂点データ（青の開始・長さ・黄・歩行者の点滅、周期・ずらし・種別・モード）と時刻から決めるので、ワールドでの処理は描画だけ。
    /// サブメッシュ: 0 灯器の箱（濃い灰）/ 1 柱と腕（明るい灰）/ 2 灯火。
    /// 配置（日本の慣習）: 車用は流入路から見て交差点の向こう側・左に柱を立て、腕で流入車線の上に吊る（青が運転者から見て左）。
    /// 歩行者用は横断歩道の両端の、横断歩道の外（停止線の側。渡る人の通り道を空ける）の歩道に、向こう岸へ向けて付ける。近い柱は 1 本にまとめる。
    /// </summary>
    public static class KaidoTrafficSignals
    {
        // ---- 寸法 (m)。日本の LED 薄型灯器 ----
        const float HeadW = 1.05f, HeadH = 0.38f, HeadD = 0.14f, Lens = 0.27f, LensGap = 0.335f;
        const float SignClear = 0.35f;
        const float PoleTol = 0.005f;   // 柱のまわりの円の内外を見る許し（座標が遠いと float の丸めが mm になる）   // 柱の根元の巻きの外から標識の柱まで（標識の板の半分 0.3m ＋ 余裕）
        const float HeadBottom = 5.3f, ArmY = 5.95f, PoleTop = 6.7f, PoleR = 0.12f;
        const float PedW = 0.36f, PedH = 0.80f, PedD = 0.17f, PedLens = 0.30f, PedCenterY = 2.8f, PedPoleTop = 3.4f, PedPoleR = 0.08f;
        /// <summary>横断歩道の外の縁（交差点から遠い側）から柱の中心まで。渡る人の通り道（横断歩道の幅を歩道へ延ばした所）を空ける。</summary>
        public const float PoleClear = 1.0f;

        public static readonly Color HeadColor = new Color(0.16f, 0.17f, 0.18f);
        public static readonly Color PoleColor = new Color(0.62f, 0.63f, 0.61f);

        internal class M
        {
            public readonly List<Vector3> v = new List<Vector3>(), n = new List<Vector3>();
            public readonly List<Vector2> uv = new List<Vector2>();
            public readonly List<Vector4> t2 = new List<Vector4>(), t3 = new List<Vector4>();
            public readonly List<int>[] tri = { new List<int>(), new List<int>(), new List<int>() };

            /// <summary>o を後ろに足す（番号はずらす）。</summary>
            public void Append(M o)
            {
                int off = v.Count;
                v.AddRange(o.v); n.AddRange(o.n); uv.AddRange(o.uv); t2.AddRange(o.t2); t3.AddRange(o.t3);
                for (int s = 0; s < tri.Length; s++) { var src = o.tri[s]; var dst = tri[s]; for (int i = 0; i < src.Count; i++) dst.Add(src[i] + off); }
            }

            public int Add(Vector3 p, Vector3 nrm, Vector2 u, Vector4 a = default, Vector4 b = default)
            {
                v.Add(p); n.Add(nrm); uv.Add(u); t2.Add(a); t3.Add(b); return v.Count - 1;
            }

            /// <summary>a→b→c→d が法線 nrm から見て時計回りになるよう張る。</summary>
            public void Quad(Vector3 a, Vector3 b, Vector3 c, Vector3 d, Vector3 nrm, int sub, Vector4 t2v = default, Vector4 t3v = default, bool uvs = false)
            {
                int i0 = Add(a, nrm, uvs ? new Vector2(0, 0) : Vector2.zero, t2v, t3v);
                int i1 = Add(b, nrm, uvs ? new Vector2(0, 1) : Vector2.zero, t2v, t3v);
                int i2 = Add(c, nrm, uvs ? new Vector2(1, 1) : Vector2.zero, t2v, t3v);
                int i3 = Add(d, nrm, uvs ? new Vector2(1, 0) : Vector2.zero, t2v, t3v);
                if (Vector3.Dot(Vector3.Cross(b - a, c - a), nrm) >= 0f) { tri[sub].AddRange(new[] { i0, i1, i2, i0, i2, i3 }); }
                else { tri[sub].AddRange(new[] { i0, i2, i1, i0, i3, i2 }); }
            }

            /// <summary>中心 c、軸 r/u/f、半分の大きさ h の箱。</summary>
            public void Box(Vector3 c, Vector3 r, Vector3 u, Vector3 f, Vector3 h, int sub)
            {
                Vector3 X = r * h.x, Y = u * h.y, Z = f * h.z;
                void Face(Vector3 n, Vector3 a, Vector3 b) { Vector3 o = c + n; Quad(o - a - b, o - a + b, o + a + b, o + a - b, n.normalized, sub); }
                Face(Z, X, Y); Face(-Z, X, Y); Face(X, Z, Y); Face(-X, Z, Y); Face(Y, X, Z); Face(-Y, X, Z);
            }

            public void Cylinder(Vector3 a, Vector3 b, float r, int sub, int sides = 8)
            {
                Vector3 ax = (b - a).normalized;
                Vector3 p = Vector3.Cross(ax, Mathf.Abs(ax.y) < 0.9f ? Vector3.up : Vector3.right).normalized, q = Vector3.Cross(ax, p);
                for (int k = 0; k < sides; k++)
                {
                    float t0 = k * Mathf.PI * 2f / sides, t1 = (k + 1) * Mathf.PI * 2f / sides;
                    Vector3 d0 = p * Mathf.Cos(t0) + q * Mathf.Sin(t0), d1 = p * Mathf.Cos(t1) + q * Mathf.Sin(t1);
                    // 側面はスムースシェード（頂点の法線を外向きの放射方向に。角の数を増やさず丸く見せる）
                    int i0 = Add(a + d0 * r, d0, Vector2.zero), i1 = Add(b + d0 * r, d0, Vector2.zero);
                    int i2 = Add(b + d1 * r, d1, Vector2.zero), i3 = Add(a + d1 * r, d1, Vector2.zero);
                    if (Vector3.Dot(Vector3.Cross(v[i1] - v[i0], v[i2] - v[i0]), d0 + d1) >= 0f) tri[sub].AddRange(new[] { i0, i1, i2, i0, i2, i3 });
                    else tri[sub].AddRange(new[] { i0, i2, i1, i0, i3, i2 });
                }
                // 上の蓋
                Vector3 top = b; int c0 = Add(top, ax, Vector2.zero);
                for (int k = 0; k < sides; k++)
                {
                    float t0 = k * Mathf.PI * 2f / sides, t1 = (k + 1) * Mathf.PI * 2f / sides;
                    int i1 = Add(top + (p * Mathf.Cos(t0) + q * Mathf.Sin(t0)) * r, ax, Vector2.zero);
                    int i2 = Add(top + (p * Mathf.Cos(t1) + q * Mathf.Sin(t1)) * r, ax, Vector2.zero);
                    if (Vector3.Dot(Vector3.Cross(v[i1] - v[c0], v[i2] - v[c0]), ax) >= 0f) tri[sub].AddRange(new[] { c0, i1, i2 });
                    else tri[sub].AddRange(new[] { c0, i2, i1 });
                }
            }

            /// <summary>
            /// レンズの庇（フード）。レンズの中心 c の周り、上から両脇の下の方まで（-20°〜200°）の円弧を、前（f）へ depth 出す。
            /// 先端は少し下げる。表と裏の両面。
            /// </summary>
            public void Hood(Vector3 c, Vector3 r, Vector3 u, Vector3 f, float radius, float depth, int sub)
            {
                const int Seg = 12;
                Vector3 tip = f * depth + Vector3.down * (depth * 0.15f);
                // スムース: 円弧の点ごとに法線（外側は外向き、内側は内向き）を持たせて頂点を共有する
                foreach (float side in new[] { 1f, -1f })
                {
                    var bi = new int[Seg + 1]; var ti = new int[Seg + 1]; var d = new Vector3[Seg + 1];
                    for (int k = 0; k <= Seg; k++)
                    {
                        float a = (-20f + 220f * k / Seg) * Mathf.Deg2Rad;
                        d[k] = r * Mathf.Cos(a) + u * Mathf.Sin(a);
                        Vector3 p = c + d[k] * radius;
                        bi[k] = Add(p, d[k] * side, Vector2.zero);
                        ti[k] = Add(p + tip, d[k] * side, Vector2.zero);
                    }
                    for (int k = 0; k < Seg; k++)
                    {
                        Vector3 nn = (d[k] + d[k + 1]).normalized * side;
                        if (Vector3.Dot(Vector3.Cross(v[bi[k + 1]] - v[bi[k]], v[ti[k + 1]] - v[bi[k]]), nn) >= 0f) tri[sub].AddRange(new[] { bi[k], bi[k + 1], ti[k + 1], bi[k], ti[k + 1], ti[k] });
                        else tri[sub].AddRange(new[] { bi[k], ti[k + 1], bi[k + 1], bi[k], ti[k], ti[k + 1] });
                    }
                }
            }

            /// <summary>レンズ（灯火）。r = 右方向、u = 上方向、f = 前（見る人の側）。</summary>
            public void Lens(Vector3 c, Vector3 r, Vector3 u, Vector3 f, float w, float h, Vector4 timing, Vector4 info)
            {
                Vector3 X = r * (w * 0.5f), Y = u * (h * 0.5f);
                int i0 = Add(c - X - Y, f, new Vector2(0, 0), timing, info);
                int i1 = Add(c - X + Y, f, new Vector2(0, 1), timing, info);
                int i2 = Add(c + X + Y, f, new Vector2(1, 1), timing, info);
                int i3 = Add(c + X - Y, f, new Vector2(1, 0), timing, info);
                if (Vector3.Dot(Vector3.Cross(v[i1] - v[i0], v[i2] - v[i0]), f) >= 0f) tri[2].AddRange(new[] { i0, i1, i2, i0, i2, i3 });
                else tri[2].AddRange(new[] { i0, i2, i1, i0, i3, i2 });
            }
        }

        /// <summary>自動の現示: 道なり（主道路）→ 脇道 の 2 現示。歩行者は、渡る枝の車が止まっている現示で青。</summary>
        public static void AutoPlan(KaidoNetwork net, KaidoNodes.Geometry g)
        {
            var s = g.node.signal;
            float C = Mathf.Max(10f, s.cycle), Y = s.yellow, R = s.allRed;
            float la = Mathf.Max(5f, C * s.mainShare - Y - R);
            float bStart = la + Y + R;
            float lb = Mathf.Max(5f, C - bStart - Y - R);
            var mainSet = new HashSet<Approach>();
            foreach (var a in g.approaches) if (a.through) mainSet.Add(a);
            if (mainSet.Count == 0)
            {
                // 道なりが無い交差点: いちばん向かい合う 2 本を主に
                float best = -2f; Approach pa = null, pb = null;
                for (int i = 0; i < g.approaches.Count; i++)
                for (int j = i + 1; j < g.approaches.Count; j++)
                {
                    float o = -Vector3.Dot(g.approaches[i].dir, g.approaches[j].dir);
                    if (o > best) { best = o; pa = g.approaches[i]; pb = g.approaches[j]; }
                }
                if (pa != null) { mainSet.Add(pa); mainSet.Add(pb); }
            }
            foreach (var a in g.approaches)
            {
                bool main = mainSet.Contains(a);
                a.arm.greenStart = main ? 0f : bStart;
                a.arm.greenLength = main ? la : lb;
                a.arm.pedStart = main ? bStart : 0f;
                a.arm.pedLength = Mathf.Max(3f, (main ? lb : la) - s.pedLead);
            }
        }

        static float Mode(KaidoNetwork.NodeSignal s, KaidoNetwork.Arm a, bool ped)
        {
            if (s.mode == KaidoNetwork.SignalMode.Fixed) return 1f;
            if (ped) return 0f;
            return a.kind == KaidoNetwork.ArmKind.Through ? 2f : 3f;
        }

        static float Height(KaidoNetwork net, Approach a, float dist)
        {
            var spline = net.splineContainer.Splines[a.arm.spline];
            return KaidoNodes.MainHeight(a, spline, dist);
        }

        /// <summary>
        /// 枝 a の、交差点から along 進んだ所の中心線の点と、枝の向き（交差点から離れる向き）の右。区間のスプラインで測る
        /// （交差点の近くで曲がる枝でも、柱を縁の外に立てられる）。
        /// </summary>
        static void ArmAt(KaidoNetwork net, Approach a, float along, out Vector3 p, out Vector3 right)
        {
            var spline = net.splineContainer.Splines[a.arm.spline];
            float len = spline.GetLength();
            float d = Mathf.Clamp(a.arm.end ? len - along : along, 0f, len);
            float t = spline.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Normalized);
            spline.Evaluate(t, out var pos, out var tan, out _);
            Vector3 f = (Vector3)tan; if (a.arm.end) f = -f; f.y = 0f;
            right = f.sqrMagnitude > 1e-8f ? Vector3.Cross(Vector3.up, f.normalized) : a.right;
            p = (Vector3)pos;
        }

        /// <summary>車用の灯器 1 つ。head は灯器の中心、face は前（運転者側）、raise は腕の高さのずらし。</summary>
        internal class Car { public int pole; public Vector3 head, face; public float raise; }

        const float HeadSpace = 0.15f, SameArmTurn = 30f, ArmRaise = 0.6f, ArmExtendMax = 3f;

        /// <summary>
        /// 同じ柱の車用の灯器が重なる（中心の水平距離が灯器の幅＋0.15m 未満）とき、腕に沿って並べ直す。重ならない灯器は動かさない。
        /// 重なる組の中で向きが 30° 以上違う灯器は別の腕（0.6m 上）にし、腕の先の側に並べる（下の腕が上の灯器を突き抜けない）。
        /// 並びは灯器の幅＋0.15m おき、同じ向きの組は元の腕の先から根元へ。根元が柱に当たるなら腕を伸ばす（最大 3m）。
        /// </summary>
        static void Spread(List<Car> cars, List<(Vector3 p, float top, float r)> poles)
        {
            float step = HeadW + HeadSpace;
            Vector2 H(Vector3 v) => new Vector2(v.x, v.z);
            var done = new HashSet<Car>();
            foreach (var c0 in cars)
            {
                if (done.Contains(c0)) continue;
                // c0 と重なりでつながる灯器の組（同じ柱）
                var group = new List<Car> { c0 }; done.Add(c0);
                for (int i = 0; i < group.Count; i++)
                    foreach (var c in cars)
                        if (!done.Contains(c) && c.pole == group[i].pole && (H(c.head) - H(group[i].head)).magnitude < step && Mathf.Abs(c.head.y - group[i].head.y) < HeadH)
                        { group.Add(c); done.Add(c); }
                if (group.Count < 2) continue;
                var pole = poles[c0.pole];
                // 腕の向き: 柱から灯器の中ほどへ（柱の真上なら最初の灯器の横）
                Vector3 mid = Vector3.zero; foreach (var c in group) mid += c.head; mid /= group.Count;
                Vector3 u = mid - pole.p; u.y = 0f;
                if (u.sqrMagnitude < 1e-4f) u = Vector3.Cross(Vector3.up, c0.face);
                u.Normalize();
                // 向きで腕を分ける（最初の灯器と 30° 未満なら同じ腕）
                var levels = new List<List<Car>>();
                foreach (var c in group)
                {
                    List<Car> to = null;
                    foreach (var l in levels) if (Vector2.Angle(H(l[0].face), H(c.face)) < SameArmTurn) { to = l; break; }
                    if (to == null) { to = new List<Car>(); levels.Add(to); }
                    to.Add(c);
                }
                float Proj(Car c) => Vector3.Dot(c.head - pole.p, u);
                foreach (var l in levels) l.Sort((a, b) => Proj(b).CompareTo(Proj(a)));   // 腕の先から
                // 並び: 根元から 下の腕の組 → 上の腕の組。下の腕の組の先は元の腕の先のまま
                float tip = Proj(levels[0][0]);
                float root = tip - (levels[0].Count - 1) * step;
                float minRoot = pole.r + HeadW * 0.5f + 0.1f;
                if (root < minRoot) root += Mathf.Min(minRoot - root, ArmExtendMax);
                int slot = 0;
                for (int k = 0; k < levels.Count; k++)
                {
                    var l = levels[k];
                    for (int j = l.Count - 1; j >= 0; j--, slot++)   // 根元から（並びの最後が腕の先）
                    {
                        var c = l[j];
                        c.head += u * (root + slot * step - Proj(c));
                        c.raise = k * ArmRaise;
                        c.head.y += c.raise;
                    }
                }
            }
        }

        /// <summary>信号のある交差点の灯器・柱をまとめたメッシュ。無ければ null。</summary>
        /// <summary>交差点 1 つ分の灯器・柱（作り直しの間で覚えておき、近くが変わらなければ使い回す）。</summary>
        public class Piece { internal M m; internal List<(Vector3 p, float top, float r)> poles; internal List<Car> cars; }

        /// <summary>
        /// 信号のある交差点 g の灯器・柱（Piece）を作る。polesOnly なら柱の位置と太さだけを決める（メッシュは作らない）。
        /// 柱の位置を決めるのはここだけ（標識の置き場所も、ここで決めた柱からよける）。
        /// </summary>
        static Piece MakePiece(KaidoNetwork net, KaidoNodes.Geometry g, KaidoRoadCover cover, KaidoFoot foot, bool polesOnly)
        {
                var x = net.intersection;
                var sig = g.node.signal;
                var m = new M();
                if (sig.autoPlan && !polesOnly) AutoPlan(net, g);
                Vector3 C = g.center;
                var poles = new List<(Vector3 p, float top, float r)>();
                // 灯器は柱が決まってから付ける（近い柱は 1 本にまとめるので、まとめた柱の位置と太さに合わせる）
                var heads = new List<System.Action>();
                var cars = new List<Car>();   // 車用の灯器（同じ柱で重なるものを Spread が並べ直す）
                // 柱を立てる（番号を返す）。車道の上なら外へ 0.25m ずつ 3m まで、だめなら周り 4m までの車道でない所へずらす。無ければ立てない（-1）
                // headOnFoot: 灯器を柱の根元から決まった高さに付ける柱（歩行者用）。根元が動いても柱の長さは変えない
                int Pole(Vector3 p, float top, float r, Vector3 outward, bool headOnFoot = false)
                {
                    p = KaidoWalkBands.Off(net, p, r * 1.3f);   // 横断歩道の歩く帯の中なら、道に沿って交差点から遠い側へ帯の外まで
                    bool Free(Vector3 q, float rr) => KaidoStandPlace.RoadFree(cover, foot, q, rr);   // 標識と同じ規則
                    if (!Free(p, r * 1.4f))
                    {
                        Vector3 o = outward; o.y = 0f; o.Normalize();
                        bool ok = false;
                        for (float s = 0.25f; s <= 3f && !ok; s += 0.25f) if (Free(p + o * s, r * 1.4f)) { KaidoDiag.Hit("signal.moved", p); p += o * s; ok = true; }
                        for (float rr = 0.5f; rr <= 4f && !ok; rr += 0.5f)
                            for (int k = 0; k < 16 && !ok; k++)
                            {
                                float ang = k * Mathf.PI * 2f / 16f;
                                Vector3 q = p + new Vector3(Mathf.Cos(ang), 0f, Mathf.Sin(ang)) * rr;
                                if (Free(q, r * 1.4f)) { KaidoDiag.Hit("signal.moved", p); p = q; ok = true; }
                            }
                        if (!ok) { KaidoDiag.Hit("signal.skipped", p); return -1; }
                        if (!KaidoWalkBands.Free(net, p)) { KaidoDiag.Hit("signal.skipped", p); return -1; }   // ずらした先が横断歩道の帯なら立てない
                    }
                    p = KaidoStandPlace.ClearOfLines(net, p, r * 1.3f, top);   // 同じ所の柵・植え込みなどにかかるなら、その外へ（電柱の通信線より高い柱は通信線の帯も）
                    if (!Free(p, r)) { KaidoDiag.Hit("signal.skipped", p); return -1; }   // 柵を避けて車道へ戻ったなら立てない
                    // 最後の位置（柵をよけた後）でも横断歩道の歩く帯の外（検査と同じ点・同じ帯。柱の面まで外）。入っていれば帯の外へ、だめなら立てない
                    if (!KaidoWalkBands.Free(net, p, r))
                    {
                        p = KaidoWalkBands.Off(net, p, r * 1.3f);
                        if (!KaidoWalkBands.Free(net, p, r) || !Free(p, r)) { KaidoDiag.Hit("signal.skipped", p); return -1; }
                    }
                    // 灯器を根元から決まった高さに付ける柱（歩行者用）は、灯器の下端が路面から決まった高さになる地面にだけ（標識の板と同じ規則）
                    if (!KaidoStandPlace.Foot(foot, p, headOnFoot ? PedCenterY - PedH * 0.5f : float.NaN, KaidoDecals.PoleBury, out float fy)) { KaidoDiag.Hit("signal.skipped", p); return -1; }
                    // 根元を面（路面・歩道・テレイン）に合わせる。柱の頭の高さは変えない（灯器・腕は交差点の高さで決まっている）
                    if (!headOnFoot) top += p.y - fy;
                    p.y = fy;
                    for (int i = 0; i < poles.Count; i++)
                    {
                        var q = poles[i];
                        if (new Vector2(q.p.x - p.x, q.p.z - p.z).magnitude < 1.6f) { poles[i] = (q.p, Mathf.Max(q.top, top), Mathf.Max(q.r, r)); return i; }
                    }
                    poles.Add((p, top, r));
                    return poles.Count - 1;
                }

                float maxHalf = 0f; foreach (var b in g.approaches) maxHalf = Mathf.Max(maxHalf, b.half);
                foreach (var A in g.approaches)
                {
                    var ow = net.SegmentOneWay(A.arm.spline);
                    // ---- 車用: この枝から入ってくる車向け ----
                    if (ow == KaidoNetwork.OneWay.None || KaidoParallel.Approaching(net, A.arm))
                    {
                        Vector3 d = -A.dir, left = A.right;   // 運転者の進む向きと、運転者から見た左
                        Approach O = null; float od = 0.7f;
                        foreach (var b in g.approaches) { float k = Vector3.Dot(b.dir, d); if (b != A && k > od) { od = k; O = b; } }
                        // 向こう側の枝の、横断歩道の外（停止線の側）。横断歩道が無ければ停止線の外の縁、停止線も無ければ切り口から 1.5m
                        float far = O != null ? O.markTrim + (O.arm.crosswalk ? x.crosswalkInset + x.crosswalkLength + PoleClear : O.arm.stopLine ? x.stopLineGap + x.stopLineWidth : 1.5f) : maxHalf + 2.5f;
                        Vector3 baseA = C + A.right * A.lat;
                        float y0 = O != null ? Height(net, O, far) : C.y;
                        Vector3 polePos = baseA + d * far + left * (A.half + 1.0f); polePos.y = y0;
                        float headLat = ow == KaidoNetwork.OneWay.None ? A.half * 0.5f : 0f;
                        Vector3 headPos = baseA + d * far + left * headLat; headPos.y = y0 + HeadBottom + HeadH * 0.5f;
                        Vector3 outward = left;
                        if (O != null)
                        {
                            // 向こう側の枝の上で測る（曲がる枝・幅の違う枝でも、柱はその枝の縁の外）。運転者の左 = 向こう側の枝の左
                            ArmAt(net, O, far, out var op, out var orr);
                            outward = -orr;
                            polePos = op + outward * (O.half + 1.0f); polePos.y = y0;
                            headLat = ow == KaidoNetwork.OneWay.None ? Mathf.Min(A.half, O.half) * 0.5f : 0f;
                            headPos = op + outward * headLat; headPos.y = y0 + HeadBottom + HeadH * 0.5f;
                        }
                        int pi = Pole(polePos, PoleTop, PoleR, outward);
                        var timing = new Vector4(A.arm.greenStart, A.arm.greenLength, sig.yellow, sig.pedFlash);
                        var arm = A.arm;
                        Car car = pi >= 0 ? new Car { pole = pi, head = headPos, face = -d } : null;
                        if (car != null) cars.Add(car);
                        if (pi >= 0) heads.Add(() =>
                        {
                            Vector3 pp = poles[pi].p;
                            Vector3 hp = car.head;   // 同じ柱の灯器どうしが重なれば Spread がずらした位置（高さも）
                            // 腕（柱から灯器の上まで）と吊り金具
                            Vector3 armB = hp; armB.y = y0 + ArmY + car.raise;
                            Vector3 armA = new Vector3(pp.x, armB.y, pp.z);   // 腕の根元は灯器と同じ高さ（柱の根元は面に合わせて上下する）
                            m.Cylinder(armA, armB + (armB - armA).normalized * 0.15f, 0.055f, 1, 6);
                            float hangTop = armB.y, hangBottom = hp.y + HeadH * 0.5f;
                            if (hangTop > hangBottom) m.Box(new Vector3(hp.x, (hangTop + hangBottom) * 0.5f, hp.z), left, Vector3.up, -d, new Vector3(0.03f, (hangTop - hangBottom) * 0.5f, 0.03f), 1);
                            // 灯器: 前（-d 側 = 運転者側）にレンズ。運転者から見て左から 青・黄・赤
                            Vector3 f = -d;
                            m.Box(hp, left, Vector3.up, f, new Vector3(HeadW * 0.5f, HeadH * 0.5f, HeadD * 0.5f), 0);
                            for (int k = 0; k < 3; k++)
                            {
                                Vector3 lc = hp + left * (LensGap * (1 - k)) + f * (HeadD * 0.5f + 0.004f);
                                m.Lens(lc, -left, Vector3.up, f, Lens, Lens, timing, new Vector4(sig.cycle, sig.offset, k, Mode(sig, arm, false)));
                                m.Hood(lc, left, Vector3.up, f, Lens * 0.56f, 0.15f, 0);   // 庇（レンズの上半分を囲む丸いフード）
                            }
                            // 灯器の背面の取付金具（腕から吊る部分の受け）
                            m.Box(hp - f * (HeadD * 0.5f + 0.03f), left, Vector3.up, f, new Vector3(0.12f, 0.08f, 0.03f), 1);
                        });
                    }

                    // ---- 歩行者用: この枝を渡る横断歩道の両端。柱は横断歩道の外の縁から PoleClear 外（停止線の側）の歩道に ----
                    if (A.arm.crosswalk)
                    {
                        float dc = A.markTrim + x.crosswalkInset + x.crosswalkLength + PoleClear;
                        ArmAt(net, A, dc, out var mid, out var ar);
                        float y = Height(net, A, dc);
                        var timing = new Vector4(A.arm.pedStart, A.arm.pedLength, sig.yellow, sig.pedFlash);
                        float mode = Mode(sig, A.arm, true);
                        foreach (float side in new[] { 1f, -1f })
                        {
                            Vector3 end = mid + ar * (side * (A.half + 0.8f)); end.y = y;
                            Vector3 f = -ar * side;                            // 向こう岸へ向ける
                            Vector3 rr = Vector3.Cross(Vector3.up, f).normalized;
                            int pi = Pole(end, PedPoleTop, PedPoleR, -f, true);
                            if (pi < 0) continue;
                            heads.Add(() =>
                            {
                                Vector3 pp = poles[pi].p; float pr = poles[pi].r;
                                Vector3 hc = pp + f * (pr + PedD * 0.5f) + Vector3.up * PedCenterY;
                                m.Box(hc, rr, Vector3.up, f, new Vector3(PedW * 0.5f, PedH * 0.5f, PedD * 0.5f), 0);
                                Vector3 face = hc + f * (PedD * 0.5f + 0.004f);
                                m.Lens(face + Vector3.up * (PedH * 0.25f), rr, Vector3.up, f, PedLens, PedLens, timing, new Vector4(sig.cycle, sig.offset, 4, mode));   // 上: 赤（止まれ）
                                m.Lens(face - Vector3.up * (PedH * 0.25f), rr, Vector3.up, f, PedLens, PedLens, timing, new Vector4(sig.cycle, sig.offset, 3, mode));   // 下: 青（進め）
                                m.Hood(face + Vector3.up * (PedH * 0.25f), rr, Vector3.up, f, PedLens * 0.6f, 0.12f, 0);
                                m.Hood(face - Vector3.up * (PedH * 0.25f), rr, Vector3.up, f, PedLens * 0.6f, 0.12f, 0);
                                // 柱に抱かせるバンド（上下 2 か所）
                                foreach (float by in new[] { PedCenterY - PedH * 0.3f, PedCenterY + PedH * 0.3f })
                                    m.Box(pp + f * (pr + 0.01f) + Vector3.up * by, rr, Vector3.up, f, new Vector3(0.05f, 0.025f, 0.02f), 1);
                            });
                        }
                    }
                }
                Spread(cars, poles);
                if (polesOnly) return new Piece { poles = poles, cars = cars };   // 柱の位置だけ（標識を先に柱からよけるため。メッシュは作らない）
                foreach (var h in heads) h();
                foreach (var (p, top, r) in poles)
                {
                    m.Cylinder(p, p + Vector3.up * top, r, 1, 10);
                    m.Cylinder(p + Vector3.up * top, p + Vector3.up * (top + 0.05f), r * 1.12f, 1, 10);   // 頭のキャップ
                    m.Cylinder(p + Vector3.down * 0.5f, p + Vector3.up * 0.25f, r * 1.3f, 1, 10);   // 根元の巻き（地面から少し出す）
                    m.Cylinder(p + Vector3.down * KaidoDecals.PoleBury, p + Vector3.down * 0.5f, r * 1.4f, 1, 10);   // 地面の下まで（道路を地面より高くしても浮かない）
                }
                return new Piece { m = m, poles = poles, cars = cars };
        }

        /// <summary>信号のある交差点すべての柱の位置と太さ（ネットワークのローカル）。標識を先に柱からよけるのに使う。</summary>
        public static List<(Vector3 p, float r)> PolePlan(KaidoNetwork net, List<KaidoNodes.Geometry> geoms, KaidoRoadCover cover, KaidoFoot foot)
        {
            var res = new List<(Vector3 p, float r)>();
            for (int gi = 0; gi < geoms.Count; gi++)
            {
                var g = geoms[gi]; var sig = g.node.signal;
                if (sig == null || sig.mode == KaidoNetwork.SignalMode.None || g.approaches.Count < 3) continue;
                KaidoDiag.Mute++;   // 柱をずらした・立てなかった数は信号を作るときに数える
                try { foreach (var (p, _, r) in MakePiece(net, g, cover, foot, true).poles) res.Add((p, r)); }
                finally { KaidoDiag.Mute--; }
            }
            return res;
        }

        /// <summary>
        /// 標識の根元 sp を信号の柱から離す。柱のまわり（根元の巻き r*1.3 ＋ SignClear）に入っていれば、その円の上で元の向きに近い順に、
        /// 車道でも横断歩道の帯でもない所へ移す（高さはそのまま）。置ける所が無ければ false。標識の置き場所（KaidoSigns）と、信号を作るときの守りの両方がこれを使う。
        /// </summary>
        internal static bool ClearOfPoles(KaidoNetwork net, KaidoRoadCover cover, List<(Vector3 p, float r)> poles, ref Vector3 sp, out bool moved)
        {
            moved = false;
            bool Inside(Vector3 q) { foreach (var (p, r) in poles) { Vector3 v = q - p; v.y = 0f; if (v.magnitude < r * 1.3f + SignClear - PoleTol) return true; } return false; }
            for (int pass = 0; pass < 3; pass++)   // 1 本からよけた先が別の柱のまわりなら、もう一度
            {
                bool hit = false;
                foreach (var (p, r) in poles)
                {
                    Vector3 v = sp - p; v.y = 0f;
                    float need = r * 1.3f + SignClear;
                    if (v.magnitude >= need - PoleTol) continue;
                    hit = true;
                    v = v.sqrMagnitude > 1e-6f ? v.normalized : Vector3.right;
                    float a0 = Mathf.Atan2(v.z, v.x);
                    bool ok = false;
                    for (int k = 0; k < 16 && !ok; k++)
                    {
                        float a = a0 + ((k + 1) / 2) * (k % 2 == 1 ? 1f : -1f) * Mathf.PI / 8f;
                        Vector3 q = p + new Vector3(Mathf.Cos(a), 0f, Mathf.Sin(a)) * (need + PoleTol);   // 少し外（遠い座標の丸めで守りが「中」と見ないように）
                        if (!KaidoWalkBands.Free(net, q) || !cover.Clear(q, 0.3f) || Inside(q)) continue;   // ほかの柱のまわりにも入らない所
                        sp = new Vector3(q.x, sp.y, q.z); ok = true;
                    }
                    if (!ok) return false;
                    moved = true;
                }
                if (!hit) return true;
            }
            return !Inside(sp);
        }

        /// <summary>
        /// pieces が null でなければ交差点ごとの部品をそこに覚える。reuse(交差点の番号) が true の交差点は覚えた部品を使い回す（部分再生成用）。
        /// 標識・付属物を柱からよける所は毎回全部の交差点でやる。keep が null でなく、どの交差点の部品も作り直さず減りもしなければ keep を返す（前と同じメッシュ）。
        /// </summary>
        public static Mesh Build(KaidoNetwork net, List<KaidoNodes.Geometry> geoms, KaidoRoadCover cover = null, KaidoFoot foot = null, Piece[] pieces = null, System.Func<int, bool> reuse = null, Mesh keep = null)
        {
            bool changed = keep == null || pieces == null || reuse == null;
            var order = new List<Piece>();
            var all = new M();
            var x = net.intersection;
            // 柱を車道の上に立てない（標識と同じ。道路が近い・重なる所）
            if (cover == null) { cover = new KaidoRoadCover(); cover.AddRoad(KaidoGenerator.RoadMesh(net)); }
            if (foot == null) foot = new KaidoFoot(net);
            // 標識（先に立ててある）の位置は 1 回だけ読み、動かしたら書き戻す（交差点ごとに全部の標識の Transform を読まない）
            var signsT = net.transform.Find(KaidoNetwork.SignsChildName);
            var signList = new List<Transform>(); var signPos = new List<Vector3>(); var signGone = new List<bool>();
            if (signsT != null) foreach (Transform st in signsT) { signList.Add(st); signPos.Add(st.localPosition); signGone.Add(false); }
            for (int gi = 0; gi < geoms.Count; gi++)
            {
                var g = geoms[gi];
                var sig = g.node.signal;
                if (sig == null || sig.mode == KaidoNetwork.SignalMode.None || g.approaches.Count < 3) { if (pieces != null) { if (pieces[gi] != null) changed = true; pieces[gi] = null; } continue; }
                var pc = pieces != null && reuse != null && reuse(gi) ? pieces[gi] : null;
                if (pc == null)
                {
                pc = MakePiece(net, g, cover, foot, false);
                changed = true;
                if (pieces != null) pieces[gi] = pc;
                }
                // 標識（先に立ててある）と柱を重ねない: 柱のまわり（根元の巻き＋標識の板の半分）に入った標識は、柱から離れる向きへ押し出して根元を面に合わせ直す
                // 柱のまわりの範囲（いちばん広い need）の外の標識は見なくてよい
                float px0 = float.MaxValue, px1 = float.MinValue, pz0 = float.MaxValue, pz1 = float.MinValue;
                foreach (var (p, top, r) in pc.poles) { float nd = r * 1.3f + SignClear; px0 = Mathf.Min(px0, p.x - nd); px1 = Mathf.Max(px1, p.x + nd); pz0 = Mathf.Min(pz0, p.z - nd); pz1 = Mathf.Max(pz1, p.z + nd); }
                for (int si = 0; si < signList.Count; si++)
                {
                    if (signGone[si]) continue;
                    var st = signList[si];
                    { var q0 = signPos[si]; if (q0.x < px0 - 0.01f || q0.x > px1 + 0.01f || q0.z < pz0 - 0.01f || q0.z > pz1 + 0.01f) continue; }
                    {
                        // 標識の置き場所で先によけてある（KaidoSigns）。ここは同じ規則の守り
                        var pl = new List<(Vector3 p, float r)>(); foreach (var (p, _, r) in pc.poles) pl.Add((p, r));
                        Vector3 sp = signPos[si];
                        if (!ClearOfPoles(net, cover, pl, ref sp, out bool mv)) { KaidoDiag.Hit("sign.offSignalSkipped", sp); Object.DestroyImmediate(st.gameObject); signGone[si] = true; continue; }   // 置ける所が無ければ立てない
                        if (!mv) continue;
                        if (!KaidoStandPlace.Foot(foot, sp, KaidoSigns.SignBoardBottom, KaidoDecals.PoleBury, out float sy)) { KaidoDiag.Hit("sign.offSignalSkipped", sp); Object.DestroyImmediate(st.gameObject); signGone[si] = true; continue; }
                        sp.y = sy;
                        st.localPosition = sp;
                        signPos[si] = st.localPosition;
                        KaidoDiag.Hit("sign.offSignal", sp);
                    }
                }
                // 街路樹・プレハブ（先に並べてある）: 柱・灯器に枝葉がかかる物は立てない（交差点の角の木は信号を隠すので植えない）
                var attT = net.transform.Find(KaidoNetwork.AttachmentsChildName);
                var attList = new List<Transform>();
                if (attT != null) foreach (Transform at in attT) attList.Add(at);
                foreach (var at in attList)
                {
                    var rs = at.GetComponentsInChildren<Renderer>();
                    if (rs.Length == 0) continue;
                    var bb = rs[0].bounds; foreach (var rr in rs) bb.Encapsulate(rr.bounds);
                    float rad = Mathf.Max(bb.extents.x, bb.extents.z);
                    Vector3 c = net.transform.InverseTransformPoint(bb.center);
                    bool hit = false;
                    foreach (var (p, top, r) in pc.poles) if (new Vector2(c.x - p.x, c.z - p.z).magnitude < rad + r * 1.3f + 0.05f) { hit = true; break; }
                    foreach (var car in pc.cars) if (new Vector2(c.x - car.head.x, c.z - car.head.z).magnitude < rad + HeadW) { hit = true; break; }
                    if (!hit) continue;
                    KaidoDiag.Hit("attachment.offSignal", c);
                    Object.DestroyImmediate(at.gameObject);
                }
                order.Add(pc);
            }
            if (!changed) return keep;
            int nv = 0; var nt = new int[all.tri.Length];
            foreach (var pc in order) { nv += pc.m.v.Count; for (int s = 0; s < nt.Length; s++) nt[s] += pc.m.tri[s].Count; }
            all.v.Capacity = all.n.Capacity = all.uv.Capacity = all.t2.Capacity = all.t3.Capacity = nv;   // 足しながら伸ばし直さない
            for (int s = 0; s < nt.Length; s++) all.tri[s].Capacity = nt[s];
            foreach (var pc in order) all.Append(pc.m);
            if (all.v.Count == 0) return null;
            var mesh = new Mesh { name = "signals", indexFormat = all.v.Count > 65000 ? IndexFormat.UInt32 : IndexFormat.UInt16 };
            mesh.SetVertices(all.v); mesh.SetNormals(all.n); mesh.SetUVs(0, all.uv); mesh.SetUVs(2, all.t2); mesh.SetUVs(3, all.t3);
            mesh.subMeshCount = 3;
            for (int i = 0; i < 3; i++) mesh.SetTriangles(all.tri[i], i);
            mesh.RecalculateBounds();
            return mesh;
        }

        /// <summary>灯器・柱・灯火のマテリアル（サブメッシュの順）。</summary>
        public static Material[] Materials()
        {
            string path = KaidoDecals.DecalFolder + "/SignalLamp.mat";
            var lamp = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (lamp == null)
            {
                lamp = new Material(Shader.Find("Kaido/Signal Lamp"));
                AssetDatabase.CreateAsset(lamp, path);
            }
            return new[] { KaidoRoadside.MaterialFor(HeadColor), KaidoRoadside.MaterialFor(PoleColor), lamp };
        }
    }
}
