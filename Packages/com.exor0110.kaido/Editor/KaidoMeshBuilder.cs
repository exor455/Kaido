using System.Collections.Generic;
using Unity.Mathematics;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>スプラインの適応サンプリングと道路メッシュの組み立て。</summary>
    public static class KaidoMeshBuilder
    {
        public struct Sample
        {
            public Vector3 pos;
            public Vector3 forward;
            public Vector3 right;
            public Vector3 up;
            public float distance;
            // 交差点の手前の右左折車線（18）。extra = 左右それぞれに広げる幅、inSide = 交差点へ入ってくる車の側（-1 左 / +1 右 / 0 なし）、
            // inShift = 入ってくる側の車線の横のずれ（左折車線を足すと外へ、右折車線を足すと中央側に空きができる）
            public float extra, inShift;
            public int inSide;
            // 区間の幅の変化（始まりの幅 → 終わりの幅を直線で）。taper = 始まりの幅からの片側の増え（減れば負）、half = 始まりの幅の半分
            public float taper, half;
            // 始点の並び → 終点の並びへの移り具合（交差点の切り口 0 → 切り口 1）。車線の数・並びが変わる区間の区画線で使う
            public float frac;
            // バスベイ（KaidoBusBays）: 左右それぞれの縁を外へ広げる幅（その側だけ）
            public float bayL, bayR;
        }

        /// <summary>side の側（-1 左 / +1 右）のバスベイの広がり。</summary>
        public static float Bay(Sample s, int side) => side < 0 ? s.bayL : side > 0 ? s.bayR : 0f;

        /// <summary>ストリップ上の距離 d のバスベイの広がり（左・右）。</summary>
        public static void BayAt(List<Sample> strip, float d, out float left, out float right)
        {
            left = right = 0f;
            int n = strip.Count;
            if (n == 0) return;
            if (d <= strip[0].distance) { left = strip[0].bayL; right = strip[0].bayR; return; }
            if (d >= strip[n - 1].distance) { left = strip[n - 1].bayL; right = strip[n - 1].bayR; return; }
            int lo = 0, hi = n - 1;
            while (hi - lo > 1) { int mid = (lo + hi) / 2; if (strip[mid].distance <= d) lo = mid; else hi = mid; }
            float t = Mathf.InverseLerp(strip[lo].distance, strip[hi].distance, d);
            left = Mathf.Lerp(strip[lo].bayL, strip[hi].bayL, t);
            right = Mathf.Lerp(strip[lo].bayR, strip[hi].bayR, t);
        }

        /// <summary>沿道を作る間だけ、その線の側（+1 右 / -1 左）を入れる。Interpolate がその側へ広がった分だけ位置をずらす。</summary>
        public static int ShiftSide;

        /// <summary>ストリップ上の距離 d の幅の変化（taper, half）。</summary>
        public static void TaperAt(List<Sample> strip, float d, out float taper, out float half) => TaperAt(strip, d, out taper, out half, out _);

        public static float FracAt(List<Sample> strip, float d) { TaperAt(strip, d, out _, out _, out float f); return f; }

        public static void TaperAt(List<Sample> strip, float d, out float taper, out float half, out float frac)
        {
            taper = half = frac = 0f;
            int n = strip.Count;
            if (n == 0) return;
            if (d <= strip[0].distance) { taper = strip[0].taper; half = strip[0].half; frac = strip[0].frac; return; }
            if (d >= strip[n - 1].distance) { taper = strip[n - 1].taper; half = strip[n - 1].half; frac = strip[n - 1].frac; return; }
            int lo = 0, hi = n - 1;
            while (hi - lo > 1) { int mid = (lo + hi) / 2; if (strip[mid].distance <= d) lo = mid; else hi = mid; }
            float t = Mathf.InverseLerp(strip[lo].distance, strip[hi].distance, d);
            taper = Mathf.Lerp(strip[lo].taper, strip[hi].taper, t);
            frac = Mathf.Lerp(strip[lo].frac, strip[hi].frac, t);
            half = strip[lo].half;
        }

        /// <summary>
        /// 区画線の横位置を、幅の変わる区間のその場所の位置に写す。edge（道の縁に付く線）は縁と一緒に taper だけ動き、
        /// 中の線（中央線・車線境界線）は幅に比例して広がる（中央線は動かない）。
        /// </summary>
        public static float MapTaper(float lat, float taper, float half, bool edge)
        {
            if (Mathf.Abs(taper) < 1e-5f || half <= 1e-3f) return lat;
            if (edge) return lat + Mathf.Sign(lat) * taper;
            return lat * (half + taper) / half;
        }

        /// <summary>ストリップ上の距離 d の広がり（extra, inShift, inSide）。</summary>
        public static void WidenAt(List<Sample> strip, float d, out float extra, out float inShift, out int inSide)
        {
            extra = inShift = 0f; inSide = 0;
            int n = strip.Count;
            if (n == 0) return;
            if (d <= strip[0].distance) { extra = strip[0].extra; inShift = strip[0].inShift; inSide = strip[0].inSide; return; }
            if (d >= strip[n - 1].distance) { extra = strip[n - 1].extra; inShift = strip[n - 1].inShift; inSide = strip[n - 1].inSide; return; }
            int lo = 0, hi = n - 1;
            while (hi - lo > 1) { int mid = (lo + hi) / 2; if (strip[mid].distance <= d) lo = mid; else hi = mid; }
            float t = Mathf.InverseLerp(strip[lo].distance, strip[hi].distance, d);
            extra = Mathf.Lerp(strip[lo].extra, strip[hi].extra, t);
            inShift = Mathf.Lerp(strip[lo].inShift, strip[hi].inShift, t);
            inSide = strip[lo].inSide != 0 ? strip[lo].inSide : strip[hi].inSide;
        }

        /// <summary>
        /// 区画線の横位置を、右左折車線で広がった所の位置に写す（中央 0 → 対向側へずれた中央線、入ってくる側の線 → inShift だけずらす、出ていく側 → 外へ extra）。
        /// edge なら道の縁に付く線（外側線・横断歩道の端）として、外へ extra だけ広げる。
        /// </summary>
        public static float MapLat(float lat, float extra, float inShift, int inSide, bool edge)
        {
            if (inSide == 0 || extra <= 0f) return lat;
            if (edge) return lat + Mathf.Sign(lat) * extra;
            if (Mathf.Abs(lat) < 1e-4f) return -inSide * extra;
            return Mathf.Sign(lat) == inSide ? lat + inShift : lat - inSide * extra;
        }

        /// <summary>複数サブメッシュ対応の頂点バッファ。</summary>
        public class Builder
        {
            public readonly List<Vector3> v = new List<Vector3>();
            public readonly List<Vector3> n = new List<Vector3>();
            public readonly List<Vector2> uv = new List<Vector2>();
            public readonly List<List<int>> tri = new List<List<int>> { new List<int>() };
            // 境目の帯の混ぜ量（頂点色 R。0 = 自分のマテリアル → 1 = 隣のマテリアル）。入れた頂点まで（その先は 0）。帯が無ければ空
            public readonly List<float> bw = new List<float>();

            public void SetBlend(int i, float t)
            {
                while (bw.Count <= i) bw.Add(0f);
                bw[i] = t;
            }

            public List<int> Sub(int i)
            {
                while (tri.Count <= i) tri.Add(new List<int>());
                return tri[i];
            }

            public int Add(Vector3 p, Vector3 normal, Vector2 t)
            {
                v.Add(p); n.Add(normal); uv.Add(t);
                return v.Count - 1;
            }

            /// <summary>
            /// 四角形 a,b,c,d（インデックス）。2 枚の三角形それぞれを、幾何法線が normal 側を向くように巻く。
            /// 1 枚目だけで向きを決めると、1 枚目が潰れている（角の歩道で外縁の 2 点が街区の角の同じ点に集まる）とき向きが当てにならず、
            /// 2 枚目が裏返って穴になる。四角がへこんでいて a-c で切ると 2 枚が逆向きになるときは b-d で切る。
            /// a-c で切ると細長い三角形（Sliver: 1 点が向かいの辺のほぼ上にある四角）ができ、b-d なら 2 枚とも細長くならず向きもそろうときも b-d で切る。
            /// </summary>
            public void Quad(int a, int b, int c, int d, Vector3 normal, int sub = 0)
            {
                float s1 = Vector3.Dot(Vector3.Cross(v[b] - v[a], v[c] - v[a]), normal), s2 = Vector3.Dot(Vector3.Cross(v[c] - v[a], v[d] - v[a]), normal);
                if (s1 * s2 < 0f && Mathf.Abs(s1) > 1e-8f && Mathf.Abs(s2) > 1e-8f) { Tri(a, b, d, normal, sub); Tri(b, c, d, normal, sub); return; }
                if ((Sliver(v[a], v[b], v[c]) || Sliver(v[a], v[c], v[d])) && !Sliver(v[a], v[b], v[d]) && !Sliver(v[b], v[c], v[d]))
                {
                    float t1 = Vector3.Dot(Vector3.Cross(v[b] - v[a], v[d] - v[a]), normal), t2 = Vector3.Dot(Vector3.Cross(v[c] - v[b], v[d] - v[b]), normal);
                    if (t1 * t2 > 0f) { Tri(a, b, d, normal, sub); Tri(b, c, d, normal, sub); return; }
                }
                Tri(a, b, c, normal, sub); Tri(a, c, d, normal, sub);
            }

            /// <summary>位置で四角形を足す（頂点を 4 つ新規に作る）。</summary>
            public void Quad(Vector3 a, Vector3 b, Vector3 c, Vector3 d, Vector3 normal, int sub = 0)
            {
                int i = Add(a, normal, new Vector2(0, 0));
                Add(b, normal, new Vector2(0, 1)); Add(c, normal, new Vector2(1, 1)); Add(d, normal, new Vector2(1, 0));
                Quad(i, i + 1, i + 2, i + 3, normal, sub);
            }

            public void Tri(int a, int b, int c, Vector3 normal, int sub = 0)
            {
                var t = Sub(sub);
                Vector3 g = Vector3.Cross(v[b] - v[a], v[c] - v[a]);
                if (!Visible(a, b, c)) return;
                if (Vector3.Dot(g, normal) >= 0f) { t.Add(a); t.Add(b); t.Add(c); } else { t.Add(a); t.Add(c); t.Add(b); }
            }

            /// <summary>
            /// 面積 1mm² 以上で、幅（いちばん長い辺に対する高さ）1mm 以上の三角形か。これ未満は作らない（急カーブの内側で縁の点が 1 点に集まった四角、
            /// 外形の同じ位置の 2 点、扇で隣の外縁の点が 1mm 未満ずれた四角の片方、車道に掛かった沿道を切ったときの境目の点が頂点に重なった物など。
            /// 見えず、影と当たり判定を乱すだけ。抜いても隙間は 1mm 未満）。
            /// 細長い三角形（Sliver: 幅 MinStep 未満で長さの 1/100 未満。急カーブの内側や詰めた外縁で幅のある帯がつぶれた所、切り口の点が頂点の
            /// すぐそばに来た所）も作らない。四角は Quad が細長くならない切り方を先に選ぶので、残るのは面そのものがつぶれた所だけ（抜いた隙間は 5mm 未満）。
            /// </summary>
            public bool Visible(int a, int b, int c)
            {
                Vector3 e0 = v[b] - v[a], e1 = v[c] - v[a], e2 = v[c] - v[b];
                float cr = Vector3.Cross(e0, e1).sqrMagnitude;
                if (cr < 4e-12f) return false;
                float l2 = Mathf.Max(e0.sqrMagnitude, Mathf.Max(e1.sqrMagnitude, e2.sqrMagnitude));
                return cr >= 1e-6f * l2 && !Sliver(v[a], v[b], v[c]);   // (2 × 面積 / 長い辺)² ≥ 1mm²
            }

            public Mesh ToMesh(string name, bool withAttributes, bool withUV = true, bool dropped = false)
            {
                // Tri を通らずに足した三角形（沿道を車道で切った物など）も同じ決まりで落とす（dropped: もう落としてある）
                if (!dropped)
                foreach (var t in tri)
                {
                    int w = 0;
                    for (int i = 0; i + 2 < t.Count; i += 3)
                        if (Visible(t[i], t[i + 1], t[i + 2])) { t[w++] = t[i]; t[w++] = t[i + 1]; t[w++] = t[i + 2]; }
                    t.RemoveRange(w, t.Count - w);
                }
                var m = new Mesh { name = name };
                m.indexFormat = v.Count > 65000 ? IndexFormat.UInt32 : IndexFormat.UInt16;
                m.SetVertices(v);
                if (withAttributes) { m.SetNormals(n); if (withUV) m.SetUVs(0, uv); }
                if (withAttributes && bw.Count > 0)
                {
                    var cols = new List<Color32>(v.Count);
                    for (int i = 0; i < v.Count; i++) cols.Add(new Color32((byte)Mathf.RoundToInt(Mathf.Clamp01(i < bw.Count ? bw[i] : 0f) * 255f), 0, 0, 255));
                    m.SetColors(cols);
                }
                int subs = 0;
                for (int i = 0; i < tri.Count; i++) if (tri[i].Count > 0) subs = i + 1;
                m.subMeshCount = Mathf.Max(1, subs);
                for (int i = 0; i < m.subMeshCount; i++) m.SetTriangles(i < tri.Count ? tri[i] : new List<int>(), i, true);
                return m;
            }
        }

        /// <summary>
        /// 1 本のスプラインを距離で歩きながら、直線部は maxSeg まで間引き、方向が angleDeg 以上変わる所で区切る。
        /// 結果は toRoot で変換した座標。startTrim / endTrim ぶん両端を切り詰める。短すぎれば null。
        /// </summary>
        /// <remarks>
        /// minRadius &gt; 0 なら、折れた点（直線ツールの角）を半径 minRadius の円弧に置き換える（スプラインは変えない）。
        /// 円弧の分割点の distance は角の前後の距離を等分した値（区画線・沿道の範囲がスプラインの距離のまま使える）。
        /// 前後の辺が短くて半径を取りきれない角は小さい半径で丸め、その位置を tight に入れる（toRoot の座標）。
        /// </remarks>
        public static List<Sample> SampleSpline(Spline spline, Matrix4x4 toRoot,
            float minSeg, float maxSeg, float angleDeg, float startTrim = 0f, float endTrim = 0f,
            float minRadius = 0f, List<Vector3> tight = null, Flatten flatten = null)
        {
            if (spline == null || spline.Count < 2) return null;
            minSeg = Mathf.Max(0.05f, minSeg);
            maxSeg = Mathf.Max(minSeg, maxSeg);
            float probe = Mathf.Max(0.05f, minSeg * 0.5f);

            float total = spline.GetLength();
            float start = Mathf.Max(0f, startTrim);
            float length = total - Mathf.Max(0f, endTrim);
            if (length - start < 0.01f) return null;   // 切り口と切り口の間に長さがあれば帯を作る（短い区間で両側の交差点の面の間に抜けを残さない）

            // 点（ノット）の距離。折れた点（直線ツールの角）はそこで必ず分割する。
            // 分割しないと手前の分割点から角の先へ斜めに結ばれ、路面が角を通らずにねじれる
            var kds = new List<float> { 0f };
            for (int k = 1; k < spline.Count - 1; k++) kds.Add(spline.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance));
            kds.Add(total);
            // 角ごとに、円弧が角の前後へはみ出す長さ T = R・tan(θ/2)。前後の辺の半分と切り詰めの範囲を超えないよう縮める
            var corners = new List<(float kd, float T)>();
            for (int k = 1; k < kds.Count - 1; k++)
            {
                float kd = kds[k];
                if (kd <= start + 0.05f || kd >= length - 0.05f) continue;
                float theta = CornerAngle(spline, kd, toRoot);
                if (theta < 3f) continue;
                float T = 0f;
                if (minRadius > 0f)
                {
                    float tanHalf = Mathf.Tan(Mathf.Min(theta, 170f) * 0.5f * Mathf.Deg2Rad);
                    float want = minRadius * tanHalf;
                    float room = Mathf.Min(Mathf.Min((kd - kds[k - 1]) * 0.5f, (kds[k + 1] - kd) * 0.5f), Mathf.Min(kd - start - 0.05f, length - kd - 0.05f));
                    T = Mathf.Min(want, Mathf.Max(0f, room));
                    if (T < want - 0.01f && tight != null) tight.Add(Evaluate(spline, kd, toRoot).pos);
                }
                corners.Add((kd, T));
            }
            int nextCorner = 0;
            // 折れていない点も分割点にする（点の高さがそのまま路面に出る。地面に合わせて足した点が路面に効くように）
            var plain = new List<float>();
            for (int k = 1; k < kds.Count - 1; k++)
            {
                float kd = kds[k];
                if (kd <= start + 0.05f || kd >= length - 0.05f) continue;
                bool isCorner = false; foreach (var c in corners) if (Mathf.Abs(c.kd - kd) < 1e-3f) { isCorner = true; break; }
                if (!isCorner) plain.Add(kd);
            }
            int nextPlain = 0;

            var strip = new List<Sample>();
            Sample last = Evaluate(spline, start, toRoot);
            strip.Add(last);

            for (float d = start + probe; d < length; d += probe)
            {
                while (nextPlain < plain.Count && plain[nextPlain] <= last.distance + 0.02f) nextPlain++;
                if (nextPlain < plain.Count && d >= plain[nextPlain] && (nextCorner >= corners.Count || plain[nextPlain] < corners[nextCorner].kd - corners[nextCorner].T))
                {
                    var ks = Evaluate(spline, plain[nextPlain++], toRoot);
                    if (ks.distance - last.distance > 0.02f) { strip.Add(ks); last = ks; }
                    continue;
                }
                if (nextCorner < corners.Count && d >= corners[nextCorner].kd - corners[nextCorner].T)
                {
                    var (kd, T) = corners[nextCorner++];
                    if (T < 0.05f)
                    {
                        var ks = Corner(spline, kd, toRoot);
                        if (ks.HasValue && kd - last.distance > 0.02f) { strip.Add(ks.Value); last = ks.Value; }
                    }
                    else
                    {
                        foreach (var a in Arc(spline, kd, T, angleDeg, toRoot))
                            if (a.distance - last.distance > 0.02f) { strip.Add(a); last = a; }
                        d = kd + T;   // 円弧の先から歩きなおす
                    }
                    continue;
                }
                Sample s = Evaluate(spline, d, toRoot);
                float since = d - last.distance;
                float angle = Vector3.Angle(last.forward, s.forward);
                // 路面の傾き（上向き）が 0.5° 変わったら区切る: 片勾配の変わり目でねじれた四角形が対角線で折れ、
                // 区画線（四角形の中をなめらかに補間）が路面から浮く・潜るのを道幅 7m で 1cm 以下に抑える。縦の曲がり（坂の頂上・谷）も 1 つの頂点で勾配が 1% 前後しか変わらず、縁が折れ線に見えない
                float tilt = Vector3.Angle(last.up, s.up);
                if (since >= maxSeg || ((angle >= angleDeg || tilt >= 0.5f) && since >= minSeg))
                {
                    strip.Add(s);
                    last = s;
                }
            }

            Sample end = Evaluate(spline, length, toRoot);
            if (strip.Count > 1 && length - last.distance < minSeg * 0.5f)
                strip[strip.Count - 1] = end;
            else
                strip.Add(end);
            if (minRadius > 0f && flatten != null && flatten.roadHalf > 0f) EaseTight(spline, toRoot, strip, minRadius, flatten.roadHalf);
            if (flatten != null) FlattenJoined(spline, strip, flatten, toRoot, minSeg, maxSeg, angleDeg);
            return strip;
        }

        /// <summary>
        /// なめらかな曲がりで半径が minRadius（区間の最小カーブ半径）未満の所（点を近くに並べて横へ大きく動かした所など）を、その前後だけ中心線をならして
        /// minRadius まで緩める（スプラインは変えない。角の円弧と同じ考え）。中心線は点の線から路面の半幅 roadHalf より離さない（路面は点の線を外れない）。
        /// その中で緩めきれない所（道幅より急なヘアピン・引き返し）は元のまま（急カーブの警告で知らせる）。両端の点は動かさない。
        /// </summary>
        const float EaseSlope = 0.1f;   // ならした中心線が窓の端から 1m 進むごとに点の線から離れてよい量 (m)。約 6°（端での折れの上限）

        static void EaseTight(Spline spline, Matrix4x4 toRoot, List<Sample> strip, float minRadius, float roadHalf)
        {
            int n = strip.Count;
            if (n < 3) return;
            float lo = strip[0].distance, hi = strip[n - 1].distance;
            // 足りない所（KaidoWarnings と同じ見積もり: 前後の分割点の向きの差）を窓にまとめる
            var wins = new List<(float a, float b)>();
            float pad = minRadius * 2f + 2f;
            for (int k = 1; k < n - 1; k++)
            {
                Vector3 fa = strip[k - 1].forward, fb = strip[k + 1].forward; fa.y = 0f; fb.y = 0f;
                float ang = Vector3.Angle(fa, fb) * Mathf.Deg2Rad, ds = strip[k + 1].distance - strip[k - 1].distance;
                if (ang < 1e-3f || ds / ang >= minRadius * 0.95f) continue;
                float a = Mathf.Max(lo + 0.5f, strip[k].distance - pad), b = Mathf.Min(hi - 0.5f, strip[k].distance + pad);
                if (b - a < 2f) continue;
                if (wins.Count > 0 && a <= wins[wins.Count - 1].b) wins[wins.Count - 1] = (wins[wins.Count - 1].a, Mathf.Max(b, wins[wins.Count - 1].b));
                else wins.Add((a, b));
            }
            if (wins.Count == 0) return;
            const float H = 0.25f; const int S = 4;   // 細かい点の間隔、半径を測る・ならす間（1m）
            foreach (var (a, b) in wins)
            {
                int m = Mathf.CeilToInt((b - a) / H);
                if (m < S * 3) continue;
                var D = new float[m + 1]; var P = new Vector2[m + 1]; var P0 = new Vector2[m + 1]; var Y = new float[m + 1];
                for (int i = 0; i <= m; i++) { D[i] = a + (b - a) * i / m; var e = Evaluate(spline, D[i], toRoot); P[i] = P0[i] = new Vector2(e.pos.x, e.pos.z); Y[i] = e.pos.y; }
                float MinR()
                {
                    float r = float.MaxValue;
                    for (int i = S; i <= m - S; i++) r = Mathf.Min(r, KaidoStroke.Circumradius(P[i - S], P[i], P[i + S]));
                    return r;
                }
                float r0 = MinR();
                if (r0 >= minRadius * 0.95f) continue;
                bool ok = false;
                var Q = new Vector2[m + 1];
                for (int it = 0; it < 3000; it++)
                {
                    // 窓の両端 1/4 は重みを 0 から 1 へ（端で折れない）
                    for (int i = 0; i <= m; i++) Q[i] = P[i];
                    for (int i = 1; i < m; i++)
                    {
                        float w = Mathf.Clamp01(Mathf.Min(i, m - i) / (m * 0.25f));
                        Vector2 t = i >= S && i <= m - S ? ((P[i - S] + P[i + S]) * 0.5f + (P[i - 1] + P[i + 1]) * 0.5f) * 0.5f : (P[i - 1] + P[i + 1]) * 0.5f;
                        Vector2 q = P[i] + (t - P[i]) * (0.5f * w);
                        // 点の線から離してよいのは路面の半幅まで、かつ窓の端からの距離 × EaseSlope まで（繰り返すと重みが小さくても隣に寄っていくので、
                        // 端の近くは離れる量そのものを抑える。抑えないと窓の端・帯の端で中心線が点の線へ急に戻って折れ、外側の縁の弦が路面を削る）
                        float cap = Mathf.Min(roadHalf, EaseSlope * H * Mathf.Min(i, m - i));
                        Vector2 dv = q - P0[i];
                        if (dv.magnitude > cap) q = P0[i] + dv.normalized * cap;
                        Q[i] = q;
                    }
                    for (int i = 0; i <= m; i++) P[i] = Q[i];
                    if ((it & 15) == 15 && MinR() >= minRadius * 0.97f) { ok = true; break; }
                }
                if (!ok) continue;
                // 窓の中の分割点を、ならした線の上に 1m おき（と窓の中のスプラインの点）で置き直す
                var kds = new List<float>();
                for (int k = 1; k < spline.Count - 1; k++) { float kd = spline.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance); if (kd > a && kd < b) kds.Add(kd); }
                var ds2 = new List<float>();
                for (int i = S; i < m; i += S) ds2.Add(D[i]);
                // スプラインの点はそのまま使い、半分の間隔より近い 1m おきの点は捨てる（近い 2 点は、内側の縁で横向きの差から
                // ほぼ同じ所に重なり、坂では高さだけ違う急な面（段）になる）
                foreach (float kd in kds) { ds2.RemoveAll(x => Mathf.Abs(x - kd) < S * H * 0.5f); ds2.Add(kd); }
                ds2.Sort();
                Sample At(float d)
                {
                    float f = Mathf.Clamp((d - a) / (b - a) * m, 0f, m); int i0 = Mathf.Min(m - 1, Mathf.FloorToInt(f)); float u = f - i0;
                    Vector2 p = Vector2.Lerp(P[i0], P[i0 + 1], u);
                    int ia = Mathf.Max(0, i0 - 1), ib = Mathf.Min(m, i0 + 2);
                    Vector2 fw = (P[ib] - P[ia]).normalized;
                    var e = Evaluate(spline, d, toRoot);   // 高さと縦の向きは点の線のまま
                    var s = e; s.pos = new Vector3(p.x, e.pos.y, p.y);
                    float fy = e.forward.y; Vector2 eh = new Vector2(e.forward.x, e.forward.z);
                    s.forward = new Vector3(fw.x * eh.magnitude, fy, fw.y * eh.magnitude).normalized;
                    s.right = Vector3.Cross(Vector3.up, s.forward).normalized;
                    s.up = Vector3.Cross(s.forward, s.right).normalized;
                    return s;
                }
                strip.RemoveAll(s => s.distance > a && s.distance < b);
                int at = strip.FindIndex(s => s.distance > b); if (at < 0) at = strip.Count;
                var ins = new List<Sample>(); foreach (float d in ds2) ins.Add(At(d));
                strip.InsertRange(at, ins);
                KaidoDiag.Hit("strip.easeTight", strip[at].pos);
            }
        }

        /// <summary>
        /// ストリップの [from, to] を切り出す（両端は補間、間は元の分割点そのまま）。区画線を路面と同じ折れ線に乗せるため
        /// （別に分割し直すと、縦に曲がった坂で高さが数 cm ずれて文字が路面に潜る）。短すぎれば null。
        /// </summary>
        public static List<Sample> SubStrip(List<Sample> strip, float from, float to)
        {
            if (strip == null || to - from < 0.5f) return null;
            var res = new List<Sample>();
            void At(float d)
            {
                int keep = ShiftSide; ShiftSide = 0;
                Interpolate(strip, d, out var p, out var f, out var r, out var u);
                ShiftSide = keep;
                WidenAt(strip, d, out float ex, out float sh, out int side);
                TaperAt(strip, d, out float tp, out float hf, out float fr);
                BayAt(strip, d, out float bl, out float br);
                res.Add(new Sample { pos = p, forward = f, right = r, up = u, distance = d, extra = ex, inShift = sh, inSide = side, taper = tp, half = hf, frac = fr, bayL = bl, bayR = br });
            }
            At(from);
            foreach (var s in strip) if (s.distance > from + 0.01f && s.distance < to - 0.01f) res.Add(s);
            At(to);
            return res;
        }

        /// <summary>ストリップ上の距離 d の位置と向きを補間する。</summary>
        public static void Interpolate(List<Sample> strip, float d,
            out Vector3 pos, out Vector3 fwd, out Vector3 right, out Vector3 up)
        {
            int n = strip.Count;
            // 範囲外: 切らずに通す継ぎ目の先はその向こうの帯の上、それ以外は端の向きで直線に延長する（継ぎ目の中心に揃えた横断歩道などで使う）
            if ((d < strip[0].distance - 1e-4f || d > strip[n - 1].distance + 1e-4f) && GhostAt(strip, d, out var gs))
            {
                pos = gs.pos + gs.right * (ShiftSide * (gs.extra + gs.taper + Bay(gs, ShiftSide))); fwd = gs.forward; right = gs.right; up = gs.up; return;
            }
            if (d <= strip[0].distance) { var s = strip[0]; pos = s.pos + s.forward * (d - s.distance) + s.right * (ShiftSide * (s.extra + s.taper + Bay(s, ShiftSide))); fwd = s.forward; right = s.right; up = s.up; return; }
            if (d >= strip[n - 1].distance) { var s = strip[n - 1]; pos = s.pos + s.forward * (d - s.distance) + s.right * (ShiftSide * (s.extra + s.taper + Bay(s, ShiftSide))); fwd = s.forward; right = s.right; up = s.up; return; }
            int lo = 0, hi = n - 1;
            while (hi - lo > 1)
            {
                int mid = (lo + hi) / 2;
                if (strip[mid].distance <= d) lo = mid; else hi = mid;
            }
            var A = strip[lo]; var B = strip[hi];
            float t = Mathf.InverseLerp(A.distance, B.distance, d);
            pos = Vector3.Lerp(A.pos, B.pos, t);
            fwd = Vector3.Slerp(A.forward, B.forward, t).normalized;
            up = Vector3.Slerp(A.up, B.up, t).normalized;
            right = Vector3.Cross(up, fwd).normalized;
            // 分割点の上ちょうどなら、保存してある横方向をそのまま使う（留め継ぎで伸ばした横方向を保つため）
            if (t < 1e-4f) { right = A.right; fwd = A.forward; }
            else if (t > 1f - 1e-4f) { right = B.right; fwd = B.forward; }
            if (ShiftSide != 0) pos += right * (ShiftSide * Mathf.Lerp(A.extra + A.taper + Bay(A, ShiftSide), B.extra + B.taper + Bay(B, ShiftSide), t));   // 右左折車線・幅の変化・バスベイで縁が動いた分
        }

        /// <summary>折れた点の前後の向きの差（水平、度）。</summary>
        static float CornerAngle(Spline spline, float d, Matrix4x4 toRoot)
        {
            const float eps = 0.02f;
            Vector3 fin = Evaluate(spline, Mathf.Max(0f, d - eps), toRoot).forward, fout = Evaluate(spline, d + eps, toRoot).forward;
            fin.y = 0f; fout.y = 0f;
            if (fin.sqrMagnitude < 1e-6f || fout.sqrMagnitude < 1e-6f) return 0f;
            return Vector3.Angle(fin, fout);
        }

        /// <summary>
        /// 角 kd の前後 T を、両方の辺に接する円弧で結ぶ分割点（両端を含む）。
        /// 高さと勾配は元のスプラインの同じ距離の値（縦の形は変えない）。
        /// </summary>
        static List<Sample> Arc(Spline spline, float kd, float T, float angleDeg, Matrix4x4 toRoot)
        {
            var a = Evaluate(spline, kd - T, toRoot);
            var c = Evaluate(spline, kd + T, toRoot);
            Vector3 fin = a.forward, fout = c.forward; fin.y = 0f; fout.y = 0f; fin.Normalize(); fout.Normalize();
            float theta = Vector3.SignedAngle(fin, fout, Vector3.up);
            float R = T / Mathf.Tan(Mathf.Abs(theta) * 0.5f * Mathf.Deg2Rad);
            Vector3 rightIn = Vector3.Cross(Vector3.up, fin);
            Vector3 center = a.pos + rightIn * (theta > 0f ? R : -R);   // 右へ曲がるなら中心は右
            center.y = 0f;
            Vector3 r0 = a.pos - center; r0.y = 0f;
            int n = Mathf.Max(2, Mathf.CeilToInt(Mathf.Abs(theta) / Mathf.Max(5f, angleDeg)));
            var res = new List<Sample>(n + 1);
            for (int j = 0; j <= n; j++)
            {
                float t = (float)j / n;
                var q = Quaternion.AngleAxis(theta * t, Vector3.up);
                var e = Evaluate(spline, kd - T + 2f * T * t, toRoot);   // 高さと勾配
                Vector3 h = q * fin;
                Vector3 eh = e.forward; eh.y = 0f;
                float slope = eh.sqrMagnitude > 1e-8f ? e.forward.y / eh.magnitude : 0f;
                var s = new Sample
                {
                    pos = center + q * r0 + Vector3.up * e.pos.y,
                    forward = (h + Vector3.up * slope).normalized,
                    right = Vector3.Cross(Vector3.up, h).normalized,
                    distance = e.distance,
                };
                s.up = Vector3.Cross(s.forward, s.right).normalized;
                res.Add(s);
            }
            return res;
        }

        /// <summary>
        /// 折れた点の分割点。向きは前後の辺の中間、横方向は 1/cos(半角) に伸ばす（留め継ぎ）。
        /// 折れていなければ null（ふつうの分割に任せる）。伸ばしすぎで尖らないよう 1/0.35 倍で止める。
        /// </summary>
        static Sample? Corner(Spline spline, float d, Matrix4x4 toRoot)
        {
            const float eps = 0.02f;
            var a = Evaluate(spline, Mathf.Max(0f, d - eps), toRoot);
            var c = Evaluate(spline, d + eps, toRoot);
            Vector3 fin = a.forward, fout = c.forward; fin.y = 0f; fout.y = 0f;
            if (fin.sqrMagnitude < 1e-6f || fout.sqrMagnitude < 1e-6f) return null;
            fin.Normalize(); fout.Normalize();
            if (Vector3.Angle(fin, fout) < 3f) return null;
            var s = Evaluate(spline, d, toRoot);
            Vector3 f = fin + fout; f = f.sqrMagnitude > 1e-6f ? f.normalized : fout;
            float cos = Mathf.Max(0.35f, Vector3.Dot(f, fout));
            Vector3 f3 = (a.forward + c.forward).normalized;   // 勾配込みの進行方向
            if (f3.sqrMagnitude > 1e-6f) s.forward = f3;
            s.right = Vector3.Cross(Vector3.up, f) / cos;
            s.up = Vector3.Cross(s.forward, s.right.normalized).normalized;
            return s;
        }

        static Sample Evaluate(Spline spline, float distance, Matrix4x4 toRoot)
        {
            float t = spline.ConvertIndexUnit(distance, PathIndexUnit.Distance, PathIndexUnit.Normalized);
            spline.Evaluate(t, out float3 p, out float3 tan, out float3 up);
            // 両端は点そのものの位置と接線の向き（Evaluate の端は数値の誤差で向きが 0.05° ほどずれ、継ぎ目の両側の断面がそろわずに細い隙間を埋める三角形ができる）
            bool s0 = distance <= 1e-4f, s1 = distance >= spline.GetLength() - 1e-4f;
            if (spline.Count >= 2 && !spline.Closed && (s0 || s1))
            {
                var kn = spline[s0 ? 0 : spline.Count - 1];
                float3 kt = math.rotate(kn.Rotation, s0 ? kn.TangentOut : -kn.TangentIn);
                p = kn.Position;
                if (math.lengthsq(kt) > 1e-10f) tan = kt;
            }
            Vector3 fwd = (Vector3)tan;
            if (fwd.sqrMagnitude < 1e-8f)
            {
                // 直線ツールの点（接線の長さ 0）の上では向きが出ないので、すぐ先（終点ならすぐ手前）の位置から取る
                const float dt = 1e-3f;
                fwd = t + dt <= 1f ? (Vector3)(spline.EvaluatePosition(t + dt) - p) : (Vector3)(p - spline.EvaluatePosition(t - dt));
                if (fwd.sqrMagnitude < 1e-12f) fwd = Vector3.forward;
            }

            // 断面は常に水平（スプラインの up は使わない）。急坂＋急カーブで路面がねじれるのを防ぐ
            var s = new Sample
            {
                pos = toRoot.MultiplyPoint3x4((Vector3)p),
                forward = toRoot.MultiplyVector(fwd).normalized,
                distance = distance,
            };
            s.right = Vector3.Cross(Vector3.up, s.forward).normalized;
            if (s.right.sqrMagnitude < 1e-6f) s.right = Vector3.right;
            s.up = Vector3.Cross(s.forward, s.right).normalized;
            return s;
        }

        /// <summary>
        /// 左右の縁の位置。カーブ半径が幅の半分より小さい所では内側の縁が後戻りして折り返すので、
        /// 後戻りした点は直前の縁の点に潰す。
        /// </summary>
        public static void EdgePoints(List<Sample> strip, float hw, out Vector3[] L, out Vector3[] R)
        {
            L = UnfoldedRow(strip, s => s.pos - s.right * (hw + s.extra + s.taper + s.bayL));   // 右左折車線・幅の変化の所は左右に広がる（バスベイはその側だけ）
            R = UnfoldedRow(strip, s => s.pos + s.right * (hw + s.extra + s.taper + s.bayR));
        }

        /// <summary>
        /// 帯の分割点ごとの点 at(分割点) の列。急カーブの内側の折り返しは Unfold で切る。切らずに通す継ぎ目の向こうの帯も
        /// つないだ 1 本の線で切り（JoinedDs）、自分の分だけを返す。路面の縁・区画線で共通（沿道は JoinedDs で同じ規則）。
        /// </summary>
        public static Vector3[] UnfoldedRow(List<Sample> strip, System.Func<Sample, Vector3> at)
        {
            int count = strip.Count;
            var ds = new List<float>(count); foreach (var s in strip) ds.Add(s.distance);
            var jd = JoinedDs(strip, ds, out int own0);
            int m = jd.Count;
            var P = new Vector3[m]; var F = new Vector3[m];
            for (int i = 0; i < m; i++)
            {
                int k = i - own0;
                Sample s = k >= 0 && k < count ? strip[k] : GhostAt(strip, jd[i], out var g) ? g : strip[k < 0 ? 0 : count - 1];
                P[i] = at(s); F[i] = s.forward;
            }
            Unfold(P, F);
            if (m == count) return P;
            var res = new Vector3[count];
            System.Array.Copy(P, own0, res, 0, count);
            return res;
        }

        /// <summary>
        /// 急カーブの内側で縁の折れ線が折り返してできた輪を切り落とす。
        /// 線分 i と、その先の線分 j が交わるなら、間の点（i+1..j）を全部その交点に寄せる（点の数は変えない）。
        /// 交わらずに後ろへ戻るだけの所は、前の点に留める。fwd は各点の進行方向。
        /// 両端の切り口（端の点を通り、端の進行方向に垂直な線）を越えた縁は、切り口と交わる点に寄せる。
        /// 継ぎ目をまたいで折り返す輪は、両側の帯がそれぞれ継ぎ目の切り口で切るので、両側の縁が切り口の上でそろう。
        /// 交わらずに後ろへ戻るだけの所と、前の点から MinStep 未満しか進まない所（カーブの中心の近くで点が詰まる所）も、前の点に留める（終わりの点は動かさない）。
        /// 詰まった点を残すと、となりの列との間が幅 MinStep 未満の細長い三角形になる。重ねた点の三角形は面積 0 なので作られない（Builder.Visible）。fwd は各点の進行方向。
        /// </summary>
        public static void Unfold(Vector3[] p, Vector3[] fwd)
        {
            int m = p.Length;
            if (m >= 3) { ClipAtEnd(p, fwd[m - 1], false); ClipAtEnd(p, fwd[0], true); }
            const int Window = 96;   // 輪を探す範囲（分割点の数）
            for (int i = 0; i + 2 < m; i++)
            {
                int hitJ = -1; Vector3 hit = default;
                for (int j = Mathf.Min(m - 2, i + Window); j >= i + 2; j--)   // いちばん大きい輪を切る
                    if (SegXZ(p[i], p[i + 1], p[j], p[j + 1], out float ta, out float tb))
                    {
                        hitJ = j;
                        hit = Vector3.Lerp(p[i], p[i + 1], ta);
                        hit.y = Mathf.Lerp(Mathf.Lerp(p[i].y, p[i + 1].y, ta), Mathf.Lerp(p[j].y, p[j + 1].y, tb), 0.5f);
                        break;
                    }
                if (hitJ < 0) continue;
                // 折り返しの輪は進行方向と逆に回る区間を含む。含まないのは道路そのものが交差しているだけなので切らない
                bool back = false;
                for (int k = i + 1; k <= hitJ && !back; k++) back = Vector3.Dot(p[k + 1] - p[k], fwd[k]) < 0f;
                if (!back) continue;
                for (int k = i + 1; k <= hitJ; k++) p[k] = hit;
                i = hitJ - 1;   // 交点から先を続けて見る
            }
            for (int i = 1; i < m; i++)
                if (Vector3.Dot(p[i] - p[i - 1], fwd[i - 1]) < 0f || (i < m - 1 && (p[i] - p[i - 1]).sqrMagnitude < MinStep * MinStep)) p[i] = p[i - 1];
        }

        /// <summary>端の切り口の外へ出た縁の点（端から続く分）を、切り口と交わる点に寄せる。f = 端の進行方向、start = 始まりの端。</summary>
        static void ClipAtEnd(Vector3[] p, Vector3 f, bool start)
        {
            int m = p.Length;
            f.y = 0f;
            if (f.sqrMagnitude < 1e-8f) return;
            f = f.normalized * (start ? -1f : 1f);   // 切り口の外向き
            int e = start ? 0 : m - 1, step = start ? 1 : -1;
            Vector3 o = p[e];
            float Out(Vector3 q) => (q.x - o.x) * f.x + (q.z - o.z) * f.z;
            int k = e + step;
            while (k >= 0 && k < m && Out(p[k]) > 1e-4f) k += step;
            if (k == e + step || k < 0 || k >= m) return;   // 越えていない・全部が外（触らない）
            float a = Out(p[k]), b = Out(p[k - step]);       // a ≤ 0（内）、b > 0（外）
            Vector3 h = Vector3.Lerp(p[k], p[k - step], -a / (b - a));
            for (int i = e; i != k; i += step) p[i] = h;
        }
        /// <summary>縁の点の列で、前の点からこれ未満しか進まない点は前の点に重ねる（m）。</summary>
        public const float MinStep = 0.005f;

        /// <summary>
        /// 細長い三角形か: 幅（いちばん長い辺に対する高さ）が MinStep 未満で、長さの 1/100 未満（検査の MeshSliver と同じ決まり）。
        /// 四角の切り方・多角形の分け方は、これを避けられる方を選ぶ。
        /// </summary>
        public static bool Sliver(Vector3 a, Vector3 b, Vector3 c)
        {
            // 頂点の並びによらず同じ答え（原点から遠い所では引き算の丸めが並びで変わり、見た目と当たり判定で同じ三角形の答えが割れる）
            if (Less(b, a)) (a, b) = (b, a);
            if (Less(c, b)) (b, c) = (c, b);
            if (Less(b, a)) (a, b) = (b, a);
            float L = Mathf.Max((b - a).magnitude, Mathf.Max((c - b).magnitude, (a - c).magnitude));
            if (L < 1e-6f) return false;
            float h = Vector3.Cross(b - a, c - a).magnitude / L;
            return h < MinStep && h < L / 100f;
        }
        static bool Less(Vector3 p, Vector3 q) => p.x < q.x || (p.x == q.x && (p.z < q.z || (p.z == q.z && p.y < q.y)));

        /// <summary>縦断を均す窓の半分（内側の縁に沿った距離, m）。</summary>
        internal const float TightSmooth = 6f;

        /// <summary>路面の中心がスプライン（点の線）から外れてよい高さ (m)。均しはこの中だけで働く（急な折り返しの内側の崖は急カーブの警告で知らせる）。</summary>
        public const float MaxSplineDev = 0.3f;

        /// <summary>FlattenTight の縁の位置（区間の始まりと終わりの広い方の幅の半分 ＋ 右左折車線 1 本分）。帯を作るところ全部がこれを渡す。</summary>
        public static Flatten FlattenHalf(KaidoNetwork net, int s)
        {
            float Half(int i) => Mathf.Max(net.SegmentWidth(i), net.SegmentEndWidth(i)) * 0.5f + 3f;
            var f = new Flatten { half = Half(s), roadHalf = Mathf.Min(net.SegmentWidth(s), net.SegmentEndWidth(s)) * 0.5f };
            var sps = net.splineContainer.Splines;
            // 切らずに通す枝 2 本の継ぎ目（継ぎ目の横断歩道・同じ形の継ぎ目）の向こうの区間も、1 本の帯として一緒に均す
            foreach (bool end in new[] { false, true })
            {
                var arm = KaidoNodes.FindArm(net, s, end, out var nd);
                if (arm == null || nd == null || nd.arms.Count != 2) continue;
                var o = nd.arms[0] == arm ? nd.arms[1] : nd.arms[0];
                if (o.spline < 0 || o.spline >= sps.Count) continue;
                var g = KaidoNodes.ComputeGeometry(net, nd);
                if (g.cut || g.approaches.Count != 2) continue;
                var j = new Flatten.Joint { spline = sps[o.spline], end = o.end, minR = net.SegmentMinRadius(o.spline), half = Half(o.spline) };
                if (end) f.next = j; else f.prev = j;
            }
            return f;
        }

        /// <summary>FlattenTight の設定。half = 縁の位置。prev / next = 始まり側・終わり側の、切らずに通す継ぎ目の向こうの区間（無ければ null）。
        /// roadHalf = 路面の半幅（狭い方）。EaseTight が中心線をずらしてよい上限（路面が点の線を外れない）。</summary>
        public class Flatten
        {
            public float half, roadHalf;
            public Joint prev, next;
            public class Joint { public Spline spline; public bool end; public float minR, half; }
        }

        /// <summary>
        /// 継ぎ目の向こうの区間の帯（均す前）を前後につないだ 1 本の帯で FlattenTight をかけ、自分の分の高さを取る。
        /// 区間ごとに均すと継ぎ目の高さだけが元のままに留まり、急カーブの継ぎ目で路面が段・折れになる。両側が同じ 1 本の帯で均すので継ぎ目でそろう
        /// </summary>
        /// <summary>帯の分割点のうち、スプラインの点（端も含む）の上にあるもの。FlattenTight はその高さを動かさず、均す窓もそこで切る（路面は点を通る）。</summary>
        static List<bool> KnotPins(Spline sp, List<Sample> s)
        {
            var kds = new List<float>();
            for (int k = 0; k < sp.Count; k++) kds.Add(k == sp.Count - 1 ? sp.GetLength() : sp.ConvertIndexUnit(k, PathIndexUnit.Knot, PathIndexUnit.Distance));
            var pins = new List<bool>(s.Count);
            foreach (var smp in s) { bool p = false; foreach (float kd in kds) if (Mathf.Abs(kd - smp.distance) < 1e-3f) { p = true; break; } pins.Add(p); }
            return pins;
        }

        static void FlattenJoined(Spline spline, List<Sample> strip, Flatten f, Matrix4x4 toRoot, float minSeg, float maxSeg, float angleDeg)
        {
            var all = new List<Sample>(); var hs = new List<float>(); var pins = new List<bool>();
            void Add(Flatten.Joint j, bool after)
            {
                var n = SampleSpline(j.spline, toRoot, minSeg, maxSeg, angleDeg, 0f, 0f, j.minR);
                if (n == null) return;
                var pn = KnotPins(j.spline, n);
                // 前につなぐ区間は継ぎ目で終わる向き、後ろにつなぐ区間は継ぎ目から始まる向きに並べる（逆向きなら裏返す）
                if (after == j.end)
                {
                    n.Reverse(); pn.Reverse();
                    for (int i = 0; i < n.Count; i++) { var s = n[i]; s.forward = -s.forward; s.right = -s.right; n[i] = s; }
                }
                all.AddRange(n); pins.AddRange(pn); for (int i = 0; i < n.Count; i++) hs.Add(j.half);
            }
            if (f.prev != null) Add(f.prev, false);
            int own = all.Count;
            all.AddRange(strip); pins.AddRange(KnotPins(spline, strip)); for (int i = 0; i < strip.Count; i++) hs.Add(f.half);
            if (f.next != null) Add(f.next, true);
            FlattenTight(all, hs, pins);
            for (int i = 0; i < strip.Count; i++) { var s = strip[i]; s.pos.y = all[own + i].pos.y; strip[i] = s; }
            // なめらかな継ぎ目の断面: 両側の端の向きの和（どちらの帯から作っても同じ値）。端の向きを別々に取ると数値の誤差で数 mm 食い違い、埋める三角形が細くなる
            void Seam(int mine, int other)
            {
                if (other < 0 || other >= all.Count || Vector3.Distance(all[other].pos, strip[mine].pos) > 1e-3f) return;
                if (Vector3.Angle(strip[mine].forward, all[other].forward) > 1f) return;   // 折れた継ぎ目（角度のある 2 本）はそのまま。そろえるのはなめらかな継ぎ目の誤差だけ
                var s = strip[mine];
                Vector3 f = s.forward + all[other].forward;
                if (f.sqrMagnitude < 1e-8f) return;
                Vector3 r = Vector3.Cross(Vector3.up, f.normalized);
                if (r.sqrMagnitude < 1e-6f) return;
                s.forward = f.normalized; s.right = r.normalized; s.up = Vector3.Cross(s.forward, s.right).normalized;
                strip[mine] = s;
            }
            if (own > 0) Seam(0, own - 1);
            if (own + strip.Count < all.Count) Seam(strip.Count - 1, own + strip.Count);
            // 継ぎ目の向こうの帯（均したあと）を覚える。距離は自分の帯の続き（前は始まりより手前、後ろは終わりより先）
            var g = new Ghost();
            if (own > 0)
            {
                g.before = new List<Sample>();
                float acc = 0f;
                for (int i = own - 1; i >= 0 && acc <= GhostLength; i--)
                {
                    acc += Vector3.Distance(all[i].pos, all[i + 1].pos);
                    var s = all[i]; s.distance = strip[0].distance - acc; g.before.Insert(0, s);
                }
            }
            int tail = own + strip.Count;
            if (tail < all.Count)
            {
                g.after = new List<Sample>();
                float acc = 0f;
                for (int i = tail; i < all.Count && acc <= GhostLength; i++)
                {
                    acc += Vector3.Distance(all[i].pos, all[i - 1].pos);
                    var s = all[i]; s.distance = strip[strip.Count - 1].distance + acc; g.after.Add(s);
                }
            }
            if (g.before != null || g.after != null) ghosts.AddOrUpdate(strip, g);
        }

        /// <summary>継ぎ目の向こうの帯をどこまで覚えるか (m)。縁の折り返しの輪が継ぎ目をまたいで収まる長さ。</summary>
        const float GhostLength = 40f;

        /// <summary>切らずに通す継ぎ目の向こうの帯（ghost）。before は始まりより手前（昇順）、after は終わりより先。</summary>
        class Ghost { public List<Sample> before, after; }
        static readonly System.Runtime.CompilerServices.ConditionalWeakTable<List<Sample>, Ghost> ghosts = new System.Runtime.CompilerServices.ConditionalWeakTable<List<Sample>, Ghost>();

        /// <summary>
        /// 縁の列を作る距離 ds（昇順）を、範囲が帯の端の継ぎ目に届いていれば、継ぎ目の向こうの帯の分割点まで延ばす（自分の分は own0 から ds.Count 個）。
        /// 延ばした所も Interpolate がその帯の上の点を返すので、継ぎ目をまたぐ 1 本の線で Unfold・外縁の上限をかけ、自分の分だけを取れる。
        /// 路面の縁・沿道・区画線で同じ規則（継ぎ目の両側で縁が同じ点に着く）。
        /// </summary>
        public static List<float> JoinedDs(List<Sample> strip, List<float> ds, out int own0)
        {
            own0 = 0;
            if (strip == null || ds == null || ds.Count == 0 || !ghosts.TryGetValue(strip, out var g)) return ds;
            var res = new List<float>();
            if (g.before != null && ds[0] <= strip[0].distance + 0.05f)
                foreach (var s in g.before) if (s.distance < ds[0] - 0.05f) res.Add(s.distance);
            own0 = res.Count;
            res.AddRange(ds);
            float last = ds[ds.Count - 1];
            if (g.after != null && last >= strip[strip.Count - 1].distance - 0.05f)
                foreach (var s in g.after) if (s.distance > last + 0.05f) res.Add(s.distance);
            return res;
        }

        /// <summary>帯の範囲の外の距離 d を、継ぎ目の向こうの帯の上で補間する（無ければ false）。横のずれ（右左折車線・幅の変化）は端の値のまま続ける。</summary>
        static bool GhostAt(List<Sample> strip, float d, out Sample s)
        {
            s = default;
            if (!ghosts.TryGetValue(strip, out var g)) return false;
            bool before = d < strip[0].distance;
            var list = before ? g.before : g.after;
            if (list == null || list.Count == 0) return false;
            var e = before ? strip[0] : strip[strip.Count - 1];
            Sample A, B;
            if (before)
            {
                if (d < list[0].distance) return false;
                int i = 0; while (i + 1 < list.Count && list[i + 1].distance <= d) i++;
                A = list[i]; B = i + 1 < list.Count ? list[i + 1] : e;
            }
            else
            {
                if (d > list[list.Count - 1].distance) return false;
                int i = list.Count - 1; while (i > 0 && list[i - 1].distance >= d) i--;
                A = i > 0 ? list[i - 1] : e; B = list[i];
            }
            float t = Mathf.InverseLerp(A.distance, B.distance, d);
            s = e; s.distance = d;
            s.pos = Vector3.Lerp(A.pos, B.pos, t);
            s.forward = Vector3.Slerp(A.forward, B.forward, t).normalized;
            s.up = Vector3.Slerp(A.up, B.up, t).normalized;
            s.right = Vector3.Cross(s.up, s.forward).normalized;
            return true;
        }

        /// <summary>
        /// 坂の急カーブで内側の縁が崖にならないよう、中心線の高さを「内側の縁に沿った距離」で ±TightSmooth の平均にする
        /// （スプラインの点と両端の高さは変えず、窓はその前後の点で切る。pins = 点の上の分割点）。
        /// 断面は水平なので、内側の縁の勾配 = 中心線の勾配 × 中心線の長さ / 内側の縁の長さ。急カーブの内側では縁が縮み（折り返せば 0）、上り下りが縁の短い所に集まって段になる。
        /// 内側の縁の距離で均すと、一様な勾配の所（直線・一定の半径のカーブ）は高さが変わらず、
        /// 縁が詰まった所だけ平らになり、上り下りはその前後へ分かれる（実際のヘアピンの緩和）。同じ窓で中心の距離で平均した分を引くので、縦断の曲がり（山・谷）は均さない（縁が詰まった分だけが動く）。
        /// half = 点ごとの区間の幅の半分（縁の位置。継ぎ目の向こうの区間の点はその区間の値）。帯を作るところ全部（SampleSpline）で同じ規則なので、路面・沿道・区画線・地形が同じ高さになる
        /// </summary>
        static void FlattenTight(List<Sample> strip, List<float> half, List<bool> pins)
        {
            int m = strip.Count;
            if (m < 3) return;
            var y = new float[m];
            for (int i = 0; i < m; i++) y[i] = strip[i].pos.y;
            // 内側の縁の距離: 縁 = 左右の縁（路面と同じく折り返しを切り落とした線）のうち、短く進む方。
            float[] EdgeDist()
            {
                var ed = new float[m];
                var L = new Vector3[m]; var R = new Vector3[m]; var F = new Vector3[m];
                for (int i = 0; i < m; i++) { Vector3 r = strip[i].right; r.y = 0f; L[i] = strip[i].pos - r * half[i]; R[i] = strip[i].pos + r * half[i]; F[i] = strip[i].forward; }
                Unfold(L, F); Unfold(R, F);
                for (int i = 1; i < m; i++)
                {
                    float dl = new Vector2(L[i].x - L[i - 1].x, L[i].z - L[i - 1].z).magnitude, dr = new Vector2(R[i].x - R[i - 1].x, R[i].z - R[i - 1].z).magnitude;
                    // 折り返す前の縁が進む向きへ進む長さ（戻る所は 0）も見て、短い方
                    Vector3 f = strip[i - 1].forward; f.y = 0f; f.Normalize();
                    Vector3 r0 = strip[i - 1].right, r1 = strip[i].right, dc = strip[i].pos - strip[i - 1].pos; r0.y = 0f; r1.y = 0f; dc.y = 0f;
                    float hh = half[i], pl = Mathf.Max(0f, Vector3.Dot(dc - (r1 - r0) * hh, f)), pr = Mathf.Max(0f, Vector3.Dot(dc + (r1 - r0) * hh, f));
                    ed[i] = ed[i - 1] + Mathf.Min(Mathf.Min(dl, dr), Mathf.Min(pl, pr));
                }
                return ed;
            }
            var e = EdgeDist();
            // 路面は点（スプラインの点・帯の両端）を通る: 点の高さは変えず、均す窓 ±TightSmooth（内側の縁の距離）は前後の点で切る（点をまたいで均さない）。
            // 縁が詰まって点と同じ所にある分割点（縁の距離が点と同じ）は点の高さ（縁の上の高さは縁の距離だけで決まる。詰まった所で別の高さだと崖）。
            // ただし点から中心線で TightSmooth まで（縁が長く詰まったままの所を全部平らにしない）
            const float Eps = 1e-3f;
            var yv = (float[])y.Clone();
            for (int i = 0; i < m; i++)
            {
                if (!pins[i]) continue;
                for (int k = i - 1; k >= 0 && e[i] - e[k] < Eps && Mathf.Abs(strip[i].distance - strip[k].distance) <= TightSmooth; k--) yv[k] = y[i];
                for (int k = i + 1; k < m && e[k] - e[i] < Eps && Mathf.Abs(strip[k].distance - strip[i].distance) <= TightSmooth; k++) yv[k] = y[i];
            }
            var pe0 = new float[m]; var pe1 = new float[m];
            { float p = e[0]; for (int i = 0; i < m; i++) { if (i == 0 || pins[i]) p = e[i]; pe0[i] = p; } }
            { float p = e[m - 1]; for (int i = m - 1; i >= 0; i--) { if (i == m - 1 || pins[i]) p = e[i]; pe1[i] = p; } }
            // 中心の水平の距離。同じ窓で中心の距離でも平均し、その差だけを足す: 縁が詰まらない所（直線）は 0 で、縦の曲がり（山・谷）は均さない。
            // 窓は点で 0 に縮むので、縦の曲がりを均すと点ごとに路面が点の高さへ戻って折れる
            var c = new float[m];
            for (int i = 1; i < m; i++) c[i] = c[i - 1] + new Vector2(strip[i].pos.x - strip[i - 1].pos.x, strip[i].pos.z - strip[i - 1].pos.z).magnitude;
            var pc0 = new float[m]; var pc1 = new float[m];
            { float p = c[0]; for (int i = 0; i < m; i++) { if (i == 0 || pins[i]) p = c[i]; pc0[i] = p; } }
            { float p = c[m - 1]; for (int i = m - 1; i >= 0; i--) { if (i == m - 1 || pins[i]) p = c[i]; pc1[i] = p; } }
            // 距離 x の上で高さ v を線で結び、[at − w, at + w] で平均する
            float Avg(float[] x, float[] v, float at, float w, ref int lo)
            {
                float a = at - w, b = at + w, sum = 0f;
                while (lo > 0 && x[lo] > a) lo--;
                while (lo + 1 < m && x[lo + 1] < a) lo++;
                for (int k = lo; k + 1 < m && x[k] < b; k++)
                {
                    float s0 = Mathf.Max(a, x[k]), s1 = Mathf.Min(b, x[k + 1]);
                    if (s1 <= s0) continue;
                    float len = x[k + 1] - x[k];
                    float y0 = len > 1e-6f ? Mathf.Lerp(v[k], v[k + 1], (s0 - x[k]) / len) : v[k + 1], y1 = len > 1e-6f ? Mathf.Lerp(v[k], v[k + 1], (s1 - x[k]) / len) : v[k + 1];
                    sum += (y0 + y1) * 0.5f * (s1 - s0);
                }
                return sum / (b - a);
            }
            int lo = 0, loC = 0;
            for (int i = 1; i < m - 1; i++)
            {
                if (pins[i]) continue;
                float w = Mathf.Min(TightSmooth, e[i] - pe0[i], pe1[i] - e[i]), ny = yv[i];
                if (w >= Eps)
                {
                    ny = Avg(e, yv, e[i], w, ref lo);
                    float wc = Mathf.Min(TightSmooth, c[i] - pc0[i], pc1[i] - c[i]);
                    if (wc >= Eps) ny += y[i] - Avg(c, y, c[i], wc, ref loC);
                }
                var s = strip[i]; s.pos.y = Mathf.Clamp(ny, y[i] - MaxSplineDev, y[i] + MaxSplineDev); strip[i] = s;   // スプラインの高さ ±MaxSplineDev に収める
            }
        }

        /// <summary>XZ 平面で線分 ab と cd が（端を除いて）交わるか。</summary>
        static bool SegXZ(Vector3 a, Vector3 b, Vector3 c, Vector3 d, out float ta, out float tb)
        {
            ta = tb = 0f;
            float rx = b.x - a.x, rz = b.z - a.z, sx = d.x - c.x, sz = d.z - c.z;
            float den = rx * sz - rz * sx;
            if (Mathf.Abs(den) < 1e-9f) return false;
            float qx = c.x - a.x, qz = c.z - a.z;
            ta = (qx * sz - qz * sx) / den;
            tb = (qx * rz - qz * rx) / den;
            return ta > 1e-4f && ta < 1f - 1e-4f && tb > 1e-4f && tb < 1f - 1e-4f;
        }

        /// <summary>
        /// 区画線は路面と同じ三角形の上に乗る: marks の三角形を、同じ部品（区間の帯・交差点）の路面 road の上を向いた三角形で真上から切り分け、
        /// 切った片の頂点を、その路面の三角形の面から浮かせ量（minLift〜minLift + StackLift に収めた 3 頂点の値を面の中で補間）だけ上に置く。
        /// 区画線の帯を路面の帯と別に区切る・別の対角線で折ると、ねじれた所・曲がった坂で線の中ほどが潜る・浮く。
        /// 路面の外にはみ出す三角形（交差点の面の側に掛かる物）はそのまま。塗りの線のサブメッシュ（0..paintSubs-1）だけ（文字の模様は SurfaceY で高さを取る）。
        /// </summary>
        const float DrapeRaise = 0.02f;   // 路面からはみ出す区画線の三角形を持ち上げる上限 (m)

        public static void Drape(Builder marks, Builder road, int paintSubs, float minLift)
        {
            // 路面の上を向いた三角形（XZ で切る）と、2m の格子
            var rt = new List<(Vector3 a, Vector3 b, Vector3 c)>();
            foreach (var t in road.tri)
                for (int i = 0; i + 2 < t.Count; i += 3)
                {
                    Vector3 a = road.v[t[i]], b = road.v[t[i + 1]], c = road.v[t[i + 2]];
                    var nn = Vector3.Cross(b - a, c - a);
                    if (nn.sqrMagnitude < 1e-12f || Mathf.Abs(nn.normalized.y) < 0.3f) continue;
                    if (nn.y > 0f) { var s = b; b = c; c = s; }   // 下の Cross2（x, z の外積）が正の向きにそろえる
                    rt.Add((a, b, c));
                }
            if (rt.Count == 0) return;
            const float Cell = 2f;
            long Key(int x, int z) => ((long)x << 32) ^ (uint)z;
            var grid = new Dictionary<long, List<int>>();
            for (int i = 0; i < rt.Count; i++)
            {
                var (a, b, c) = rt[i];
                int x0 = Mathf.FloorToInt(Mathf.Min(a.x, Mathf.Min(b.x, c.x)) / Cell), x1 = Mathf.FloorToInt(Mathf.Max(a.x, Mathf.Max(b.x, c.x)) / Cell);
                int z0 = Mathf.FloorToInt(Mathf.Min(a.z, Mathf.Min(b.z, c.z)) / Cell), z1 = Mathf.FloorToInt(Mathf.Max(a.z, Mathf.Max(b.z, c.z)) / Cell);
                for (int x = x0; x <= x1; x++) for (int z = z0; z <= z1; z++) { if (!grid.TryGetValue(Key(x, z), out var l)) grid[Key(x, z)] = l = new List<int>(); l.Add(i); }
            }
            float Cross2(Vector2 o, Vector2 p, Vector2 q) => (p.x - o.x) * (q.y - o.y) - (p.y - o.y) * (q.x - o.x);
            Vector2 XZ2(Vector3 p) => new Vector2(p.x, p.z);
            // 面の高さ（XZ の点 p。三角形の平面を延ばす）
            float PlaneY((Vector3 a, Vector3 b, Vector3 c) r, Vector2 p)
            {
                Vector2 a = XZ2(r.a), b = XZ2(r.b), c = XZ2(r.c);
                float den = Cross2(a, b, c);
                if (Mathf.Abs(den) < 1e-10f) return r.a.y;
                float u = Cross2(p, b, c) / den, v = Cross2(a, p, c) / den;
                return r.a.y * u + r.b.y * v + r.c.y * (1f - u - v);
            }
            bool Inside((Vector3 a, Vector3 b, Vector3 c) r, Vector2 p, float tol) =>
                Cross2(XZ2(r.a), XZ2(r.b), p) >= -tol && Cross2(XZ2(r.b), XZ2(r.c), p) >= -tol && Cross2(XZ2(r.c), XZ2(r.a), p) >= -tol;
            List<int> Near(Vector2 lo, Vector2 hi)
            {
                var res = new List<int>(); var seen = new HashSet<int>();
                for (int x = Mathf.FloorToInt(lo.x / Cell); x <= Mathf.FloorToInt(hi.x / Cell); x++)
                    for (int z = Mathf.FloorToInt(lo.y / Cell); z <= Mathf.FloorToInt(hi.y / Cell); z++)
                        if (grid.TryGetValue(Key(x, z), out var l)) foreach (int i in l) if (seen.Add(i)) res.Add(i);
                return res;
            }
            // 点の真下の路面の高さ（near のうち、元の高さ y に近い面）。無ければ NaN
            float RoadY(List<int> near, Vector3 p)
            {
                float best = float.NaN, bd = float.MaxValue;
                foreach (int i in near)
                {
                    if (!Inside(rt[i], XZ2(p), 1e-5f)) continue;
                    float y = PlaneY(rt[i], XZ2(p)), d = Mathf.Abs(p.y - y);
                    if (d < bd && d < 0.5f) { bd = d; best = y; }
                }
                return best;
            }
            for (int s = 0; s < marks.tri.Count && s < paintSubs; s++)
            {
                var src = marks.tri[s];
                var dst = new List<int>(src.Count);
                for (int i = 0; i + 2 < src.Count; i += 3)
                {
                    int ia = src[i], ib = src[i + 1], ic = src[i + 2];
                    Vector3 A = marks.v[ia], B = marks.v[ib], C = marks.v[ic];
                    Vector2 a2 = XZ2(A), b2 = XZ2(B), c2 = XZ2(C);
                    float area = Cross2(a2, b2, c2);
                    var near = Near(Vector2.Min(a2, Vector2.Min(b2, c2)), Vector2.Max(a2, Vector2.Max(b2, c2)));
                    float yA = RoadY(near, A), yB = RoadY(near, B), yC = RoadY(near, C);
                    if (Mathf.Abs(area) < 1e-8f) { dst.Add(ia); dst.Add(ib); dst.Add(ic); continue; }
                    bool off = float.IsNaN(yA) || float.IsNaN(yB) || float.IsNaN(yC);   // 頂点が路面の外（交差点の面の側に掛かる）
                    // 浮かせ量は minLift〜minLift + StackLift（重ねて塗る物の分）だけを残す。元の頂点は帯の補間の高さなので、ねじれた四角（坂の急カーブ）では
                    // 路面の三角形の面から数 cm ずれる。そのずれは残さず、高さは路面の三角形（SurfaceY と同じ面）＋浮かせ量で決める
                    float Lift(float o) => Mathf.Clamp(o, minLift, minLift + KaidoMarkings.StackLift);
                    float oA = off ? 0f : Lift(A.y - yA), oB = off ? 0f : Lift(B.y - yB), oC = off ? 0f : Lift(C.y - yC);
                    Vector3 up = marks.n[ia];
                    var pieces = new List<List<Vector2>>(); float covered = 0f;
                    foreach (int r in near)
                    {
                        // 区画線の三角形（XZ）を路面の三角形で切る（Sutherland–Hodgman、路面の三角形は反時計回り）
                        var poly = new List<Vector2> { a2, b2, c2 };
                        if (area < 0f) poly.Reverse();
                        var (ra, rb, rc) = rt[r];
                        Vector2[] e = { XZ2(ra), XZ2(rb), XZ2(rc) };
                        for (int k = 0; k < 3 && poly.Count >= 3; k++)
                        {
                            Vector2 p0 = e[k], p1 = e[(k + 1) % 3];
                            var outp = new List<Vector2>();
                            for (int j = 0; j < poly.Count; j++)
                            {
                                Vector2 cur = poly[j], nxt = poly[(j + 1) % poly.Count];
                                float sc = Cross2(p0, p1, cur), sn = Cross2(p0, p1, nxt);
                                if (sc >= 0f) outp.Add(cur);
                                if ((sc >= 0f) != (sn >= 0f)) outp.Add(Vector2.Lerp(cur, nxt, sc / (sc - sn)));
                            }
                            poly = outp;
                        }
                        if (poly.Count < 3) continue;
                        float pa = 0f; for (int j = 1; j + 1 < poly.Count; j++) pa += Cross2(poly[0], poly[j], poly[j + 1]);
                        if (pa < 1e-8f) continue;
                        // 元の高さに近い面だけ（同じ所に重なる別の層の路面には乗せない）
                        Vector2 cen = Vector2.zero; foreach (var q in poly) cen += q; cen /= poly.Count;
                        float u0 = Cross2(cen, b2, c2) / area, v0 = Cross2(a2, cen, c2) / area;
                        float yOrig = A.y * u0 + B.y * v0 + C.y * (1f - u0 - v0);
                        if (Mathf.Abs(yOrig - PlaneY(rt[r], cen)) > 0.5f) continue;
                        poly.Add(new Vector2(r, 0f));   // 末尾に路面の三角形の番号を持たせる
                        pieces.Add(poly); covered += pa;
                    }
                    // 全部が路面の上に乗らないなら（面の外にはみ出す）形はそのまま。ただし乗っている所（切った片の頂点）で路面＋minLift より下なら、
                    // その分だけ三角形ごと持ち上げる（ねじれた四角の対角線の折れ目をまたぐ線が、帯の端で潜らない。上げ幅は MarkFloat の許しより十分小さい DrapeRaise まで）
                    if (off || Mathf.Abs(covered - Mathf.Abs(area)) > Mathf.Abs(area) * 0.01f + 1e-6f)
                    {
                        float raise = 0f;
                        foreach (var poly in pieces)
                        {
                            int r = (int)poly[poly.Count - 1].x;
                            for (int j = 0; j + 1 < poly.Count; j++)
                            {
                                Vector2 q = poly[j];
                                float u = Cross2(q, b2, c2) / area, v = Cross2(a2, q, c2) / area;
                                raise = Mathf.Max(raise, PlaneY(rt[r], q) + minLift - (A.y * u + B.y * v + C.y * (1f - u - v)));
                            }
                        }
                        raise = Mathf.Min(raise, DrapeRaise);
                        if (raise > 1e-4f)
                        {
                            dst.Add(marks.Add(A + Vector3.up * raise, marks.n[ia], marks.uv[ia]));
                            dst.Add(marks.Add(B + Vector3.up * raise, marks.n[ib], marks.uv[ib]));
                            dst.Add(marks.Add(C + Vector3.up * raise, marks.n[ic], marks.uv[ic]));
                        }
                        else { dst.Add(ia); dst.Add(ib); dst.Add(ic); }
                        continue;
                    }
                    foreach (var poly in pieces)
                    {
                        int r = (int)poly[poly.Count - 1].x; poly.RemoveAt(poly.Count - 1);
                        var idx = new int[poly.Count];
                        for (int j = 0; j < poly.Count; j++)
                        {
                            Vector2 q = poly[j];
                            float u = Cross2(q, b2, c2) / area, v = Cross2(a2, q, c2) / area, w = 1f - u - v;
                            float y = PlaneY(rt[r], q) + oA * u + oB * v + oC * w;
                            Vector2 t = marks.uv[ia] * u + marks.uv[ib] * v + marks.uv[ic] * w;
                            idx[j] = marks.Add(new Vector3(q.x, y, q.y), up, t);
                        }
                        // 扇で（上から見て反時計回り = 上向き）
                        for (int j = 1; j + 1 < idx.Length; j++)
                        {
                            if (!marks.Visible(idx[0], idx[j], idx[j + 1])) continue;
                            dst.Add(idx[0]); dst.Add(idx[j + 1]); dst.Add(idx[j]);
                        }
                    }
                }
                marks.tri[s] = dst;
            }
            // 切り分けて使われなくなった頂点を除く
            var map = new int[marks.v.Count];
            for (int i = 0; i < map.Length; i++) map[i] = -1;
            var nv = new List<Vector3>(); var nn2 = new List<Vector3>(); var nuv = new List<Vector2>();
            foreach (var t in marks.tri)
                for (int i = 0; i < t.Count; i++)
                {
                    int o = t[i];
                    if (map[o] < 0) { map[o] = nv.Count; nv.Add(marks.v[o]); nn2.Add(marks.n[o]); nuv.Add(marks.uv[o]); }
                    t[i] = map[o];
                }
            marks.v.Clear(); marks.v.AddRange(nv); marks.n.Clear(); marks.n.AddRange(nn2); marks.uv.Clear(); marks.uv.AddRange(nuv);
        }

        /// <summary>道路 1 区間（上面＋側面）を追加。側面は上面と同じマテリアルで、テクスチャは進行方向に沿って貼る。</summary>
        /// <summary>true なら路面の UV をワールドの XZ / uvRepeat にする（交差点のパッチと同じ貼り方なので境目で模様がつながる）。</summary>
        public static bool WorldUV = true;

        static Vector2 TopUV(Vector3 p, float u, float v, float uvRepeat) => WorldUV ? new Vector2(p.x, p.z) / uvRepeat : new Vector2(u, v);

        public static void AddRoadStrip(Builder b, List<Sample> strip, float width, float thickness, float uvRepeat, int sub = 0)
            => AddRoadStrip(b, strip, width, thickness, uvRepeat, sub, 0f, 0, 0f, 0f, 0, 0f);

        /// <summary>境目の帯のいちばん短い長さ（これ未満なら帯を作らない）。</summary>
        public const float MinBlend = 0.5f;

        struct Row { public Vector3 l, r, up, right; public float d; }

        /// <summary>
        /// 道路 1 区間。始点側の blend0 (m)・終点側の blend1 (m) は境目の帯: その範囲を別のサブメッシュ（sub0 / sub1 = 自分と隣を混ぜるマテリアル）にし、
        /// 頂点色 R を端で peak0 / peak1（隣の割合。脇道の口のパッチで混ぜ始めていれば 1 未満）→ 内側で 0（自分）にする。
        /// 縁の位置は帯の無いときと同じ（帯全体で縁を求めてから、境の断面を縁の線の上に足す）。両端の帯が重なるときは半分ずつ。
        /// </summary>
        public static void AddRoadStrip(Builder b, List<Sample> strip, float width, float thickness, float uvRepeat, int sub,
            float blend0, int sub0, float peak0, float blend1, int sub1, float peak1)
        {
            int count = strip.Count;
            if (count < 2) return;
            float hw = width * 0.5f;
            uvRepeat = Mathf.Max(0.01f, uvRepeat);
            EdgePoints(strip, hw, out var L, out var R);
            var rows = new List<Row>(count);
            for (int i = 0; i < count; i++) rows.Add(new Row { l = L[i], r = R[i], up = strip[i].up, right = strip[i].right, d = strip[i].distance });
            float d0 = rows[0].d, d1 = rows[count - 1].d, len = d1 - d0;
            float most = blend0 > 0f && blend1 > 0f ? len * 0.5f : len;
            blend0 = Mathf.Min(blend0, most); blend1 = Mathf.Min(blend1, most);
            if (blend0 < MinBlend) blend0 = 0f;
            if (blend1 < MinBlend) blend1 = 0f;
            if (blend0 <= 0f && blend1 <= 0f) { Part(rows, d0, d1, sub, 0f, 0f); return; }
            if (blend0 > 0f) Part(Cut(d0, d0 + blend0), d0, d0 + blend0, sub0, peak0, 0f);
            Part(Cut(d0 + blend0, d1 - blend1), d0 + blend0, d1 - blend1, sub, 0f, 0f);
            if (blend1 > 0f) Part(Cut(d1 - blend1, d1), d1 - blend1, d1, sub1, 0f, peak1);

            // 距離 d の断面（前後の断面の間を直線で。縁の点は元の縁の線の上）
            Row At(float d)
            {
                int lo = 0, hi = count - 1;
                while (hi - lo > 1) { int mid = (lo + hi) / 2; if (rows[mid].d <= d) lo = mid; else hi = mid; }
                float t = Mathf.InverseLerp(rows[lo].d, rows[hi].d, d);
                return new Row { l = Vector3.Lerp(rows[lo].l, rows[hi].l, t), r = Vector3.Lerp(rows[lo].r, rows[hi].r, t),
                    up = Vector3.Lerp(rows[lo].up, rows[hi].up, t).normalized, right = Vector3.Lerp(rows[lo].right, rows[hi].right, t).normalized, d = d };
            }

            List<Row> Cut(float from, float to)
            {
                var part = new List<Row>();
                if (to - from < 1e-3f) return part;
                part.Add(from <= d0 + 1e-4f ? rows[0] : At(from));
                foreach (var x in rows) if (x.d > from + 0.01f && x.d < to - 0.01f) part.Add(x);
                part.Add(to >= d1 - 1e-4f ? rows[count - 1] : At(to));
                return part;
            }

            // 断面の列 part を sub に張る。t0・t1 = from・to での混ぜ量
            void Part(List<Row> part, float from, float to, int s, float t0, float t1)
            {
                int pc = part.Count;
                if (pc < 2) return;
                bool blend = t0 != 0f || t1 != 0f;
                int V(Vector3 p, Vector3 normal, Vector2 uv, float d)
                {
                    int k = b.Add(p, normal, uv);
                    if (blend) b.SetBlend(k, Mathf.Lerp(t0, t1, Mathf.InverseLerp(from, to, d)));
                    return k;
                }
                var top = new int[pc, 2];
                for (int i = 0; i < pc; i++)
                {
                    float vv = part[i].d / uvRepeat;
                    top[i, 0] = V(part[i].l, part[i].up, TopUV(part[i].l, 0f, vv, uvRepeat), part[i].d);
                    top[i, 1] = V(part[i].r, part[i].up, TopUV(part[i].r, 1f, vv, uvRepeat), part[i].d);
                }
                for (int i = 0; i < pc - 1; i++)
                    b.Quad(top[i, 0], top[i + 1, 0], top[i + 1, 1], top[i, 1], part[i].up, s);

                if (thickness > 0f)
                {
                    float tv = thickness / uvRepeat;
                    var left = new int[pc, 2];
                    var right = new int[pc, 2];
                    for (int i = 0; i < pc; i++)
                    {
                        var x = part[i];
                        float uu = x.d / uvRepeat;
                        Vector3 down = Vector3.up * thickness; // 断面は水平なので厚みも鉛直（パッチの壁と底が揃う）
                        left[i, 0] = V(x.l, -x.right, new Vector2(uu, tv), x.d);
                        left[i, 1] = V(x.l - down, -x.right, new Vector2(uu, 0f), x.d);
                        right[i, 0] = V(x.r, x.right, new Vector2(uu, tv), x.d);
                        right[i, 1] = V(x.r - down, x.right, new Vector2(uu, 0f), x.d);
                    }
                    for (int i = 0; i < pc - 1; i++)
                    {
                        b.Quad(left[i, 0], left[i + 1, 0], left[i + 1, 1], left[i, 1], -part[i].right, s);
                        b.Quad(right[i, 0], right[i + 1, 0], right[i + 1, 1], right[i, 1], part[i].right, s);
                    }
                }
            }
        }

        /// <summary>コライダー用: 上面だけ。</summary>
        public static void AddColliderStrip(Builder b, List<Sample> strip, float width)
        {
            int count = strip.Count;
            if (count < 2) return;
            EdgePoints(strip, width * 0.5f, out var L, out var R);
            var top = new int[count, 2];
            for (int i = 0; i < count; i++)
            {
                top[i, 0] = b.Add(L[i], strip[i].up, Vector2.zero);
                top[i, 1] = b.Add(R[i], strip[i].up, Vector2.zero);
            }
            for (int i = 0; i < count - 1; i++)
                b.Quad(top[i, 0], top[i + 1, 0], top[i + 1, 1], top[i, 1], strip[i].up);
        }

        /// <summary>単純多角形（凹あり）の三角形分割。XZ 平面でイヤークリッピング。返り値は頂点 index の 3 つ組。</summary>
        public static List<int> EarClip(List<Vector3> p)
        {
            int n = p.Count;
            var tris = new List<int>();
            if (n < 3) return tris;
            var idx = new List<int>(n);
            for (int i = 0; i < n; i++) idx.Add(i);
            float area = 0f;
            for (int i = 0; i < n; i++) { var a = p[i]; var b = p[(i + 1) % n]; area += a.x * b.z - b.x * a.z; }
            if (area < 0f) idx.Reverse();

            float Cross(Vector3 a, Vector3 b, Vector3 c) => (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x);
            bool InTri(Vector3 q, Vector3 a, Vector3 b, Vector3 c) => Cross(a, b, q) >= -1e-6f && Cross(b, c, q) >= -1e-6f && Cross(c, a, q) >= -1e-6f;

            int guard = 0;
            while (idx.Count > 3 && guard++ < 10000)
            {
                bool found = false;
                int c = idx.Count;
                // 耳は細長くない物（Sliver でない）を先に取る。ほぼ一直線の 3 点の耳を取ると細長い三角形が残る
                for (int pass = 0; pass < 2 && !found; pass++)
                for (int i = 0; i < c; i++)
                {
                    int i0 = idx[(i - 1 + c) % c], i1 = idx[i], i2 = idx[(i + 1) % c];
                    if (Cross(p[i0], p[i1], p[i2]) <= 1e-6f) continue; // 凹角
                    if (pass == 0 && Sliver(new Vector3(p[i0].x, 0f, p[i0].z), new Vector3(p[i1].x, 0f, p[i1].z), new Vector3(p[i2].x, 0f, p[i2].z))) continue;
                    bool blocked = false;
                    for (int k = 0; k < c && !blocked; k++)
                    {
                        int ik = idx[k];
                        if (ik == i0 || ik == i1 || ik == i2) continue;
                        if (InTri(p[ik], p[i0], p[i1], p[i2])) blocked = true;
                    }
                    if (blocked) continue;
                    tris.Add(i0); tris.Add(i1); tris.Add(i2);
                    idx.RemoveAt(i);
                    found = true;
                    break;
                }
                if (!found)
                {
                    for (int i = 1; i < idx.Count - 1; i++) { tris.Add(idx[0]); tris.Add(idx[i]); tris.Add(idx[i + 1]); }
                    idx.Clear();
                }
            }
            if (idx.Count == 3) { tris.Add(idx[0]); tris.Add(idx[1]); tris.Add(idx[2]); }
            return tris;
        }

        /// <summary>
        /// 凹を含む路面パッチ（交差点の継ぎ足し）。イヤークリッピングで三角形化し、cutEdge が false の辺に側面を張る。
        /// </summary>
        public static void AddPolygonEar(Builder b, List<Vector3> polygon, float uvRepeat, bool withUv, float thickness, List<bool> cutEdge, int sub = 0)
        {
            int n = polygon.Count;
            if (n < 3) return;
            uvRepeat = Mathf.Max(0.01f, uvRepeat);
            var idx = new int[n];
            for (int i = 0; i < n; i++)
                idx[i] = b.Add(polygon[i], Vector3.up, withUv ? new Vector2(polygon[i].x, polygon[i].z) / uvRepeat : Vector2.zero);
            var tris = EarClip(polygon);
            for (int t = 0; t < tris.Count; t += 3) b.Tri(idx[tris[t]], idx[tris[t + 1]], idx[tris[t + 2]], Vector3.up, sub);

            if (thickness <= 0f) return;
            Vector3 centroid = Vector3.zero; foreach (var p in polygon) centroid += p; centroid /= n;
            float tv = thickness / uvRepeat, along = 0f;
            for (int i = 0; i < n; i++)
            {
                if (cutEdge != null && i < cutEdge.Count && cutEdge[i]) continue;
                Vector3 p0 = polygon[i], p1 = polygon[(i + 1) % n];
                float len = Vector3.Distance(p0, p1);
                if (len < 1e-4f) continue;
                Vector3 nrm = Vector3.Cross(Vector3.up, p1 - p0).normalized;
                if (Vector3.Dot(nrm, (p0 + p1) * 0.5f - centroid) < 0f) nrm = -nrm;
                Vector3 down = Vector3.up * thickness;
                int a = b.Add(p0, nrm, new Vector2(along / uvRepeat, tv));
                int bb = b.Add(p1, nrm, new Vector2((along + len) / uvRepeat, tv));
                int cc = b.Add(p1 - down, nrm, new Vector2((along + len) / uvRepeat, 0f));
                int d = b.Add(p0 - down, nrm, new Vector2(along / uvRepeat, 0f));
                b.Quad(a, bb, cc, d, nrm, sub);
                along += len;
            }
        }

        /// <summary>polygon[0] を要にした扇形（隅切り）。cutEdge が false の辺に側面を張る。</summary>
        public static void AddPolygonFanFirst(Builder b, List<Vector3> polygon, float uvRepeat, bool withUv, float thickness, List<bool> cutEdge, int sub = 0)
        {
            int n = polygon.Count;
            if (n < 3) return;
            uvRepeat = Mathf.Max(0.01f, uvRepeat);
            var idx = new int[n];
            for (int i = 0; i < n; i++)
                idx[i] = b.Add(polygon[i], Vector3.up, withUv ? new Vector2(polygon[i].x, polygon[i].z) / uvRepeat : Vector2.zero);
            for (int i = 1; i < n - 1; i++) b.Tri(idx[0], idx[i], idx[i + 1], Vector3.up, sub);
            if (thickness <= 0f) return;
            // 側面の向きは要（polygon[0]）から見て外側。重心だと弧が長いとき円の内側に入り、向きが裏返る
            Vector3 centroid = polygon[0];
            float tv = thickness / uvRepeat, along = 0f;
            for (int i = 0; i < n; i++)
            {
                if (cutEdge != null && i < cutEdge.Count && cutEdge[i]) continue;
                Vector3 p0 = polygon[i], p1 = polygon[(i + 1) % n];
                float len = Vector3.Distance(p0, p1);
                if (len < 1e-4f) continue;
                Vector3 nrm = Vector3.Cross(Vector3.up, p1 - p0).normalized;
                if (Vector3.Dot(nrm, (p0 + p1) * 0.5f - centroid) < 0f) nrm = -nrm;
                Vector3 down = Vector3.up * thickness;
                int a = b.Add(p0, nrm, new Vector2(along / uvRepeat, tv));
                int bb = b.Add(p1, nrm, new Vector2((along + len) / uvRepeat, tv));
                int cc = b.Add(p1 - down, nrm, new Vector2((along + len) / uvRepeat, 0f));
                int d = b.Add(p0 - down, nrm, new Vector2(along / uvRepeat, 0f));
                b.Quad(a, bb, cc, d, nrm, sub);
                along += len;
            }
        }

        /// <summary>道なりの対の継ぎ目: 片方の端の断面ともう片方の始まりの断面が一致しないとき（わずかな折れ）に埋める。</summary>
        /// <summary>
        /// 交差点で道なりの 2 本の端の断面（位置と、進む向きの右）をつなぐ面。折れていても、向かい合っていても隙間を埋める。
        /// </summary>
        public static void AddBridge(Builder b, Vector3 ePos, Vector3 eRight, float eDist, Vector3 sPos, Vector3 sRight, float width, float thickness, float uvRepeat, int sub)
            => AddBridge(b, ePos, eRight, eDist, Vector3.up, false, sPos, sRight, Vector3.up, false, width, thickness, uvRepeat, sub);

        /// <summary>
        /// eUp/sUp はつながる帯の端の法線、eFlip/sFlip はその帯の左右（u）がこの面の左右と逆か。
        /// 帯と同じ法線・UV にしないと、継ぎ目の三角形だけ陰影やテクスチャの向きが変わって筋に見える。
        /// </summary>
        public static void AddBridge(Builder b, Vector3 ePos, Vector3 eRight, float eDist, Vector3 eUp, bool eFlip, Vector3 sPos, Vector3 sRight, Vector3 sUp, bool sFlip,
            float width, float thickness, float uvRepeat, int sub)
        {
            var e = new Sample { pos = ePos, right = eRight, distance = eDist };
            var s = new Sample { pos = sPos, right = sRight };
            float hw = width * 0.5f;
            Vector3 eL = e.pos - e.right * hw, eR = e.pos + e.right * hw, sL = s.pos - s.right * hw, sR = s.pos + s.right * hw;
            if (Vector3.Distance(eL, sL) < 1e-3f && Vector3.Distance(eR, sR) < 1e-3f) return;
            float v0 = e.distance / Mathf.Max(0.01f, uvRepeat), v1 = v0 + Vector3.Distance(e.pos, s.pos) / Mathf.Max(0.01f, uvRepeat);
            float eu0 = eFlip ? 1f : 0f, su0 = sFlip ? 1f : 0f;
            int a = b.Add(eL, eUp, TopUV(eL, eu0, v0, uvRepeat)), bb = b.Add(sL, sUp, TopUV(sL, su0, v1, uvRepeat));
            int c = b.Add(sR, sUp, TopUV(sR, 1f - su0, v1, uvRepeat)), d = b.Add(eR, eUp, TopUV(eR, 1f - eu0, v0, uvRepeat));
            // 道なりが交差点で折れていると四角形がねじれる（半分が裏返って穴になる）ので、三角形 2 つをそれぞれ上向きに
            b.Tri(a, bb, c, Vector3.up, sub);
            b.Tri(a, c, d, Vector3.up, sub);
            if (thickness > 0f)
            {
                Vector3 dn = Vector3.up * thickness;
                b.Quad(eL, sL, sL - dn, eL - dn, -e.right, sub);
                b.Quad(eR, sR, sR - dn, eR - dn, e.right, sub);
            }
        }

        /// <summary>
        /// 交差点などの路面ポリゴン（中心からの扇形）。uvRepeat で XZ 平面にタイル。
        /// thickness > 0 なら、cutEdge が false の辺（道路の切り口以外）に道路と同じ厚みの側面を張る。
        /// </summary>
        /// <summary>
        /// 交差点の面を、中心から外周へ ringStep ごとの輪で区切った格子で作る（同心の輪 × 放射の線。T 字の継ぎ目が無い）。
        /// 外周の点の高さはそのまま、中の点の高さは height(p)（枝の縦断を混ぜた高さ）。法線は面の形から計算する（坂の途中で陰影が帯と揃う）。
        /// thickness > 0 なら、cutEdge が false の外周の辺に側面を張る。
        /// </summary>
        // 三角形の太さ: 面積の 2 倍 ÷ いちばん長い辺の 2 乗（正三角形で約 0.87、一直線で 0）。上から見た回り方が sig と逆なら -1
        static float Quality(Builder b, int i0, int i1, int i2, float sig)
        {
            Vector3 p0 = b.v[i0], p1 = b.v[i1], p2 = b.v[i2];
            float plan = (p1.x - p0.x) * (p2.z - p0.z) - (p2.x - p0.x) * (p1.z - p0.z);
            if (plan * sig < 0f) return -1f;
            float L = Mathf.Max((p1 - p0).sqrMagnitude, (p2 - p1).sqrMagnitude, (p0 - p2).sqrMagnitude);
            return L > 1e-12f ? Vector3.Cross(p1 - p0, p2 - p0).magnitude / L : 0f;
        }

        public static void AddRingFace(Builder b, Vector3 center, List<Vector3> polygon, System.Func<Vector3, float> height, float ringStep, float uvRepeat, bool withUv,
            float thickness = 0f, List<bool> cutEdge = null, int sub = 0)
        {
            if (polygon.Count < 3) return;
            const float MinEdge = 0.01f;
            // 外周の辺を ringStep 以内に区切る（辺が長いと大きな三角形が高さの式から外れて、区画線が面に潜る）。高さは辺の両端から直線で
            {
                var dp = new List<Vector3>(); var dc = new List<bool>();
                for (int i = 0; i < polygon.Count; i++)
                {
                    Vector3 p0 = polygon[i], p1 = polygon[(i + 1) % polygon.Count];
                    bool ce = cutEdge != null && i < cutEdge.Count && cutEdge[i];
                    int seg = Mathf.Max(1, Mathf.CeilToInt(new Vector2(p1.x - p0.x, p1.z - p0.z).magnitude / Mathf.Max(0.25f, ringStep)));
                    // 前の点から 1cm 未満の点はまとめる（切り口の端の点を残す）。外周の辺が 1cm 未満だと面に細長い三角形ができる
                    if (dp.Count > 0 && new Vector2(p0.x - dp[dp.Count - 1].x, p0.z - dp[dp.Count - 1].z).magnitude < MinEdge)
                    {
                        if (ce) dp[dp.Count - 1] = p0;
                        dc[dc.Count - 1] = ce;
                        for (int k = 1; k < seg; k++) { dp.Add(Vector3.Lerp(p0, p1, (float)k / seg)); dc.Add(ce); }
                        continue;
                    }
                    for (int k = 0; k < seg; k++) { dp.Add(Vector3.Lerp(p0, p1, (float)k / seg)); dc.Add(ce); }
                }
                while (dp.Count > 3 && new Vector2(dp[0].x - dp[dp.Count - 1].x, dp[0].z - dp[dp.Count - 1].z).magnitude < MinEdge) { dp.RemoveAt(dp.Count - 1); dc.RemoveAt(dc.Count - 1); }
                polygon = dp; cutEdge = dc;
            }
            int n = polygon.Count;
            uvRepeat = Mathf.Max(0.01f, uvRepeat);
            float maxR = 0f;
            foreach (var p in polygon) maxR = Mathf.Max(maxR, new Vector2(p.x - center.x, p.z - center.z).magnitude);
            int R = Mathf.Clamp(Mathf.CeilToInt(maxR / Mathf.Max(0.5f, ringStep)), 1, 32);
            int start = b.v.Count;
            Vector2 UV(Vector3 p) => withUv ? new Vector2(p.x, p.z) / uvRepeat : Vector2.zero;
            Vector3 c = center; c.y = height(center);
            int ci = b.Add(c, Vector3.up, UV(c));
            // 中の輪は点の間隔を RingGap 以上に間引く（輪 k の点は輪 k+1 の点の一部）。外周の点が細かい（隅切りの弧）と、
            // 中心に近い輪ほど放射の線が詰まって四角が潰れ、細長い三角形になる
            const float RingGap = 0.3f;
            var keep = new List<int>[R + 1];
            keep[R] = new List<int>(n);
            for (int i = 0; i < n; i++) keep[R].Add(i);
            for (int k = R - 1; k >= 1; k--)
            {
                float tk = (float)k / R;
                Vector2 At(int i) { Vector3 q = Vector3.Lerp(center, polygon[i], tk); return new Vector2(q.x, q.z); }
                var K = new List<int>();
                // 同じ放射の線の上に並ぶ点（外形の辺が中心へ向かう所）は中の輪では 1 点に（輪の間が同じ線上の 3 点の三角形になる）
                bool SameRay(int i, int j) { Vector2 p = At(i) - new Vector2(center.x, center.z), q = At(j) - new Vector2(center.x, center.z); return Mathf.Abs(p.x * q.y - p.y * q.x) < 0.01f * Mathf.Max(p.magnitude, q.magnitude) && Vector2.Dot(p, q) > 0f; }
                foreach (int i in keep[k + 1]) if (K.Count == 0 || ((At(i) - At(K[K.Count - 1])).magnitude >= RingGap && !SameRay(i, K[K.Count - 1]))) K.Add(i);
                while (K.Count > 3 && (At(K[K.Count - 1]) - At(K[0])).magnitude < RingGap) K.RemoveAt(K.Count - 1);
                keep[k] = K.Count >= 3 ? K : new List<int>(keep[k + 1]);
            }
            var ring = new int[R + 1, n];
            for (int k = 1; k <= R; k++)
                foreach (int i in keep[k])
                {
                    Vector3 p = Vector3.Lerp(center, polygon[i], (float)k / R);
                    p.y = k == R ? polygon[i].y : height(p);
                    ring[k, i] = b.Add(p, Vector3.up, UV(p));
                }
            int triStart = b.Sub(sub).Count;
            for (int m = 0; m < keep[1].Count; m++) b.Tri(ci, ring[1, keep[1][m]], ring[1, keep[1][(m + 1) % keep[1].Count]], Vector3.up, sub);
            // 輪 k の隣どうしの点 a→c と、輪 k+1 の a から c までの点の列の間: 列の各辺と a の三角形、最後に a・列の終わり・c。
            // 三角形はそれぞれ上向きに（外形が中心から見通せない所で四角形が折れても、半分が裏返らない）
            for (int k = 1; k < R; k++)
            {
                var K = keep[k]; var K1 = keep[k + 1];
                int pos = 0;
                var O = new List<int>();
                for (int m = 0; m < K.Count; m++)
                {
                    int a = K[m], c2 = K[(m + 1) % K.Count];
                    while (K1[pos] != a) pos = (pos + 1) % K1.Count;
                    O.Clear();
                    int u = pos;
                    O.Add(ring[k + 1, K1[u]]);
                    do { u = (u + 1) % K1.Count; O.Add(ring[k + 1, K1[u]]); } while (K1[u] != c2);
                    // 輪 k の 2 点 A・C と輪 k+1 の点の列 O の間: O の辺を、途中の点 O[s] までは A と、そこから先は C と結ぶ。
                    // s は、できる三角形のいちばん細いものがいちばん太くなる所（外形の辺が中心へ向かう所で、同じ放射の線に並んだ 3 点の三角形を作らない）
                    int A = ring[k, a], C = ring[k, c2], best = O.Count - 1; float bestQ = -1f;
                    // 向き: A → O → C の多角形の回り方。逆向きの三角形（重なって折れる）は選ばない
                    float sig = 0f; { var P = new List<int> { A }; P.AddRange(O); P.Add(C); for (int q = 0; q < P.Count; q++) { Vector3 p0 = b.v[P[q]], p1 = b.v[P[(q + 1) % P.Count]]; sig += p0.x * p1.z - p1.x * p0.z; } }
                    for (int s = O.Count - 1; s >= 0; s--)
                    {
                        float q = Quality(b, A, O[s], C, sig);
                        for (int j = 0; j + 1 < O.Count && q > bestQ; j++) q = Mathf.Min(q, Quality(b, j < s ? A : C, O[j], O[j + 1], sig));
                        if (q > bestQ + 1e-6f) { bestQ = q; best = s; }
                    }
                    for (int j = 0; j + 1 < O.Count; j++) b.Tri(j < best ? A : C, O[j], O[j + 1], Vector3.up, sub);
                    b.Tri(A, O[best], C, Vector3.up, sub);
                }
            }
            // 法線: 面の三角形の法線を頂点に集める（面積の重み）
            var acc = new Vector3[b.v.Count - start];
            var t = b.Sub(sub);
            for (int q = triStart; q + 2 < t.Count; q += 3)
            {
                int i0 = t[q], i1 = t[q + 1], i2 = t[q + 2];
                Vector3 fn = Vector3.Cross(b.v[i1] - b.v[i0], b.v[i2] - b.v[i0]);
                if (fn.y < 0f) fn = -fn;
                acc[i0 - start] += fn; acc[i1 - start] += fn; acc[i2 - start] += fn;
            }
            for (int q = 0; q < acc.Length; q++) if (acc[q].sqrMagnitude > 1e-10f) b.n[start + q] = acc[q].normalized;

            if (thickness <= 0f) return;
            float tv = thickness / uvRepeat, along = 0f;
            for (int i = 0; i < n; i++)
            {
                if (cutEdge != null && i < cutEdge.Count && cutEdge[i]) continue;
                Vector3 p0 = polygon[i], p1 = polygon[(i + 1) % n];
                float len = Vector3.Distance(p0, p1);
                if (len < 1e-4f) continue;
                Vector3 nrm = Vector3.Cross(Vector3.up, p1 - p0).normalized;
                if (Vector3.Dot(nrm, (p0 + p1) * 0.5f - center) < 0f) nrm = -nrm;
                Vector3 down = Vector3.up * thickness;
                int a = b.Add(p0, nrm, new Vector2(along / uvRepeat, tv));
                int bb = b.Add(p1, nrm, new Vector2((along + len) / uvRepeat, tv));
                int cc = b.Add(p1 - down, nrm, new Vector2((along + len) / uvRepeat, 0f));
                int d = b.Add(p0 - down, nrm, new Vector2(along / uvRepeat, 0f));
                b.Quad(a, bb, cc, d, nrm, sub);
                along += len;
            }
        }

        public static void AddPolygon(Builder b, Vector3 center, List<Vector3> polygon, float uvRepeat, bool withUv,
            float thickness = 0f, List<bool> cutEdge = null, int sub = 0)
        {
            int n = polygon.Count;
            if (n < 3) return;
            uvRepeat = Mathf.Max(0.01f, uvRepeat);
            int c = b.Add(center, Vector3.up, withUv ? new Vector2(center.x, center.z) / uvRepeat : Vector2.zero);
            var idx = new int[n];
            for (int i = 0; i < n; i++)
                idx[i] = b.Add(polygon[i], Vector3.up, withUv ? new Vector2(polygon[i].x, polygon[i].z) / uvRepeat : Vector2.zero);
            for (int i = 0; i < n; i++) b.Tri(c, idx[i], idx[(i + 1) % n], Vector3.up, sub);

            if (thickness <= 0f) return;
            float tv = thickness / uvRepeat;
            float along = 0f;
            for (int i = 0; i < n; i++)
            {
                if (cutEdge != null && i < cutEdge.Count && cutEdge[i]) continue;
                Vector3 p0 = polygon[i], p1 = polygon[(i + 1) % n];
                float len = Vector3.Distance(p0, p1);
                if (len < 1e-4f) continue;
                // 外向きの法線: 中心から離れる側
                Vector3 edge = p1 - p0;
                Vector3 nrm = Vector3.Cross(Vector3.up, edge).normalized;
                if (Vector3.Dot(nrm, (p0 + p1) * 0.5f - center) < 0f) nrm = -nrm;
                Vector3 down = Vector3.up * thickness;
                int a = b.Add(p0, nrm, new Vector2(along / uvRepeat, tv));
                int bb = b.Add(p1, nrm, new Vector2((along + len) / uvRepeat, tv));
                int cc = b.Add(p1 - down, nrm, new Vector2((along + len) / uvRepeat, 0f));
                int d = b.Add(p0 - down, nrm, new Vector2(along / uvRepeat, 0f));
                b.Quad(a, bb, cc, d, nrm, sub);
                along += len;
            }
        }
    }
}
