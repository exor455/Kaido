using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>標識の自動配置。一時停止の枝の「止まれ」、一方通行の枝の「一方通行」/「進入禁止」。プレハブのインスタンスなのでメッシュは共有。</summary>
    public static class KaidoSigns
    {
        public static void Rebuild(KaidoNetwork net, List<KaidoNodes.Geometry> geoms) => Rebuild(net, geoms, null, null);

        /// <summary>
        /// nodes / splines が null でなければ、その交差点（番号）と区間（番号）の標識だけを置き直す（部分再生成用）。
        /// 標識の名前の末尾に _n交差点 / _s区間 を付けて、どこの標識かを見分ける。
        /// </summary>
        public static void Rebuild(KaidoNetwork net, List<KaidoNodes.Geometry> geoms, HashSet<int> nodes, HashSet<int> splines, KaidoRoadCover cover = null, KaidoFoot foot = null)
        {
            var parentT = net.transform.Find(KaidoNetwork.SignsChildName);
            if (!net.stopSigns)
            {
                if (parentT != null) Object.DestroyImmediate(parentT.gameObject);
                return;
            }
            bool partial = nodes != null && splines != null;
            GameObject parent;
            // 置き直す標識は消さずに取っておき、同じプレハブの標識を立てるときに使い回す（プレハブの複製と消去が重い）。余りは最後に消す
            var pool = new Dictionary<GameObject, List<GameObject>>();
            var pooled = new HashSet<Transform>();
            if (parentT == null)
            {
                parent = new GameObject(KaidoNetwork.SignsChildName);
                parent.transform.SetParent(net.transform, false);
            }
            else
            {
                parent = parentT.gameObject;
                for (int i = parent.transform.childCount - 1; i >= 0; i--)
                {
                    var c = parent.transform.GetChild(i).gameObject;
                    if (partial && !Owned(c.name, nodes, splines)) continue;
                    var src = PrefabUtility.IsPartOfPrefabInstance(c) && PrefabUtility.GetOutermostPrefabInstanceRoot(c) == c ? PrefabUtility.GetCorrespondingObjectFromSource(c) : null;
                    if (src == null) { Object.DestroyImmediate(c); continue; }
                    if (!pool.TryGetValue(src, out var pl)) pool[src] = pl = new List<GameObject>();
                    pl.Add(c); pooled.Add(c.transform);
                }
            }

            int index = 0;
            string tag = "";
            // 標識を車道の上に立てない（道路が近い・重なる所では路肩が別の道の車道になる）。車道の上なら近くの車道でない所へずらし、無ければ立てない
            if (cover == null) { cover = new KaidoRoadCover(); cover.AddRoad(KaidoGenerator.RoadMesh(net)); }
            if (foot == null) foot = new KaidoFoot(net);
            var placed = new List<Vector3>();   // 立てた標識の根元（重ならないように）
            foreach (Transform c in parent.transform) if (!pooled.Contains(c)) placed.Add(c.localPosition);
            var attT = net.transform.Find(KaidoNetwork.AttachmentsChildName);   // 街路樹・プレハブ（先に並べてある）の根元とも重ねない
            if (attT != null) foreach (Transform c in attT) placed.Add(c.localPosition);
            // away: 先に立てた標識と重なるときにずらす向き（水平。交差点・カーブから遠くなる向き）
            bool Free(Vector3 p, float r) => KaidoStandPlace.RoadFree(cover, foot, p, r);
            var sigPoles = KaidoTrafficSignals.PolePlan(net, geoms, cover, foot);   // 信号の柱（標識より後に立てるが、位置はここで先に決めてよける）
            // onDeck: 路面の縁の内側（路肩・床版）に立てる。路肩の外に立てられない所（KaidoStandPlace.Foot）は、ここで縁の内側へ移す
            // serves: ずらし終えた位置で立ててよいか（仕える車線から見て、ほかの所の車の方が近ければ立てない）
            void Place(GameObject prefab, string name, Vector3 pos, Vector3 face, Vector3 away, bool onDeck = false, System.Func<Vector3, bool> serves = null)
            {
                away.y = 0f; away = away.sqrMagnitude > 1e-8f ? away.normalized : Vector3.zero;
                if (!onDeck && !KaidoStandPlace.Foot(foot, pos, SignBoardBottom, KaidoDecals.PoleBury, out _))
                {
                    if (!EdgeInside(net, cover, pos, out pos) || InJunction(geoms, pos)) { KaidoDiag.Hit("sign.skipped", pos); return; }   // 交差点の面の上（車の通る所）には立てない
                    onDeck = true;
                }
                for (int tries = 0; ; tries++)
                {
                    pos = KaidoWalkBands.Off(net, pos, SignPoleR);   // 横断歩道の歩く帯の中なら、道に沿って交差点から遠い側へ帯の外まで
                    if (!onDeck && !Free(pos, 0f))   // 橋の床版の路肩に置くもの（onDeck）は自分の路面の上で正しい
                    {
                        Vector3 found = pos; bool ok = false;
                        for (float r = 0.5f; r <= 4f && !ok; r += 0.5f)
                            for (int k = 0; k < 16; k++)
                            {
                                float ang = k * Mathf.PI * 2f / 16f;
                                Vector3 q = pos + new Vector3(Mathf.Cos(ang), 0f, Mathf.Sin(ang)) * r;
                                if (Free(q, 0.3f)) { found = q; ok = true; break; }
                            }
                        if (!ok) { KaidoDiag.Hit("sign.skipped", pos); return; }
                        KaidoDiag.Hit("sign.moved", pos);
                        pos = found;
                        if (!KaidoWalkBands.Free(net, pos)) { KaidoDiag.Hit("sign.skipped", pos); return; }   // ずらした先が横断歩道の帯なら立てない
                    }
                    if (!onDeck) pos = KaidoStandPlace.ClearOfLines(net, pos, SignPlateR);   // 同じ所の柵・植え込みなどに板がかかるなら、その外へ
                    if (sigPoles.Count > 0 && !KaidoTrafficSignals.ClearOfPoles(net, cover, sigPoles, ref pos, out _)) { KaidoDiag.Hit("sign.skipped", pos); return; }   // 信号の柱のまわりなら、柱から離す（置ける所が無ければ立てない）
                    // 先に立てた標識と重なる（板どうしがぶつかる距離）なら away へ SignGap ずらしてやり直す
                    bool clash = false;
                    foreach (var q in placed) if (new Vector2(q.x - pos.x, q.z - pos.z).magnitude < SignGap - 1e-3f) { clash = true; break; }
                    if (!clash) break;
                    if (tries >= 4 || away == Vector3.zero) { KaidoDiag.Hit("sign.skipped", pos); return; }
                    KaidoDiag.Hit("sign.spread", pos);
                    pos += away * SignGap;
                }
                // ずらし終えた位置（柵・信号の柱を避けた後）でも横断歩道の歩く帯の外（信号の柱と同じ決まり。柱の面まで外）。入っていれば帯の外へ、だめなら立てない
                if (!KaidoWalkBands.Free(net, pos, SignPoleR)) { pos = KaidoWalkBands.Off(net, pos, SignPoleR); if (!KaidoWalkBands.Free(net, pos, SignPoleR)) { KaidoDiag.Hit("sign.skipped", pos); return; } }
                // ずらし終えた位置がまだ車道の上（柵を避けて・重なりを避けて戻ったなど）、または立てられない地面なら立てない
                float footY = pos.y;
                if (!onDeck && (!Free(pos, 0f) || !KaidoStandPlace.Foot(foot, pos, SignBoardBottom, KaidoDecals.PoleBury, out footY))) { KaidoDiag.Hit("sign.skipped", pos); return; }
                // 根元を面に合わせる。路面の縁の内側なら路面、外なら地面（面は仕える道路の路面の縁の高さから探す）
                if (onDeck) { float ry = cover.Height(pos, 1.5f); if (float.IsNaN(ry) || KaidoStandPlace.Buried(foot, pos, ry)) { KaidoDiag.Hit("sign.skipped", pos); return; } pos.y = ry; }
                else pos.y = footY;
                if (serves != null && !serves(pos)) { KaidoDiag.Hit("sign.skipped", pos); return; }
                placed.Add(pos);
                GameObject go;
                if (pool.TryGetValue(prefab, out var pl) && pl.Count > 0) { go = pl[pl.Count - 1]; pl.RemoveAt(pl.Count - 1); go.transform.SetAsLastSibling(); }   // 新しく複製したのと同じ並び（最後）に
                else go = (GameObject)PrefabUtility.InstantiatePrefab(prefab, parent.transform);
                go.name = name + "_" + (index++) + tag;
                go.transform.localPosition = pos;
                go.transform.localRotation = Quaternion.LookRotation(face, Vector3.up); // +Z（板の表）を運転者側へ
            }
            for (int gi = 0; gi < geoms.Count; gi++)
            {
                var g = geoms[gi];
                if (partial && !nodes.Contains(gi)) continue;
                tag = "_n" + gi; index = 0;   // 番号は交差点・区間ごと（一部だけ作り直しても同じ名前）
                if (g.approaches.Count < 3) continue;
                foreach (var a in g.approaches)
                {
                    var x = net.intersection;
                    float len = net.splineContainer.Splines[a.arm.spline].GetLength();
                    bool approaching = KaidoParallel.Approaching(net, a.arm);
                    bool signalized = g.node.signal != null && g.node.signal.mode != KaidoNetwork.SignalMode.None;
                    if (a.arm.stop && a.arm.stopSign && approaching && !signalized)   // 信号のある交差点に「止まれ」は立てない
                    {
                        // 停止線の運転者側の縁から少し手前、進行方向左の路肩に立てる。向かってくる車に板を向ける
                        float stopEdge = a.markTrim + (a.arm.crosswalk ? x.crosswalkInset + x.crosswalkLength : 0f)
                            + (a.arm.stopLine ? x.stopLineGap + x.stopLineWidth : 0f);
                        float along = stopEdge + 0.5f;
                        if (along <= len * 0.9f)
                        {
                            Vector3 pos = Shoulder(net, a, along, +1f, out Vector3 dir);
                            Place(KaidoDecals.StopSignPrefab(), "StopSign", pos, dir, dir);
                        }
                    }
                    bool leaving = net.SegmentOneWay(a.arm.spline) == KaidoNetwork.OneWay.None || !approaching;
                    if (a.arm.speedSign && leaving)
                    {
                        // 交差点から出る車向け: 開口部の先 speedSignOffset、出る車の左（-right）の路肩、板は交差点側へ
                        float along = a.markTrim + x.speedSignOffset;
                        if (along <= len * 0.9f)
                        {
                            Vector3 pos = Shoulder(net, a, along, -1f, out Vector3 dir);
                            Place(KaidoDecals.SpeedSignPrefab(KaidoSpeed.Resolve(net, a.arm.spline)), "SpeedSign", pos, -dir, dir);
                        }
                    }
                    // 横断歩道の標識: 横断歩道の外の縁（停止線の側）から少し外の両脇（渡る人の通り道に立てない）。入ってくる車（左の路肩）と出ていく車（反対側の路肩）の両方に向ける
                    if (a.arm.crosswalk && a.arm.crosswalkSign)
                    {
                        float along = a.markTrim + x.crosswalkInset + x.crosswalkLength + 0.4f;
                        if (along <= len * 0.9f)
                        {
                            bool twoWay = net.SegmentOneWay(a.arm.spline) == KaidoNetwork.OneWay.None;
                            if (twoWay || approaching)
                            {
                                Vector3 pos = Shoulder(net, a, along, +1f, out Vector3 dir);
                                Place(KaidoDecals.CrosswalkSignPrefab(), "CrosswalkSign", pos, dir, dir);
                            }
                            if (twoWay || !approaching)
                            {
                                Vector3 pos = Shoulder(net, a, along, -1f, out Vector3 dir);
                                Place(KaidoDecals.CrosswalkSignPrefab(), "CrosswalkSign", pos, -dir, dir);
                            }
                        }
                    }
                    // 徐行の標識: 入ってくる車の左の路肩（止まれの標識と同じ位置。両方あるときは少し手前）
                    if (a.arm.slowSign && approaching && !signalized)
                    {
                        float stopEdge = a.markTrim + (a.arm.crosswalk ? x.crosswalkInset + x.crosswalkLength : 0f)
                            + (a.arm.stop && a.arm.stopLine ? x.stopLineGap + x.stopLineWidth : 0f);
                        float along = stopEdge + 0.5f + (a.arm.stop && a.arm.stopSign ? 1.5f : 0f);
                        if (along <= len * 0.9f)
                        {
                            Vector3 pos = Shoulder(net, a, along, +1f, out Vector3 dir);
                            Place(KaidoDecals.SlowSignPrefab(), "SlowSign", pos, dir, dir);
                        }
                    }
                    if (a.arm.oneWay && a.arm.oneWaySign)
                    {
                        // 開口部の脇（交差点から見て左の路肩）に、交差点側へ板を向けて立てる
                        float along = a.markTrim + 1f;
                        if (along <= len * 0.9f)
                        {
                            Vector3 pos = Shoulder(net, a, along, -1f, out Vector3 dir);
                            Place(a.arm.oneWayOut ? KaidoDecals.OneWaySignPrefab() : KaidoDecals.NoEntrySignPrefab(),
                                a.arm.oneWayOut ? "OneWay" : "NoEntry", pos, -a.dir, a.dir);
                        }
                    }
                }
            }
            // 警戒標識: 急カーブ・急勾配の手前（両方向）
            if (net.warningSigns)
            {
                var spl = net.splineContainer.Splines;
                for (int i = 0; i < spl.Count; i++)
                {
                    if (partial && !splines.Contains(i)) continue;
                    tag = "_s" + i; index = 0;
                    var sp = spl[i];
                    var an = KaidoSpeed.Analyze(sp);

                    float dist = net.intersection.warningSignDistance;
                    var ow = net.SegmentOneWay(i);   // 一方通行は車の走る向きにだけ立てる（逆向きの板は誰にも見えない）
                    foreach (var f in an.features)
                    {
                        // 始点→終点へ走る車（手前 = start - dist）と、終点→始点へ走る車（手前 = end + dist）
                        foreach (bool forward in new[] { true, false })
                        {
                            if ((ow == KaidoNetwork.OneWay.Forward && !forward) || (ow == KaidoNetwork.OneWay.Backward && forward)) continue;
                            // 手前のほかのカーブの途中には立てない（路肩が車道に掛かり、ずらすと別の所の車に向く）。そのカーブの出口まで寄せる
                            if (!KaidoSpeed.Before(an.features, f, forward, dist, 0f, out float d, out _)) continue;
                            if (d < 2f || d > an.length - 2f) continue;
                            string code;
                            if (f.curve)
                            {
                                // 運転者が最初に出会う曲がりの向き。向きが途中で変わる（S 字）なら背向屈曲（204）
                                bool turnR = forward ? f.firstRight : !f.lastRight;
                                code = (f.firstRight != f.lastRight ? "204" : f.sharp ? "203" : "202") + (turnR ? "-R" : "-L");
                            }
                            else
                            {
                                bool up = forward ? f.grade > 0f : f.grade < 0f;
                                code = up ? "212-3" : "212-4";   // 212-3 上り急勾配、212-4 下り急勾配
                            }
                            float t = sp.ConvertIndexUnit(d, PathIndexUnit.Distance, PathIndexUnit.Normalized);
                            sp.Evaluate(t, out var p, out var tan, out var _);
                            Vector3 fwd = ((Vector3)tan); fwd.y = 0f; fwd = fwd.normalized * (forward ? 1f : -1f);
                            Vector3 right = Vector3.Cross(Vector3.up, fwd);          // 走る向きの右
                            float halfW = net.SegmentWidthAt(i, d / an.length) * 0.5f;
                            Vector3 pos = (Vector3)p - right * (halfW + 0.6f);        // 左の路肩（幅の変わる区間はその場所の幅）
                            if (InJunction(geoms, pos)) continue;                    // 交差点の中（ほかの道の路面の上）には立てない
                            // いちばん近い中心線がこの区間の d のそば（ずらした分まで）で、車の左にあり、板がその所の車に 60° 以内で向く所だけ
                            // （急な折り返しの間の狭い所では隣の脚の車の方が近く、曲がりの途中ではその所の車に向かない）
                            int si = i; float sd = d; bool fw = forward;
                            Place(KaidoDecals.WarningSignPrefab(code), "Warn" + code, pos, -fwd, -fwd, false,
                                q => NearestCenter(net, q, out int ns, out float nd, out Vector3 np, out Vector3 nt) && ns == si && Mathf.Abs(nd - sd) <= halfW + 5f
                                    && Vector3.Dot(Vector3.Cross(Vector3.up, fw ? nt : -nt), q - np) < 0f && Vector3.Dot(fwd, fw ? nt : -nt) >= 0.5f);
                        }
                    }
                }
            }
            foreach (var pl in pool.Values) foreach (var c in pl) if (c != null) Object.DestroyImmediate(c);
            if (parent.transform.childCount == 0) { Object.DestroyImmediate(parent); return; }
            // 並びは全部作り直したときと同じ（交差点の番号順、区間の番号順、その中の立てた順）。一部だけ作り直しても名前と並びが変わらない
            var kids = new List<Transform>();
            foreach (Transform c in parent.transform) kids.Add(c);
            kids.Sort((a, b) => SortKey(a.name).CompareTo(SortKey(b.name)));
            for (int i = 0; i < kids.Count; i++) kids[i].SetSiblingIndex(i);
        }

        /// <summary>標識の名前（名前_番号_n交差点 / _s区間）から並びの順。</summary>
        static long SortKey(string name)
        {
            var m = System.Text.RegularExpressions.Regex.Match(name, @"_(\d+)_([ns])(\d+)$");
            if (!m.Success) return long.MaxValue;
            return (m.Groups[2].Value == "n" ? 0L : 1L << 40) + long.Parse(m.Groups[3].Value) * 100000L + long.Parse(m.Groups[1].Value);
        }

        /// <summary>local（道路網のローカル）にいちばん近い中心線（水平の距離）: 区間 s、始点からの距離 d、その点 p、向き tan（水平、始点→終点）。</summary>
        static bool NearestCenter(KaidoNetwork net, Vector3 local, out int s, out float d, out Vector3 p, out Vector3 tan)
        {
            s = -1; d = 0f; p = Vector3.zero; tan = Vector3.forward;
            var spl = net.splineContainer.Splines; float best = float.MaxValue;
            Vector2 q = new Vector2(local.x, local.z);
            for (int i = 0; i < spl.Count; i++)
            {
                var sp = spl[i]; float len = sp.GetLength();
                if (sp.Count < 2 || len < 0.1f) continue;
                int n = Mathf.Max(2, Mathf.CeilToInt(len));
                Vector3 a = (Vector3)sp.EvaluatePosition(0f); float run = 0f;
                for (int k = 1; k <= n; k++)
                {
                    Vector3 b = (Vector3)sp.EvaluatePosition(k / (float)n);
                    Vector2 A = new Vector2(a.x, a.z), B = new Vector2(b.x, b.z), AB = B - A;
                    float L = AB.magnitude;
                    float t = L > 1e-6f ? Mathf.Clamp01(Vector2.Dot(q - A, AB) / (L * L)) : 0f;
                    float dist = (q - (A + AB * t)).magnitude;
                    if (dist < best && L > 1e-6f) { best = dist; s = i; d = run + L * t; p = Vector3.Lerp(a, b, t); tan = new Vector3(AB.x, 0f, AB.y) / L; }
                    run += L; a = b;
                }
            }
            return s >= 0;
        }

        const float SignPoleR = 0.03f;     // 標識の柱の半径（KaidoDecals の柱）
        const float SignPlateR = 0.3f;     // 標識の板の半分の幅（柵・植え込みと重ねない幅）
        const float SignGap = 0.8f;        // 標識どうしの根元の間（板の幅 0.6m ＋ 余裕）
        const float DeckSignInset = 0.15f;   // 床版の上に置く標識の柱: 欄干の内側の面からこれだけ内側

        public const float SignBoardBottom = 1.6f;   // 標識の板の下端の、根元からの高さ（KaidoDecals.SignPrefab: 板の中心 1.9m、高さ 0.6m）

        /// <summary>
        /// local にいちばん近い区間の、local の側の路面の縁から DeckSignInset 内側（路肩・床版の上。橋なら欄干の内側）。高さはそこの路面。
        /// 縁に路面が無ければ（幅の決まり方と路面の端が違う所）0.25m ずつ内側へ、中心から 0.5m まで。
        /// </summary>
        static bool EdgeInside(KaidoNetwork net, KaidoRoadCover cover, Vector3 local, out Vector3 edge)
        {
            edge = local;
            if (!KaidoStandPlace.Nearest(net, local, out int s, out var np, out float t)) return false;
            Vector3 dir = local - np; dir.y = 0f;
            if (dir.sqrMagnitude < 1e-6f) return false;
            dir.Normalize();
            for (float lat = net.SegmentWidthAt(s, t) * 0.5f - DeckSignInset; lat >= 0.5f; lat -= 0.25f)
            {
                Vector3 q = np + dir * lat;
                float ry = cover.Height(q, 1.5f);
                if (float.IsNaN(ry)) continue;
                q.y = ry; edge = q;
                return true;
            }
            return false;
        }

        /// <summary>名前の末尾 _n番号 / _s番号 が、置き直す交差点・区間のものか。</summary>
        static bool Owned(string name, HashSet<int> nodes, HashSet<int> splines)
        {
            int u = name.LastIndexOf('_');
            if (u < 0 || u + 2 > name.Length) return true;   // 見分けられない古い標識は置き直す側へ
            char kind = name[u + 1];
            if (!int.TryParse(name.Substring(u + 2), out int idx)) return true;
            return kind == 'n' ? nodes.Contains(idx) : kind == 's' ? splines.Contains(idx) : true;
        }

        /// <summary>p が交差点の範囲（中心から、いちばん長い切り詰め＋いちばん広い半幅＋1m）に入るか。</summary>
        static bool InJunction(List<KaidoNodes.Geometry> geoms, Vector3 p)
        {
            foreach (var g in geoms)
            {
                if (g.approaches.Count < 3) continue;
                float r = 0f;
                foreach (var a in g.approaches) r = Mathf.Max(r, a.markTrim + a.half + 1f);
                if (new Vector2(p.x - g.center.x, p.z - g.center.z).magnitude < r) return true;
            }
            return false;
        }

        /// <summary>
        /// 枝の、交差点の中心から along 進んだ所の路肩（side = +1 なら枝の向きの右、-1 なら左）。中心からの直線ではなく区間のスプライン上で測る
        /// （交差点の近くで曲がる道・上下線の対の片側でも、車道の中に立てない）。
        /// </summary>
        /// <summary>
        /// 枝 a の、交差点から along 進んだ所の路肩（side: +1 で入ってくる車の左）。そこがほかの道の車道にかかる
        /// （浅い角度で合流する枝など）ときは、交差点から離れる方へ 1.5m ずつずらして車道の外に立てる（15m まで）。
        /// </summary>
        static Vector3 Shoulder(KaidoNetwork net, KaidoNodes.Approach a, float along, float side) => Shoulder(net, a, along, side, out _);

        /// <summary>dir: 立てた所の中心線の向き（交差点から外へ、水平）。板はこの向きで車に向ける（曲がる枝では、枝の向き a.dir と違う）。</summary>
        static Vector3 Shoulder(KaidoNetwork net, KaidoNodes.Approach a, float along, float side, out Vector3 dir)
        {
            float len = net.splineContainer.Splines[a.arm.spline].GetLength();
            Vector3 first = ShoulderAt(net, a, along, side, out Vector3 firstDir);
            dir = firstDir;
            for (float extra = 0f; extra <= 15f && along + extra < len * 0.95f; extra += 1.5f)
            {
                Vector3 p = extra == 0f ? first : ShoulderAt(net, a, along + extra, side, out dir);
                if (!OnOtherRoad(net, a.arm.spline, p)) return p;
            }
            dir = firstDir;
            return first;
        }

        /// <summary>local がほかの区間の車道（中心線から半幅＋0.3m 以内、高さ ±3m）の上か。</summary>
        static bool OnOtherRoad(KaidoNetwork net, int self, Vector3 local)
        {
            var sps = net.splineContainer.Splines;
            for (int i = 0; i < sps.Count; i++)
            {
                if (i == self || sps[i].Count < 2 || KaidoGenerator.FarXZ(net, i, local, net.SegmentMaxWidth(i) * 0.5f + 0.3f)) continue;
                SplineUtility.GetNearestPoint(sps[i], (Unity.Mathematics.float3)local, out var np, out _, 4, 2);
                if (Mathf.Abs(np.y - local.y) > 3f) continue;
                if (new Vector2(np.x - local.x, np.z - local.z).magnitude < net.SegmentMaxWidth(i) * 0.5f + 0.3f) return true;
            }
            return false;
        }

        static Vector3 ShoulderAt(KaidoNetwork net, KaidoNodes.Approach a, float along, float side, out Vector3 dir)
        {
            var spline = net.splineContainer.Splines[a.arm.spline];
            float len = spline.GetLength();
            float d = Mathf.Clamp(a.arm.end ? len - along : along, 0f, len);
            float t = SplineUtility.ConvertIndexUnit(spline, d, PathIndexUnit.Distance, PathIndexUnit.Normalized);
            spline.Evaluate(t, out var p, out var tan, out _);
            Vector3 f = (Vector3)tan; if (a.arm.end) f = -f; f.y = 0f;
            Vector3 r = f.sqrMagnitude > 1e-8f ? Vector3.Cross(Vector3.up, f.normalized) : a.right;
            dir = f.sqrMagnitude > 1e-8f ? f.normalized : a.dir;
            // 上下線の対の片側: 相手（分離帯・反対車線）の側には立てず、外側の路肩へ
            if (a.partner != null)
            {
                Vector3 away = a.endPos - a.partner.endPos; away.y = 0f;
                if (Vector3.Dot(away, r) * side < 0f) side = -side;
            }
            return (Vector3)p + r * (side * (a.half + 0.6f));
        }

        static float HeightAt(KaidoNetwork net, KaidoNodes.Approach a, float along)
        {
            var spline = net.splineContainer.Splines[a.arm.spline];
            float len = spline.GetLength();
            float d = Mathf.Clamp(a.arm.end ? len - along : along, 0f, len);
            float t = UnityEngine.Splines.SplineUtility.ConvertIndexUnit(spline, d, UnityEngine.Splines.PathIndexUnit.Distance, UnityEngine.Splines.PathIndexUnit.Normalized);
            return ((Vector3)UnityEngine.Splines.SplineUtility.EvaluatePosition(spline, t)).y;
        }
    }
}
