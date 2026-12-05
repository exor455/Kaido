using System.Collections.Generic;
using System.Linq;
using UnityEngine;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 確認用の数え上げ: 変な引き方のときだけ働く規則（車道の上の沿道を沈める・輪を閉じる・自分との交わりを交差点にするなど）が
    /// 何回働いたか（と最初の数か所の位置。道路網のローカル座標）。普通の道では 0 回であることを回帰の確認で確かめる。動きには関わらない。
    /// </summary>
    public static class KaidoDiag
    {
        static readonly Dictionary<string, int> counts = new Dictionary<string, int>();
        public static readonly List<(string rule, Vector3 pos)> Places = new List<(string, Vector3)>();
        /// <summary>0 より大きい間は数えない（同じ規則を下見で先に回す所。本番で 1 回だけ数える）。</summary>
        public static int Mute;
        public static void Hit(string rule, int n = 1) { if (n <= 0 || Mute > 0) return; counts.TryGetValue(rule, out int c); counts[rule] = c + n; }
        public static void Hit(string rule, Vector3 pos, int n = 1) { Hit(rule, n); if (Places.Count < 32) Places.Add((rule, pos)); }
        public static void Reset() { counts.Clear(); Places.Clear(); }
        public static int Get(string rule) => counts.TryGetValue(rule, out int c) ? c : 0;
        public static string Summary() => string.Join(", ", counts.OrderBy(k => k.Key).Select(k => $"{k.Key}={k.Value}"));
    }
}
