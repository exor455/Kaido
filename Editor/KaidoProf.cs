using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 計測用（開発用）: 段階ごとの時間と GC の割り当て量を足し上げる。環境変数 KAIDO_PROF=1 のときだけ動く。動きには関わらない。
    /// using (KaidoProf.S("名前")) { ... } で囲む。入れ子の名前は親/子でつなぐ。
    /// </summary>
    public static class KaidoProf
    {
        public static readonly bool On = Environment.GetEnvironmentVariable("KAIDO_PROF") == "1";
        public static Func<long> Bytes = GC.GetAllocatedBytesForCurrentThread;   // 割り当て量の数え方（Unity の Mono では 0 を返すので計測側で差し替える）
        public class Stat { public double ms; public long bytes; public int count; }
        public static readonly Dictionary<string, Stat> Stats = new Dictionary<string, Stat>();
        static readonly List<string> stack = new List<string>();
        static readonly Stopwatch clock = Stopwatch.StartNew();

        public struct Scope : IDisposable
        {
            readonly string key; readonly double t0; readonly long b0;
            internal Scope(string key, double t0, long b0) { this.key = key; this.t0 = t0; this.b0 = b0; }
            public void Dispose()
            {
                if (key == null) return;
                if (!Stats.TryGetValue(key, out var s)) Stats[key] = s = new Stat();
                s.ms += clock.Elapsed.TotalMilliseconds - t0; s.bytes += Bytes() - b0; s.count++;
                stack.RemoveAt(stack.Count - 1);
            }
        }

        public static Scope S(string name)
        {
            if (!On) return default;
            string key = stack.Count > 0 ? stack[stack.Count - 1] + "/" + name : name;
            stack.Add(key);
            return new Scope(key, clock.Elapsed.TotalMilliseconds, Bytes());
        }

        public static readonly List<string> Notes = new List<string>();   // 作り直しの範囲など
        public static void Reset() { Stats.Clear(); stack.Clear(); Notes.Clear(); }
    }
}
