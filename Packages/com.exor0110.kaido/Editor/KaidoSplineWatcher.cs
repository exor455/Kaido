using System.Collections.Generic;
using UnityEditor;
using UnityEngine;
using UnityEngine.Splines;

namespace KaidoTool.Editor
{
    /// <summary>Splines 標準ツールでの編集を拾って、autoRegenerate なネットワークを再生成する。</summary>
    [InitializeOnLoad]
    static class KaidoSplineWatcher
    {
        static readonly Dictionary<KaidoNetwork, HashSet<int>> pending = new Dictionary<KaidoNetwork, HashSet<int>>();
        static bool scheduled;

        static KaidoSplineWatcher()
        {
            Spline.Changed += OnSplineChanged;
            // Undo/Redo はデータだけ戻るので、生成物を作り直す（Undo の処理中には触らず、次のフレームで）
            Undo.undoRedoPerformed += () =>
            {
                if (Application.isPlaying) return;
                EditorApplication.delayCall += () =>
                {
                    foreach (var net in Object.FindObjectsOfType<KaidoNetwork>(true))
                        if (net != null && net.autoRegenerate && net.splineContainer != null) KaidoGenerator.RegenerateChanged(net);
                };
            };
        }

        static void OnSplineChanged(Spline spline, int knotIndex, SplineModification mod)
        {
            if (Application.isPlaying || KaidoGenerator.Suppress || KaidoStroke.InProgress) return;
            foreach (var net in Object.FindObjectsOfType<KaidoNetwork>(true))
            {
                if (!net.autoRegenerate || net.splineContainer == null) continue;
                var list = net.splineContainer.Splines;
                for (int i = 0; i < list.Count; i++)
                    if (ReferenceEquals(list[i], spline))
                    {
                        if (!pending.TryGetValue(net, out var set)) pending[net] = set = new HashSet<int>();
                        set.Add(i);   // 動いた区間（その周りだけ作り直す）
                        break;
                    }
            }
            if (pending.Count == 0 || scheduled) return;
            scheduled = true;
            EditorApplication.delayCall += Flush;
        }

        static void Flush()
        {
            scheduled = false;
            if (KaidoStroke.InProgress) { scheduled = true; EditorApplication.delayCall += Flush; return; }
            var jobs = new List<KeyValuePair<KaidoNetwork, HashSet<int>>>(pending);
            pending.Clear();
            foreach (var kv in jobs)
                if (kv.Key != null) KaidoGenerator.RegeneratePartial(kv.Key, kv.Value);
        }
    }
}
