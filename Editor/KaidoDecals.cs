using System.IO;
using UnityEditor;
using UnityEngine;

namespace KaidoTool.Editor
{
    /// <summary>
    /// 文字や標識のテクスチャ・マテリアル・プレハブを生成する（外部アセット不要）。
    /// 文字は OS の日本語フォントを TextMesh で描画してカメラで焼く。
    /// </summary>
    public static class KaidoDecals
    {
        // 作った物（焼いた路面文字・マテリアル・標識のプレハブ）は利用者のデータ側、配布する元の標識の絵はツール側
        public const string DecalFolder = KaidoPaths.Data + "/Decals";
        public const string PrefabFolder = KaidoPaths.Data + "/Prefabs";
        public static string SignArtFolder => KaidoPaths.Root + "/Signs";   // 同梱の標識の絵
        public const string UserSignFolder = KaidoPaths.Data + "/Signs";      // 利用者が差し替える標識の絵（同名の PNG）
        static readonly string[] FontNames = { "Yu Gothic", "Meiryo", "MS Gothic", "Yu Gothic UI", "Noto Sans CJK JP" };

        static Font LoadJapaneseFont()
        {
            foreach (var n in FontNames)
            {
                var f = Font.CreateDynamicFontFromOSFont(n, 64);
                if (f != null && f.dynamic) return f;
            }
            return Font.CreateDynamicFontFromOSFont(Font.GetOSInstalledFontNames()[0], 64);
        }

        /// <summary>
        /// text を幅 w × 高さ h のテクスチャに白で描く（背景は透明）。縦書きは行で表す（"れ\nま\n止"）。
        /// glyphAspect = 1 文字の高さ / 幅（縦長にしたいときは > 1）。
        /// </summary>
        public static Texture2D RenderText(string text, int w, int h, float glyphAspect, bool bold, Color color)
        {
            var font = LoadJapaneseFont();
            var go = new GameObject("KaidoTextRender") { hideFlags = HideFlags.HideAndDontSave };
            var tm = go.AddComponent<TextMesh>();
            tm.font = font; tm.fontSize = 64; tm.fontStyle = bold ? FontStyle.Bold : FontStyle.Normal;
            tm.text = text; tm.anchor = TextAnchor.MiddleCenter; tm.alignment = TextAlignment.Center;
            tm.color = color; tm.lineSpacing = 0.8f; tm.characterSize = 1f;
            go.GetComponent<MeshRenderer>().sharedMaterial = font.material;

            var camGo = new GameObject("KaidoTextCam") { hideFlags = HideFlags.HideAndDontSave };
            var cam = camGo.AddComponent<Camera>();
            cam.orthographic = true; cam.clearFlags = CameraClearFlags.SolidColor; cam.backgroundColor = new Color(0, 0, 0, 0);
            cam.cullingMask = ~0; cam.nearClipPlane = 0.1f; cam.farClipPlane = 10f;
            go.transform.position = new Vector3(1000f, 1000f, 1000f);
            cam.transform.position = go.transform.position + new Vector3(0, 0, -5f);
            cam.transform.LookAt(go.transform.position);

            // テキストの実寸に合わせてカメラを合わせ、縦横比をテクスチャに合わせて引き伸ばす
            var r = go.GetComponent<MeshRenderer>();
            tm.text = text; // bounds 更新
            Bounds bb = r.bounds;
            float tw = Mathf.Max(0.01f, bb.size.x), th = Mathf.Max(0.01f, bb.size.y);
            float wantAspect = (float)h / w; // テクスチャの 高さ/幅
            float textAspect = th / tw;
            // 文字を glyphAspect 倍に縦長にしつつ、テクスチャ全体に収める
            float sy = glyphAspect, sx = 1f;
            float a = textAspect * sy / sx;
            if (a > wantAspect) sx *= a / wantAspect; else sy *= wantAspect / a;
            go.transform.localScale = new Vector3(sx, sy, 1f);
            bb = r.bounds;
            cam.orthographicSize = bb.size.y * 0.5f * 1.12f;
            cam.aspect = (float)w / h;
            cam.transform.position = bb.center + new Vector3(0, 0, -5f);

            var rt = new RenderTexture(w, h, 24, RenderTextureFormat.ARGB32);
            cam.targetTexture = rt;
            cam.Render();
            RenderTexture.active = rt;
            var tex = new Texture2D(w, h, TextureFormat.RGBA32, false);
            tex.ReadPixels(new Rect(0, 0, w, h), 0, 0);
            tex.Apply();
            RenderTexture.active = null;
            cam.targetTexture = null;
            Object.DestroyImmediate(rt);
            Object.DestroyImmediate(camGo);
            Object.DestroyImmediate(go);
            // フォントの材質は白以外に発色しないことがあるので色を上書き
            var px = tex.GetPixels();
            for (int i = 0; i < px.Length; i++) px[i] = new Color(color.r, color.g, color.b, px[i].a);
            tex.SetPixels(px); tex.Apply();
            return tex;
        }

        static Texture2D SaveTexture(Texture2D tex, string path, bool alpha)
        {
            Directory.CreateDirectory(Path.GetDirectoryName(path));
            File.WriteAllBytes(path, tex.EncodeToPNG());
            Object.DestroyImmediate(tex);
            AssetDatabase.ImportAsset(path);
            var imp = (TextureImporter)AssetImporter.GetAtPath(path);
            imp.alphaIsTransparency = alpha;
            imp.textureCompression = TextureImporterCompression.Compressed;
            imp.wrapMode = TextureWrapMode.Clamp;
            imp.maxTextureSize = 256;
            imp.SaveAndReimport();
            return AssetDatabase.LoadAssetAtPath<Texture2D>(path);
        }

        /// <summary>標識の裏のマテリアル（Kaido/Sign Back。表の画像のアルファで形を切り抜き、色は金属の灰色）。</summary>
        static Material BackMaterial(string path, Texture2D tex)
        {
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat == null)
            {
                mat = new Material(Shader.Find("Kaido/Sign Back"));
                AssetDatabase.CreateAsset(mat, path);
            }
            mat.mainTexture = tex;
            EditorUtility.SetDirty(mat);
            return mat;
        }

        static Material CutoutMaterial(string path, Texture2D tex)
        {
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat == null)
            {
                mat = new Material(Shader.Find("Standard"));
                AssetDatabase.CreateAsset(mat, path);
            }
            mat.mainTexture = tex;
            mat.color = Color.white;
            mat.SetFloat("_Mode", 1f);
            mat.SetOverrideTag("RenderType", "TransparentCutout");
            mat.SetInt("_SrcBlend", (int)UnityEngine.Rendering.BlendMode.One);
            mat.SetInt("_DstBlend", (int)UnityEngine.Rendering.BlendMode.Zero);
            mat.SetInt("_ZWrite", 1);
            mat.EnableKeyword("_ALPHATEST_ON"); mat.DisableKeyword("_ALPHABLEND_ON"); mat.DisableKeyword("_ALPHAPREMULTIPLY_ON");
            mat.SetFloat("_Cutoff", 0.5f);
            mat.SetFloat("_Glossiness", 0.1f);
            mat.renderQueue = 2450;
            EditorUtility.SetDirty(mat);
            return mat;
        }

        /// <summary>路面の「止まれ」。縦長の文字 3 つ（運転者に近い側が 止）。テクスチャの上が進行方向（停止線側）。</summary>
        public static Material StopTextMaterial()
        {
            string matPath = DecalFolder + "/StopText.mat";
            var existing = AssetDatabase.LoadAssetAtPath<Material>(matPath);
            if (existing != null && existing.mainTexture != null) return existing;
            var tex = SaveTexture(RenderText("止\nま\nれ", 128, 512, 1.6f, true, Color.white), DecalFolder + "/StopText.png", true);
            return CutoutMaterial(matPath, tex);
        }

        /// <summary>路面の「横断者注意」。縦長 5 文字、運転者に近い側が 横。</summary>
        public static Material WarningTextMaterial()
        {
            string matPath = DecalFolder + "/WarningText.mat";
            var existing = AssetDatabase.LoadAssetAtPath<Material>(matPath);
            if (existing != null && existing.mainTexture != null) return existing;
            var tex = SaveTexture(RenderText("横\n断\n者\n注\n意", 128, 1024, 1.5f, true, Color.white), DecalFolder + "/WarningText.png", true);
            return CutoutMaterial(matPath, tex);
        }

        /// <summary>路面の「速度落とせ」（法定外表示。白の縦長 5 文字、運転者に近い側が 速）。</summary>
        public static Material SlowDownTextMaterial()
        {
            string matPath = DecalFolder + "/SlowDownText.mat";
            var existing = AssetDatabase.LoadAssetAtPath<Material>(matPath);
            if (existing != null && existing.mainTexture != null) return existing;
            var tex = SaveTexture(RenderText("速\n度\n落\nと\nせ", 128, 1024, 1.5f, true, Color.white), DecalFolder + "/SlowDownText.png", true);
            return CutoutMaterial(matPath, tex);
        }

        /// <summary>バスベイの停車部の「バス」。白の縦長 2 文字、バスに近い側が バ。</summary>
        public static Material BusTextMaterial()
        {
            string matPath = DecalFolder + "/BusText.mat";
            var existing = AssetDatabase.LoadAssetAtPath<Material>(matPath);
            if (existing != null && existing.mainTexture != null) return existing;
            var tex = SaveTexture(RenderText("バ\nス", 128, 384, 1.6f, true, Color.white), DecalFolder + "/BusText.png", true);
            return CutoutMaterial(matPath, tex);
        }

        /// <summary>路面の速度数字（最高速度の規制標示。黄色の縦長の数字）。</summary>
        public static Material SpeedTextMaterial(int kmh)
        {
            string matPath = DecalFolder + "/SpeedTextY" + kmh + ".mat";
            var existing = AssetDatabase.LoadAssetAtPath<Material>(matPath);
            if (existing != null && existing.mainTexture != null) return existing;
            var yellow = new Color(0.96f, 0.72f, 0.05f);
            var tex = SaveTexture(RenderText(kmh.ToString(), 128, 256, 2.4f, true, yellow), DecalFolder + "/SpeedTextY" + kmh + ".png", true);
            return CutoutMaterial(matPath, tex);
        }

        /// <summary>最高速度の標識（赤い縁の白い円に青い数字）。Decals/SpeedSignNN.png があればそれを使う。</summary>
        public static GameObject SpeedSignPrefab(int kmh) => SignPrefab("SpeedSign" + kmh, () => SpeedSignTexture(kmh), new Vector2(0.6f, 0.6f));

        /// <summary>警戒標識（黄色いひし形）。code は 202-L / 203-R / 212 / 212-2 など。Decals/Warn<code>.png があればそれを使う。</summary>
        public static GameObject WarningSignPrefab(string code) => SignPrefab("Warn" + code, () => WarningSignTexture(code), new Vector2(0.6f, 0.6f));

        static Texture2D SpeedSignTexture(int kmh)
        {
            const int S = 256;
            var tex = new Texture2D(S, S, TextureFormat.RGBA32, false);
            var px = new Color[S * S];
            var red = new Color(0.8f, 0.05f, 0.08f, 1f);
            for (int y = 0; y < S; y++)
            for (int x = 0; x < S; x++)
            {
                float u = (x + 0.5f) / S - 0.5f, v = (y + 0.5f) / S - 0.5f;
                float r = Mathf.Sqrt(u * u + v * v);
                Color col = new Color(0, 0, 0, 0);
                if (r < 0.48f) col = red;
                if (r < 0.40f) col = Color.white;
                px[y * S + x] = col;
            }
            tex.SetPixels(px); tex.Apply();
            Blit(tex, RenderText(kmh.ToString(), 150, 120, 1.3f, true, new Color(0.05f, 0.25f, 0.7f)), (S - 150) / 2, (S - 120) / 2);
            return tex;
        }

        static Texture2D WarningSignTexture(string code)
        {
            const int S = 256;
            var tex = new Texture2D(S, S, TextureFormat.RGBA32, false);
            var px = new Color[S * S];
            var yellow = new Color(0.98f, 0.8f, 0.05f, 1f);
            for (int y = 0; y < S; y++)
            for (int x = 0; x < S; x++)
            {
                float u = Mathf.Abs((x + 0.5f) / S - 0.5f), v = Mathf.Abs((y + 0.5f) / S - 0.5f);
                Color col = new Color(0, 0, 0, 0);
                if (u + v < 0.49f) col = Color.black;
                if (u + v < 0.44f) col = yellow;
                px[y * S + x] = col;
            }
            tex.SetPixels(px); tex.Apply();
            string label = code.StartsWith("212-4") ? "下り\n急勾配" : code.StartsWith("212") ? "上り\n急勾配"
                : code.StartsWith("204") ? (code.EndsWith("R") ? "右\n背向" : "左\n背向")
                : code.StartsWith("203") ? (code.EndsWith("R") ? "右\n屈折" : "左\n屈折") : (code.EndsWith("R") ? "右\n屈曲" : "左\n屈曲");
            Blit(tex, RenderText(label, 120, 110, 1f, true, Color.black), (S - 120) / 2, (S - 110) / 2);
            return tex;
        }

        /// <summary>止まれ標識（逆三角、赤地に白文字）のテクスチャ。</summary>
        static Texture2D StopSignTexture()
        {
            const int S = 256;
            var tex = new Texture2D(S, S, TextureFormat.RGBA32, false);
            var px = new Color[S * S];
            Vector2 a = new Vector2(0.03f, 0.95f), b = new Vector2(0.97f, 0.95f), c = new Vector2(0.5f, 0.07f);
            float Cross(Vector2 p, Vector2 q, Vector2 r) => (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
            bool In(Vector2 p, Vector2 p0, Vector2 p1, Vector2 p2)
            {
                float d0 = Cross(p0, p1, p), d1 = Cross(p1, p2, p), d2 = Cross(p2, p0, p);
                return (d0 >= 0 && d1 >= 0 && d2 >= 0) || (d0 <= 0 && d1 <= 0 && d2 <= 0);
            }
            // 内側の三角形（白縁の内側）
            Vector2 ctr = (a + b + c) / 3f;
            Vector2 a2 = Vector2.Lerp(a, ctr, 0.1f), b2 = Vector2.Lerp(b, ctr, 0.1f), c2 = Vector2.Lerp(c, ctr, 0.1f);
            var red = new Color(0.8f, 0.05f, 0.08f, 1f);
            for (int y = 0; y < S; y++)
            for (int x = 0; x < S; x++)
            {
                var p = new Vector2((x + 0.5f) / S, (y + 0.5f) / S);
                Color col = new Color(0, 0, 0, 0);
                if (In(p, a, b, c)) col = Color.white;
                if (In(p, a2, b2, c2)) col = red;
                px[y * S + x] = col;
            }
            tex.SetPixels(px); tex.Apply();
            // 文字を合成
            var text = RenderText("止まれ", 136, 52, 1f, true, Color.white);
            int ox = (S - 136) / 2, oy = (int)(S * 0.66f) - 26;
            for (int y = 0; y < 52; y++)
            for (int x = 0; x < 136; x++)
            {
                var t = text.GetPixel(x, y);
                if (t.a < 0.1f) continue;
                int tx = ox + x, ty = oy + y;
                if (tx < 0 || ty < 0 || tx >= S || ty >= S) continue;
                var bg = tex.GetPixel(tx, ty);
                tex.SetPixel(tx, ty, Color.Lerp(bg, Color.white, t.a));
            }
            Object.DestroyImmediate(text);
            tex.Apply();
            return tex;
        }

        public const float PoleBury = 3f;   // 標識の柱を根元からこれだけ下へ伸ばす

        static Mesh Prism(float radius, float height, int sides)
        {
            var verts = new System.Collections.Generic.List<Vector3>();
            var norms = new System.Collections.Generic.List<Vector3>();
            var tris = new System.Collections.Generic.List<int>();
            for (int i = 0; i <= sides; i++)
            {
                float ang = i * Mathf.PI * 2f / sides;
                var n = new Vector3(Mathf.Cos(ang), 0, Mathf.Sin(ang));
                verts.Add(n * radius + Vector3.down * PoleBury); norms.Add(n);   // 地面の下まで（道路を地面より高くしても柱が浮かない）
                verts.Add(n * radius + Vector3.up * height); norms.Add(n);
            }
            for (int i = 0; i < sides; i++)
            {
                int k = i * 2;
                tris.Add(k); tris.Add(k + 1); tris.Add(k + 2);
                tris.Add(k + 1); tris.Add(k + 3); tris.Add(k + 2);
            }
            var m = new Mesh { name = "pole" };
            m.SetVertices(verts); m.SetNormals(norms); m.SetTriangles(tris, 0);
            m.RecalculateBounds();
            return m;
        }

        static Material PlainMaterial(string path, Color color)
        {
            var mat = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (mat != null) return mat;
            mat = new Material(Shader.Find("Standard")) { color = color };
            mat.SetFloat("_Glossiness", 0.3f); mat.SetFloat("_Metallic", 0.4f);
            Directory.CreateDirectory(Path.GetDirectoryName(path));
            AssetDatabase.CreateAsset(mat, path);
            return mat;
        }

        /// <summary>止まれ標識のプレハブ（支柱＋板）。原点は地面、+Z が板の表（運転者に向ける）。</summary>
        public static GameObject StopSignPrefab() => SignPrefab("StopSign", StopSignTexture, new Vector2(0.8f, 0.8f));

        /// <summary>一方通行の標識（青地に白い矢印、下に「一方通行」）。</summary>
        public static GameObject OneWaySignPrefab() => SignPrefab("OneWaySign", OneWaySignTexture, new Vector2(0.6f, 0.6f));

        /// <summary>横断歩道の標識（407 の A、青い四角に白い三角と人）。画像は Decals/CrosswalkSign.png（公式の図から取り込み済み）。</summary>
        public static GameObject CrosswalkSignPrefab() => SignPrefab("CrosswalkSign", BlankSignTexture, new Vector2(0.6f, 0.6f));

        /// <summary>徐行の標識（329 の A、赤い逆三角に「徐行」）。画像は Decals/SlowSign.png（取り込み済み）。</summary>
        public static GameObject SlowSignPrefab() => SignPrefab("SlowSign", BlankSignTexture, new Vector2(0.8f, 0.8f));

        // 画像が無いときの代わり（白い板）
        static Texture2D BlankSignTexture()
        {
            var tex = new Texture2D(4, 4, TextureFormat.RGBA32, false);
            var px = new Color[16]; for (int i = 0; i < 16; i++) px[i] = Color.white;
            tex.SetPixels(px); tex.Apply();
            return tex;
        }

        /// <summary>進入禁止の標識（赤い円に白い横棒）。</summary>
        public static GameObject NoEntrySignPrefab() => SignPrefab("NoEntrySign", NoEntrySignTexture, new Vector2(0.6f, 0.6f));

        /// <summary>支柱＋四角い板の標識プレハブ。テクスチャは初回だけ描いて PNG に保存。</summary>
        static GameObject SignPrefab(string name, System.Func<Texture2D> paint, Vector2 boardSize)
        {
            string path = PrefabFolder + "/" + name + ".prefab";
            {
                var pole0 = AssetDatabase.LoadAssetAtPath<Mesh>(PrefabFolder + "/StopSign_Pole.asset");
                if (pole0 != null && pole0.bounds.min.y > -PoleBury + 0.01f)
                {
                    // 地面の下へ伸ばす前の柱: 同じアセットの中身を差し替える（全標識のプレハブからの参照は保つ）
                    var np = Prism(0.03f, 2.3f, 8);
                    pole0.Clear(); EditorUtility.CopySerialized(np, pole0); pole0.name = "pole"; EditorUtility.SetDirty(pole0);
                    Object.DestroyImmediate(np);
                }
            }
            var existing = AssetDatabase.LoadAssetAtPath<GameObject>(path);
            if (existing != null && existing.transform.Find("Back") != null)   // 裏の板が無い古いプレハブは作り直す（同じパスに上書きするので置いた標識はそのまま）
            {
                // 利用者の差し替えの絵があれば、板のマテリアルの絵だけ差し替える（プレハブはそのまま）
                var user = AssetDatabase.LoadAssetAtPath<Texture2D>(UserSignFolder + "/" + name + ".png");
                if (user != null)
                {
                    var m = AssetDatabase.LoadAssetAtPath<Material>(DecalFolder + "/" + name + ".mat");
                    if (m != null && m.mainTexture != user) CutoutMaterial(DecalFolder + "/" + name + ".mat", user);
                }
                return existing;
            }
            Directory.CreateDirectory(PrefabFolder);

            // 元の絵（ツールに同梱）→ 以前に描いて保存した物 → 無ければ描いてデータ側に保存
            // 利用者の差し替え（Assets/KaidoData/Signs）→ 同梱の絵 → 前に作った絵
            var signTex = AssetDatabase.LoadAssetAtPath<Texture2D>(UserSignFolder + "/" + name + ".png");
            if (signTex == null) signTex = AssetDatabase.LoadAssetAtPath<Texture2D>(SignArtFolder + "/" + name + ".png");
            if (signTex == null) signTex = AssetDatabase.LoadAssetAtPath<Texture2D>(DecalFolder + "/" + name + ".png");
            if (signTex == null) signTex = SaveTexture(paint(), DecalFolder + "/" + name + ".png", true);
            var signMat = CutoutMaterial(DecalFolder + "/" + name + ".mat", signTex);
            var poleMat = PlainMaterial(DecalFolder + "/Pole.mat", new Color(0.55f, 0.57f, 0.6f));

            var pole = AssetDatabase.LoadAssetAtPath<Mesh>(PrefabFolder + "/StopSign_Pole.asset");
            if (pole == null) { pole = Prism(0.03f, 2.3f, 8); AssetDatabase.CreateAsset(pole, PrefabFolder + "/StopSign_Pole.asset"); }
            var root = new GameObject(name);
            var poleGo = new GameObject("Pole");
            poleGo.transform.SetParent(root.transform, false);
            poleGo.AddComponent<MeshFilter>().sharedMesh = pole;
            poleGo.AddComponent<MeshRenderer>().sharedMaterial = poleMat;
            var board = GameObject.CreatePrimitive(PrimitiveType.Quad);
            Object.DestroyImmediate(board.GetComponent<Collider>());
            board.name = "Board";
            board.transform.SetParent(root.transform, false);
            board.transform.localPosition = new Vector3(0, 1.9f, 0.04f);
            board.transform.localRotation = Quaternion.Euler(0, 180f, 0); // Quad の表は -Z なので +Z 向きに
            board.transform.localScale = new Vector3(boardSize.x, boardSize.y, 1f);
            board.GetComponent<MeshRenderer>().sharedMaterial = signMat;
            // 裏の板: 表と同じ形（画像のアルファ）で、金属の灰色。表のすぐ後ろに、逆向きに
            var back = GameObject.CreatePrimitive(PrimitiveType.Quad);
            Object.DestroyImmediate(back.GetComponent<Collider>());
            back.name = "Back";
            back.transform.SetParent(root.transform, false);
            back.transform.localPosition = new Vector3(0, 1.9f, 0.035f);
            back.transform.localRotation = Quaternion.identity;   // 表は -Z（裏から見る人の側）
            back.transform.localScale = new Vector3(boardSize.x, boardSize.y, 1f);
            back.GetComponent<MeshRenderer>().sharedMaterial = BackMaterial(DecalFolder + "/" + name + "_Back.mat", signTex);
            var prefab = PrefabUtility.SaveAsPrefabAsset(root, path);
            Object.DestroyImmediate(root);
            return prefab;
        }

        /// <summary>一方通行: 青い四角に白い上向き矢印（進める向き）、下に小さく「一方通行」。</summary>
        static Texture2D OneWaySignTexture()
        {
            const int S = 256;
            var tex = new Texture2D(S, S, TextureFormat.RGBA32, false);
            var px = new Color[S * S];
            var blue = new Color(0.05f, 0.3f, 0.75f, 1f);
            for (int y = 0; y < S; y++)
            for (int x = 0; x < S; x++)
            {
                float u = (x + 0.5f) / S, v = (y + 0.5f) / S;
                Color col = blue;
                // 矢印: 軸（幅 0.16、v 0.30〜0.62）＋ 三角の頭（v 0.58〜0.86、底辺幅 0.5）
                bool shaft = Mathf.Abs(u - 0.5f) < 0.08f && v > 0.30f && v < 0.62f;
                float headT = (v - 0.58f) / 0.28f;
                bool head = headT >= 0f && headT <= 1f && Mathf.Abs(u - 0.5f) < 0.25f * (1f - headT);
                if (shaft || head) col = Color.white;
                px[y * S + x] = col;
            }
            tex.SetPixels(px); tex.Apply();
            Blit(tex, RenderText("一方通行", 160, 40, 1f, true, Color.white), (S - 160) / 2, (int)(S * 0.08f));
            return tex;
        }

        /// <summary>進入禁止: 白い縁の赤い円に白い横棒。</summary>
        static Texture2D NoEntrySignTexture()
        {
            const int S = 256;
            var tex = new Texture2D(S, S, TextureFormat.RGBA32, false);
            var px = new Color[S * S];
            var red = new Color(0.8f, 0.05f, 0.08f, 1f);
            for (int y = 0; y < S; y++)
            for (int x = 0; x < S; x++)
            {
                float u = (x + 0.5f) / S - 0.5f, v = (y + 0.5f) / S - 0.5f;
                float r = Mathf.Sqrt(u * u + v * v);
                Color col = new Color(0, 0, 0, 0);
                if (r < 0.48f) col = Color.white;
                if (r < 0.44f) col = red;
                if (r < 0.44f && Mathf.Abs(v) < 0.07f && Mathf.Abs(u) < 0.33f) col = Color.white;
                px[y * S + x] = col;
            }
            tex.SetPixels(px); tex.Apply();
            return tex;
        }

        /// <summary>text（透明背景）を tex の (ox, oy) に合成して text を破棄する。</summary>
        static void Blit(Texture2D tex, Texture2D text, int ox, int oy)
        {
            for (int y = 0; y < text.height; y++)
            for (int x = 0; x < text.width; x++)
            {
                var t = text.GetPixel(x, y);
                if (t.a < 0.1f) continue;
                int tx = ox + x, ty = oy + y;
                if (tx < 0 || ty < 0 || tx >= tex.width || ty >= tex.height) continue;
                tex.SetPixel(tx, ty, Color.Lerp(tex.GetPixel(tx, ty), Color.white, t.a));
            }
            Object.DestroyImmediate(text);
            tex.Apply();
        }

        /// <summary>ガードレール 1 モジュール（4m）のプレハブ。原点は始端の地面、+Z が進行方向、+X が外側。</summary>
        public static GameObject GuardrailPrefab()
        {
            string path = PrefabFolder + "/Guardrail.prefab";
            var existing = AssetDatabase.LoadAssetAtPath<GameObject>(path);
            if (existing != null) return existing;
            Directory.CreateDirectory(PrefabFolder);
            var mat = PlainMaterial(DecalFolder + "/Guardrail.mat", new Color(0.9f, 0.9f, 0.88f));

            const float len = 4f;
            var verts = new System.Collections.Generic.List<Vector3>();
            var norms = new System.Collections.Generic.List<Vector3>();
            var tris = new System.Collections.Generic.List<int>();
            void Box(Vector3 c, Vector3 size)
            {
                Vector3 h = size * 0.5f;
                Vector3[] n = { Vector3.right, Vector3.left, Vector3.up, Vector3.down, Vector3.forward, Vector3.back };
                foreach (var nn in n)
                {
                    Vector3 u = Mathf.Abs(nn.y) > 0.5f ? Vector3.right : Vector3.up;
                    Vector3 v = Vector3.Cross(nn, u);
                    Vector3 f = c + Vector3.Scale(nn, h);
                    Vector3 du = Vector3.Scale(u, h), dv = Vector3.Scale(v, h);
                    int i = verts.Count;
                    verts.Add(f - du - dv); verts.Add(f - du + dv); verts.Add(f + du + dv); verts.Add(f + du - dv);
                    for (int k = 0; k < 4; k++) norms.Add(nn);
                    Vector3 g = Vector3.Cross(verts[i + 1] - verts[i], verts[i + 2] - verts[i]);
                    if (Vector3.Dot(g, nn) >= 0) { tris.AddRange(new[] { i, i + 1, i + 2, i, i + 2, i + 3 }); }
                    else { tris.AddRange(new[] { i, i + 2, i + 1, i, i + 3, i + 2 }); }
                }
            }
            Box(new Vector3(0f, 0.65f, len * 0.5f), new Vector3(0.06f, 0.35f, len));   // ビーム
            Box(new Vector3(0.05f, 0.4f, 0.1f), new Vector3(0.08f, 0.8f, 0.08f));        // 支柱
            var mesh = new Mesh { name = "guardrail" };
            mesh.SetVertices(verts); mesh.SetNormals(norms); mesh.SetTriangles(tris, 0);
            mesh.RecalculateBounds();
            AssetDatabase.CreateAsset(mesh, PrefabFolder + "/Guardrail_Mesh.asset");
            var root = new GameObject("Guardrail");
            root.AddComponent<MeshFilter>().sharedMesh = mesh;
            root.AddComponent<MeshRenderer>().sharedMaterial = mat;
            var prefab = PrefabUtility.SaveAsPrefabAsset(root, path);
            Object.DestroyImmediate(root);
            return prefab;
        }
    }
}
