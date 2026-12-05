# Kaido (街道)

日本の道路を引く Unity エディタ拡張です。スプラインから路面・交差点・区画線・標識・信号・沿道を作ります。VRChat ワールド向け（Unity 2022.3、Built-in RP）。

## 入れ方（VCC / ALCOM）

1. <https://exor455.github.io/Kaido/> を開いて「VCC に追加」を押す
   （または Settings > Packages > Add Repository に `https://exor455.github.io/Kaido/index.json` を入れる）
2. プロジェクトの Manage Project で「Kaido (街道)」の ＋ を押す

Splines（`com.unity.splines`）は Unity が自動で入れます。

前に .unitypackage で `Assets/Kaido` に入れていた場合は、VCC が自動で消して入れ替えます。作った道と `Assets/KaidoData` はそのまま残ります。

## 使い方

[Packages/com.exor0110.kaido/README.md](Packages/com.exor0110.kaido/README.md) を読んでください。Unity では Window > Kaido README で開けます。

## ライセンス

MIT。同梱の素材の出どころは [LICENSE.md](Packages/com.exor0110.kaido/LICENSE.md) にあります。

---

### リリースの手順（作者用）

1. 本体の `package.json` の `version` を上げる
2. `.\sync.ps1` で差分を見て、`.\sync.ps1 -Apply` で写す
3. commit して push
4. GitHub の Actions > Release > Run workflow
