# 入れ方

VCC（VRChat Creator Companion）か ALCOM から入れます。

## 1. リポジトリを足す（最初の 1 回だけ）

<a class="vcc" href="vcc://vpm/addRepo?url=https%3A%2F%2Fexor455.github.io%2FKaido%2Findex.json">VCC に追加</a>

ボタンを押すと VCC（または ALCOM）が開くので、そのまま追加します。

ボタンが効かないときは、Settings > Packages > Add Repository に次の URL を入れてください。

```
https://exor455.github.io/Kaido/index.json
```

## 2. プロジェクトに入れる

1. VCC（または ALCOM）でプロジェクトの Manage Project を開く
2. 一覧の「Kaido (街道)」の ＋ を押す
3. プロジェクトを開く

Kaido が使う Unity 公式の Splines パッケージは、Unity が自動で入れます。

## 新しいバージョンにする

Manage Project の「Kaido (街道)」でバージョンを選び直します。

## 前に .unitypackage で入れていた場合

そのまま上の手順で入れてください。`Assets/Kaido` は VCC が消して入れ替えます。作った道と `Assets/KaidoData` はそのまま残ります。

## 動く環境

- Unity 2022.3（VRChat の推奨バージョン）
- Built-in レンダーパイプライン（VRChat ワールド）
