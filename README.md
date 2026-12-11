# vehicle-strength-studio

車両の強度・負荷シミュレーションを、**実車両の設計判断・発注判断に使える水準**で
行うためのソフトです。クライアント（GUI）と計算サーバーを分離し、計算は
別PC（PowerEdge R320等）で実行します。

## 構成

```
crates/
  common/   共有ライブラリ: 荷重ケース計算（車両パラメータ→リンク力→BJ反力）、
            片持ち梁検証ケース生成、HTTPプロトコル型
  server/   vehicle-fea-server: ヘッドレスHTTPジョブサーバー
  client/   vehicle-fea-client: egui GUIクライアント
docs/       設計書
validation/ 検証ケース（片持ち梁・円孔平板）と結果
loads/      荷重生成のPythonプロトタイプ（Rust版の検証基準）
server/     計算サーバーのセットアップ手順・ベンチ・GPUライザーチェックリスト
materials/  材料プロファイルの例（サーバーが起動時に読み込む）
```

## 現在できること（v0.1）

- 車両パラメータ（質量・重心高・トレッド等）から荷重ケース5件
  （コーナリング/ブレーキ/バンプ/複合/縁石衝撃）のリンク力・
  ボールジョイント反力・キャリパー力を計算（釣合い残差つき）
- 片持ち梁の検証ケースをサーバーでCalculiX実行し、理論解と比較
  （ソルバーが無い環境では `solver_missing` と明示し、結果を捏造しない）
- Windows / Linux 両対応（CIで両OSビルド＋テスト）

## まだできないこと（正直な範囲）

- STEP取込・メッシュ生成・FEM本解析・コンター表示（Phase 1）
- 疲労評価（Phase 3）。**静的強度だけで疲労寿命は判断できません**
- 荷重ケースの妥当性そのものはソフトでは保証できません。
  実測パラメータの投入と、発注前の手計算照合・実物試験を前提とします

## 計算エンジンについて

FEMソルバーは自作せず、実績のある **CalculiX + Gmsh** を使います。
自作するのは荷重生成・検証・レポートです。検証ケース
（片持ち梁たわみ誤差0.13%、円孔平板Kt=3.01）は `validation/RESULTS.md` を参照。

## ダウンロード

リリース資産はOS×役割ごとに分かれています。必要なものだけ落としてください。

| 資産 | 中身 |
|---|---|
| `vehicle-strength-studio-vX.Y.Z-windows-server.zip` | Windows用サーバー |
| `vehicle-strength-studio-vX.Y.Z-windows-client.zip` | Windows用クライアント |
| `vehicle-strength-studio-vX.Y.Z-linux-server.tar.gz` | Linux用サーバー |
| `vehicle-strength-studio-vX.Y.Z-linux-client.tar.gz` | Linux用クライアント |

クライアントとサーバーはHTTP+JSONで通信するため、OSの組み合わせは自由です
（例：Linuxサーバー＋Windowsクライアント）。プロトコルバージョンが合わない
組み合わせでは、クライアントが接続時に警告を表示します。
サーバーとクライアントは同じリリースに揃えるのが安全です。

## 実行方法

```bash
# サーバー（計算PC）
PORT=8731 CCX_PATH=/opt/vehicle-fea/bin/ccx ./vehicle-fea-server

# クライアント（手元PC）
./vehicle-fea-client
```

サーバーのセットアップは `server/setup-linux.sh` / `server/setup-windows.ps1`、
性能測定は `server/bench_ccx.py` を参照。

## 車両プリセット

学生フォーミュラ級と実車級の両方に対応するため、車両プリセットを3種用意しています。
クライアントのドロップダウンで選ぶと車両パラメータとハードポイントが入り、
そのまま数値を編集できます。APIでは `vehicle_preset` にidを渡します
（明示した `vehicle` / `hardpoints` がプリセットより優先されます）。

| id | 内容 |
|---|---|
| `student-formula` | 290kg級FSAEサンプル |
| `real-car-compact` | 1150kg級FFコンパクトのサンプル |
| `real-car-sports` | 1450kg級スポーツのサンプル |

いずれも**出発点のサンプル値**です。発注判断の前に、実車両の実測値
（質量・前後配分・重心高・ハードポイント）に置き換えてください。
実車コンパクトは本来マクファーソン式が多いですが、荷重モデルは現状
ダブルウィッシュボーン近似です（マクファーソン対応は予定）。

## 材料プロファイル

材料はプロファイル（JSON）で読み込みます。組込みは8種
（A7075-T6 / A6061-T6 / A2017-T4 / S45C / SCM435 / SUS304 /
Ti-6Al-4V / FCD450）で、値はJIS/AMSの**規格最小級**です。
発注前には実材のミルシート・調質条件で確認してください。

サーバーは起動時に `MATERIALS_DIR`（既定 `./materials`）の `*.json` を読み、
同じidの組込みプロファイルを上書き、新しいidは追加します。
書式は `materials/custom-example.json` が例です。

```json
{"id": "my-alloy", "name": "自社合金", "temper": "T6",
 "youngs_modulus_mpa": 70000.0, "poisson_ratio": 0.33,
 "density_tonne_per_mm3": 2.8e-9,
 "yield_strength_mpa": 400.0, "ultimate_strength_mpa": 450.0,
 "source": "ミルシート 2026-01", "notes": ""}
```

密度は内部単位系（mm-N-MPa-tonne）の tonne/mm³ で書きます
（1 g/cm³ = 1e-9 tonne/mm³）。

**未知の材料**は `yield_strength_mpa: null` で表せます。その場合、
応力は計算できますが**安全率は出ません**（結果に「降伏不明」と明示されます）。
数値を捏造しないための仕様です。クライアントの「カスタム」でも
E・ν・密度・降伏（任意）を直接入力できます。

ジョブ結果には使用した材料プロファイル全体が記録されるため、
後から「どの材料値で判定したか」を追跡できます。

## 開発

```bash
cargo test
cargo build --release
```

タグ `v*` を打つとGitHub ActionsがWindows/Linux両方のバイナリを
リリースに添付します。

## ライセンス

MIT
