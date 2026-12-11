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

## 開発

```bash
cargo test
cargo build --release
```

タグ `v*` を打つとGitHub ActionsがWindows/Linux両方のバイナリを
リリースに添付します。

## ライセンス

MIT
