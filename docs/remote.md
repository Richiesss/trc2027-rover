# 遠隔で見る（コントロールセンター）

ローバー（または trc-dev）の **3D・実行中のログ・状態・記録ファイル** を、研究室でも学外でも、手元の Mac のブラウザで見るための仕組みです。

```text
 ローバー / trc-dev                                    Mac（コントロールセンター）
┌──────────────────────────────┐   Tailscale（VPN）   ┌────────────────────────────┐
│ foxglove_bridge   :8765  3D   │ ───── SSH トンネル ──▶ │ Foxglove（ブラウザ）         │
│ monitor_web_node  :8780       │ ───── そのまま ─────▶ │ http://trc-dev:8780        │
│   状態 / ログ / 記録ファイル    │                      │                            │
└──────────────────────────────┘                      └────────────────────────────┘
```

- **Tailscale**：インターネット越しに、自分の機械どうしを同じ LAN にいるようにつなぐ VPN。大学のファイアウォールの内側にある trc-dev にも、学外から届く
- **monitor_web_node**：ローバーで動く小さな Web サーバー。見るだけで、指令は送らない。1 秒に 1 回、1 KB 程度しか使わないので、細い回線でも動く
- **foxglove_bridge**：3D 表示用（今までと同じ）。点群を送るので通信量は多い（数 Mbps）

## 1. 準備（最初の 1 回だけ）

trc-dev と Mac には Tailscale が入っていて、もうつながっています。確認するには、Mac で:

```bash
tailscale status          # trc-dev が出ていれば OK
```

実機の Jetson を新しく用意したときは、そちらにも入れて同じアカウントでログインします:

```bash
curl -fsSL https://tailscale.com/install.sh | sh
sudo tailscale up         # 表示された URL を Mac のブラウザで開いてログイン
sudo tailscale set --hostname=trc-rover    # 名前をつける（任意）
```

ハード担当にも見てもらうときは、Tailscale の管理画面（login.tailscale.com）から、その機械だけを共有（Share）します。

## 2. 状態・ログ・記録ファイル（ブラウザ）

`./scripts/sim_view.sh` でシミュレーターを起動すると、`monitor_web_node` も一緒に起動します（`foxglove:=false` なら起動しない。`monitor:=false` で個別に止められる）。
実機では次のコマンドで起動します:

```bash
ros2 launch trc_bringup monitor.launch.py
```

Mac のブラウザで **http://trc-dev:8780** を開きます（実機なら `http://trc-rover:8780` など、Tailscale でつけた名前）。

| タブ | 中身 |
| --- | --- |
| 状態 | ミッションの進み具合、緊急停止、GNSS（RTK Fix か）、緯度経度、map 座標、方位、速さ、指令、電池の電圧、障害物での停止、空転率、LiDAR の跳び。各値の下に「何秒前に届いたか」。3 秒以上古いと黄色、10 秒以上は灰色（届いていない） |
| ログ | 全ノードの出力（`/rosout`）を流し見。WARN 以上だけ・ノード名でしぼる、もできる。最新の 1000 行をローバー側で覚えている |
| 記録ファイル | `~/trc2027/logs`（シミュレーターのログ、シナリオの結果、制御履歴の CSV）と `~/trc2027/bags`（rosbag）。`.log`・`.md`・`.csv` などはその場で表示（長いものは最後の 256 KB）、ほかはダウンロード |

**接続できる相手を制限しています**：つなげるのは自分自身（localhost）と Tailscale の機械だけです。研究室の LAN の他の PC からは「許可していない接続元です」になります。

## 3. 3D（Foxglove）

ブラウザ版の Foxglove（https のページ）から、`ws://trc-dev:8765` のように localhost でない相手には、ブラウザが接続を弾くことがあります。そのため、**SSH トンネルを Tailscale 越しに張って** localhost として見るのが確実です:

```bash
./scripts/foxglove_tunnel.sh trc-dev     # Mac で。学外でも Tailscale の名前で届く
```

Foxglove を開き、`ws://localhost:8765` につなぎます（遠隔モニタの「状態」タブにある「Foxglove を開く」ボタンからでも開けます）。表示するトピックは `docs/setup-native.md` の「シミュレーションを画面で見る」を見てください。

学外から見るときの通信量を減らすコツ:

- 3D パネルでは、見る点群だけをオンにする（`/unilidar/cloud` と `/fake/world` が重い。`/planner/elevation` は軽い）
- 「Log」パネルは使わず、遠隔モニタの「ログ」タブを見る

Foxglove のデスクトップ版（Mac アプリ）なら、トンネルなしで `ws://trc-dev:8765` に直接つなげます。

**実機（`monitor.launch.py`）の foxglove_bridge は見るだけ**です。Foxglove からの送信（「Publish pose」で目標を送る、サービスの呼び出し、パラメータの書き換え）は切ってあります。foxglove_bridge は誰が送ってきたかを確かめないので、同じネットワークにいる人なら誰でもローバーを動かせてしまうからです。試験で目標を送りたいときだけ `foxglove_publish:=true` にします。シミュレーター（`sim_test.launch.py`）は今までどおり送信もできます。

## 4. 大会会場では

会場ではインターネットにつながらず、Tailscale が使えないかもしれません。その場合は、持ち込みの Wi-Fi ルーターにローバーと Mac の両方をつなぎ、ルーターの IP の範囲を許可します:

```bash
ros2 launch trc_bringup monitor.launch.py allow:=192.168.0.0/16   # ルーターの範囲に合わせる
```

Mac からは `http://<ローバーの IP>:8780`、3D は Foxglove デスクトップ版で `ws://<ローバーの IP>:8765` を開きます。

Wi-Fi が届かないほど離れたら、見られるのは LoRa で届く 1 秒ごとの状態だけになります（地上局のノードは作成中）。そのあいだのログはローバーの中に残るので、戻ってきてから「記録ファイル」タブで読めます。

## 5. うまくいかないとき

| 症状 | 確かめること |
| --- | --- |
| http://trc-dev:8780 が開かない | Mac で `tailscale status` に trc-dev が出るか／trc-dev で `ss -ltn \| grep 8780`（モニタが起動しているか） |
| 「許可していない接続元です」 | Tailscale を通さずにつないでいる（研究室の LAN の IP など）。会場では `allow:=` を足す |
| 状態がすべて「未受信」 | モニタとほかのノードで `ROS_DOMAIN_ID` が違う（trc-dev では 28）。画面下に出る ROS_DOMAIN_ID を見る |
| 「⚠ ○ 秒応答なし」 | 回線が切れたか、ローバー側のモニタが止まった。つながり直すと自動で続きから表示する |
| 3D がカクつく | 表示する点群を減らす。学外から見るときは特に |
