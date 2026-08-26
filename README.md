# rsf_library

RSF-X001 自己位置推定センサ用の、ROS に依存しない C++17 ネイティブクライアントライブラリです。
プロトコルは「RSF-X001 通信仕様書」(C-42-04636) に基づいています。

センサに繋いでデータを見たいだけなら、付属の `rsf_driver` をビルドして実行するだけで済みます。
自分のアプリケーションに組み込む場合は `rsf::Client` にコールバックを登録します。
実機が手元になくても、疑似センサ `rsf_mock_sensor` で一通り動かせます。

| 実行ファイル | 何をするもの |
| --- | --- |
| `rsf_driver` | センサに繋いで、届いているデータを画面に表示し続ける。まずはこれ |
| `rsf_mock_sensor` | 実機の代わりに合成データを流す疑似センサ |
| `rsf_recorder` | 受信データをテキストログと ROS 2 バッグ (MCAP) に記録する |
| `rsf_soak` | 長時間流し続けて、メモリやフレームレートが安定しているかを判定する |

## クイックスタート

**1. ビルドする**（Windows 11 + Visual Studio 2022。Linux / macOS は[ビルド](#ビルド)へ）

```powershell
mkdir build
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
```

**2a. 実機がある場合** — センサの IP を指定して起動します。停止は Ctrl-C です。

```powershell
.\build\Release\rsf_driver.exe --host 192.168.0.100 --layout legacy
```

`--layout legacy` はフレーム形式の指定です。省略しても自動判定しますが、実機は legacy 形式と
判っているので、指定しておくほうが確実です（[実機ファームウェアの形式](#実機ファームウェアの形式重要)）。

**2b. 実機がない場合** — 端末を 2 つ開き、疑似センサとクライアントを繋ぎます。

```powershell
# 端末 1: 疑似センサ
.\build\Release\rsf_mock_sensor.exe --port 10941

# 端末 2: クライアント
.\build\Release\rsf_driver.exe --host 127.0.0.1 --port 10941
```

データタイプごとの受信レートと最新値が並べば成功です。何も出ない・繋がらないときは
[困ったときは](#困ったときは)を見てください。

## 目的別ガイド

| やりたいこと | 見るところ |
| --- | --- |
| データが届いているか確認したい | [rsf_driver で見る](#rsf_driver-で見る) |
| 実機なしで開発・確認したい | [実機なしで動かす](#実機なしで動かす) |
| データを記録して後で見返したい | [ログを記録する](#ログを記録するrecorder) |
| 何時間も動かして安定性を確かめたい | [長時間稼働の検証](#長時間稼働の検証ソークテスト) |
| 自分のコードから使いたい | [自分のコードから使う](#自分のコードから使う) |
| 繋がらない・データが来ない | [困ったときは](#困ったときは) |
| ライブラリの中身を触りたい | [詳細リファレンス](#詳細リファレンス) |

## ビルド

### Windows 11 + Visual Studio 2022

「C++ によるデスクトップ開発」ワークロードが入っていれば、追加のインストールは不要です。

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
```

**リポジトリのルート (`hokuyo_rsf`) と `rsf_library` のどちらから実行しても通ります。**
ルートから実行した場合、ROS 環境が無ければ自動的に rsf_library だけをビルドします
（ROS ノードはスキップされ、その旨が構成時に表示されます）。

| 実行ディレクトリ | 成果物の場所 | 生成される .sln |
| --- | --- | --- |
| `rsf_node2`（リポジトリのルート） | `build\rsf_library\Release\` | `build\rsf_node2.sln` |
| `rsf_node2\rsf_library` | `build\Release\` | `build\rsf_library.sln` |

テストと実行:

```powershell
ctest --test-dir build -C Release
.\build\Release\rsf_driver.exe --help              # rsf_library から実行した場合
.\build\Release\rsf_driver.exe --host 192.168.0.100
```

Debug ビルドは `--config Debug` に変えるだけです（再構成は不要）。
生成された `.sln` をそのまま Visual Studio で開いてビルド・デバッグすることもできます。

### 単体（ROS 不要、Linux / macOS）

```bash
mkdir build
cmake -S rsf_library -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
./build/rsf_library_tests      # ユニットテスト
./build/rsf_driver --help
```

### ROS 2 パッケージの一部として

リポジトリルートの `CMakeLists.txt`（ROS 2 パッケージ `rsf_node2`）から `add_subdirectory` されるので、通常のビルドに含まれます。

```bash
colcon build --symlink-install --packages-select rsf_node2
ros2 run rsf_node2 rsf_driver --host 192.168.0.100
```

## rsf_driver で見る

接続 → `START_STREAMING` → `START_RSF` を実行し、受信状況を**その場で更新される表示**で見せます。
IMU やオドメトリは 1000 Hz で届くので、流しっぱなしにすると読めません。データタイプごとに
1 行を割り当てて、最新値・受信レート・累計件数をその行の上に上書きしていきます。

```
rsf_driver 0.1.0   192.168.0.100:10940   up 00:01:23
  state    connected     layout  header=little crc=big length=excludes-crc
  traffic     8.95 MB/s   total    16.18 MB   frames 3485
  errors   crc 0   resync 0   decode 0   reconnects 0

  DATA TYPE              RATE      COUNT  LATEST
  FIX                  1.0 Hz         83  lat=  35.6812362 deg  lon=  139.7671248 deg  alt=40.500 m (WGS84)
        status=2 gbas-fix   service=GPS|GLONASS   cov-type=3 known
        cov=[2.500 0.000 0.000 | 0.000 2.500 0.000 | 0.000 0.000 9.000] m^2 (ENU n/e/u)
  GGA                  1.0 Hz         83  id="$GPGGA" quality=4 rtk-fixed sats=21 hdop=0.80 diff-age=3 s station="0123"
        utc=123519.000 (hhmmss 12:35:19.000)
        lat=  3540.8741700 N =   35.6812362 deg   lon= 13946.0274900 E =   139.7671248 deg
        alt=40.500 M (MSL)   undulation=36.700 M (geoid separation)
  RMC                  1.0 Hz         83  id="$GPRMC" mode=R rtk-fixed status=V date="120326" = 2026-03-12
        utc=123519.000 (hhmmss 12:35:19.000)
        lat=    35.6812362 N =   35.6812362 deg   lon=   139.7671248 E =   139.7671248 deg
        speed=10.000 kn = 5.14 m/s   track=92.50 deg   mag-var=7.500 W
  ZDA                  1.0 Hz         83  id="$GPZDA" date=2026-03-12 utc=45296 s (12:34:56) tz=+00:00
  HOKUYO_CLOUD2       20.0 Hz       1660  points= 28800  z=[ -2.00   2.00]  stamp=1787021374.329
  IMU               1000.0 Hz      83000  w=(  0.097   0.020   0.300) a=(  0.100   0.000   9.810)
  SWITCH_ODOM       1000.0 Hz      83000  pos=(   -2.23     9.75    0.35) rpy=( 0.000  0.000  1.796) v= 1.50 w= 0.000
  SWITCH_ODOM_STATE 1000.0 Hz      83000  normal                   (normal)
  SWITCH_ODOM_TYPE  1000.0 Hz      83000  LIO (switch)             (using LIO)
  DIAGNOSTICS_ARRAY    1.0 Hz         83  v1.0.3 SN000042 healthy 47C cpu=33% up=83s odom=normal/LIO gnss=good/GNSS

  [   12.345] INFO     connected to 192.168.0.100:10940
```

まだ 1 件も届いていないデータタイプは行が出ません。**どのデータが来ていて、どれが来ていないか**が
一目で分かるので、接続確認やレートの検証にはこの形が向いています。

```bash
rsf_driver [--host 192.168.0.100] [--port 10940] [--refresh 200] [--scroll]
           [--inplace] [--decimate 100] [--no-rsf]
           [--duration SECONDS] [--layout auto|spec|legacy]
```

| オプション | 説明 |
| --- | --- |
| `--compact` | GNSS 系（GGA / RMC / ZDA / FIX）も 1 行に要約する。既定は全フィールド展開 |
| `--refresh MS` | 再描画の周期（既定 200 ms）。値を小さくしても受信処理には影響しません |
| `--scroll` | 上書きせず、1 メッセージ 1 行で流し続ける従来の表示 |
| `--inplace` | リダイレクト先でも上書き表示を強制する |
| `--decimate N` | `--scroll` 時のみ有効。1000 Hz のデータを N 個に 1 個だけ表示（既定 100） |

**出力をファイルやパイプにリダイレクトした場合は、自動的に `--scroll` に切り替わります。**
上書き表示はエスケープシーケンスを使うため、そのままログに落とすと読めなくなるためです。
（`--inplace` を付ければ強制できます。）

表示行は端末幅に合わせて切り詰められるので、折り返しで表示が崩れることはありません。
幅 120 桁あれば全項目が収まります。

## 実機なしで動かす

センサが手元に無くても、クライアント側の開発とテストは一通り行えます。付属の疑似センサ
`rsf_mock_sensor` を使う方法と、[フレームを自分で組み立てる方法](#フレームを自分で作る)の 2 つがあります。

### 疑似センサ rsf_mock_sensor を使う

`rsf_driver` と同じディレクトリにビルドされます。TCP で待ち受け、仕様書の表 3-3 の頻度で
**全 15 データタイプ**の合成データを流します。

```powershell
# 端末 1: 疑似センサを起動（ポートは空いていれば何番でもかまいません）
.\build\Release\rsf_mock_sensor.exe --port 10941

# 端末 2: クライアントを繋ぐ
.\build\Release\rsf_driver.exe --host 127.0.0.1 --port 10941
```

```bash
# Linux / ROS 2 環境
ros2 run rsf_node2 rsf_mock_sensor --port 10940 &
ros2 run rsf_node2 rsf_driver --host 127.0.0.1
```

| オプション | 説明 |
| --- | --- |
| `--port PORT` | 待ち受けポート（既定 10940） |
| `--rate FACTOR` | 全体の出力レートを倍率で変える。`--rate 0.05` で 20 分の 1 になり、1 件ずつ目で追える |
| `--points N` | 1 スキャンあたりの点数（既定 28800） |
| `--layout spec\|legacy` | 送出するフレーム形式。クライアント側の自動判定を試すのに使う |
| `--drop-crc N` | N フレームに 1 回 CRC を壊す。クライアントの再同期処理を試すのに使う |

コマンドも解釈します。`START_STREAMING` を受け取るまで何も送らず、`START_RSF` を受け取ってから
位置推定データを流し始めます（仕様書 3.4 の状態遷移）。受け取ったコマンドには ACK を返します。

```
waiting for a client on port 10940...
client connected
received START_STREAMING
received START_RSF
```

使いどころの例:

- **クライアントの受信処理を先に作る** — センサの手配を待たずに進められます
- **再同期処理の確認** — `--drop-crc 50` で壊れたフレームを混ぜ、`rsf_driver` の `errors` 行に
  CRC エラーと resync が増えること、それでも受信が続くことを確認できます
- **形式の自動判定の確認** — `--layout legacy` で起動し、クライアントが latch する形式を見ます
- **3D Viewer の描画確認** — 円を描いて移動する自己位置と、回転する点群が出ます

> **注意:** 高頻度ストリームは 20 Hz のティックごとにまとめ送りしています。Windows ではスリープの
> 分解能の関係で、1000 Hz 指定でも実測 700〜800 Hz 程度になります。レートの厳密な再現が要る場合は
> ティック間隔の制御を書き換えてください。

## ログを記録する（recorder）

受信したデータを **テキストログ** と **ROS 2 バッグ（MCAP 形式）** の両方で残せます。
起動のしかたは 2 通りあり、どちらも同じ設定ファイルを使います。

```powershell
# 1) rsf_driver の表示はそのままに、記録を足す（設定ファイルは省略可）
.\build\Release\rsf_driver.exe --host 192.168.0.100 --layout legacy --record
.\build\Release\rsf_driver.exe --host 192.168.0.100 --layout legacy --record .\config\recorder.yaml

# 2) 記録だけを単体で動かす
.\build\Release\rsf_recorder.exe --host 192.168.0.100 --layout legacy --config .\config\recorder.yaml
.\build\Release\rsf_recorder.exe --host 192.168.0.100 --duration 5m --output-dir D:\logs
```

設定ファイルを省略すると、全 15 データタイプをテキストと MCAP の両方に記録します。
雛形は `--write-config` で書き出せます。

```powershell
.\build\Release\rsf_recorder.exe --write-config .\config\recorder.yaml
```

### 出力

1 回の記録につき 1 つのディレクトリができます。

```
<output_dir>/<name>/
  <name>_0.mcap     ROS 2 バッグ本体（CDR、トピックごとに 1 チャンネル）
  metadata.yaml     rosbag2 のメタデータ（ros2 bag info / rosbag2_py 用）
  <name>.log        テキストログ
```

テキストログは 1 メッセージ 1 行で、先頭が UNIX 時刻です。`grep` や `awk` でそのまま扱えます。

```
1787128591.811020800 HOKUYO_CLOUD2     points=28800 z=[-2.500 2.500]
1787128591.811020800 IMU               w=(0.00102 0.01997 0.20000) a=(0.10000 0.00000 9.81000)
1787128593.094103000 GGA               id=$GPGGA utc=123519.000 lat=3441.6235819N lon=13530.1437877E qual=4 sats=21 ...
```

### 設定ファイル

書式は YAML の小さな部分集合です（`#` コメント、`key: value`、`[a, b]` の並び、
`- ` で始まるリスト項目）。時間は `30s` / `5m` / `1h` と書け、`0` はすべて「制限なし」です。

```yaml
recorder:
  output_dir: "./records"
  name: "rsf_%Y%m%d_%H%M%S"   # strftime。実行ごとに時刻で名前が付く
  formats: [text, mcap]        # 片方だけでもよい
  ros_distro: jazzy            # metadata.yaml の書式: humble か jazzy
  duration: 0                  # 記録全体の上限（時間）
  max_messages: 0              # 〃（件数）
  max_size_mb: 0               # 〃（容量）

frames:                        # メッセージヘッダの frame_id
  odom: rsf_odom
  utm: rsf_utm/utm
  lidar: rsf_hokuyo3d
  imu: rsf_hokuyo3d_imu
  gnss: rsf_gnss

defaults:                      # 全データタイプに先に適用される
  enabled: false               # false にすると「data に挙げたものだけ記録」になる

data:
  - type: HOKUYO_CLOUD2
    duration: 10s              # このタイプを 10 秒ぶんだけ
  - type: IMU
    max_rate: 20               # 1 kHz で届くものを 20 Hz に間引く
    max_messages: 100          # 100 個で打ち切り
  - type: SWITCH_ODOM
    decimate: 100              # 100 個に 1 個
    start_delay: 1s            # 開始 1 秒後から
```

データタイプごとに指定できるキー:

| キー | 意味 |
| --- | --- |
| `enabled` | このタイプを記録するか |
| `topic` | トピック名。省略すると ROS 2 ノードと同じ名前になる |
| `decimate` | N 個に 1 個だけ記録する |
| `max_rate` | 記録レートの上限 [Hz]。`decimate` の後に効く |
| `max_messages` | このタイプの記録件数の上限 |
| `duration` | このタイプの記録時間。最初の 1 件目から数える |
| `start_delay` | 記録開始からこの時間は無視する |

タイプ名は `FIX` `GGA` `RMC` `ZDA` `HOKUYO_CLOUD2` `IMU` `LIO_ODOM` `SWITCH_FIX`
`UTM_ODOM` `SWITCH_ODOM` `SWITCH_ODOM_STATE` `SWITCH_ODOM_TYPE` `SWITCH_FIX_STATE`
`SWITCH_FIX_TYPE` `DIAGNOSTICS_ARRAY` です（小文字でも可。`cloud` や `diagnostics` の短縮形もあります）。

コマンドラインは設定ファイルより優先されるので、1 つの設定を出力先や長さだけ変えて使い回せます
（`--output-dir` `--name` `--duration` `--formats` `--distro`）。

### ROS 2 での読み方

記録されるトピック名・メッセージ型・frame_id は ROS 2 ノード `rsf_node2` と同じです。

| データタイプ | トピック | メッセージ型 |
| --- | --- | --- |
| FIX / SWITCH_FIX | `/rsf/nav_sat_fix`, `/rsf/rsf_fix` | `sensor_msgs/msg/NavSatFix` |
| GGA / RMC / ZDA | `/rsf/gpgga`, `/rsf/gprmc`, `/rsf/gpzda` | `nmea_msgs/msg/Gpgga` ほか |
| HOKUYO_CLOUD2 | `/rsf/hokuyo_cloud2` | `sensor_msgs/msg/PointCloud2` |
| IMU | `/rsf/imu` | `sensor_msgs/msg/Imu` |
| LIO_ODOM / UTM_ODOM / SWITCH_ODOM | `/rsf/lio_imu_rate_odom`, `/rsf/utm_coord_odom`, `/rsf/rsf_odom` | `nav_msgs/msg/Odometry` |
| SWITCH_*_STATE / _TYPE | `/rsf/rsf_odom_state` ほか | `std_msgs/msg/String` |
| DIAGNOSTICS_ARRAY | `/rsf/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` |

Humble で MCAP を読むには `ros-humble-rosbag2-storage-mcap` パッケージが必要です
（Iron 以降は標準で入っています）。Humble と Jazzy では `metadata.yaml` の書式が違うので、`ros_distro`（または `--distro`）で
合わせてください。MCAP ファイル自体はどちらでも同じです。

```bash
# Humble / Jazzy 共通
ros2 bag info records/rsf_20260819_170000
ros2 bag play records/rsf_20260819_170000
```

`rosbag2_py` からはそのまま開けます。

```python
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri="records/rsf_20260819_170000", storage_id="mcap"),
            rosbag2_py.ConverterOptions(input_serialization_format="cdr",
                                        output_serialization_format="cdr"))
types = {t.name: t.type for t in reader.get_all_topics_and_types()}

while reader.has_next():
    topic, payload, stamp = reader.read_next()
    message = deserialize_message(payload, get_message(types[topic]))
```

記録したバッグの検証には [`tools/verify_bag.py`](tools/verify_bag.py) を使えます。
ROS 2 が無い PC でも構造検証（`--no-ros`）だけは動きます。

```bash
source /opt/ros/jazzy/setup.bash
python3 tools/verify_bag.py records/rsf_20260819_170000
```

#### バッグの時刻について

MCAP の `log_time` には、センサが載せてきたスタンプではなく **メッセージを受け取った
ホスト側の時刻** を書きます。`ros2 bag record` と同じで、rosbag2 はこの `log_time`
どおりに待って再生するためです。センサのスタンプは `publish_time` と、メッセージ本体の
`header.stamp` にそのまま残るので、解析側で必要ならそちらを見てください。

2026-08 以前のバージョンは `log_time` にもセンサのスタンプを書いていました。センサは
接続直後に数十秒から数分前の古いスタンプを付けたメッセージを数個送ってくることがあり、
その 1 個がバッグの開始時刻になってしまいます。こうなると `ros2 bag play` は最初の
1 件を出したあとその空白の分だけ待ち続け、何も publish しないうえ、その間は Ctrl+C にも
反応しません。録り直せない過去のバッグは [`tools/repair_bag.py`](tools/repair_bag.py) で
直せます。記録順は正しいので、`log_time` を記録順に単調増加へ丸めるだけです。
書き直す際に索引も付けるので、新しく録ったバッグと同じように時刻順に読めるように
なります（メッセージの中身と `header.stamp` は変更しません）。

```bash
python3 tools/repair_bag.py records/rsf_20260819_170000
# -> records/rsf_20260819_170000_repaired に書き出す
```

#### チャンクとインデックス

既定では MCAP をチャンク化して書き、各チャンクの後ろに `MessageIndex`、サマリに
`ChunkIndex` を置きます。この索引があると、

- rosbag2 が要求どおり受信時刻順に読める（無いと
  `attempted to read in receive timestamp order with no message index` と警告して
  file order にフォールバックする）、
- `ros2 bag play --start-offset` でシークできる、
- Foxglove でシークバーを掴んで移動できる、
- 大きいバッグから一部の時間帯だけ読み出すのが速い、

という違いが出ます。チャンクは 4 MB たまるごとに書き出されます。

代わりに失うのは耐クラッシュ性です。索引なしの旧レイアウトはメッセージを即座に
ファイルへ流し込むので、記録中にプロセスが強制終了しても最後の 1 バイトまで有効な
レコードのまま残ります。チャンク化していると、まだ書き出していないチャンク（最大
4 MB 分）が失われます。SIGKILL で試すと、書き出し済みのチャンクは読めますが、
未書き出し分とサマリは残りません。

長時間の実測記録のように「途中で落ちても取れた分は死守したい」場合は、索引を諦めて
旧レイアウトに戻せます。

```yaml
recorder:
  chunked: false
```

```bash
rsf_recorder --no-chunks       # 設定ファイルを書かずに切り替える
```

どちらのレイアウトでも `tools/verify_bag.py` が構造を検証し、先頭にどちらで書かれて
いるかを表示します。

### 制限事項

- MCAP は常に無圧縮です。外部ライブラリを増やさないための選択で、容量を詰めたい場合は
  `mcap compress` を後からかけてください。
- ファイル分割はしません。`max_size_mb` は分割ではなく記録の打ち切りです。
- `metadata.yaml` の QoS プロファイルは空、Jazzy の `type_description_hash` も空にしています。
  再生も `rosbag2_py` からの読み出しも問題ありませんが、QoS まで再現したい場合は
  記録後に書き足してください。
- 点群は 20 Hz でも 1 秒あたり十数 MB になります。長時間記録するときは `decimate` や
  `duration` で絞るか、空き容量を確認してから始めてください。

## 長時間稼働の検証（ソークテスト）

数時間から数日にわたって動かしたときにだけ現れる不具合 — 少しずつ増えるメモリ、
再接続のたびに返ってこないハンドル、じわじわ上がる CPU、ソケットは繋がったままなのに
止まってしまうストリーム — を機械的に判定するための仕組みです。

| ファイル | 役割 |
| --- | --- |
| [`examples/rsf_soak.cpp`](examples/rsf_soak.cpp) | `rsf_driver` と同じようにストリームを受け続けながら、自プロセスの資源とクライアント統計を一定間隔で記録し、最後に合否を出す |
| [`tools/soak_test.ps1`](tools/soak_test.ps1) | 疑似センサの起動・定期再起動・結果の保存までまとめて面倒を見る実行スクリプト（Windows） |

`rsf_soak` は全ペイロードを復号します。ソケットだけでなくデコーダと点群バッファも
長時間の検証対象に入ります。

### 実行

```powershell
# 疑似センサ相手に 8 時間（実機なしで、まず土台を確認する）
.\tools\soak_test.ps1 -Duration 8h -Mock -Port 10941

# 実機相手に 24 時間
.\tools\soak_test.ps1 -Duration 24h -SensorHost 192.168.0.100

# 12 時間、10 分ごとに疑似センサを落として再接続を繰り返させる
.\tools\soak_test.ps1 -Duration 12h -Mock -Port 10941 -RestartSensorEvery 600

# 送信を 2 倍速にし、5000 フレームに 1 回 CRC を壊して、劣化を早く見る
.\tools\soak_test.ps1 -Duration 4h -Mock -Port 10941 -MockRate 2.0 -DropCrc 5000
```

`rsf_soak` は単体でも動きます（Linux / ROS 2 環境でも同じように使えます）。

```bash
./build/rsf_soak --host 192.168.0.100 --duration 24h --interval 60 --csv soak.csv
```

主なオプション:

| オプション | 意味 |
| --- | --- |
| `--duration SPEC` | 実行時間。`3600` / `90s` / `30m` / `8h` / `2d` |
| `--interval SEC` | 記録間隔（既定 60 秒） |
| `--csv PATH` | 1 サンプル 1 行の CSV を書き出す |
| `--stall-timeout SEC` | 接続中にこの秒数データが来なければストール（既定 5 秒） |
| `--max-growth MB` | 1 時間あたりに許容するメモリ増加（既定 1.0 MB/h） |
| `--max-handle-growth N` | 1 時間あたりに許容するハンドル増加（既定 1.0/h） |

終了コードは全項目合格で 0、いずれか不合格で 1 なので、そのまま夜間ジョブや CI に載せられます。

### 判定している内容

| 項目 | 見ているもの | 不合格の条件 |
| --- | --- | --- |
| memory | private bytes（Linux は `VmData`）の最小二乗傾き | 傾きが上限超 **かつ** 実増加が 2 MB 超 |
| handles | ハンドル数（Linux は fd 数）の傾き | 傾きが上限超 **かつ** 実増加が 8 個超 |
| threads | スレッド数 | 実行中に 1 本でも増えた |
| data flow | 接続中にデータが途切れた時間 | ストールが 1 回でもあった |
| decoding | `decode_errors` | 1 件でもあった |
| framing | CRC 不一致・再同期回数 | 参考表示のみ（不合格にはしない） |
| connection | 再接続回数 | 参考表示のみ（意図的に落とす検証があるため） |
| throughput | サンプルごとのフレームレート | 最低値が中央値の半分未満 |

メモリとハンドルの傾きは、30 分に満たない実行では
`run too short to judge` と表示され、判定には使われません。数分の実行では
ハンドル 1 個の差が「+30/h」に外挿されてしまい、意味のある数字にならないためです。
本番の判定は最低でも 1 時間、できれば 8 時間以上で行ってください。

### 結果の見方

1 回の実行ごとに `results\soak_<日時>\` が作られます。

| ファイル | 内容 |
| --- | --- |
| `soak.csv` | サンプル 1 行 = 1 レコード。Excel や matplotlib でそのまま図にできる |
| `soak.log` | 途中経過と最終レポート。実行中は `Get-Content -Wait` で追える |
| `summary.txt` | 最終レポートだけを抜き出したもの |
| `mock.log` | 疑似センサの出力（`mock.001.log` … は再起動で退避したもの） |

`soak.csv` の主な列は `elapsed_s`, `rss_mb`, `private_mb`, `handles`, `threads`,
`cpu_pct`, `frame_rate_hz`, `throughput_mb_s`, `crc_errors`, `resyncs`,
`disconnects`, `stalls` です。`private_mb` を時間に対して描いたときに
右肩上がりの直線になっていなければ、メモリは安定しています。

### 注意点

- **ポートの取り合い。** Windows は `SO_REUSEADDR` を認めるため、別のプロセス
  （WSL の `wslrelay.exe` など）が同じポートで待ち受けていても疑似センサの `bind()` は
  成功してしまい、接続だけがそちらに吸い込まれます。スクリプトは起動前後に
  待ち受けプロセスを確認して、その場合はエラーで止まります。`-Port 10941` のように
  別番号を指定してください。
- **疑似センサは実機の代わりにはなりません。** 疑似センサ相手の合格は
  「クライアント側に長時間の劣化がない」ことしか示しません。実機のファームウェア、
  ネットワーク機器、電源まで含めた検証は、実機に対して同じスクリプトを流してください。
- **時計。** 判定はすべて `steady_clock` を基準にしているので、実行中に
  システム時刻が補正されても結果は歪みません。

## 自分のコードから使う

```cpp
#include "rsf/rsf.hpp"

rsf::ClientConfig config;
config.host = "192.168.0.100";

rsf::ClientCallbacks callbacks;
callbacks.on_odometry = [](const rsf::Odometry& odom) {
  // odom.source が kSwitchOdom / kUtmOdom / kLioOdom のどれかを示す
};
callbacks.on_point_cloud = [](const rsf::PointCloud& cloud) {
  // cloud.points は POINTXYZIT の配列
};

rsf::Client client(config, callbacks);
client.connect();
while (running) {
  client.spinOnce(std::chrono::milliseconds(100));   // コールバックはこのスレッドで呼ばれる
}
client.disconnect();
```

`client.start()` を使えば内部スレッドで同じループを回します。アプリ側にループがある場合
（ROS ノード、Web サーバのイベントループなど）は `spinOnce()` を直接呼ぶ形が扱いやすいです。

## 実機ファームウェアの形式（重要）

仕様書 C-42-04636 と、既存の `hokuyo_spel_master` ドライバ（実機で動作していた実装）とで、
記述が食い違う箇所が 3 つあります。両方を受け付けたうえで、実際に届いたフレームから
判定する作りにしています。

**実測（2026-08-19、192.168.0.100 の実機）では legacy 形式**
（ヘッダ = ビッグエンディアン、`length` は CRC を含む）でした。仕様書どおりの形式では
センサは一切応答しません。ファームウェアが確定している現場では
`--layout legacy` を明示するのが確実です。

| 箇所 | 仕様書 | 既存ドライバ | 本ライブラリの扱い |
| --- | --- | --- | --- |
| ヘッダ数値のバイトオーダー | リトルエンディアン (3.1) | ネットワークバイトオーダー | CRC が一致する方を自動判定 |
| メッセージ長 `length` | CRC 部を含まない (3.1) | CRC 部を含む | 同上 |
| 点群ペイロード | `24 byte × N` のみ (3.8.2) | 先頭に点数 (Uint32) が付く | 長さから一意に判別（`4 + 24N` は 24 の倍数にならないため衝突しない） |

`FrameParser` は 8 通りの組み合わせを CRC で検証し、3 フレーム連続で一致した形式を採用して以後は
その形式のみで解釈します（`ParserOptions::layout_confirmations`）。

受信だけでは判定できないケースが 1 つあります。起動直後、こちらが送る `START_STREAMING` の形式が
実機と違うとセンサが応答せず、ストリームが始まらないため判定材料がありません。この場合
`Client` は `layout_probe_interval`（既定 750 ms）ごとに、**接続を張り直してから**
次の形式で起動コマンドを送ります。

接続を張り直すのが要点です。形式の違うコマンドを受け取ったセンサは `length` を逆の
バイトオーダーで読むため、ありもしない長さのペイロードを待ち続ける状態に入り、
以後そこへ送ったコマンドはすべてそのペイロードとして飲み込まれます。同じ接続のまま
形式を変えて再送しても復帰しません（実機で確認済み。仕様書形式のコマンドを 1 通送った
だけで、その後 legacy 形式を送ってもセンサは沈黙したままでした）。

**実機で形式が確定したら、production では自動判定を切って固定することを推奨します。**
そのほうが、通信異常を別形式として解釈してしまう余地がなくなり、異常が異常として現れます。

```cpp
config.parser.layout = rsf::specificationLayout();  // または rsf::legacyLayout()
config.parser.auto_detect_layout = false;
```

`rsf_driver --layout spec` / `--layout legacy` で、どちらが実機の形式かを確認できます。
実測の手順と結果は[長時間稼働の検証](#長時間稼働の検証ソークテスト)のログにも残ります。

## 困ったときは

| 症状 | 原因と対処 |
| --- | --- |
| 接続はできるのにデータが 1 件も来ない | フレーム形式の不一致です。`--layout legacy` を付けてください。実機は legacy 形式です（[詳細](#実機ファームウェアの形式重要)） |
| 疑似センサに繋いだのにデータが来ない | 同じポートを別のプロセス（WSL の `wslrelay.exe` など）が待ち受けています。Windows では二重 bind が成功してしまい、接続がそちらへ吸われます。`--port 10941` のように番号を変えてください |
| `bind() to port ... failed` | そのポートが使用中です。上と同じく別番号にしてください |
| 画面が崩れる／変な文字が出る | 出力をファイルやパイプに送ると自動で 1 行表示に切り替わります。端末で上書き表示を強制するときだけ `--inplace` を使ってください |
| 数値が読めないほど流れる | 1000 Hz のストリームが混ざっています。既定の上書き表示のまま使うか、`--scroll --decimate 500` で間引いてください |
| 疑似センサが 1000 Hz 出ない（700〜800 Hz） | Windows のスリープ分解能によるもので、異常ではありません |
| ビルドで `MSB6003` が出る | パスが深すぎます。`C:\work\` などに移すか、Ninja 構成を使ってください（[ビルドの詳細](#ビルドの詳細)） |
| テストが失敗する | `ctest --test-dir build -C Release --output-on-failure` で失敗個所が出ます |
| `ros2 bag info` がバッグを開けない | `ros_distro` が実際の distro と合っているか確認してください（`metadata.yaml` の書式が Humble と Jazzy で違います）。`.mcap` を直接開く手もあります |
| 記録の容量が大きすぎる | 点群が大半です。設定ファイルの `decimate` / `max_rate` / `duration` で絞ってください |
| 通信が時々切れる | 自動再接続が既定で有効です。`rsf_driver` の `errors` 行の `reconnects` で回数を確認できます。頻発する場合は配線と電源を疑ってください |

---

# 詳細リファレンス

ここから先は、ライブラリの中身に手を入れる場合の情報です。使うだけなら読む必要はありません。

## 構成

依存の向きは一方向で、下の層は上の層を知りません。ROS も標準出力も、コアライブラリには一切入りません。

| レイヤ | ファイル | 役割 |
| --- | --- | --- |
| 基礎 | `byte_order.hpp`, `crc.hpp`, `time.hpp` | エンディアン非依存の読み書き、CRC-16/CCITT、UNIX 時刻 |
| プロトコル定義 | `protocol.hpp` | 定数・列挙・ヘッダの符号化/復号・コマンド生成 |
| データ型 | `types.hpp` | 復号後のプレーンなデータ構造 |
| ペイロード復号 | `decoder.hpp` | バイト列 → `types.hpp` の構造体 |
| ペイロード生成 | `encoder.hpp` | `types.hpp` の構造体 → バイト列（復号の逆。実機が無いときに使う） |
| フレーミング | `frame_parser.hpp` | バイトストリーム → フレーム（再同期・CRC 検証つき） |
| 通信 | `tcp_socket.hpp` | POSIX / Winsock 両対応の TCP クライアント |
| 統合 | `client.hpp` | 接続管理・コマンド送信・コールバック配信 |

`FrameParser` はソケットから切り離してあるので、TCP 以外（記録ファイルの再生、WebSocket 中継など）でも
そのまま使えます。

## ビルドの詳細

### Visual Studio でフォルダとして開く場合

`CMakePresets.json` も用意してあるので、**「ローカル フォルダーを開く」** で `rsf_library` を開けば
構成の選択（`Visual Studio 2022 (x64)` / `Ninja Release (x64)`）とビルドが IDE から行えます。
スタートアップ項目に `rsf_driver.exe` を選べば F5 で実行できます。

Ninja 構成は上記コマンドより構成が大幅に速い（約 170 秒 → 約 35 秒）ので、コマンドラインで
繰り返しビルドする場合は **開発者用コマンド プロンプト for VS 2022** から次を使ってください。

```powershell
cmake --preset ninja-release
cmake --build --preset ninja-release
```

> **注意:** MSBuild は長いパスで `MSB6003` エラーを出すことがあります。リポジトリを
> `C:\Users\...\Downloads\...` のような深い階層に置いている場合は、`C:\work\` などに移すか
> Ninja を使ってください。

## NMEA 電文の詳細表示

GGA / RMC / ZDA / FIX は、**そのデータタイプの行の位置にそのまま展開されます**（既定で有効）。
1 行の要約では入りきらない項目 — 測位時刻、方位記号、単位文字、ジオイド高、補正情報経過時間、
基準局 ID、磁気偏差とその方向、ナビゲーションステータス、共分散行列、タイムゾーン — を
すべて出します。行の先頭は該当タイプの `LATEST` 列に入り、残りは直下に続きます。

`--scroll` 併用時も同じ形で、電文が届いた位置にそのまま複数行で出力されます。

```
[    0.010] GGA                id="$GPGGA" quality=4 rtk-fixed sats=21 hdop=0.80 diff-age=3 s station="0123"
             utc=123519.000 (hhmmss 12:35:19.000)
             lat=  3540.8741700 N =   35.6812362 deg   lon= 13946.0274900 E =   139.7671248 deg
             alt=40.500 M (MSL)   undulation=36.700 M (geoid separation)
```

生値と解釈値を併記しています。GGA の緯度経度は `ddmm.mmmm` 形式なので 10 進度への変換値を、
RMC の `date` は `ddmmyy` なので暦日を、コード値には名前（`quality=4 rtk-fixed`、
`mode=R rtk-fixed`、`service=GPS|GLONASS`）を並べて表示します。

要約 1 行に戻したい場合は `--compact` を付けてください。

> **UTC 時刻の解釈について:** 仕様書 3.8.4 / 3.8.5 は GGA・RMC の `utc second` を「s」としか
> 書いておらず、NMEA の `hhmmss.ss` 形式なのか秒数なのかが確定できません。そのため**生値を
> 必ず表示**したうえで、86400 以上なら `hhmmss`、未満なら 1 日の経過秒として解釈した値を
> 併記しています。実機の値を見て、どちらが正しいかを確認してください。

## フレームを自分で作る

疑似センサや単体テストの中身は、次の 4 ステップです。

```cpp
#include "rsf/rsf.hpp"

// 1. 型付きの構造体に値を入れる
rsf::Odometry odometry;
odometry.position.x = 1.5f;
odometry.position.y = -2.5f;
odometry.orientation.w = 1.0f;
odometry.linear_velocity.x = 2.0f;

// 2. ペイロードに変換する（仕様書どおりの 340 byte になる）
std::vector<std::uint8_t> payload;
rsf::encode::odometry(odometry, payload);

// 3. ヘッダと CRC を付けてフレームにする
std::vector<std::uint8_t> frame;
rsf::encodeFrame(rsf::MessageType::kData,
                 static_cast<std::uint8_t>(rsf::DataType::kSwitchOdom),
                 rsf::Timestamp::now(),
                 /*sequence=*/1,
                 payload.data(), payload.size(),
                 rsf::specificationLayout(),   // または rsf::legacyLayout()
                 frame);

// 4. あとは送るだけ
send(socket, frame.data(), frame.size(), 0);
```

`rsf::encode::*` は `rsf::decode::*` の逆関数で、`odometry` `pointCloud` `navSatFix` `gga`
`rmc` `zda` `imu` `diagnostics` `text` が揃っています。フィールドの並び順とバイト数は
往復テスト（encode → decode で元の値に戻ること）で固定してあるので、オフセットを自分で
数える必要はありません。

ソケットを介さずに `FrameParser` へ直接流し込むこともできます。受信処理のテストはこの形が
一番手軽です。

```cpp
rsf::FrameParser parser;
parser.append(frame.data(), frame.size());

rsf::FrameView view;
while (parser.next(view)) {
  if (view.dataType() == rsf::DataType::kSwitchOdom) {
    rsf::Odometry decoded;
    rsf::decode::odometry(view.payload, view.payload_size, decoded);
  }
}
```

仕様書に無い並びを試したい場合や、壊れたペイロードを作りたい場合は `rsf::ByteWriter` で
バイト単位に組めます（`ByteReader` の逆で、値を追記していきます）。

```cpp
std::vector<std::uint8_t> payload;
rsf::ByteWriter w(payload);
w.fixedString("$GPZDA", 6);   // 終端文字なしの固定長フィールド
w.u32(45296);                 // utc seconds
w.u8(12);                     // day
w.u8(3);                      // month
w.u16(2026);                  // year
w.i8(0);                      // タイムゾーン（時）
w.u8(0);                      // タイムゾーン（分）
```

## 疑似センサを自作する

用途に合わせて作り直す場合は [`examples/rsf_mock_sensor.cpp`](examples/rsf_mock_sensor.cpp) を
下敷きにしてください。構造は次の 3 つだけです。

1. **待ち受けと送信** — 素の TCP ソケット。`MockSensor::listen()` / `accept()` / `writeAll()`
2. **コマンド受信** — クライアントと同じ `rsf::FrameParser` でコマンドを解析し、状態を変える。
   自作する場合もここは使い回せます（`MockSensor::pollCommands()`）
3. **データ生成** — `make*()` 群が `types.hpp` の構造体を作り、`rsf::encode::*` が
   ペイロードにする

データタイプを 1 つ足すには、生成関数を書いて送出ループに 1 行足すだけです。

```cpp
rsf::encode::imu(makeImu(t), payload);
sensor.send(rsf::DataType::kImu, payload, stamp);
```

記録したデータを再生する疑似センサにしたい場合は、`make*()` の代わりにファイルから
読んだ値を構造体に詰めれば、残りの経路はそのまま使えます。

## テストの中で使う

ソケットまで含めた疎通を検証したい場合は、テスト内の `MockSensor`
（[`tests/test_rsf_library.cpp`](tests/test_rsf_library.cpp) の `testClientOverLoopback`）が
最小の実装例です。127.0.0.1 の空きポート（ポート 0 を bind して OS に選ばせる）で待ち受け、
フレームを送り、クライアントが返してきたコマンドを検証します。テストが待ち続けないよう、
accept にタイムアウトを入れてあります。

## 単体テスト

テストは [`tests/test_rsf_library.cpp`](tests/test_rsf_library.cpp) の 1 ファイルだけで、
外部のテストフレームワークには依存していません。ビルドすると `rsf_library_tests` が生成されます。

### 実行

```powershell
# Windows (rsf_library からビルドした場合)
ctest --test-dir build -C Release
.\build\Release\rsf_library_tests.exe          # 直接実行

# Windows (リポジトリのルートからビルドした場合)
.\build\rsf_library\Release\rsf_library_tests.exe
```

```bash
# Linux / macOS
ctest --test-dir build
./build/rsf_library_tests
```

成功時の出力:

```
339 checks, 0 failures
```

失敗すると、失敗したチェックの位置と式がそのまま出て、終了コードが 1 になります。

```
FAIL .../tests/test_rsf_library.cpp:198: odometry.position.x ~= 1.5
339 checks, 1 failures
```

ctest からは 1 つのテストとして登録されているので、内訳を見たいときは `--output-on-failure` を
付けるか、実行ファイルを直接叩いてください。

```powershell
ctest --test-dir build -C Release --output-on-failure
```

テストを含めたくない場合は `-DRSF_BUILD_TESTS=OFF` を付けて構成します。

### 検証している内容

| テスト関数 | 内容 |
| --- | --- |
| `testCrc` | CRC-16/CCITT の既知ベクタ (`"123456789"` → `0x29B1`)、分割計算の一致 |
| `testByteOrder` | LE/BE の読み書き、`ByteReader` が末尾を越えた読み出しを拒否すること |
| `testHeaderRoundTrip` | 8 通りすべての形式でヘッダを符号化 → 復号して一致すること |
| `testOdometryDecode` | 340 byte の復号、共分散の並び、長さ不足の拒否 |
| `testPointCloudDecode` | 仕様書形式（`24×N`）と旧形式（点数 Uint32 付き）の両方、点数不一致の拒否 |
| `testNavSatFixDecode` | 100 byte の復号、負の測位ステータス、GNSS 種別のビットフラグ |
| `testGgaDecode` / `testRmcDecode` / `testZdaDecode` | NMEA 各センテンスの全フィールド、`ddmm.mmmm` → 10 進度変換、南緯・西経の符号 |
| `testGnssNames` | 測位品質・測位モード・GNSS 種別ビットフラグの名前解決（未定義ビットが落ちないこと） |
| `testImuDecode` / `testImuAxes` | 148 byte の復号、IMU → LiDAR の軸対応 (3.8.7) |
| `testDiagnosticsDecode` | 43 byte の復号、IP アドレス整形、状態値の列挙への変換 |
| `testStateStrings` | 表 3-12 / 3-13 の文字列解析（空白・大文字小文字の違いを吸収すること） |
| `testParserSingleFrame` | 8 通りすべての形式でフレームを取り出せること |
| `testParserByteAtATime` | 1 バイトずつ流し込んでもフレームが復元できること |
| `testParserMultipleFramesAndDialectLatch` | 連続フレームの取り出しと、形式の自動判定・固定 |
| `testParserResynchronises` | 先頭のゴミ（偽の `SP` を含む）を読み飛ばして復帰すること |
| `testParserRejectsCorruptedPayload` | CRC 不一致を捨て、次の正常フレームは通すこと |
| `testByteWriter` | `ByteWriter` の書き込みと `ByteReader` での読み戻し、固定長フィールドの切り詰め |
| `testEncodeDecodeRoundTrip` | 全ペイロードの encode → decode で元の値に戻ること（符号化と復号のフィールド順の一致） |
| `testParserFixedLayoutMode` | 自動判定を切ったとき、別形式のフレームを受け付けないこと |
| `testClientOverLoopback` | ループバックソケット経由の `Client` 疎通（接続 → コマンド送信 → 受信 → 切断） |

### テストを追加する

`tests/test_rsf_library.cpp` に関数を書いて、`main()` の呼び出し一覧に足すだけです。
`CHECK(式)` は真偽、`CHECK_NEAR(a, b, 許容誤差)` は浮動小数の比較に使います。
ペイロードの組み立てには `appendF32` / `appendF64` / `appendU32` ヘルパがあります。

```cpp
void testZdaDecode() {
  std::vector<std::uint8_t> payload;
  const char* id = "$GPZDA";
  payload.insert(payload.end(), id, id + 6);
  appendU32(payload, 45296);  // utc seconds
  payload.push_back(12);      // day
  payload.push_back(3);       // month
  payload.push_back(0xEA);    // year 2026, little-endian
  payload.push_back(0x07);
  payload.push_back(0);       // hour offset, always 0
  payload.push_back(0);       // minute offset, always 0

  // 仕様書の byte 数と一致しているかをまず確認しておくと、
  // 構造体を触ったときのずれがここで止まります。
  CHECK(payload.size() == rsf::payload_size::kZda);

  rsf::ZdaSentence zda;
  CHECK(rsf::decode::zda(payload.data(), payload.size(), zda));
  CHECK(zda.year == 2026);
  CHECK(zda.day == 12);

  // 1 byte 足りない入力は、境界外を読まずに false を返すこと。
  payload.pop_back();
  CHECK(!rsf::decode::zda(payload.data(), payload.size(), zda));
}

int main() {
  // ...
  testZdaDecode();   // ここに追加する
}
```

### 実機なしでフレームを作る

テスト内の `makeFrame()` ヘルパは `rsf::encodeFrame()` でセンサ側と同じフレームを組み立てて
います。書き方は「[実機なしで動かす](#実機なしで動かす)」を参照してください。

## 将来の 3D Viewer (Web) に向けて

- コアライブラリは ROS にもレンダリングにも依存しないので、ビューワのバックエンド
  （TCP → WebSocket 中継サーバなど）にそのまま組み込めます。
- `types.hpp` の構造体はプレーンなデータのみで、JSON 化や GPU バッファへの転送が容易です。
  `PointCloud::points` は 24 byte 固定長の配列なので、そのままバイナリで転送できます。
- `ClientCallbacks::on_frame` で復号前の生フレームを取得できます。記録や、フレームをそのまま
  中継したい場合に使います。
- `FrameParser` は入力がバイト列であればよいので、WebAssembly ビルドでも動作します
  （ソケット層 `tcp_socket.*` のみプラットフォーム依存）。
- GNSS の緯度経度は `NavSatFix`（10 進度）と `GgaSentence`（`ddmm.mmmm`、`latitudeDegrees()` で
  10 進度に変換）の 2 系統があります。地図表示には 10 進度を使ってください。

