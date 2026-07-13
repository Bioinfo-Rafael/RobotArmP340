# ultraArm P340 Python setup

Elephant Robotics ultraArm P340 を、このPCから Python で安全に接続確認するためのセットアップです。

## 現在の結論

- OS: macOS 26.5, Build 25F71
- CPU: arm64
- 検出されたUSBシリアル: `/dev/cu.usbserial-110`
- USB情報: `USB Serial`, VID `0x1A86`, PID `0x7523`
- 追加USBシリアルドライバ: 現時点では不要そうです。デバイスノードが作られ、Pythonから開けました。
- Pythonのみで進められる状態: はい。pymycobot経由で接続、バージョン値、関節角度、座標を読めました。
- 推奨するPython: このPCでは構築済みの `.venv` Python 3.14.5 を使ってください。`pymycobot==4.0.6` の import と実機読み取りを確認済みです。
- 実機動作: `go_zero()` 後、J1を0度から5度へ低速移動し、0度へ戻る小範囲テストに成功しました。

読み取り結果:

- port: `/dev/cu.usbserial-110`
- baudrate: `115200`
- system/firmware version: `0`
- modify version: `0`
- current joint angles: `[0.0, 0.0, 0.0, 0.0]`
- current coordinates: `[235.55, 0.0, 130.0, 0.0]`
- homing switch state: `ENDSTOP[0 ,1 ,0]`
- moving-end state: `0`
- error state: installed `ultraArmP340` APIには明示的なエラー状態取得メソッドが見つかりませんでした。

`is_moving_end()` はAPI上 `1` が movement ended、`0` が not ended と解釈されますが、今回の読み取りでは静止しているように見える状態でも `0` が返りました。動作試験時は戻り値だけに頼らず、必ず目視で安全確認してください。

## 対象機種

- Elephant Robotics ultraArm P340
- Python API: `pymycobot.ultraArmP340.ultraArmP340`
- 通信速度: `115200`

公式Pythonドキュメントとインストール済み `pymycobot==4.0.6` の実体で、以下を確認しました。

- import: `from pymycobot.ultraArmP340 import ultraArmP340`
- signature: `ultraArmP340(port, baudrate=115200, timeout=0.1, debug=False)`
- 読み取りメソッド: `get_system_version`, `get_modify_version`, `get_angles_info`, `get_coords_info`, `is_moving_end`
- 原点スイッチ読み取り: `get_switch_state`
- 動作メソッド: `set_angle`, `set_angles`, `set_coords`, `go_zero`, `set_jog_stop`
- 関節範囲: J1 `-150..170`, J2 `-20..90`, J3 `-5..110`, J4 `-179..179`
- speed範囲: installed APIでは `1..200`

## 対応OS

このセットアップは Python + pyserial + pymycobot なので、macOS / Ubuntu / Windows で使える構成にしています。

今回実測したOSは macOS 26.5 arm64 です。UbuntuやWindowsではまだこのPC上で実行していません。

## 構築したPython環境

作業ディレクトリ:

```bash
/Users/cls-lab/Git/RobotP340/ultraarm_p340_setup
```

グローバル環境の実測:

```text
python --version  -> Python 3.13.13
python3 --version -> Python 3.13.13
python3 -m pip --version -> pip 26.0.1 from /Users/cls-lab/miniconda3/lib/python3.13/site-packages
git --version -> git version 2.54.0
```

構築済み `.venv`:

```text
.venv/bin/python --version -> Python 3.14.5
.venv/bin/python -m pip --version -> pip 26.1.1
```

注意: このPCでは `python3 --version` は Miniconda の 3.13.13 を指しましたが、作成された `.venv` は Homebrew の Python 3.14.5 を使っています。今回の実機読み取りは `.venv` の Python 3.14.5 で成功しています。

## Jupyter Notebookコントローラの実行環境

Notebook:

```text
ultraarm_p340_controller.ipynb
```

想定する実行環境:

```text
作業ディレクトリ: /Users/cls-lab/Git/RobotP340/ultraarm_p340_setup
Python: .venv/bin/python
Python version: 3.14.5
Robot API: pymycobot.ultraArmP340.ultraArmP340
pymycobot: 4.0.6
baudrate: 115200
既知のポート: /dev/cu.usbserial-110
UI: ipywidgets
```

開発時の確認は、実機に接続せずMockモードで行いました。

```bash
ULTRAARM_MOCK_MODE=1 .venv/bin/python
```

Mockモードでは `FakeRobot` を使うため、`set_angles()`、`go_zero()`、`get_angles_info()` などのUI動作確認で実機コマンドは送信されません。実機で使う場合は `ULTRAARM_MOCK_MODE` を未設定、またはfalse相当にしてNotebookを起動してください。

## 仮想環境の作成と有効化

macOS / Ubuntu:

```bash
cd /Users/cls-lab/Git/RobotP340/ultraarm_p340_setup
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

Windows PowerShell:

```powershell
cd path\to\ultraarm_p340_setup
py -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

PowerShellでスクリプト実行が拒否される場合は、管理者権限で全面変更せず、現在ユーザーだけに限定して確認してください。

```powershell
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
```

## 依存関係

`requirements.txt` は、今回実際にimportと読み取り確認したバージョンで固定しています。

```text
pymycobot==4.0.6
pyserial==3.5
numpy==2.5.1
pytest==9.1.1
ipywidgets==8.1.8
```

インストール済みパッケージ確認:

```bash
python -m pip freeze
```

## シリアルポートの確認

共通:

```bash
python scripts/list_serial_ports.py
```

今回の結果:

```text
/dev/cu.usbserial-110
description: USB Serial
VID: 0x1A86
PID: 0x7523
HWID: USB VID:PID=1A86:7523 LOCATION=1-1
```

macOSでの追加確認:

```bash
sw_vers
uname -m
python3 --version
ls /dev/cu.*
system_profiler SPUSBDataType
ioreg -p IOUSB -r -n "USB Serial" -l
```

今回 `system_profiler SPUSBDataType` はUSB詳細を出しませんでしたが、`ioreg` で `USB Serial` / VID `6790` / PID `29987` を確認しました。16進数では VID `0x1A86`, PID `0x7523` です。

Ubuntuでの確認例:

```bash
lsb_release -a
uname -m
python3 --version
lsusb
ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
```

Windows PowerShellでの確認例:

```powershell
python --version
py --version
[System.IO.Ports.SerialPort]::getportnames()
Get-PnpDevice -Class Ports
Get-PnpDevice -PresentOnly | Where-Object { $_.FriendlyName -match "USB|Serial|CH340|COM" }
```

ポート名の例:

- macOS: `/dev/cu.usbserial-110`, `/dev/cu.wchusbserialXXXX`, `/dev/cu.usbmodemXXXX`
- Ubuntu: `/dev/ttyUSB0`, `/dev/ttyACM0`
- Windows: `COM3`, `COM4`

## 接続テスト

ロボットは動かしません。ポート存在確認、シリアルopen確認、API import、バージョンと角度の読み取りだけを行います。

```bash
python scripts/connection_test.py --port /dev/cu.usbserial-110
```

または:

```bash
ULTRAARM_PORT=/dev/ttyUSB0 python scripts/connection_test.py
```

今回の成功結果:

```text
Serial port open/close check succeeded.
Imported pymycobot.ultraArmP340.ultraArmP340 successfully.
System/firmware version read completed: 0
Modify version read completed: 0
Current joint angles read completed: [0.0, 0.0, 0.0, 0.0]
Connection test succeeded.
```

ログ:

```text
logs/connection_test_20260712-231408.log
```

## 状態取得

ロボットは動かしません。

```bash
python scripts/read_robot_state.py --port /dev/cu.usbserial-110
```

今回の成功結果:

```text
System/firmware version: 0
Modify version: 0
Current joint angles: [0.0, 0.0, 0.0, 0.0]
Current coordinates: [235.55, 0.0, 130.0, 0.0]
Homing switch state: ENDSTOP[0 ,1 ,0]
Moving-end state: 0
Error state: no explicit error-state method found in installed ultraArmP340 API.
```

ログ:

```text
logs/read_robot_state_20260712-233948.log
```

## 安全な動作テスト

原点復帰後に、ユーザー確認付きでJ1の小角度動作に成功しています。

## 次回の実行手順

通常は次の順番で実行します。

```bash
cd /Users/cls-lab/Git/RobotP340/ultraarm_p340_setup
source .venv/bin/activate
python scripts/list_serial_ports.py
python scripts/read_robot_state.py --port /dev/cu.usbserial-110
```

電源投入直後や、まだ原点復帰していない状態では、先に原点復帰します。

```bash
python scripts/safe_go_zero.py --port /dev/cu.usbserial-110 --execute
```

表示された安全確認を満たした場合だけ、`GO_ZERO` と入力します。

原点復帰後、小角度テストを実行します。

```bash
python scripts/safe_motion_test.py --port /dev/cu.usbserial-110 --execute --power-on
```

表示された安全確認を満たした場合だけ、`YES` と入力します。実行時は最初の実移動として `power_on()` と `go_zero()` を行い、その後にJ1を5度だけ低速で動かして、元の角度へ戻します。

dry-run:

```bash
python scripts/safe_motion_test.py --port /dev/cu.usbserial-110
```

実行する場合は、周囲の安全確認後にだけ `--execute` を付けます。

```bash
python scripts/safe_motion_test.py --port /dev/cu.usbserial-110 --execute
```

互換性のため `--power-on` オプションは残していますが、現在は `YES` 入力後の `go_zero()` 前に必ず `power_on()` を送ります。

```bash
python scripts/safe_motion_test.py --port /dev/cu.usbserial-110 --execute --power-on
```

`power_on()` と `go_zero()` は `YES` 入力後にだけ実行されます。`go_zero()` は複数軸が大きく動く可能性があるため、実機周辺の安全確認が必要です。

安全仕様:

- `--port` 必須
- `--execute` がない場合はdry-run
- `YES` 入力後、最初の実移動として `power_on()` と `go_zero()` を実行する
- `go_zero()` 後に現在角度を読む
- J1を原点復帰後の現在角度から最大5度だけ低速で動かす
- 数秒後に元の角度へ戻す
- speedは初回テスト用に `1..20` に制限
- installed APIの角度制限をコード内で検査
- `YES` と正確に入力された場合だけ動く
- Ctrl+C時はAPIにある `set_jog_stop()` を試す
- 各処理の前後を `logs/safe_motion_test_*.log` に記録
- 各処理の前後で角度/座標をターミナルにも表示

## 角度・速度・関節を変える方法

基本的にはファイルを書き換えず、コマンドライン引数で変更します。

例:

```bash
python scripts/safe_motion_test.py --port /dev/cu.usbserial-110 --execute --power-on --joint 1 --delta 3 --speed 8
```

指定できる主な引数:

- `--joint`: 動かす関節番号。ultraArm P340では `1..4` が定義されています。
- `--delta`: 現在角度から動かす角度差。初回安全上限として最大 `5.0` 度に制限しています。
- `--speed`: 移動速度。初回安全上限として `1..20` に制限しています。
- `--hold-seconds`: 目標角度で待つ秒数。デフォルトは `3.0` 秒です。
- `--power-on`: 互換性のため残しています。現在は指定の有無に関係なく、`YES` 入力後の `go_zero()` 前に `power_on()` を送ります。

デフォルト値や安全上限を変える場合は、[scripts/safe_motion_test.py](/Users/cls-lab/Git/RobotP340/ultraarm_p340_setup/scripts/safe_motion_test.py:29) の先頭付近を編集します。

```python
DEFAULT_DELTA_DEG = 5.0
MAX_DELTA_DEG = 5.0
DEFAULT_SPEED = 10
MAX_FIRST_TEST_SPEED = 20
DEFAULT_HOLD_SECONDS = 3.0
```

`MAX_DELTA_DEG` や `MAX_FIRST_TEST_SPEED` を上げると危険度も上がります。大きな角度や高速動作に進む前に、可動範囲、ケーブル、エンドエフェクタ、非常停止手段を再確認してください。

## 通常操作用スクリプト

初回テスト用の `--delta 5` / `--speed 20` 制限を外した通常操作用として、`scripts/manual_motion.py` を追加しています。

このスクリプトで外しているもの:

- `safe_motion_test.py` の「最大5度だけ」の制限
- `safe_motion_test.py` の「初回用speed最大20」の制限

このスクリプトでも残しているもの:

- `--execute` がない場合はdry-run
- 実行前に `MOVE` 入力が必要
- 関節移動 / 座標移動の前に安全確認を表示
- `go-zero` 以外の実機移動では、安全確認後に必ず `power_on()` と `go_zero()` を先に実行
- installed `pymycobot` のロボット仕様範囲チェック
- speed `1..200`
- J1 `-150..170`, J2 `-20..90`, J3 `-5..110`, J4 `-179..179`
- coords X `-360..366.55`, Y `-365.55..365.55`, Z `-140..130`, E `-180..180`

重要: `manual_motion.py` は絶対値指定です。`--angle 30` は「現在位置から30度」ではなく「その関節を30度へ移動」です。

2026-07-13のスイープ確認中に、API上の角度と物理的なアーム姿勢が対応していない可能性が確認されました。現在は安全のため、`go-zero` 以外の実機移動では `--calibration-confirmed` を追加しない限り `--execute` を拒否します。このフラグは、原点復帰/校正後に `get_angles_info()` の値と実機姿勢が対応していることを別途確認できた場合だけ使ってください。

dry-run:

```bash
python scripts/manual_motion.py --port /dev/cu.usbserial-110 --power-on angle --joint 1 --angle 30 --speed 20
```

実行:

```bash
python scripts/manual_motion.py --port /dev/cu.usbserial-110 --execute --calibration-confirmed --power-on angle --joint 1 --angle 30 --speed 20
```

表示された安全確認を満たした場合だけ、`MOVE` と入力します。

複数関節を絶対角度へ動かす例:

```bash
python scripts/manual_motion.py --port /dev/cu.usbserial-110 --execute --calibration-confirmed --power-on angles --angles 30 0 0 0 --speed 20
```

座標を指定する例:

```bash
python scripts/manual_motion.py --port /dev/cu.usbserial-110 --execute --calibration-confirmed --power-on coord --axis X --value 250 --speed 20
python scripts/manual_motion.py --port /dev/cu.usbserial-110 --execute --calibration-confirmed --power-on coords --coords 235.55 20 130 0 --speed 20
```

原点復帰も同じスクリプトから実行できます。

```bash
python scripts/manual_motion.py --port /dev/cu.usbserial-110 --execute go-zero
```

ユーザーが例に出した以下のコマンドは、`--joint 30` が無効です。

```bash
python scripts/safe_motion_test.py --port /dev/cu.usbserial-110 --execute --power-on --joint 30 --delta 30 --speed 20
```

30度へ動かしたい場合は、関節番号を `1..4` から選び、通常操作用スクリプトで目標角度として指定します。

```bash
python scripts/manual_motion.py --port /dev/cu.usbserial-110 --execute --calibration-confirmed --power-on angle --joint 1 --angle 30 --speed 20
```

実行前に表示される確認:

```text
- No people or objects are around the arm.
- Cables will not snag.
- The end effector will not collide with anything.
- Emergency stop or power-off is immediately possible.
```

## 全関節の順次スイープ

全関節を1軸ずつ、安全マージンを取った範囲で往復させる `scripts/joint_sweep.py` を追加しています。

このスクリプトは、複数関節を同時に全可動域へ動かしません。デフォルトではJoint 1からJoint 3までを順番に処理します。

重要: 2026-07-13の実機確認で、`get_angles_info()` が目標角度に到達したように変化しても、物理アームが限界方向へ押し続ける可能性が確認されました。アームが下を向いたままさらに下がる、右回転で物理可動域に来ても動き続ける、という症状です。この状態では内部角度と物理姿勢の対応を信用できません。

そのため、`joint_sweep.py --execute` は `--calibration-confirmed` がない限り拒否します。これは安全解除フラグではなく、「原点復帰/校正後に、読み取り角度と物理姿勢の対応を別途確認できた」という記録用フラグです。速度やマージン変更で回避しようとせず、まず機械的な干渉解除、電源OFF、原点/校正状態の確認を優先してください。

1サイクルの経路:

```text
Joint 1: safe_min -> safe_max -> safe_min -> neutral
Joint 2: safe_min -> safe_max -> safe_min -> neutral
Joint 3: safe_min -> safe_max -> safe_min -> neutral
```

Joint 4はアクセサリ扱いのため、`--include-accessory` を指定した場合だけ対象になります。Joint 4は `set_angles()` には含めず、`set_angle(4, target, speed)` で個別に動かします。実際の `get_angles_info()` が3要素しか返さない場合はJoint 4をスキップします。

インストール済み `pymycobot` から実行時に読む制限:

```text
J1: -150..170
J2: -20..90
J3: -5..110
J4: -179..179 accessory only
```

デフォルトでは各端から10度のマージンを取ります。

```text
J1: -140..160
J2: -10..80
J3: 5..100
J4: -169..169
```

`--margin` を大きくすると、物理端から遠い狭い範囲だけを往復します。基準姿勢 `[0.0, 20.0, 20.0]` はインストール済み関節制限内であれば許可します。

校正確認後に引っかかりを避けつつ速度を上げたい場合は、まず `--margin 40` くらいで範囲を狭めてください。現在のように物理姿勢とAPI角度の対応が怪しい場合は、この例を実行しないでください。

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --speed 30 \
  --margin 40 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

この場合の範囲:

```text
J1: -110..130
J2: 20..50
J3: 35..70
```

もっと速くする場合も、速度上限は50です。

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --speed 50 \
  --margin 40 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

`--speed` は最大50まで許可しています。ただし、引っかかりが出た方向では速度を上げるほど危険です。

右側または左側だけが引っかかる場合は、関節ごとに非対称の範囲を指定できます。見た目の左右と角度の正負は設置向きで逆に感じることがあるため、ログの `target_angle` を見て調整してください。

J1だけを狭い範囲で確認する例:

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --joints 1 \
  --j1-min -130 \
  --j1-max 70 \
  --speed 30 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

J1の右側が危ない場合は、`--j1-max` を小さくします。左側に余裕がある場合は、`--j1-min` をより小さい値へ広げられます。ただし、インストール済み制限 `J1 -150..170` の外側は拒否されます。

全関節スイープでもJ1だけ狭める例:

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --j1-min -130 \
  --j1-max 70 \
  --speed 30 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

基準姿勢:

```text
[0.0, 20.0, 20.0]
```

dry-run:

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 2 \
  --speed 15 \
  --margin 10
```

dry-run出力:

```text
DRY-RUN: no robot connection is opened and no motion commands are sent.
targets: [1, 2, 3]
planned paths:
  J1: [-140.0, 160.0, -140.0, 0.0]
  J2: [-10.0, 80.0, -10.0, 20.0]
  J3: [5.0, 100.0, 5.0, 20.0]
estimated total move commands: 24
```

1サイクルだけ実行:

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --speed 15 \
  --margin 10 \
  --execute \
  --calibration-confirmed
```

3サイクル実行:

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 3 \
  --speed 15 \
  --margin 10 \
  --execute \
  --calibration-confirmed
```

連続モード。無制限運転ではなく、デフォルト100サイクルで自動停止します。

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --continuous \
  --max-continuous-cycles 100 \
  --speed 15 \
  --margin 10 \
  --execute \
  --calibration-confirmed
```

Joint 4を含める場合:

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --speed 15 \
  --margin 10 \
  --include-accessory \
  --execute \
  --calibration-confirmed
```

実行時には、有限回運転では:

```text
START
```

連続運転では:

```text
CONT
```

を正確に入力した場合だけ開始します。

安全機能:

- `--execute` なしでは実機へ接続しない
- `--execute` には、読み取り角度と物理姿勢の対応確認後の `--calibration-confirmed` も必須
- スイープ開始前に必ず `power_on()` と `go_zero()` を実行
- `--cycles` と `--continuous` の同時指定を拒否
- `--margin` は5度未満を拒否
- speedは最大50
- 各端で最低0.5秒停止
- 各サイクル間で最低2秒停止
- 10サイクルごとに30秒クールダウン
- 到達確認は `get_angles_info()` を0.2秒ごとに取得し、±2度以内を連続2回確認
- 対象外関節が5度以上動いた場合は中止
- 異常時は自動で `go_zero()` や基準姿勢へ戻さない
- 例外時の `set_jog_stop()` はbest-effortであり、緊急停止としては扱わない

ログ:

```text
logs/joint_sweep_YYYYMMDD-HHMMSS.jsonl
```

実機で確認した関節ごとの暫定可動域メモは [JOINT_RANGE_NOTES.md](/Users/cls-lab/Git/RobotP340/ultraarm_p340_setup/JOINT_RANGE_NOTES.md) に記録しています。

0.1度単位で実用限界を探る場合は、`joint_sweep.py` ではなく [scripts/joint_range_probe.py](/Users/cls-lab/Git/RobotP340/ultraarm_p340_setup/scripts/joint_range_probe.py) を使います。各ターゲット到達後に `OK` / `BAD` / `STOP` を入力して、操作者の目視確認をログに残します。

現在わかっている範囲だけをJ1、J2、J3の順に動かすコマンド:

```bash
python scripts/joint_sweep.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --joints 1 2 3 \
  --j1-min -140 \
  --j1-max 160 \
  --j2-min 0 \
  --j2-max 65.1 \
  --j3-min 15 \
  --j3-max 60 \
  --speed 50 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

確認入力は `START` だけです。J1の右回転側は以前に違和感があったため、押し続け・異音・引っかかりがあれば即電源OFFしてください。

`joint_sweep.py` の原点復帰タイムアウトは45秒です。実測では `go_zero()` が30秒前後かかることがあるため、スイープ本体の `--move-timeout` とは別に少し余裕を持たせています。

J1、J2、J3を同時に動かす場合は [scripts/known_range_combo_motion.py](/Users/cls-lab/Git/RobotP340/ultraarm_p340_setup/scripts/known_range_combo_motion.py) を使います。これは探索ではなく、既知OK範囲内の固定ポーズ列だけを `set_angles()` で送ります。

dry-run:

```bash
python scripts/known_range_combo_motion.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --speed 50
```

実行:

```bash
python scripts/known_range_combo_motion.py \
  --port /dev/cu.usbserial-110 \
  --cycles 1 \
  --speed 50 \
  --move-timeout 90 \
  --execute \
  --calibration-confirmed
```

確認入力は `START` だけです。予定ポーズは `[0,20,20] -> [-140,0,15] -> [160,65.1,60] -> [-140,0,15] -> [0,20,20]` です。

## トラブルシューティング

### Permission denied

Ubuntu:

- `ls -l /dev/ttyUSB0` で所有グループを確認
- 多くの場合は `dialout` グループです
- 対処例: `sudo usermod -aG dialout $USER` 後、ログアウト/ログイン
- `chmod 777 /dev/ttyUSB0` は使わないでください
- 恒久対応が必要な場合はudev ruleを最小権限で作成します

macOS:

- `/dev/cu.*` を使います。`/dev/tty.*` より通信開始が安定することがあります。
- myStudio、myBlockly、シリアルモニタ、ROSノードがポートを掴んでいないか確認します。

Windows:

- Device ManagerでCOM番号を確認
- 同じCOMポートを開いているアプリを閉じます

### ドライバが認識されない

- 充電専用ではなくデータ対応USBケーブルを使っているか確認
- ロボット本体の電源を確認
- USBハブを避け、PC本体のUSBポートへ接続
- macOS: `ls /dev/cu.*`, `ioreg -p IOUSB -w0`
- Ubuntu: `lsusb`, `dmesg | tail`, `/dev/ttyUSB*`
- Windows: Device ManagerのPorts / USB Serialを確認
- 今回は `/dev/cu.usbserial-110` が作られて開けたため、追加ドライバは不要と判断しました

### ロボットから応答がない

- ポート名が正しいか確認
- baudrateが `115200` か確認
- ロボット本体の電源とUSB接続を確認
- myStudio、myBlockly、他のPython/ROSプロセスを閉じる
- USBケーブルを交換
- `python scripts/list_serial_ports.py` のVID/PIDが見えているか確認
- `pymycobot` のAPI変更が疑われる場合は、`.venv` 内で import と `hasattr` を確認

### API上は角度が変わるが実機が動かない

今回、`safe_motion_test.py --execute` 後にユーザー目視では「全然動いてない」状態でした。一方、ログ上は次のようにコントローラ応答値が変化しました。

```text
before: angles=[0.0, 0.0, 0.0, 0.0], coords=[235.55, 0.0, 130.0, 0.0]
after first motion: angles=[5.0, 0.0, 0.0, 0.0], coords=[234.65, 20.53, 130.0, 5.0]
after return: angles=[0.0, 0.0, 0.0, 0.0], coords=[235.55, 0.0, 130.0, 0.0]
```

これは、コマンド自体は受理されたが物理駆動が起きていない、または読み取り値が実角度ではなく目標値を返している可能性があります。

確認順:

1. ultraArm本体の外部電源アダプタが接続され、電源が入っているか確認する。
2. 非常停止、電源スイッチ、モータ電源、ケーブル抜けがないか確認する。
3. myStudio、myBlockly、ROS、シリアルモニタなど、他プロセスが同時接続していないか確認する。
4. 安全確認後、`safe_go_zero.py` で原点復帰できるか確認する。
5. 現在の動作スクリプトは、`--execute` と対話確認の後、最初の実移動として `power_on()` と `go_zero()` を行ってから本来の動作へ進みます。

## 原点復帰の安全確認

通常の5度テストで物理的に動かなかったため、原点復帰を切り分けに使いました。公式Pythonサンプルでは移動前に `go_zero()` を呼ぶ例が多く、通信コマンド表でも `G28` が back to zero と定義されています。

ただし `go_zero()` は複数軸が大きく動く可能性があります。dry-runでは実行せず、`--execute` と対話確認がある場合だけ実行します。専用確認用として `safe_go_zero.py` も残しています。

dry-run:

```bash
python scripts/safe_go_zero.py --port /dev/cu.usbserial-110
```

実行する場合:

```bash
python scripts/safe_go_zero.py --port /dev/cu.usbserial-110 --execute
```

実行時は、状態取得後に安全確認が表示され、`GO_ZERO` と正確に入力した場合だけ `power_on()` と `go_zero()` を送ります。

`go_zero()` が成功したら、再度小角度テストに戻ります。

```bash
python scripts/safe_motion_test.py --port /dev/cu.usbserial-110 --execute --power-on
```

今回の実行結果:

```text
python scripts/safe_go_zero.py --port /dev/cu.usbserial-110 --execute
-> GO_ZERO入力後に実機が物理的に動作
before: switch=ENDSTOP[0 ,1 ,0], angles=[0.0, 0.0, 0.0, 0.0]
after:  switch=ENDSTOP[0 ,0 ,0], angles=[0.0, 0.0, 0.0, 0.0]
```

この結果から、Python通信と実機駆動は成立しています。原点復帰前の小角度移動では論理位置だけが更新され、物理駆動しない状態だった可能性が高いです。

原点復帰後の小角度テスト:

```text
python scripts/safe_motion_test.py --port /dev/cu.usbserial-110 --execute --power-on
-> ユーザー目視で「すこし回った」
before: angles=[0.0, 0.0, 0.0, 0.0], coords=[235.55, 0.0, 130.0, 0.0]
move:   angles=[5.0, 0.0, 0.0, 0.0], coords=[234.65, 20.53, 130.0, 5.0]
return: angles=[0.0, 0.0, 0.0, 0.0], coords=[235.55, 0.0, 130.0, 0.0]
```

これで当初目標の「ユーザー確認後、低速かつ小さい範囲で動作試験」は達成済みです。

### ファームウェア更新について

このセットアップではファームウェア書き換えを自動実行しません。

理由:

- 書き換えは失敗時に復旧作業が必要になる可能性がある
- 今回の目的はPythonから安全に接続・読み取り・小範囲動作を確認すること
- すでにPythonから接続と読み取りに成功しているため、更新は不要
- myStudioによる更新が必要に見える状況になった場合も、理由を説明して作業を停止する方針

## 実行したコマンドと結果

環境調査:

```text
sw_vers -> macOS 26.5, Build 25F71
uname -m -> arm64
python3 --version -> Python 3.13.13
python --version -> Python 3.13.13
python3 -m pip --version -> pip 26.0.1
git --version -> git version 2.54.0
ls /dev/cu.* -> /dev/cu.usbserial-110 ほか
python3 -m pip show pymycobot pyserial -> not installed globally
```

USB調査:

```text
ioreg -p IOUSB -r -n "USB Serial" -l
USB Product Name: USB Serial
idVendor: 6790 / 0x1A86
idProduct: 29987 / 0x7523
```

Python環境:

```text
python3 -m venv .venv
.venv/bin/python -m pip install pymycobot pyserial
.venv/bin/python -m pip freeze
```

インストール結果:

```text
numpy==2.5.1
pymycobot==4.0.6
pyserial==3.5
```

API確認:

```text
pymycobot version: 4.0.6
module: pymycobot.ultraArmP340
class: ultraArmP340
signature: (port, baudrate=115200, timeout=0.1, debug=False)
```

非動作テスト:

```text
python scripts/list_serial_ports.py -> /dev/cu.usbserial-110 を候補として検出
python scripts/connection_test.py --port /dev/cu.usbserial-110 -> 成功
python scripts/read_robot_state.py --port /dev/cu.usbserial-110 -> 成功
python scripts/safe_motion_test.py --port /dev/cu.usbserial-110 -> dry-run成功、実機接続も動作もなし
python scripts/safe_motion_test.py --port /dev/cu.usbserial-110 --execute -> API上の角度/座標は 0->5->0 に変化。ただしユーザー目視では実機は動作せず。
python scripts/safe_motion_test.py --port /dev/cu.usbserial-110 --execute --power-on -> power_on後もAPI上のみ 0->5->0 に変化。ユーザー目視では実機は動作せず。ファン音が一瞬変化。
python scripts/safe_go_zero.py --port /dev/cu.usbserial-110 -> dry-run成功、go_zero()未実行
python scripts/safe_go_zero.py --port /dev/cu.usbserial-110 --execute -> GO_ZERO入力後に実機が物理的に動作。ENDSTOPは [0,1,0] から [0,0,0] へ変化。
python scripts/safe_motion_test.py --port /dev/cu.usbserial-110 --execute --power-on -> 原点復帰後、ユーザー目視でJ1が少し回転。低速小範囲テスト成功。
python scripts/joint_sweep.py --port /dev/cu.usbserial-110 --cycles 1 --joints 1 2 3 --j1-min -140 --j1-max 160 --j2-min 0 --j2-max 65.1 --j3-min 15 --j3-max 60 --speed 50 --move-timeout 90 --execute --calibration-confirmed -> 成功。J1/J2/J3の既知OK範囲を順次往復。
.venv/bin/python -m pytest -q -> 26 passed, 1 warning
```

保管しているログ:

```text
logs/connection_test_20260712-231408.log
logs/read_robot_state_20260712-233948.log
logs/safe_go_zero_20260712-232814.log
logs/safe_motion_test_20260712-233926.log
logs/joint_sweep_20260713-035303.jsonl
```

古いdry-run、重複した途中停止ログ、探索途中の `joint_sweep_*.jsonl` は削除済みです。探索結果は [JOINT_RANGE_NOTES.md](/Users/cls-lab/Git/RobotP340/ultraarm_p340_setup/JOINT_RANGE_NOTES.md) に要約し、最終成功ログとして `joint_sweep_20260713-035303.jsonl` を残しています。

失敗または注意:

- `system_profiler SPUSBDataType` はこの環境ではUSB詳細を返しませんでした。
- `git clone --depth 1 --branch humble https://github.com/elephantrobotics/mycobot_ros2.git ...` は一時ディレクトリでネットワーク切断により失敗しました。代わりにGitHub APIとrawファイルで必要箇所を確認しました。
- `is_moving_end()` は `0` を返しました。状態解釈は要注意です。
- `joint_sweep.py` の広範囲往復では、API角度と実機姿勢の対応が疑わしい症状が出ました。校正確認が終わるまで、速度や角度範囲を変えて再試行しないでください。

## ROS 2追加方針

Python接続は成功しましたが、ROS 2のインストールやシステム設定変更はまだ行いません。

調査結果:

- 現在のOS: macOS 26.5 arm64
- ROS 2公式としてはmacOSでsource build可能なディストリビューションがありますが、Elephant Robotics公式 `mycobot_ros2` はUbuntu前提です。
- Elephant Robotics公式リポジトリ: `https://github.com/elephantrobotics/mycobot_ros2`
- 利用可能ブランチ確認済み: `foxy`, `galactic`, `humble`
- 公式README上の対応:
  - Ubuntu 20.04 / ROS 2 Foxy -> `foxy`
  - Ubuntu 20.04 / ROS 2 Galactic -> `galactic`
  - Ubuntu 22.04 / ROS 2 Humble -> `humble`
- ultraArm P340対応パッケージ: `humble` ブランチの `ultraArm/ultraarm`
- URDF: `mycobot_description/urdf/ultraArm_p340/ultraArm_p340.urdf`
- RViz config: `ultraArm/ultraarm/config/ultraarm.rviz`
- launch:
  - `ultraArm/ultraarm/launch/test.launch.py`
  - `ultraArm/ultraarm/launch/slider_control.launch.py`
- 実機制御ノード: `ultraArm/ultraarm/ultraarm/slider_control.py`
- デフォルト実機ポート: `/dev/ttyUSB0`
- デフォルトbaudrate: `115200`
- 注意: `slider_control.py` は起動時に `go_zero()` を呼びます。今回の安全条件では、そのまま実機に対して実行しないでください。
- MoveIt2: 公式環境構築docsではMoveIt2インストールが案内されていますが、調査した `ultraArm` パッケージ内にultraArm専用MoveIt設定は見つかりませんでした。
- 古い情報との差異:
  - ultraArm docsには Ubuntu 20.04 / Foxy 推奨の記述があります。
  - GitHub READMEには Ubuntu 22.04 / Humble branch も明記されています。
  - Humble以降で進める場合は、古いFoxy前提のlaunchやPythonコードがそのまま安全とは限らないため、ポート指定、dry-run、安全確認、確認後の `go_zero()` を追加してから使います。

ROS 2を追加するなら、次の方針にします。

1. まずPythonの `safe_motion_test.py --execute` を手動安全確認つきで成功させる。
2. ROS 2はmacOSへ無理に入れず、Ubuntu 22.04 + ROS 2 Humble環境を第一候補にする。
3. `mycobot_ros2` の `humble` ブランチを取得する。
4. `ultraArm/ultraarm/ultraarm/slider_control.py` をそのまま実行しない。
5. `/dev/ttyUSB0` 固定と無確認の起動時 `go_zero()` を廃止し、ポート引数、dry-run、安全確認、確認後の `go_zero()`、低速小角度制限を追加する。
6. RVizモデル表示だけを先に確認し、実機制御launchは別段階で扱う。

## 参考リンク

- Python API公式docs: https://docs.elephantrobotics.com/docs/ultraArm-en/3-HowToUseultraArm/2-SoftwareControl/4-Python/1-InstallingthePythonEnvironment.html
- Python API詳細: https://docs.elephantrobotics.com/docs/ultraArm-en/3-HowToUseultraArm/2-SoftwareControl/4-Python/2-PythonAPI.html
- pymycobot PyPI: https://pypi.org/project/pymycobot/
- pymycobot GitHub: https://github.com/elephantrobotics/pymycobot
- ROS 2 ultraArm docs: https://docs.elephantrobotics.com/docs/ultraArm-en/3-HowToUseultraArm/2-SoftwareControl/5-ROS/2-ROS2/4-Rviz2Use.html
- mycobot_ros2 GitHub: https://github.com/elephantrobotics/mycobot_ros2
- ROS 2 target platforms: https://reps.openrobotics.org/rep-2000/
