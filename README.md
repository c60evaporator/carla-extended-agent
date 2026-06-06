# carla-extended-agent

CARLAのユーティリティ

## Installation

CARLA0.9.15（CARLA Leaderboardの対応バージョン）を想定。Python3.8が必要なので、コンバージョンのインタプリタをインストール可能なuvを使用する。

[uv](https://docs.astral.sh/uv/)をインストールしていなければ以下コマンドでインストール

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
echo 'eval "$(uv generate-shell-completion bash)"' >> ~/.bashrc
~/.bashrc
uv self update
```

以下コマンドでプロジェクトを作成（`-p 3.8`でPythonのバージョンを指定している）

```bash
uv init -p 3.8
```

以下で必要パッケージをインストール

```bash
cd [プロジェクトフォルダ]
uv add -r requirements.txt
```

以下コマンドでcarlaパッケージをuvの仮想環境から読み込めるようにする（whlによるインストールではなく.eggファイルにリンクを貼る）

```bash
echo "[CARLAのルートフォルダ]/PythonAPI/carla/dist/carla-0.9.15-py3.7-linux-x86_64.egg" >> .venv/lib/python3.8/site-packages/carla.pth
```

移行の処理はリモートではなく直接マシンを触って行う
以下コマンドでアクティベート

```bash
source .venv/bin/activate
```

CARLAを起動した状態で、以下コマンドでPython APIの動作確認。車が動けばOK

```
uv run examples/vehicle_manual_base.py
```

## Usage
