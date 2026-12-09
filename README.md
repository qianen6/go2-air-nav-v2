# Go2 Air Navigation V2

单目标避障导航 Demo：二维栅格地图、A*、自动航点、局部避障、仿真闭环和真机只读预览。真机入口不发送运动指令。

## 快速开始（Windows PowerShell / Python 3.11）

    python -m venv .go2-venv
    .\.go2-venv\Scripts\python.exe -m pip install -r requirements.txt
    .\.go2-venv\Scripts\python.exe -m unittest discover -s nav_v2/tests -v
    .\.go2-venv\Scripts\python.exe -m nav_v2.sim all

真机采集与回放见 [操作说明](nav_v2/README.md)。仿真通过不代表已经完成真机验证。
