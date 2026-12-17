# Windows 独立桌面客户端 EXE 打包脚本（原生 Edge WebView2 桌面壳，无浏览器地址栏，零 Qt DLL 依赖）
# 推荐使用官方 CPython 3.11 或 3.12（避免 Conda 环境冲突）
$ErrorActionPreference = "Stop"
python -m pip install -U pip pyinstaller pywebview

# 生成独立桌面启动入口（默认 --desktop 模式，直接打开原生暗色桌面窗口）
@"
import sys
from airsim_studio.web_server import main
if "--web" not in sys.argv and "--desktop" not in sys.argv:
    sys.argv.append("--desktop")
main()
"@ | Set-Content -Encoding UTF8 "scripts/desktop_entry.py"

pyinstaller --noconfirm --clean --onedir --windowed --name "AirSimStudio" `
  --add-data "airsim_studio/web_app;airsim_studio/web_app" `
  --add-data "plugins;plugins" `
  scripts/desktop_entry.py

Write-Host "打包完成！双击运行：dist/AirSimStudio/AirSimStudio.exe"
Write-Host "如需远程服务器纯 Web 模式，运行：dist/AirSimStudio/AirSimStudio.exe --web --host 0.0.0.0 --port 8765 --no-browser"
