# AirSim Studio 3.0

深色专业创作工作台风格的 AirSim / Cosys-AirSim / Project AirSim 多载具追逐仿真套件。

## 快速运行（零额外依赖）

```bash
python -m airsim_studio
```

- 浏览器自动打开 `http://127.0.0.1:8765/index.html`
- 如需独立桌面窗口壳：`pip install pywebview && python -m airsim_studio --desktop`
- 服务器远程部署：`python -m airsim_studio --host 0.0.0.0 --port 8765 --no-browser`

## Windows 打包为 EXE

```powershell
powershell -ExecutionPolicy Bypass -File scripts/build_exe.ps1
```
