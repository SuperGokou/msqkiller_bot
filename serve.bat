@echo off
REM 双击本文件即可启动本地服务器(常驻),用于打开演示站与 WebGL 3D 页面。
REM 启动后浏览器访问:  http://localhost:8099/        (HUD 演示站)
REM                      http://localhost:8099/render/ (WebGL 真实蚊子 3D)
REM 关闭这个黑窗口 = 停止服务器。
cd /d "%~dp0"
echo ============================================================
echo  MSQ-KILLER  本地服务器  ->  http://localhost:8099/
echo  WebGL 3D            ->  http://localhost:8099/render/
echo  关闭此窗口即停止服务器
echo ============================================================
start "" "http://localhost:8099/"
python -m http.server 8099 --directory site
pause
