@echo off
REM Build script for xDOF Robotics Toolkit
REM Creates standalone executable using PyInstaller

echo ======================================================================
echo   xDOF ROBOTICS TOOLKIT - BUILD SCRIPT
echo ======================================================================
echo.

REM Check if PyInstaller is installed
python -c "import PyInstaller" 2>nul
if errorlevel 1 (
    echo PyInstaller chua duoc cai dat!
    echo Dang cai dat PyInstaller...
    pip install pyinstaller
    if errorlevel 1 (
        echo.
        echo Loi: Khong the cai dat PyInstaller
        echo Vui long cai thu cong: pip install pyinstaller
        pause
        exit /b 1
    )
)

echo PyInstaller da san sang!
echo.

REM Clean previous build
echo Dang xoa build cu...
if exist "build" rmdir /s /q "build"
if exist "dist" rmdir /s /q "dist"
if exist "__pycache__" rmdir /s /q "__pycache__"
echo.

REM Build with PyInstaller
echo Dang build ung dung...
echo Qua trinh nay co the mat vai phut...
echo.
pyinstaller --clean robotics_app.spec

if errorlevel 1 (
    echo.
    echo Loi khi build!
    pause
    exit /b 1
)

echo.
echo ======================================================================
echo   BUILD THANH CONG!
echo ======================================================================
echo.
echo File executable: dist\xDOF_Robotics_Toolkit.exe
echo.
echo Ban co the chay truc tiep file .exe ma khong can Python!
echo.
pause
