@echo off
REM Launch the Radar Readout GUI on Windows.
REM Creates and populates the .venv on first run.

cd /d "%~dp0"

if not exist ".venv\Scripts\python.exe" (
    echo First run: creating virtual environment in .venv\ ...
    python -m venv .venv
    if errorlevel 1 (
        echo.
        echo Could not create the virtual environment. Is Python installed and on PATH?
        echo   Verify with:  python --version
        pause
        exit /b 1
    )
    call .venv\Scripts\activate.bat
    python -m pip install --upgrade pip
    pip install -r requirements.txt
    if errorlevel 1 (
        echo.
        echo Package install failed. See error above.
        pause
        exit /b 1
    )
) else (
    call .venv\Scripts\activate.bat
)

python radar_gui.py

if errorlevel 1 (
    echo.
    echo GUI exited with an error. See message above.
    pause
)
