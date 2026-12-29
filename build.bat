@echo off
cd /d "%~dp0"
echo ==========================================================
echo  SolidCraft Wire Harness Routing Plugin Build v1.2.1
echo ==========================================================
echo.

echo [1/4] Building wasm32-unknown-unknown release...
cargo build --release --target wasm32-unknown-unknown
if errorlevel 1 goto err_cargo

echo.
echo [2/4] Converting to WASM component...
wasm-tools component new target\wasm32-unknown-unknown\release\harness_suite.wasm -o plugin.wasm
if errorlevel 1 goto err_wasm

echo.
echo [3/4] Checking for WASI imports...
wasm-tools component wit plugin.wasm | findstr /i "wasi:" >nul
if not errorlevel 1 goto warn_wasi
echo [OK] No WASI imports found.
goto step4

:warn_wasi
echo [WARN] WASI imports detected. Check your target triple.

:step4
echo.
echo [4/4] Packaging wire-harness-suite-v1.2.1-install.zip...
if exist wire-harness-suite-v1.2.1-install.zip del /f /q wire-harness-suite-v1.2.1-install.zip

where python >nul 2>&1
if errorlevel 1 goto try_py
python -c "import os, json, zipfile; pj=json.load(open('plugin.json',encoding='utf-8')); raw=json.dumps(pj,ensure_ascii=False,separators=(',',':')).encode('utf-8'); z=zipfile.ZipFile('wire-harness-suite-v1.2.1-install.zip','w',zipfile.ZIP_DEFLATED); z.writestr('wire-harness-suite/plugin.json',raw); z.write('plugin.wasm','wire-harness-suite/plugin.wasm'); [z.write(os.path.join('icons',f),'wire-harness-suite/icons/'+f) for f in sorted(os.listdir('icons')) if f.endswith(('.svg','.png'))]; z.close(); print('Created: wire-harness-suite-v1.2.1-install.zip')"
if exist wire-harness-suite-v1.2.1-install.zip goto done

:try_py
where py >nul 2>&1
if errorlevel 1 goto try_ps
py -3 -c "import os, json, zipfile; pj=json.load(open('plugin.json',encoding='utf-8')); raw=json.dumps(pj,ensure_ascii=False,separators=(',',':')).encode('utf-8'); z=zipfile.ZipFile('wire-harness-suite-v1.2.1-install.zip','w',zipfile.ZIP_DEFLATED); z.writestr('wire-harness-suite/plugin.json',raw); z.write('plugin.wasm','wire-harness-suite/plugin.wasm'); [z.write(os.path.join('icons',f),'wire-harness-suite/icons/'+f) for f in sorted(os.listdir('icons')) if f.endswith(('.svg','.png'))]; z.close(); print('Created: wire-harness-suite-v1.2.1-install.zip')"
if exist wire-harness-suite-v1.2.1-install.zip goto done

:try_ps
echo [INFO] Using PowerShell .NET ZipFile...
powershell -NoProfile -ExecutionPolicy Bypass -Command "Add-Type -AssemblyName System.IO.Compression.FileSystem; $out=Join-Path (Get-Location) 'wire-harness-suite-v1.2.1-install.zip'; if(Test-Path $out){Remove-Item $out -Force}; $z=[System.IO.Compression.ZipFile]::Open($out,'Create'); [System.IO.Compression.ZipFileExtensions]::CreateEntryFromFile($z,(Join-Path (Get-Location) 'plugin.json'),'wire-harness-suite/plugin.json')|Out-Null; [System.IO.Compression.ZipFileExtensions]::CreateEntryFromFile($z,(Join-Path (Get-Location) 'plugin.wasm'),'wire-harness-suite/plugin.wasm')|Out-Null; Get-ChildItem 'icons' | Where-Object { $_.Extension -in '.svg','.png' } | ForEach-Object{[System.IO.Compression.ZipFileExtensions]::CreateEntryFromFile($z,$_.FullName,'wire-harness-suite/icons/'+$_.Name)|Out-Null}; $z.Dispose(); Write-Host 'Created: wire-harness-suite-v1.2.1-install.zip'"
if exist wire-harness-suite-v1.2.1-install.zip goto done
goto err_zip

:done
echo.
echo ==========================================================
echo  DONE! Install wire-harness-suite-v1.2.1-install.zip in SolidCraft.
echo  SolidCraft: Preferences ^> Plugins ^> Install plugin...
echo ==========================================================
pause
exit /b 0

:err_cargo
echo [ERROR] cargo build failed. Check: rustup target add wasm32-unknown-unknown
pause
exit /b 1

:err_wasm
echo [ERROR] wasm-tools failed. Check: cargo install wasm-tools
pause
exit /b 1

:err_zip
echo [ERROR] ZIP packaging failed.
pause
exit /b 1
