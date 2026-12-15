@echo off
setlocal
set "VBAM_GS_PREDAC=%USERPROFILE%\Downloads\gs_predac_v2.bin"
if exist "%VBAM_GS_PREDAC%" (
  echo Existing capture found. Rename or move "%VBAM_GS_PREDAC%" first.
  pause
  exit /b 1
)
echo Load the same AGFE ROM, select Sound Test track 42, and play for 30-45 seconds.
echo Original audio will remain audible; enhanced audio is exported afterward.
start "" /wait "%~dp0visualboyadvance-m.exe" %*
if not exist "%VBAM_GS_PREDAC%" (
  echo No matching converter invocation captured.
  pause
  exit /b 1
)
py -3 "%~dp0decode_gs_predac.py" "%VBAM_GS_PREDAC%" "%USERPROFILE%\Downloads\GS_PreDAC_v2_48k.wav"
pause
