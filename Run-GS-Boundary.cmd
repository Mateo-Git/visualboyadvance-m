@echo off
setlocal
set "VBAM_GS_BOUNDARY=1"
set "VBAM_GS_BOUNDARY_V3="
set "VBAM_GS_BOUNDARY_PCM=1"
set "VBAM_GS_BOUNDARY_V6=1"
set "VBAM_GS_HYBRID="
set "VBAM_GS_PREDAC="
set "VBAM_GS_HYBRID_LOG="
set "VBAM_GS_BOUNDARY_LOG=%USERPROFILE%\Downloads\GS_Boundary_V6_%RANDOM%_%RANDOM%.csv"
echo Golden Sun TLA V6 whole-block DMA verified PCM reconstruction. Keep VBA-M output at 48 kHz.
echo Diagnostic log: %VBAM_GS_BOUNDARY_LOG%
start "" /wait "%~dp0visualboyadvance-m.exe" %*
echo Diagnostic log: %VBAM_GS_BOUNDARY_LOG%
pause
