@echo off
setlocal
set "VBAM_GS_HYBRID="
set "VBAM_GS_PREDAC="
set "VBAM_GS_HYBRID_LOG="
start "" /wait "%~dp0visualboyadvance-m.exe" %*
