@echo off
setlocal
set "VBAM_GS_BOUNDARY="
set "VBAM_GS_BOUNDARY_LOG="
set "VBAM_GS_HYBRID="
set "VBAM_GS_HYBRID_LOG="
set "VBAM_GS_PREDAC="
start "" /wait "%~dp0visualboyadvance-m.exe" %*
