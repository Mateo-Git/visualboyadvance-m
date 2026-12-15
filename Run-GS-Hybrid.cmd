@echo off
setlocal
set "VBAM_GS_HYBRID=1"
set "VBAM_GS_PREDAC="
set "VBAM_GS_HYBRID_LOG=%USERPROFILE%\Downloads\GS_Hybrid_%RANDOM%_%RANDOM%.csv"
echo Experimental live PCM enhancement enabled for the verified AGFE ROM.
echo Stats: %VBAM_GS_HYBRID_LOG%
start "" /wait "%~dp0visualboyadvance-m.exe" %*
echo Stats: %VBAM_GS_HYBRID_LOG%
pause
