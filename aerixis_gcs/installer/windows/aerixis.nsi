; AERIXIS Mission Control - Windows installer (NSIS 3, Modern UI 2). 2026-11-12.
; Built by tools/build_windows.sh:  makensis -DVERSION=x.y.z -DSTAGE=<staged files> -DOUTFILE=<exe> aerixis.nsi
;
; Pages: Welcome -> Licence -> Components -> Folder -> Install -> Finish (start now).
; Components: Ground station (required), Desktop icon, AI Copilot (downloaded, ~2.5 GB),
;             Light / 3D simulator (shown, not available on Windows: they need Linux).
; Settings stay in %APPDATA%\AERIXIS when uninstalling; the chat model can be kept or removed.

Unicode True
!include "MUI2.nsh"
!include "LogicLib.nsh"
!include "Sections.nsh"
!include "x64.nsh"

!ifndef VERSION
  !define VERSION "0.0.0"
!endif
!define APPNAME "AERIXIS Mission Control"
!define REGKEY "Software\Microsoft\Windows\CurrentVersion\Uninstall\AERIXIS-Mission-Control"

Name "${APPNAME} ${VERSION}"
OutFile "${OUTFILE}"
InstallDir "$PROGRAMFILES64\AERIXIS Mission Control"
InstallDirRegKey HKLM "Software\AERIXIS\MissionControl" "InstallDir"
RequestExecutionLevel admin
SetCompressor /SOLID lzma
BrandingText "AERIXIS Mission Control ${VERSION}"
VIProductVersion "${VERSION}.0"
VIAddVersionKey "ProductName" "${APPNAME}"
VIAddVersionKey "FileDescription" "${APPNAME} setup"
VIAddVersionKey "FileVersion" "${VERSION}"
VIAddVersionKey "CompanyName" "AERIXIS"
VIAddVersionKey "LegalCopyright" "AERIXIS"

!define MUI_ICON "${STAGE}\aerixis.ico"
!define MUI_UNICON "${STAGE}\aerixis.ico"
!define MUI_HEADERIMAGE
!define MUI_HEADERIMAGE_RIGHT
!define MUI_HEADERIMAGE_BITMAP "${STAGE}\header.bmp"
!define MUI_WELCOMEFINISHPAGE_BITMAP "${STAGE}\wizard.bmp"
!define MUI_UNWELCOMEFINISHPAGE_BITMAP "${STAGE}\wizard.bmp"
!define MUI_ABORTWARNING
!define MUI_COMPONENTSPAGE_SMALLDESC
!define MUI_WELCOMEPAGE_TITLE "Welcome to ${APPNAME} ${VERSION}"
!define MUI_WELCOMEPAGE_TEXT "This installs the AERIXIS ground station: plan rescue missions on a map, upload them to the drones and follow them live.$\r$\n$\r$\nYou can add the offline AI Copilot on the next pages.$\r$\n$\r$\nClick Next to continue."
!define MUI_FINISHPAGE_RUN
!define MUI_FINISHPAGE_RUN_TEXT "Start ${APPNAME} now"
!define MUI_FINISHPAGE_RUN_FUNCTION LaunchApp
!define MUI_FINISHPAGE_LINK "Installation guide and safety notes"
!define MUI_FINISHPAGE_LINK_LOCATION "$INSTDIR\INSTALL.txt"

!insertmacro MUI_PAGE_WELCOME
!insertmacro MUI_PAGE_LICENSE "${STAGE}\LICENCE.txt"
!insertmacro MUI_PAGE_COMPONENTS
!insertmacro MUI_PAGE_DIRECTORY
!insertmacro MUI_PAGE_INSTFILES
!insertmacro MUI_PAGE_FINISH
!insertmacro MUI_UNPAGE_CONFIRM
!insertmacro MUI_UNPAGE_INSTFILES
!insertmacro MUI_LANGUAGE "English"

Var Copilot

Section "Ground station (required)" SecGCS
  SectionIn RO
  SetShellVarContext current
  SetOutPath "$INSTDIR"
  File /r "${STAGE}\*.*"
  WriteUninstaller "$INSTDIR\Uninstall.exe"
  WriteRegStr HKLM "Software\AERIXIS\MissionControl" "InstallDir" "$INSTDIR"
  WriteRegStr HKLM "${REGKEY}" "DisplayName" "${APPNAME}"
  WriteRegStr HKLM "${REGKEY}" "DisplayVersion" "${VERSION}"
  WriteRegStr HKLM "${REGKEY}" "Publisher" "AERIXIS"
  WriteRegStr HKLM "${REGKEY}" "DisplayIcon" "$INSTDIR\aerixis.ico"
  WriteRegStr HKLM "${REGKEY}" "InstallLocation" "$INSTDIR"
  WriteRegStr HKLM "${REGKEY}" "UninstallString" '"$INSTDIR\Uninstall.exe"'
  WriteRegDWORD HKLM "${REGKEY}" "NoModify" 1
  WriteRegDWORD HKLM "${REGKEY}" "NoRepair" 1
  WriteRegDWORD HKLM "${REGKEY}" "EstimatedSize" 40000
  CreateDirectory "$SMPROGRAMS\AERIXIS"
  CreateShortcut "$SMPROGRAMS\AERIXIS\${APPNAME}.lnk" "$INSTDIR\python\pythonw.exe" '"$INSTDIR\AERIXIS.pyw"' "$INSTDIR\aerixis.ico" 0
  CreateShortcut "$SMPROGRAMS\AERIXIS\Uninstall ${APPNAME}.lnk" "$INSTDIR\Uninstall.exe"
  CreateDirectory "$APPDATA\AERIXIS"
SectionEnd

Section "Desktop icon" SecDesktop
  SetShellVarContext current
  CreateShortcut "$DESKTOP\${APPNAME}.lnk" "$INSTDIR\python\pythonw.exe" '"$INSTDIR\AERIXIS.pyw"' "$INSTDIR\aerixis.ico" 0
SectionEnd

Section /o "AI Copilot - offline chat model (download, about 2.5 GB)" SecCopilot
  SetShellVarContext current
  DetailPrint "Downloading the AI Copilot (chat runtime + Qwen3-4B model). This can take a while."
  nsExec::ExecToLog '"$INSTDIR\python\python.exe" "$INSTDIR\installer\fetch_copilot.py" --platform windows --dest "$LOCALAPPDATA\AERIXIS\llm"'
  Pop $0
  ${If} $0 == "0"
    StrCpy $Copilot "true"
  ${Else}
    StrCpy $Copilot "false"
    MessageBox MB_ICONEXCLAMATION|MB_OK "The AI Copilot could not be downloaded (no internet?). The ground station works without it; run this installer again later to add it."
  ${EndIf}
SectionEnd

SectionGroup "Simulation (needs Linux)" SecSimGroup
  Section /o "Light simulator - PX4 SIH" SecSimLight
  SectionEnd
  Section /o "3D simulator - Gazebo" SecSim3D
  SectionEnd
SectionGroupEnd

Section "-components" SecWrite
  ; What is installed for this user (read by the ground station: Settings -> Components).
  SetShellVarContext current
  ${If} $Copilot == ""
    StrCpy $Copilot "false"
  ${EndIf}
  FileOpen $1 "$APPDATA\AERIXIS\components.json" w
  FileWrite $1 '{$\r$\n  "components": {"copilot": $Copilot, "sim_light": false, "sim_3d": false},$\r$\n'
  FileWrite $1 '  "install": {"prefix": "$INSTDIR", "version": "${VERSION}", "by": "Windows installer"}$\r$\n}$\r$\n'
  FileClose $1
SectionEnd

!insertmacro MUI_FUNCTION_DESCRIPTION_BEGIN
  !insertmacro MUI_DESCRIPTION_TEXT ${SecGCS} "Missions, maps, drone status, upload and start, diagnosis in plain words. Always installed."
  !insertmacro MUI_DESCRIPTION_TEXT ${SecDesktop} "An AERIXIS Mission Control icon on your desktop."
  !insertmacro MUI_DESCRIPTION_TEXT ${SecCopilot} "Chat that plans missions and runs the GCS, in any language, offline. Downloaded during installation (about 2.5 GB, checked)."
  !insertmacro MUI_DESCRIPTION_TEXT ${SecSimGroup} "Not available on Windows: the simulated drones run PX4 SITL and the AERIXIS onboard software, which need Linux (WSL2 support is planned). Use the Linux version to simulate."
  !insertmacro MUI_DESCRIPTION_TEXT ${SecSimLight} "Not available on Windows (needs Linux)."
  !insertmacro MUI_DESCRIPTION_TEXT ${SecSim3D} "Not available on Windows (needs Linux and a strong graphics card)."
!insertmacro MUI_FUNCTION_DESCRIPTION_END

Function .onInit
  ${IfNot} ${RunningX64}
    MessageBox MB_ICONSTOP "${APPNAME} needs 64-bit Windows 10 or 11."
    Abort
  ${EndIf}
  SetRegView 64
  ; Simulators: shown so users know they exist, greyed out on Windows.
  SectionSetFlags ${SecSimLight} ${SF_RO}
  SectionSetFlags ${SecSim3D} ${SF_RO}
  SectionSetFlags ${SecSimGroup} ${SF_RO}
FunctionEnd

Function LaunchApp
  ExecShell "" "$INSTDIR\python\pythonw.exe" '"$INSTDIR\AERIXIS.pyw"'
FunctionEnd

Section "Uninstall"
  SetShellVarContext current
  SetRegView 64
  ; Stop a running ground station (pythonw.exe from this folder).
  nsExec::Exec 'powershell -NoProfile -Command "Get-CimInstance Win32_Process -Filter \"Name=''pythonw.exe''\" | Where-Object { $$_.CommandLine -like ''*$INSTDIR*'' } | ForEach-Object { Stop-Process -Id $$_.ProcessId -Force }"'
  Delete "$DESKTOP\${APPNAME}.lnk"
  RMDir /r "$SMPROGRAMS\AERIXIS"
  RMDir /r "$INSTDIR"
  DeleteRegKey HKLM "${REGKEY}"
  DeleteRegKey HKLM "Software\AERIXIS\MissionControl"
  ${If} ${FileExists} "$LOCALAPPDATA\AERIXIS\llm\*.*"
    MessageBox MB_YESNO|MB_ICONQUESTION "Also delete the downloaded AI Copilot model (about 2.5 GB)?" IDNO keep_model
      RMDir /r "$LOCALAPPDATA\AERIXIS\llm"
    keep_model:
  ${EndIf}
  ; Settings and drone lists in %APPDATA%\AERIXIS are kept (a reinstall finds them).
SectionEnd
