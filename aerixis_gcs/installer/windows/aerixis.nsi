; AERIXIS Mission Control - Windows installer (NSIS 3, Modern UI 2). 2026-11-12, updates and firewall 2026-12-24.
; Built by tools/build_windows.sh:
;   makensis -DVERSION=1.5.0 -DVERSION4=1.5.0.65535 -DSTAGE=<staged files> -DSIZE_KB=<size> -DOUTFILE=<exe> aerixis.nsi
;
; Pages: Welcome -> Licence -> Components -> Folder -> Install -> Finish (start now).
; Components: Ground station (required), Desktop icon, AI Copilot (downloaded, ~2.5 GB),
;             Light / 3D simulator (shown, not available on Windows: they need Linux).
; Command line:  /S          installs without any window
;                /UPDATE=1   from the program's Updates page: closes the running ground station, shows the progress only,
;                            keeps every choice made before, and opens the ground station again
; Settings stay in %APPDATA%\AERIXIS when uninstalling; the chat model can be kept or removed.

Unicode True
!include "MUI2.nsh"
!include "LogicLib.nsh"
!include "Sections.nsh"
!include "FileFunc.nsh"
!include "x64.nsh"

!ifndef VERSION
  !define VERSION "0.0.0"
!endif
!ifndef VERSION4
  !define VERSION4 "0.0.0.0"
!endif
!ifndef SIZE_KB
  !define SIZE_KB 40000
!endif
!define APPNAME "AERIXIS Mission Control"
!define REGKEY "Software\Microsoft\Windows\CurrentVersion\Uninstall\AERIXIS-Mission-Control"

Name "${APPNAME} ${VERSION}"
OutFile "${OUTFILE}"
InstallDir "$PROGRAMFILES64\AERIXIS Mission Control"
RequestExecutionLevel admin
SetCompressor /SOLID lzma
BrandingText "AERIXIS Mission Control ${VERSION}"
VIProductVersion "${VERSION4}"
VIAddVersionKey "ProductName" "${APPNAME}"
VIAddVersionKey "ProductVersion" "${VERSION}"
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
!define MUI_WELCOMEPAGE_TEXT "This installs the AERIXIS ground station: plan rescue missions on a map, upload them to the drones and follow them live.$\r$\n$\r$\nIt also allows the drones' data through Windows Firewall, for this program only and from private networks only. The firewall stays on.$\r$\n$\r$\nYou can add the offline AI Copilot on the next pages.$\r$\n$\r$\nClick Next to continue."
!define MUI_FINISHPAGE_RUN
!define MUI_FINISHPAGE_RUN_TEXT "Start ${APPNAME} now"
!define MUI_FINISHPAGE_RUN_FUNCTION OpenProgram
!define MUI_FINISHPAGE_LINK "Installation guide and safety notes"
!define MUI_FINISHPAGE_LINK_LOCATION "$INSTDIR\INSTALL.txt"

!define MUI_PAGE_CUSTOMFUNCTION_PRE NotInUpdate
!insertmacro MUI_PAGE_WELCOME
!define MUI_PAGE_CUSTOMFUNCTION_PRE NotInUpdate
!insertmacro MUI_PAGE_LICENSE "${STAGE}\LICENCE.txt"
!define MUI_PAGE_CUSTOMFUNCTION_PRE NotInUpdate
!insertmacro MUI_PAGE_COMPONENTS
!define MUI_PAGE_CUSTOMFUNCTION_PRE NotInUpdate
!insertmacro MUI_PAGE_DIRECTORY
!insertmacro MUI_PAGE_INSTFILES
!define MUI_PAGE_CUSTOMFUNCTION_PRE NotInUpdate
!insertmacro MUI_PAGE_FINISH
!insertmacro MUI_UNPAGE_CONFIRM
!insertmacro MUI_UNPAGE_INSTFILES
!insertmacro MUI_LANGUAGE "English"

Var Copilot
Var Update

Section "Ground station (required)" SecGCS
  SectionIn RO
  SetShellVarContext current
  SetOutPath "$INSTDIR"
  ${If} ${FileExists} "$INSTDIR\python\python.exe"
    ; Its files are locked while it runs, and a part that the new version no longer has must not stay behind.
    ; Nothing of the user is in these folders: settings are in %APPDATA%\AERIXIS, mission records in the user's folder.
    DetailPrint "Closing the running ground station"
    InitPluginsDir
    File "/oname=$PLUGINSDIR\windows_setup.py" "${STAGE}\installer\windows_setup.py"
    nsExec::ExecToLog '"$INSTDIR\python\python.exe" "$PLUGINSDIR\windows_setup.py" stop "$INSTDIR"'
    Pop $0
    RMDir /r "$INSTDIR\gcs"
    RMDir /r "$INSTDIR\lib"
    RMDir /r "$INSTDIR\installer"
  ${EndIf}
  ClearErrors
  File /r "${STAGE}\*.*"
  ${If} ${Errors}
    SetErrorLevel 2
    MessageBox MB_ICONSTOP|MB_OK "Some files could not be written. Close ${APPNAME}, then run this installer again." /SD IDOK
    Abort "Some files could not be written"
  ${EndIf}
  WriteUninstaller "$INSTDIR\Uninstall.exe"
  WriteRegStr HKLM "Software\AERIXIS\MissionControl" "InstallDir" "$INSTDIR"
  WriteRegStr HKLM "${REGKEY}" "DisplayName" "${APPNAME}"
  WriteRegStr HKLM "${REGKEY}" "DisplayVersion" "${VERSION}"
  WriteRegStr HKLM "${REGKEY}" "Publisher" "AERIXIS"
  WriteRegStr HKLM "${REGKEY}" "DisplayIcon" "$INSTDIR\aerixis.ico"
  WriteRegStr HKLM "${REGKEY}" "InstallLocation" "$INSTDIR"
  WriteRegStr HKLM "${REGKEY}" "UninstallString" '"$INSTDIR\Uninstall.exe"'
  WriteRegStr HKLM "${REGKEY}" "QuietUninstallString" '"$INSTDIR\Uninstall.exe" /S'
  WriteRegDWORD HKLM "${REGKEY}" "NoModify" 1
  WriteRegDWORD HKLM "${REGKEY}" "NoRepair" 1
  WriteRegDWORD HKLM "${REGKEY}" "EstimatedSize" ${SIZE_KB}
  CreateDirectory "$SMPROGRAMS\AERIXIS"
  CreateShortcut "$SMPROGRAMS\AERIXIS\${APPNAME}.lnk" "$INSTDIR\python\pythonw.exe" '-X utf8 "$INSTDIR\AERIXIS.pyw"' "$INSTDIR\aerixis.ico" 0
  CreateShortcut "$SMPROGRAMS\AERIXIS\Uninstall ${APPNAME}.lnk" "$INSTDIR\Uninstall.exe"
  CreateDirectory "$APPDATA\AERIXIS"
  ; Windows drops the drones' data unless a rule lets it in. Until 1.4.5 the rule ended at the own subnet, so a drone
  ; behind a router or an MK15 never arrived. installer\windows_setup.py says exactly what is allowed.
  DetailPrint "Allowing the drones' data through Windows Firewall (this program only, private networks only)"
  nsExec::ExecToLog '"$INSTDIR\python\python.exe" "$INSTDIR\installer\windows_setup.py" allow'
  Pop $0
  ${If} $0 != "0"
    MessageBox MB_ICONEXCLAMATION|MB_OK "Windows Firewall could not be set up ($0). Open Settings > Security in ${APPNAME} and press 'Allow it', or ask the person who looks after this computer." /SD IDOK
  ${EndIf}
SectionEnd

Section "Desktop icon" SecDesktop
  SetShellVarContext current
  CreateShortcut "$DESKTOP\${APPNAME}.lnk" "$INSTDIR\python\pythonw.exe" '-X utf8 "$INSTDIR\AERIXIS.pyw"' "$INSTDIR\aerixis.ico" 0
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
    MessageBox MB_ICONEXCLAMATION|MB_OK "The AI Copilot could not be downloaded (no internet?). The ground station works without it; run this installer again later to add it." /SD IDOK
  ${EndIf}
SectionEnd

SectionGroup "Simulation (needs Linux)" SecSimGroup
  Section /o "Light simulator - PX4 SIH" SecSimLight
  SectionEnd
  Section /o "3D simulator - Gazebo" SecSim3D
  SectionEnd
SectionGroupEnd

Section "-components" SecWrite
  ; What is installed for this user (read by the ground station: Settings -> Components). An update, or running the
  ; installer again without the Copilot, leaves the choices made before as they are.
  SetShellVarContext current
  ${If} $Copilot == ""
    StrCpy $Copilot "false"
  ${EndIf}
  ${If} $Copilot == "true"
  ${OrIfNot} ${FileExists} "$APPDATA\AERIXIS\components.json"
    FileOpen $1 "$APPDATA\AERIXIS\components.json" w
    FileWrite $1 '{$\r$\n  "components": {"copilot": $Copilot, "sim_light": false, "sim_3d": false},$\r$\n'
    FileWrite $1 '  "install": {"version": "${VERSION}", "by": "Windows installer"}$\r$\n}$\r$\n'
    FileClose $1
  ${EndIf}
  ${If} $Update == "1"
    SetAutoClose true
  ${EndIf}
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
    MessageBox MB_ICONSTOP "${APPNAME} needs 64-bit Windows 10 or 11." /SD IDOK
    Abort
  ${EndIf}
  SetRegView 64
  ; The folder chosen the last time (unless /D=... names another one).
  ReadRegStr $0 HKLM "Software\AERIXIS\MissionControl" "InstallDir"
  ${If} $0 != ""
  ${AndIf} $INSTDIR == "$PROGRAMFILES64\AERIXIS Mission Control"
    StrCpy $INSTDIR $0
  ${EndIf}
  ${GetParameters} $0
  ClearErrors
  ${GetOptions} $0 "/UPDATE=" $Update
  ${If} ${Errors}
    StrCpy $Update ""
  ${EndIf}
  ${If} $Update == "1"
    !insertmacro UnselectSection ${SecDesktop}
    !insertmacro UnselectSection ${SecCopilot}
  ${EndIf}
  ; Simulators: shown so users know they exist, greyed out on Windows.
  SectionSetFlags ${SecSimLight} ${SF_RO}
  SectionSetFlags ${SecSim3D} ${SF_RO}
  SectionSetFlags ${SecSimGroup} ${SF_RO}
FunctionEnd

Function NotInUpdate
  ${If} $Update == "1"
    Abort                          ; skips this page
  ${EndIf}
FunctionEnd

Function OpenProgram
  ; This installer runs as administrator. Explorer opens the program with the user's normal rights instead.
  SetShellVarContext current
  Exec '"$WINDIR\explorer.exe" "$SMPROGRAMS\AERIXIS\${APPNAME}.lnk"'
FunctionEnd

Function .onInstSuccess
  ${If} $Update == "1"
    Call OpenProgram
  ${EndIf}
FunctionEnd

Function un.onInit
  SetRegView 64
FunctionEnd

Section "Uninstall"
  SetShellVarContext current
  SetRegView 64
  nsExec::ExecToLog '"$INSTDIR\python\python.exe" "$INSTDIR\installer\windows_setup.py" remove'
  Pop $0
  nsExec::ExecToLog '"$INSTDIR\python\python.exe" "$INSTDIR\installer\windows_setup.py" stop "$INSTDIR"'
  Pop $0
  Delete "$DESKTOP\${APPNAME}.lnk"
  RMDir /r "$SMPROGRAMS\AERIXIS"
  RMDir /r "$INSTDIR\gcs"
  RMDir /r "$INSTDIR\lib"
  RMDir /r "$INSTDIR\installer"
  RMDir /r "$INSTDIR\licences"
  RMDir /r "$INSTDIR\python"
  Delete "$INSTDIR\AERIXIS.pyw"
  Delete "$INSTDIR\aerixis.ico"
  Delete "$INSTDIR\header.bmp"
  Delete "$INSTDIR\wizard.bmp"
  Delete "$INSTDIR\INSTALL.txt"
  Delete "$INSTDIR\LICENCE.txt"
  Delete "$INSTDIR\Uninstall.exe"
  RMDir "$INSTDIR"                 ; only when empty: a folder the user chose may hold other things
  RMDir /r "$LOCALAPPDATA\AERIXIS\updates"
  DeleteRegKey HKLM "${REGKEY}"
  DeleteRegKey HKLM "Software\AERIXIS\MissionControl"
  ${If} ${FileExists} "$LOCALAPPDATA\AERIXIS\llm\*.*"
    MessageBox MB_YESNO|MB_ICONQUESTION "Also delete the downloaded AI Copilot model (about 2.5 GB)?" /SD IDNO IDNO keep_model
      RMDir /r "$LOCALAPPDATA\AERIXIS\llm"
    keep_model:
  ${EndIf}
  ; Settings and drone lists in %APPDATA%\AERIXIS are kept (a reinstall finds them).
SectionEnd
