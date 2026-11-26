; krec's Windows installer (NSIS), built by host/krec/build.sh windows:
;   makensis -DVERSION=x.y.z -DEXE=path\to\krec.exe -DOUT=path\to\krec-x.y.z-windows-x86_64-setup.exe krec.nsi
; Installs krec.exe and its icon into Program Files, a Start menu entry, an optional desktop shortcut, the
; Add/Remove Programs entry, and (optionally) krec on the PATH for headless use (krec record --config ...).
; Uninstalling removes only what it installed: recordings and saved settings are left alone.

Unicode true
!include "MUI2.nsh"
!include "WinMessages.nsh"

!ifndef VERSION
  !define VERSION "0.0.0"
!endif
!define APP "krec"
!define PUBLISHER "kiwi-offload"
!define UNINST "Software\Microsoft\Windows\CurrentVersion\Uninstall\krec"

Name "${APP} ${VERSION}"
OutFile "${OUT}"
InstallDir "$PROGRAMFILES64\krec"
InstallDirRegKey HKLM "Software\krec" "InstallDir"
RequestExecutionLevel admin
SetCompressor /SOLID lzma
BrandingText "${APP} ${VERSION}"

!define MUI_ICON "icon.ico"
!define MUI_UNICON "icon.ico"
!define MUI_ABORTWARNING
!define MUI_FINISHPAGE_RUN "$INSTDIR\krec.exe"
!define MUI_FINISHPAGE_RUN_TEXT "Start krec"

!insertmacro MUI_PAGE_WELCOME
!insertmacro MUI_PAGE_COMPONENTS
!insertmacro MUI_PAGE_DIRECTORY
!insertmacro MUI_PAGE_INSTFILES
!insertmacro MUI_PAGE_FINISH
!insertmacro MUI_UNPAGE_CONFIRM
!insertmacro MUI_UNPAGE_INSTFILES
!insertmacro MUI_LANGUAGE "English"

VIProductVersion "${VERSION}.0"
VIAddVersionKey "ProductName" "${APP}"
VIAddVersionKey "FileDescription" "krec: KiwiSDR band recorder"
VIAddVersionKey "FileVersion" "${VERSION}"
VIAddVersionKey "ProductVersion" "${VERSION}"
VIAddVersionKey "CompanyName" "${PUBLISHER}"
VIAddVersionKey "LegalCopyright" "GPL-3.0-or-later"

Section "krec" SecMain
  SectionIn RO
  SetOutPath "$INSTDIR"
  File "/oname=krec.exe" "${EXE}"
  File "icon.ico"
  File "/oname=README.md" "..\README.md"
  ; the decoders' neural networks: Microsoft's ONNX Runtime and the Visual C++ runtime it needs (app-local)
  File "/oname=onnxruntime.dll" "${ORT}"
  File "..\ko-decode\third_party\onnxruntime\vcruntime\vcruntime140.dll"
  File "..\ko-decode\third_party\onnxruntime\vcruntime\vcruntime140_1.dll"
  File "..\ko-decode\third_party\onnxruntime\vcruntime\msvcp140.dll"
  File "..\ko-decode\third_party\onnxruntime\vcruntime\msvcp140_1.dll"
  CreateDirectory "$SMPROGRAMS\krec"
  CreateShortcut "$SMPROGRAMS\krec\krec.lnk" "$INSTDIR\krec.exe" "" "$INSTDIR\icon.ico"
  CreateShortcut "$SMPROGRAMS\krec\Uninstall krec.lnk" "$INSTDIR\uninstall.exe"
  WriteRegStr HKLM "Software\krec" "InstallDir" "$INSTDIR"
  WriteRegStr HKLM "${UNINST}" "DisplayName" "${APP}"
  WriteRegStr HKLM "${UNINST}" "DisplayVersion" "${VERSION}"
  WriteRegStr HKLM "${UNINST}" "Publisher" "${PUBLISHER}"
  WriteRegStr HKLM "${UNINST}" "DisplayIcon" "$INSTDIR\icon.ico"
  WriteRegStr HKLM "${UNINST}" "InstallLocation" "$INSTDIR"
  WriteRegStr HKLM "${UNINST}" "UninstallString" '"$INSTDIR\uninstall.exe"'
  WriteRegDWORD HKLM "${UNINST}" "NoModify" 1
  WriteRegDWORD HKLM "${UNINST}" "NoRepair" 1
  WriteUninstaller "$INSTDIR\uninstall.exe"
SectionEnd

Section "Desktop shortcut" SecDesktop
  CreateShortcut "$DESKTOP\krec.lnk" "$INSTDIR\krec.exe" "" "$INSTDIR\icon.ico"
SectionEnd

Section /o "Add krec to the PATH (headless use)" SecPath
  ReadRegStr $0 HKLM "SYSTEM\CurrentControlSet\Control\Session Manager\Environment" "Path"
  WriteRegExpandStr HKLM "SYSTEM\CurrentControlSet\Control\Session Manager\Environment" "Path" "$0;$INSTDIR"
  WriteRegDWORD HKLM "Software\krec" "OnPath" 1
  SendMessage ${HWND_BROADCAST} ${WM_WININICHANGE} 0 "STR:Environment" /TIMEOUT=5000
SectionEnd

LangString DESC_Main ${LANG_ENGLISH} "krec itself (needed)."
LangString DESC_Desktop ${LANG_ENGLISH} "A shortcut on the desktop."
LangString DESC_Path ${LANG_ENGLISH} "Lets a command prompt or a scheduled task run krec record without its full path."
!insertmacro MUI_FUNCTION_DESCRIPTION_BEGIN
  !insertmacro MUI_DESCRIPTION_TEXT ${SecMain} $(DESC_Main)
  !insertmacro MUI_DESCRIPTION_TEXT ${SecDesktop} $(DESC_Desktop)
  !insertmacro MUI_DESCRIPTION_TEXT ${SecPath} $(DESC_Path)
!insertmacro MUI_FUNCTION_DESCRIPTION_END

Section "Uninstall"
  ; (the PATH entry, if added: removed by rewriting PATH without ";$INSTDIR")
  ReadRegDWORD $1 HKLM "Software\krec" "OnPath"
  StrCmp $1 1 0 nopath
    ReadRegStr $0 HKLM "SYSTEM\CurrentControlSet\Control\Session Manager\Environment" "Path"
    Push $0
    Push ";$INSTDIR"
    Call un.RemoveFromString
    Pop $0
    WriteRegExpandStr HKLM "SYSTEM\CurrentControlSet\Control\Session Manager\Environment" "Path" "$0"
    SendMessage ${HWND_BROADCAST} ${WM_WININICHANGE} 0 "STR:Environment" /TIMEOUT=5000
  nopath:
  Delete "$INSTDIR\krec.exe"
  Delete "$INSTDIR\icon.ico"
  Delete "$INSTDIR\README.md"
  Delete "$INSTDIR\onnxruntime.dll"
  Delete "$INSTDIR\vcruntime140.dll"
  Delete "$INSTDIR\vcruntime140_1.dll"
  Delete "$INSTDIR\msvcp140.dll"
  Delete "$INSTDIR\msvcp140_1.dll"
  Delete "$INSTDIR\uninstall.exe"
  RMDir "$INSTDIR"
  Delete "$SMPROGRAMS\krec\krec.lnk"
  Delete "$SMPROGRAMS\krec\Uninstall krec.lnk"
  RMDir "$SMPROGRAMS\krec"
  Delete "$DESKTOP\krec.lnk"
  DeleteRegKey HKLM "${UNINST}"
  DeleteRegKey HKLM "Software\krec"
SectionEnd

; remove every occurrence of a substring: in: string, substring (on the stack); out: the result
Function un.RemoveFromString
  Exch $1 ; substring
  Exch
  Exch $0 ; string
  Push $2
  Push $3
  Push $4
  Push $5
  StrLen $3 $1
  StrCpy $5 ""
  loop:
    StrCmp $0 "" done
    StrCpy $2 $0 $3
    StrCmp $2 $1 skip
    StrCpy $4 $0 1
    StrCpy $5 "$5$4"
    StrCpy $0 $0 "" 1
    Goto loop
  skip:
    StrCpy $0 $0 "" $3
    Goto loop
  done:
  StrCpy $0 $5
  Pop $5
  Pop $4
  Pop $3
  Pop $2
  Pop $1
  Exch $0
FunctionEnd
