#define AppName      "Weft Workbench"
#define AppPublisher "Syntalos Project"
#define AppURL       "https://github.com/syntalos/weft"
#define AppExeName   "weft-workbench.exe"
; These can be overridden from the command line: /DAppVersion=... /DDeployDir=...
#ifndef AppVersion
  #define AppVersion "0.1.0"
#endif
#ifndef AppVersionNumeric
  #define AppVersionNumeric "0.1.0"
#endif
#ifndef DeployDir
  #define DeployDir "..\win64-deploy\Weft-" + AppVersion
#endif

[Setup]
AppId={{36E7532D-DAF8-4074-8C46-375ED66180A4}}
AppName={#AppName}
AppVersion={#AppVersion}
AppVerName={#AppName} {#AppVersion}
AppPublisher={#AppPublisher}
AppPublisherURL={#AppURL}
AppSupportURL={#AppURL}
AppUpdatesURL={#AppURL}/releases

; Installer exe metadata
VersionInfoVersion={#AppVersionNumeric}
VersionInfoDescription={#AppName} Installer
VersionInfoCompany={#AppPublisher}
VersionInfoCopyright=Copyright (C) 2026 {#AppPublisher}

DefaultDirName={autopf}\Weft
DefaultGroupName=Weft
; the shortcuts go to the top level of the Start menu
DisableProgramGroupPage=yes
; Ask for admin rights only when installing system-wide; allows per-user installs too
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=dialog

LicenseFile={#DeployDir}\LICENSE.txt

OutputDir=output
OutputBaseFilename=Weft-{#AppVersion}_Setup_win64
SetupIconFile={#DeployDir}\share\icons\weft-workbench.ico
UninstallDisplayIcon={app}\bin\{#AppExeName}

Compression=lzma2/ultra64
SolidCompression=yes
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
WizardStyle=modern
; Require Windows 10 or later (Qt 6 minimum)
MinVersion=10.0
; Offer to close any running instance before installing/uninstalling
CloseApplications=yes
CloseApplicationsFilter={#AppExeName}
RestartApplications=yes

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"; Flags: unchecked

[InstallDelete]
; Remove the entire deployed tree before installing so that upgrading
; over an existing version leaves no stale files from the previous release.
Type: filesandordirs; Name: "{app}\bin"
Type: filesandordirs; Name: "{app}\share"
Type: filesandordirs; Name: "{app}\firmware"

[Files]
Source: "{#DeployDir}\bin\{#AppExeName}"; DestDir: "{app}\bin"; Flags: ignoreversion
Source: "{#DeployDir}\*"; DestDir: "{app}"; Flags: recursesubdirs createallsubdirs ignoreversion; Excludes: "bin\{#AppExeName},LICENSE.txt"
Source: "{#DeployDir}\LICENSE.txt"; DestDir: "{app}"; Flags: ignoreversion

[Icons]
Name: "{autoprograms}\{#AppName}"; Filename: "{app}\bin\{#AppExeName}"
Name: "{autoprograms}\Weft Firmware Images"; Filename: "{app}\firmware"
Name: "{autodesktop}\{#AppName}"; Filename: "{app}\bin\{#AppExeName}"; Tasks: desktopicon

[Run]
Filename: "{app}\bin\{#AppExeName}"; Description: "{cm:LaunchProgram,{#AppName}}"; Flags: nowait postinstall skipifsilent
