$ErrorActionPreference = "Stop"

# Log only to stderr when attached to an interactive terminal (or forced via GODOTW_VERBOSE=1)
function log {
    param([string]$Message)
    $verbose = $env:GODOTW_VERBOSE -eq "1"
    $quiet = $env:GODOTW_QUIET -eq "1"
    # Check if stderr is redirected (PowerShell's closest native equivalent to bash's [ -t 2 ])
    $isTerminal = -not [Console]::IsErrorRedirected
    
    if ($verbose -or ($isTerminal -and -not $quiet)) {
        $Host.UI.WriteErrorLine("[godotw] $Message")
    }
}

function err {
    param([string]$Message)
    $Host.UI.WriteErrorLine("[godotw] Error: $Message")
}

# Locate properties file
$ScriptDir = $PSScriptRoot
$PropsFile = Join-Path $ScriptDir "godot-wrapper.properties"
$ProjectDir = Join-Path $ScriptDir "src"

if (-Not (Test-Path $PropsFile)) {
    err "godot-wrapper.properties not found in $ScriptDir"
    exit 1
}

# Parse properties
$Props = Get-Content $PropsFile | ConvertFrom-StringData
$Version = $Props.godot_version.Trim()
$Variant = $Props.variant.Trim()

# Setup cache & paths
$CacheDir = Join-Path $env:USERPROFILE ".godot-wrapper\godot\$Version\$Variant"
New-Item -ItemType Directory -Force -Path $CacheDir | Out-Null

# Determine executable name and zip name based on variant
if ($Variant -eq "mono") {
    # Mono zips extract into a subfolder containing the exe and GodotSharp/
    $BinName = "Godot_v${Version}-stable_mono_win64.exe"
    $ZipName = "Godot_v${Version}-stable_mono_win64.zip"
    $ExtractedFolder = "Godot_v${Version}-stable_mono_win64"
    $GodotExe = Join-Path $CacheDir "$ExtractedFolder\$BinName"
} else {
    # Standard zips extract the .exe directly
    $BinName = "Godot_v${Version}-stable_win64.exe"
    $ZipName = "Godot_v${Version}-stable_win64.exe.zip"
    $GodotExe = Join-Path $CacheDir $BinName
}

# Download if missing
if (-Not (Test-Path $GodotExe)) {
    log "Godot $Version ($Variant) not found in cache. Downloading..."
    $Url = "https://github.com/godotengine/godot/releases/download/${Version}-stable/${ZipName}"
    $ZipPath = Join-Path $CacheDir "godot_download.zip"

    # Download (show progress only if terminal, otherwise stay silent)
    if (-not [Console]::IsErrorRedirected) {
        Invoke-WebRequest -Uri $Url -OutFile $ZipPath
    } else {
        $ProgressPreference = 'SilentlyContinue'
        Invoke-WebRequest -Uri $Url -OutFile $ZipPath
        $ProgressPreference = 'Continue'
    }

    # Extract and cleanup
    Expand-Archive -Path $ZipPath -DestinationPath $CacheDir -Force
    Remove-Item $ZipPath

    log "Download complete."
}

# Create project if none
$ProjectGodotFile = Join-Path $ProjectDir "project.godot"
if (-Not (Test-Path $ProjectGodotFile)) {
    log "Initializing project in $ProjectDir..."
    New-Item -ItemType Directory -Force -Path $ProjectDir | Out-Null
    New-Item -ItemType File -Path $ProjectGodotFile -Force | Out-Null

    $InitArgs = @("--path", $ProjectDir, "--headless", "-e", "--quit")
    # Suppress output if not a terminal (equivalent to >/dev/null 2>&1 || true)
    if ([Console]::IsErrorRedirected) {
        & $GodotExe $InitArgs *> $null
    } else {
        & $GodotExe $InitArgs
    }
}

# Execute and pass all arguments
# Only inject --path if the caller didn't already specify --path, --version, or --help
$HasPathOrInfo = $false
foreach ($arg in $args) {
    if ($arg -match "^--path(=.*)?$" -or $arg -eq "--version" -or $arg -eq "--help" -or $arg -eq "-h") {
        $HasPathOrInfo = $true
        break
    }
}

if ($HasPathOrInfo) {
    & $GodotExe $args
} else {
    & $GodotExe --path $ProjectDir $args
}

exit $LASTEXITCODE