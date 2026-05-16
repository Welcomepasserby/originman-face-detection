param(
    [string]$HostName = "192.168.127.10",

    [string]$User = "root",
    [string]$Workspace = "/userdata/dev_ws",
    [switch]$Build
)

$ErrorActionPreference = "Stop"

$PackageName = "face_detection"
$RootDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$Archive = Join-Path $env:TEMP "$PackageName.tar.gz"
$RemoteArchive = "/tmp/$PackageName.tar.gz"
$Remote = "$User@$HostName"
$RemoteSrc = "$Workspace/src"
$RemotePkg = "$RemoteSrc/$PackageName"

Write-Host "Packaging $PackageName..."
if (Test-Path $Archive) {
    Remove-Item -LiteralPath $Archive -Force
}

Push-Location $RootDir
try {
    tar `
        --exclude="./__pycache__" `
        --exclude="./*/__pycache__" `
        --exclude="./*.pyc" `
        --exclude="./build" `
        --exclude="./install" `
        --exclude="./log" `
        -czf $Archive .
}
finally {
    Pop-Location
}

Write-Host "Preparing remote workspace on $Remote..."
ssh $Remote "mkdir -p $RemoteSrc && rm -rf $RemotePkg && mkdir -p $RemotePkg"

Write-Host "Copying package archive..."
scp $Archive "${Remote}:${RemoteArchive}"

Write-Host "Extracting package on RDK..."
ssh $Remote "tar -xzf $RemoteArchive -C $RemotePkg && rm -f $RemoteArchive"

if ($Build) {
    Write-Host "Building package on RDK..."
    ssh $Remote "bash -lc 'source /opt/tros/humble/setup.bash && cd $Workspace && colcon build --packages-select $PackageName'"
}

Write-Host ""
Write-Host "Done."
Write-Host "On RDK, run:"
Write-Host "  source /opt/tros/humble/setup.bash"
Write-Host "  cd $Workspace"
Write-Host "  colcon build --packages-select $PackageName"
Write-Host "  source install/setup.bash"
Write-Host "  ros2 launch $PackageName face_tracking.launch.py"
