# Compute-server setup (Windows): CalculiX for Windows + Gmsh, pinned versions.
# Run in an elevated PowerShell. Installs into C:\vehicle-fea.
$ErrorActionPreference = "Stop"
$Prefix = "C:\vehicle-fea"
New-Item -ItemType Directory -Force -Path "$Prefix\bin", "$Prefix\src" | Out-Null
Set-Location "$Prefix\src"

Write-Host "== CalculiX for Windows (bConverged build, ccx + cgx)"
# Official CalculiX site links the Windows build from bConverged:
# http://www.bconverged.com/calculix  (CalculiX-2.24-win64.zip or similar)
# Download manually if the URL changes; keep the zip in this folder.
$ccxZip = Get-ChildItem -Filter "CalculiX*win*.zip" | Select-Object -First 1
if (-not $ccxZip) {
  Write-Host "Place the CalculiX Windows zip (from bconverged.com/calculix) in $Prefix\src and re-run."
  exit 1
}
Expand-Archive -Force $ccxZip.FullName -DestinationPath "$Prefix\calculix"
$ccx = Get-ChildItem -Recurse -Filter "ccx*.exe" "$Prefix\calculix" | Select-Object -First 1
Copy-Item $ccx.FullName "$Prefix\bin\ccx.exe"

Write-Host "== Gmsh (Windows 64-bit)"
$gmshZip = "gmsh-4.13.1-Windows64.zip"
if (-not (Test-Path $gmshZip)) {
  Invoke-WebRequest "https://gmsh.info/bin/Windows/$gmshZip" -OutFile $gmshZip
}
Expand-Archive -Force $gmshZip -DestinationPath "$Prefix\gmsh"
Copy-Item "$Prefix\gmsh\gmsh-4.13.1-Windows64\gmsh.exe" "$Prefix\bin\gmsh.exe"

Write-Host "== versions"
& "$Prefix\bin\gmsh.exe" --version

Write-Host "== validation + benchmark"
py "$PSScriptRoot\bench_ccx.py" --ccx "$Prefix\bin\ccx.exe" --threads 1,4,6,8,10

Write-Host "Done. Register the server as a Windows service once the Rust"
Write-Host "server binary exists (sc.exe create VehicleFEA binPath= ...)."
