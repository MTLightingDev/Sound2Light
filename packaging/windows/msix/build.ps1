# Creates the MSIX package for the Microsoft Store from the folder made by the "package_app" target.
# The package is not signed, the Store does that. Increase the version for every submission (the last part has to be 0).
param(
    [string]$Version = '1.0.4.0',
    [string]$PackageDir = "$PSScriptRoot\..\..\..\cmake-build-release\package"
)
$ErrorActionPreference = 'Stop'
if ($Version -notmatch '^[1-9]\d*\.\d+\.\d+\.0$') { throw "Not a valid Store version: $Version" }
$PackageDir = (Resolve-Path $PackageDir).Path
$repo = (Resolve-Path "$PSScriptRoot\..\..\..").Path
$app = Join-Path $PackageDir 'Sound2Light'
if (-not (Test-Path "$app\Sound2Light.exe")) { throw "Build the package_app target first, not found: $app" }
$sdk = Get-ChildItem "${env:ProgramFiles(x86)}\Windows Kits\10\bin\10.*\x64\makeappx.exe" | Sort-Object { [version]$_.Directory.Parent.Name } | Select-Object -Last 1
if (-not $sdk) { throw 'Windows SDK not found' }
$sdk = $sdk.DirectoryName

$layout = Join-Path $PackageDir 'msix-layout'
if (Test-Path $layout) { Remove-Item $layout -Recurse -Force }
Copy-Item $app $layout -Recurse
Copy-Item "$repo\LICENSE.txt" "$layout\LICENSE.txt"
Copy-Item "$repo\src\LICENSE.txt" "$layout\LICENSE-source.txt"
$manifest = [IO.File]::ReadAllText("$PSScriptRoot\AppxManifest.xml").Replace('@VERSION@', $Version)
[IO.File]::WriteAllText("$layout\AppxManifest.xml", $manifest)

# Images, all made from the app icon. icon.png has the margin of macOS icons, which is cut off here:
Add-Type -AssemblyName System.Drawing
$assets = (New-Item -ItemType Directory "$layout\Assets").FullName
$icon = [Drawing.Image]::FromFile("$repo\src\images\icons\icon.png")
$crop = New-Object Drawing.RectangleF ($icon.Width * 100 / 1024), ($icon.Height * 100 / 1024), ($icon.Width * 824 / 1024), ($icon.Height * 824 / 1024)
function Save-Image([string]$name, [int]$size, [double]$fill = 1) {
    $bmp = New-Object Drawing.Bitmap $size, $size
    $g = [Drawing.Graphics]::FromImage($bmp)
    $g.InterpolationMode = 'HighQualityBicubic'; $g.PixelOffsetMode = 'HighQuality'
    $w = $size * $fill; $o = ($size - $w) / 2
    $g.DrawImage($icon, (New-Object Drawing.RectangleF $o, $o, $w, $w), $crop, 'Pixel')
    $g.Dispose(); $bmp.Save("$assets\$name.png", 'Png'); $bmp.Dispose()
}
foreach ($scale in 100, 200) {
    Save-Image "StoreLogo.scale-$scale" (50 * $scale / 100)
    Save-Image "Square44x44Logo.scale-$scale" (44 * $scale / 100)
    Save-Image "Square150x150Logo.scale-$scale" (150 * $scale / 100) 0.66
}
foreach ($size in 16, 24, 32, 48, 256) {
    foreach ($suffix in '', '_altform-unplated', '_altform-lightunplated') { Save-Image "Square44x44Logo.targetsize-$size$suffix" $size }
}
$icon.Dispose()

# Index of the images:
$config = Join-Path $PackageDir 'priconfig.xml'
& "$sdk\makepri.exe" createconfig /cf $config /dq en-US /o | Out-Null
if ($LASTEXITCODE) { throw 'makepri createconfig failed' }
# keep everything in one resources.pri:
$xml = New-Object Xml.XmlDocument; $xml.Load($config)
$split = $xml.SelectSingleNode('//packaging'); if ($split) { [void]$split.ParentNode.RemoveChild($split) }
$xml.Save($config)
& "$sdk\makepri.exe" new /pr $layout /cf $config /mn "$layout\AppxManifest.xml" /of "$layout\resources.pri" /o | Out-Null
if ($LASTEXITCODE) { throw 'makepri new failed' }
Remove-Item $config

$msix = Join-Path $PackageDir "Sound2Light_${Version}_x64.msix"
& "$sdk\makeappx.exe" pack /d $layout /p $msix /o | Select-Object -Last 3
if ($LASTEXITCODE) { throw 'makeappx failed' }
"Created $msix"
