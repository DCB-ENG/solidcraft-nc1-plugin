param(
    [string]$Cargo = 'cargo',
    [string]$SolidCraftCli = 'solidcraft-cli',
    [string]$WasmMetaDce = 'wasm-metadce',
    [string]$WasmTools = 'wasm-tools',
    [string]$OutputDirectory = (Join-Path $PSScriptRoot 'dist'),
    [switch]$Offline
)

$ErrorActionPreference = 'Stop'
$source = Join-Path $PSScriptRoot 'converter/plugin'
$out = (New-Item -ItemType Directory -Force -Path $OutputDirectory).FullName
$target = Join-Path $out 'cargo'
$stage = Join-Path $out ([guid]::NewGuid().ToString('N'))
$package = (New-Item -ItemType Directory -Force -Path (Join-Path $stage 'solidcraft-dstv')).FullName

$cargoArgs = @('build', '--locked', '--release', '--target', 'wasm32-unknown-unknown',
    '--target-dir', $target, '--manifest-path', (Join-Path $source 'Cargo.toml'))
if ($Offline) { $cargoArgs += '--offline' }
& $Cargo @cargoArgs
if ($LASTEXITCODE -ne 0) { throw 'Plugin compilation failed.' }

$raw = Join-Path $target 'wasm32-unknown-unknown/release/solidcraft_dstv_plugin.wasm'
$guest = Join-Path $stage 'guest.wasm'
$world = Join-Path $source 'synchronous-adapter.wat'
& $WasmMetaDce $raw --disable-compact-imports -f (Join-Path $source 'exports.json') -o $guest > (Join-Path $stage 'reachability.log')
if ($LASTEXITCODE -ne 0) { throw 'Component dead-code elimination failed.' }
& $WasmTools component new $guest --adapt "__wbindgen_placeholder__=$world" -o (Join-Path $package 'converter.wasm')
if ($LASTEXITCODE -ne 0) { throw 'Component linking failed.' }

$compiler = Join-Path $env:WINDIR 'Microsoft.NET/Framework64/v4.0.30319/csc.exe'
$browse = (New-Item -ItemType Directory -Path (Join-Path $package 'browse')).FullName
& $compiler /nologo /target:winexe "/out:$browse/BrowseNC1.exe" /reference:System.Windows.Forms.dll `
    /reference:System.Web.Extensions.dll (Join-Path $PSScriptRoot 'converter/browse/Nc1Browse.cs')
if ($LASTEXITCODE -ne 0) { throw 'The Windows browse launcher failed to compile.' }

foreach ($item in 'plugin.json', 'icons', 'notices') {
    Copy-Item -LiteralPath (Join-Path $source "package/$item") -Destination $package -Recurse
}
Copy-Item -LiteralPath (Join-Path $source 'tests') -Destination $package -Recurse
foreach ($name in 'README.md', 'LICENSE', 'SOURCE-NOTICE.md') {
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot $name) -Destination $package
}
foreach ($name in 'LICENSE-MIT', 'LICENSE-APACHE', 'NOTICE', 'THIRD-PARTY-LICENSES.txt') {
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot "native/solidcraft/$name") -Destination (Join-Path $package 'notices')
}

$manifest = Get-Content -Raw -LiteralPath (Join-Path $package 'plugin.json') | ConvertFrom-Json
$packageFile = Join-Path $stage "SolidCraft_DSTV_Plugin_v$($manifest.version).zip"
Compress-Archive -Path "$package/*" -DestinationPath $packageFile
& $SolidCraftCli plugin check $packageFile
if ($LASTEXITCODE -ne 0) { throw 'SolidCraft plugin package check failed.' }
& $SolidCraftCli plugin test $packageFile --require-cases
if ($LASTEXITCODE -ne 0) { throw 'SolidCraft plugin tests failed.' }
$releaseFile = Join-Path $out (Split-Path $packageFile -Leaf)
Copy-Item -LiteralPath $packageFile -Destination $releaseFile -Force
Write-Output $releaseFile
