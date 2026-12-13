param(
    [switch]$HostTests,
    [string]$Sdk = $env:TRAIL_SDK,
    [string]$Toolchain = $env:TRAIL_ARM_BIN,
    [string]$Out,
    [string]$Target = 'all',
    [string]$SmlInclude = $env:TRAIL_SML_INCLUDE,
    [string]$Kernel = $env:TRAIL_FREERTOS
)
$ErrorActionPreference = 'Stop'
function Invoke-Checked([string]$Program, [string[]]$Arguments) {
    & $Program @Arguments
    if ($LASTEXITCODE) { throw "$Program failed: $LASTEXITCODE" }
}
$kind = if ($HostTests) { 'host' } else { 'arm' }
if (!$Out) { $Out = Join-Path $PSScriptRoot "build/$kind" }
$cache = Join-Path $Out 'CMakeCache.txt'
if (Test-Path -LiteralPath $cache) {
    $armCache = Select-String -LiteralPath $cache -Pattern '^CMAKE_TOOLCHAIN_FILE:.*[/\\]arm\.cmake$' -Quiet
    if ($armCache -eq [bool]$HostTests) { throw "Use a separate -Out directory for $kind" }
}
$options = @('-S', $PSScriptRoot, '-B', $Out, '-G', 'Ninja', '-DCMAKE_BUILD_TYPE=Release')
# Always pass the option, including an empty value to clear a previous configuration.
if ($SmlInclude) { $SmlInclude = (Resolve-Path -LiteralPath $SmlInclude).Path }
$options += "-DTRAIL_SML_INCLUDE:PATH=$SmlInclude"
if ($Kernel) { $Kernel = (Resolve-Path -LiteralPath $Kernel).Path }
$options += "-DTRAIL_FREERTOS:PATH=$Kernel"
if (!$HostTests) {
    if (!$Sdk) { throw 'Set TRAIL_SDK or pass -Sdk. See docs/hardware.md.' }
    $options += "-DTRAIL_SDK:PATH=$((Resolve-Path -LiteralPath $Sdk).Path)"
    if (!(Test-Path -LiteralPath $cache)) { $options += "-DCMAKE_TOOLCHAIN_FILE:FILEPATH=$PSScriptRoot/cmake/arm.cmake" }
    if ($Toolchain) { $env:TRAIL_ARM_BIN = (Resolve-Path -LiteralPath $Toolchain).Path }
}
Invoke-Checked cmake $options
Invoke-Checked cmake @('--build', $Out, '--target', $Target)
if ($HostTests) { Invoke-Checked ctest @('--test-dir', $Out, '--output-on-failure') }
