param(
    [Parameter(Mandatory)][string]$Image,
    [Parameter(Mandatory)][ValidateRange(3.0,3.6)][double]$MeasuredVolts,
    [Parameter(Mandatory)][switch]$WheelsRaised,
    [string]$OpenOcd = 'openocd'
)
$ErrorActionPreference = 'Stop'
if (!$WheelsRaised) { throw 'Raise the wheels before programming' }
$file = (Resolve-Path -LiteralPath $Image).Path.Replace('\','/')
if ($file -notmatch '\.elf$' -or $file -match '[{}\r\n]') { throw 'Expected a local ELF image' }
& $OpenOcd -f interface/stlink.cfg -f target/stm32f1x.cfg -c "program {$file} verify reset exit"
if ($LASTEXITCODE) { throw 'Programming or verification failed' }
Write-Host 'Check heartbeat, display and diagnostic flags after reset.'
