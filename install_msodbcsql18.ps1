param(
    [switch]$Quiet
)

$ErrorActionPreference = 'Stop'

function Test-SqlOdbcDriver {
    $paths = @(
        'HKLM:\SOFTWARE\ODBC\ODBCINST.INI\ODBC Drivers',
        'HKLM:\SOFTWARE\WOW6432Node\ODBC\ODBCINST.INI\ODBC Drivers'
    )
    foreach ($path in $paths) {
        if (Test-Path $path) {
            $props = Get-ItemProperty -Path $path
            foreach ($name in $props.PSObject.Properties.Name) {
                if ($name -match 'ODBC Driver (18|17|13) for SQL Server|SQL Server Native Client|^SQL Server$') {
                    return $true
                }
            }
        }
    }
    return $false
}

if (Test-SqlOdbcDriver) {
    Write-Host '[ODBC] SQL Server ODBC driver already installed.'
    exit 0
}

$arch = $env:PROCESSOR_ARCHITECTURE
if ($env:PROCESSOR_ARCHITEW6432) { $arch = $env:PROCESSOR_ARCHITEW6432 }
$link = switch ($arch.ToUpperInvariant()) {
    'AMD64' { 'https://go.microsoft.com/fwlink/?linkid=2378279' }
    'ARM64' { 'https://go.microsoft.com/fwlink/?linkid=2378647' }
    'X86'   { 'https://go.microsoft.com/fwlink/?linkid=2378646' }
    default { throw "Unsupported Windows architecture: $arch" }
}

$cache = Join-Path $env:TEMP 'SEER_AMR_MSSQL'
New-Item -ItemType Directory -Force -Path $cache | Out-Null
$msi = Join-Path $cache 'msodbcsql18.msi'

Write-Host '[ODBC] Microsoft ODBC Driver 18 for SQL Server is missing.'
Write-Host '[ODBC] Downloading the official Microsoft installer...'
try {
    Invoke-WebRequest -UseBasicParsing -Uri $link -OutFile $msi
} catch {
    throw "ODBC Driver download failed. Internet access is required for the first install. $($_.Exception.Message)"
}

if (-not (Test-Path $msi)) {
    throw 'ODBC installer download did not create the MSI file.'
}

# Microsoft requires this property for passive/quiet installations.
$arguments = @(
    '/i',
    ('"' + $msi + '"'),
    '/passive',
    '/norestart',
    'IACCEPTMSODBCSQLLICENSETERMS=YES'
)
Write-Host '[ODBC] Administrator permission may be requested by Windows.'
$proc = Start-Process -FilePath 'msiexec.exe' -ArgumentList $arguments -Verb RunAs -Wait -PassThru
if ($proc.ExitCode -notin @(0, 3010, 1641)) {
    throw "ODBC Driver installation failed with MSI exit code $($proc.ExitCode)."
}

Start-Sleep -Seconds 1
if (-not (Test-SqlOdbcDriver)) {
    throw 'Installation finished but a SQL Server ODBC driver is still not registered.'
}

Write-Host '[ODBC] Microsoft ODBC Driver for SQL Server installation completed.'
exit 0
