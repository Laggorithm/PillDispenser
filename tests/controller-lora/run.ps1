param(
    [string]$Compiler = 'C:\msys64\ucrt64\bin\gcc.exe',
    [string]$Log = (Join-Path $PSScriptRoot 'test-log.md')
)

$ErrorActionPreference = 'Stop'
$logPath = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Log)
$root = (Get-Item -LiteralPath (Join-Path $PSScriptRoot '..\..')).FullName
$mock = Join-Path $PSScriptRoot 'mock'
$temp = Join-Path ([IO.Path]::GetTempPath()) ('pills-tester-' + [guid]::NewGuid().ToString('N'))
$transcript = [System.Collections.Generic.List[string]]::new()
$result = 'FAIL'
$exitCode = 1

function Invoke-Checked {
    param([string]$Title, [string]$Program, [string[]]$Arguments)
    $transcript.Add("### $Title")
    $transcript.Add('')
    $fence = [string]::new([char]96, 3)
    $transcript.Add("${fence}text")
    $output = & $Program @Arguments 2>&1
    $code = $LASTEXITCODE
    foreach ($line in $output) { $transcript.Add([string]$line) }
    $transcript.Add($fence)
    $transcript.Add('')
    if ($code -ne 0) { throw "$Title failed with exit code $code" }
}

try {
    New-Item -ItemType Directory -Path $temp | Out-Null
    $gcc = (Get-Command $Compiler -CommandType Application).Source
    $common = @('-std=c11', '-Wall', '-Wextra', '-Werror', "-I$root", "-I$mock")
    $controller = Join-Path $temp 'controller.o'
    $tester = Join-Path $temp 'integration-test.exe'
    Invoke-Checked 'Compile controller' $gcc ($common + @(
        '-Dmain=firmware_main', '-DPILL_DISPENSER_ENABLE_LORA',
        '-DPILL_DISPENSER_LORA_APP_KEY=0', '-c', (Join-Path $root 'dispenser_controller.c'), '-o', $controller
    ))
    Invoke-Checked 'Link with real LoRa module and simulated hardware' $gcc ($common + @(
        (Join-Path $PSScriptRoot 'integration_test.c'), (Join-Path $root 'lora_telemetry.c'), $controller, '-o', $tester
    ))
    Invoke-Checked 'Run integration and fault scenarios' $tester @()
    $result = 'PASS'
    $exitCode = 0
} catch {
    $transcript.Add("**Error:** $($_.Exception.Message)")
} finally {
    if ((Test-Path -LiteralPath $temp) -and (Get-Item -LiteralPath $temp).FullName -ieq $temp) {
        Remove-Item -LiteralPath $temp -Recurse -Force
    }
    $report = @(
        '# Pills controller and LoRa integration test', '',
        "**Result:** $result", '',
        "**Run time:** $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss zzz')", '',
        'The host build uses the project controller and LoRa source with simulated board and UART. It does not confirm physical wiring, real gateway delivery, or EEPROM behavior.', '',
        'Run from PowerShell with: `pwsh -File .\tests\controller-lora\run.ps1`', ''
    ) + @($transcript.ToArray())
    [IO.File]::WriteAllLines($logPath, [string[]]$report, [Text.UTF8Encoding]::new($false))
    Write-Output "$result - $logPath"
}
exit $exitCode
