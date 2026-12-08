param(
    [Parameter(Mandatory)][string]$Port,
    [ValidateRange(1, 3600)][int]$Seconds = 120,
    [string]$Log = (Join-Path $PWD 'pills-board-test.md')
)

$ErrorActionPreference = 'Stop'
$logPath = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Log)
$serial = [IO.Ports.SerialPort]::new($Port, 115200, [IO.Ports.Parity]::None, 8, [IO.Ports.StopBits]::One)
$serial.ReadTimeout = 200
$serial.DtrEnable = $true
$writer = [IO.StreamWriter]::new($logPath, $false, [Text.UTF8Encoding]::new($false))
$fence = [string]::new([char]96, 3)
$writer.AutoFlush = $true
$writer.WriteLine('# Pills on-device diagnostic')
$writer.WriteLine("Port: $Port at 115200 baud. Started: $(Get-Date -Format o)")
$writer.WriteLine('')
$writer.WriteLine("${fence}text")
try {
    $serial.Open()
    Write-Output "Capturing $Port. Reset or flash the Pico to include BOOT in the log."
    $clock = [Diagnostics.Stopwatch]::StartNew()
    while ($clock.Elapsed.TotalSeconds -lt $Seconds) {
        try {
            $line = $serial.ReadLine().TrimEnd("`r")
            $writer.WriteLine($line)
            Write-Output $line
        } catch [TimeoutException] {}
    }
} catch {
    $writer.WriteLine("CAPTURE ERROR: $($_.Exception.Message)")
    throw
} finally {
    $writer.WriteLine($fence)
    $writer.Dispose()
    $serial.Dispose()
}
