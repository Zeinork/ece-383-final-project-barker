# Run in Windows PowerShell on the Omen. Uses your existing vision installation.
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)][string]$PiSsh,
    [Parameter(Mandatory = $true)][string]$VcmSsh,
    [Parameter(Mandatory = $true)][string]$VisionDir,
    [string]$PythonExe = "",
    [string]$PiKey = "",
    [string]$VcmKey = "",
    [int]$Camera = 1,
    [ValidateRange(1, 65535)][int]$RangePort = 8876,
    [ValidateRange(1, 65535)][int]$FusionPort = 8767,
    [switch]$BridgeMouth,
    [ValidateRange(1, 65535)][int]$MouthRelayPort = 8878,
    [ValidateRange(1, 65535)][int]$LinuxMouthPort = 8768,
    [switch]$Upright,
    [switch]$Diagnostics
)
$ErrorActionPreference = "Stop"
$owned = New-Object 'System.Collections.Generic.List[object]'

function Quote-NativeArgument([string]$Value) {
    # Start-Process/-ArgumentList joins strings. Explicit quoting retains paths with spaces.
    if ($Value.Length -gt 0 -and $Value -notmatch '[\s"]') { return $Value }
    $escaped = [regex]::Replace($Value, '(\\*)"', '$1$1\"')
    $escaped = [regex]::Replace($escaped, '(\\+)$', '$1$1')
    return '"' + $escaped + '"'
}

function Start-Owned([string]$Name, [string]$Executable, [string[]]$CommandArguments) {
    Write-Host "Starting $Name."
    $info = New-Object System.Diagnostics.ProcessStartInfo
    $info.FileName = $Executable
    $info.Arguments = (($CommandArguments | ForEach-Object { Quote-NativeArgument $_ }) -join ' ')
    $info.UseShellExecute = $false
    $process = New-Object System.Diagnostics.Process
    $process.StartInfo = $info
    if (-not $process.Start()) { throw "Could not start $Name" }
    $owned.Add([PSCustomObject]@{ Name = $Name; Process = $process })
    return $process
}

function Assert-OwnedRunning {
    foreach ($entry in $owned) {
        $entry.Process.Refresh()
        if ($entry.Process.HasExited) {
            throw "$($entry.Name) exited with code $($entry.Process.ExitCode)."
        }
    }
}

function Assert-PortFree([int]$Port) {
    $listener = [System.Net.Sockets.TcpListener]::new([System.Net.IPAddress]::Loopback, $Port)
    try { $listener.Start() }
    catch { throw "Local port $Port is busy. Stop the previous launcher/tunnel/vision process first." }
    finally { $listener.Stop() }
}

function Wait-LocalTunnel([int]$Port) {
    $deadline = [DateTime]::UtcNow.AddSeconds(15)
    while ([DateTime]::UtcNow -lt $deadline) {
        Assert-OwnedRunning
        $client = New-Object System.Net.Sockets.TcpClient
        try {
            $task = $client.ConnectAsync('127.0.0.1', $Port)
            if ($task.Wait(250) -and $client.Connected) { return }
        } catch { }
        finally { $client.Dispose() }
        Start-Sleep -Milliseconds 100
    }
    throw "Timed out waiting for the local sensor tunnel on port $Port."
}

function Quote-PowerShellString([string]$Value) { return "'" + $Value.Replace("'", "''") + "'" }

try {
    foreach ($target in @($PiSsh, $VcmSsh)) {
        if ($target.StartsWith('-') -or $target -match '\s') { throw "Use an SSH alias or USER@HOST without spaces." }
    }
    foreach ($key in @($PiKey, $VcmKey)) {
        if ($key -and -not (Test-Path -LiteralPath $key -PathType Leaf)) { throw "SSH key file does not exist: $key" }
    }
    if ($RangePort -eq $FusionPort) { throw "RangePort and FusionPort must differ." }
    if ($BridgeMouth -and ($MouthRelayPort -eq $RangePort -or $MouthRelayPort -eq $FusionPort -or $LinuxMouthPort -eq $FusionPort)) {
        throw "Mouth relay/listener ports must differ from the sensor/fusion ports on their respective computers."
    }
    # The existing FP16 launcher serves fusion on 8767; keep that contract explicit.
    if ($FusionPort -ne 8767) { throw "This launcher requires FusionPort 8767 to match run_omen_fp16.ps1." }
    $runtime = (Resolve-Path -LiteralPath $VisionDir).Path
    $visionLauncher = Join-Path $runtime 'run_omen_fp16.ps1'
    if (-not (Test-Path -LiteralPath $visionLauncher -PathType Leaf)) {
        throw "VisionDir must be the existing duke_radar folder containing run_omen_fp16.ps1."
    }
    if ($PythonExe -and -not (Test-Path -LiteralPath $PythonExe -PathType Leaf)) { throw "PythonExe does not exist." }
    $ssh = (Get-Command ssh.exe -ErrorAction Stop).Source
    $powershell = (Get-Command powershell.exe -ErrorAction Stop).Source
    Assert-PortFree $RangePort
    Assert-PortFree $FusionPort
    if ($BridgeMouth) { Assert-PortFree $MouthRelayPort }
    $sshCommon = @('-N', '-T', '-o', 'BatchMode=yes', '-o', 'ExitOnForwardFailure=yes',
                   '-o', 'ConnectTimeout=10', '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=2')
    $sensorArgs = $sshCommon + @('-L', "127.0.0.1:${RangePort}:127.0.0.1:8766")
    if ($BridgeMouth) { $sensorArgs += @('-L', "127.0.0.1:${MouthRelayPort}:127.0.0.1:8768") }
    if ($PiKey) { $sensorArgs += @('-i', (Resolve-Path -LiteralPath $PiKey).Path) }
    $sensorArgs += $PiSsh
    $null = Start-Owned 'Pi sensor SSH tunnel' $ssh $sensorArgs
    Wait-LocalTunnel $RangePort
    if ($BridgeMouth) { Wait-LocalTunnel $MouthRelayPort }

    $fusionArgs = $sshCommon + @('-R', "127.0.0.1:${FusionPort}:127.0.0.1:${FusionPort}")
    if ($BridgeMouth) { $fusionArgs += @('-R', "127.0.0.1:${LinuxMouthPort}:127.0.0.1:${MouthRelayPort}") }
    if ($VcmKey) { $fusionArgs += @('-i', (Resolve-Path -LiteralPath $VcmKey).Path) }
    $fusionArgs += $VcmSsh
    $null = Start-Owned 'Linux fusion SSH tunnel' $ssh $fusionArgs
    Start-Sleep -Milliseconds 500
    Assert-OwnedRunning

    $visionCommand = '$ErrorActionPreference = "Stop"; & ' + (Quote-PowerShellString $visionLauncher)
    $visionCommand += " -Camera $Camera -RangePort $RangePort"
    if ($PythonExe) { $visionCommand += ' -PythonExe ' + (Quote-PowerShellString (Resolve-Path -LiteralPath $PythonExe).Path) }
    if ($Upright) { $visionCommand += ' -Upright' }
    if ($Diagnostics) { $visionCommand += ' -Diagnostics' }
    $visionCommand += '; exit $LASTEXITCODE'
    $encoded = [Convert]::ToBase64String([Text.Encoding]::Unicode.GetBytes($visionCommand))
    $vision = Start-Owned 'Duke Radar vision' $powershell @('-NoProfile', '-ExecutionPolicy', 'Bypass', '-EncodedCommand', $encoded)
    Write-Host 'Windows side started. Leave this window open. Q in the vision window stops this launcher and its tunnels.'
    while ($true) {
        $vision.Refresh()
        if ($vision.HasExited) { exit $vision.ExitCode }
        Assert-OwnedRunning
        Start-Sleep -Milliseconds 200
    }
}
catch {
    Write-Error $_ -ErrorAction Continue
    exit 1
}
finally {
    # Stop only processes created here; /T includes a vision launcher's Python child.
    for ($index = $owned.Count - 1; $index -ge 0; $index--) {
        $entry = $owned[$index]
        $entry.Process.Refresh()
        if (-not $entry.Process.HasExited) {
            Write-Host "Stopping $($entry.Name)."
            & taskkill.exe /PID $entry.Process.Id /T /F 2>$null | Out-Null
        }
        $entry.Process.Dispose()
    }
}
