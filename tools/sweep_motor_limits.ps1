param(
    [string]$Port = 'COM5',
    [int]$Baud = 115200,
    [double]$MaxRps = 3.0,
    [double]$Step = 0.1,
    [int]$SettleMs = 1300,
    [int]$Samples = 2
)

$ErrorActionPreference = 'Stop'
$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$outCsv = Join-Path (Split-Path -Parent $scriptDir) 'motor_limit_raw.csv'

$sp = New-Object System.IO.Ports.SerialPort($Port, $Baud, 'None', 8, 'One')
$sp.ReadTimeout = 200
$sp.WriteTimeout = 500
$sp.Open()

function Drain([int]$ms) {
    $sb = New-Object System.Text.StringBuilder
    $end = (Get-Date).AddMilliseconds($ms)
    while ((Get-Date) -lt $end) {
        try {
            $s = $sp.ReadExisting()
            if ($s) { [void]$sb.Append($s) } else { Start-Sleep -Milliseconds 20 }
        } catch { Start-Sleep -Milliseconds 20 }
    }
    return $sb.ToString()
}

function Send-Line([string]$line) {
    $sp.Write($line + "`r`n")
}

function Get-Telemetry {
    Send-Line 'T'
    Start-Sleep -Milliseconds 120
    $txt = Drain 180
    $m = [regex]::Match($txt, 'TELEM l=([+-]?[0-9]+(?:\.[0-9]+)?) r=([+-]?[0-9]+(?:\.[0-9]+)?) sl=([+-]?[0-9]+(?:\.[0-9]+)?) sr=([+-]?[0-9]+(?:\.[0-9]+)?) lp=([+-]?[0-9]+) rp=([+-]?[0-9]+)')
    if ($m.Success) {
        return [pscustomobject]@{
            l = [double]$m.Groups[1].Value
            r = [double]$m.Groups[2].Value
            sl = [double]$m.Groups[3].Value
            sr = [double]$m.Groups[4].Value
            lp = [int]$m.Groups[5].Value
            rp = [int]$m.Groups[6].Value
        }
    }
    return $null
}

$rows = New-Object System.Collections.Generic.List[object]

try {
    # 板子可能已经在运行：先等启动打印过去，再发 S 停住
    [void](Drain 2500)
    Send-Line 'S'
    Start-Sleep -Milliseconds 300
    [void](Drain 300)

    $cases = @(
        [pscustomobject]@{ Name = 'L_forward';  Left = 'pos'; Right = 'zero' },
        [pscustomobject]@{ Name = 'L_reverse';  Left = 'neg'; Right = 'zero' },
        [pscustomobject]@{ Name = 'R_forward';  Left = 'zero'; Right = 'pos' },
        [pscustomobject]@{ Name = 'R_reverse';  Left = 'zero'; Right = 'neg' }
    )

    $steps = [int][math]::Round($MaxRps / $Step)

    foreach ($case in $cases) {
        Write-Host ("=== " + $case.Name + " ===")
        for ($k = 1; $k -le $steps; $k++) {
            $mag = [math]::Round($k * $Step, 2)
            $lcmd = 0.0
            $rcmd = 0.0
            if ($case.Left -eq 'pos')  { $lcmd =  $mag }
            if ($case.Left -eq 'neg')  { $lcmd = -$mag }
            if ($case.Right -eq 'pos') { $rcmd =  $mag }
            if ($case.Right -eq 'neg') { $rcmd = -$mag }

            Send-Line ("V,{0:0.00},{1:0.00}" -f $lcmd, $rcmd)
            Start-Sleep -Milliseconds $SettleMs

            $sumL = 0.0
            $sumR = 0.0
            $sumLp = 0.0
            $sumRp = 0.0
            $valid = 0
            for ($i = 0; $i -lt $Samples; $i++) {
                $t = Get-Telemetry
                if ($t -ne $null) {
                    $sumL += $t.l
                    $sumR += $t.r
                    $sumLp += $t.lp
                    $sumRp += $t.rp
                    $valid++
                }
            }
            if ($valid -gt 0) {
                $avgL = $sumL / $valid
                $avgR = $sumR / $valid
                $avgLp = $sumLp / $valid
                $avgRp = $sumRp / $valid
            } else {
                $avgL = 0.0; $avgR = 0.0; $avgLp = 0.0; $avgRp = 0.0
            }

            $row = [pscustomobject]@{
                case = $case.Name
                cmd_l = $lcmd
                cmd_r = $rcmd
                act_l = [math]::Round($avgL, 4)
                act_r = [math]::Round($avgR, 4)
                pwm_l = [math]::Round($avgLp, 1)
                pwm_r = [math]::Round($avgRp, 1)
                samples = $valid
            }
            $rows.Add($row)
            Write-Host ("V={0,5:0.00},{1,5:0.00}  actL={2,7:0.000} actR={3,7:0.000}  pwm={4,6:0} / {5,6:0}" -f $lcmd, $rcmd, $avgL, $avgR, $avgLp, $avgRp)
        }
        Send-Line 'V,0,0'
        Start-Sleep -Milliseconds 400
        [void](Drain 200)
    }

    Send-Line 'S'
    Start-Sleep -Milliseconds 300
} finally {
    try { Send-Line 'S' } catch { }
    Start-Sleep -Milliseconds 200
    try { $sp.Close() } catch { }
}

$rows | Export-Csv -Path $outCsv -NoTypeInformation -Encoding UTF8
Write-Host ("`nCSV written: " + $outCsv)
