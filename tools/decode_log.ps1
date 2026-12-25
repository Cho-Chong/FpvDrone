<#
.SYNOPSIS
    Zero-dependency Windows PowerShell decoder for Nanopb length-delimited FPV Drone log files (LOG000.BIN).
.DESCRIPTION
    Decodes drone.LogPacket streams written via pb_encode_delimited (matching proto/log.proto).
.EXAMPLE
    .\tools\decode_log.ps1 H:\LOG000.BIN
    .\tools\decode_log.ps1 H:\LOG000.BIN -TextOnly
    .\tools\decode_log.ps1 H:\LOG000.BIN -TelemetryOnly -Csv telemetry.csv
#>
param(
    [Parameter(Mandatory = $true, Position = 0)]
    [string]$Path,

    [switch]$TextOnly,
    [switch]$TelemetryOnly,
    [string]$Csv
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$SeverityNames = @{
    0 = 'INFO'
    1 = 'WARN'
    2 = 'ERROR'
}

function Read-Varint {
    param(
        [byte[]]$Buf,
        [ref]$Pos,
        [int]$End
    )
    [int64]$result = 0
    [int]$shift = 0
    while ($true) {
        if ($Pos.Value -ge $End) {
            throw [System.IO.EndOfStreamException]::new('Unexpected EOF while reading varint')
        }
        [int]$b = $Buf[$Pos.Value]
        $Pos.Value++
        $result = $result -bor (([int64]($b -band 0x7F)) -shl $shift)
        if (($b -band 0x80) -eq 0) {
            return $result
        }
        $shift += 7
        if ($shift -gt 62) {
            throw 'Malformed varint (> 63 bits)'
        }
    }
}

function Decode-ZigZag {
    param([int64]$Val)
    [uint32]$u = [uint32]($Val -band 0xFFFFFFFF)
    [int64]$shifted = [int64]($u -shr 1)
    if (($u -band 1) -ne 0) {
        return [int32](-$shifted - 1)
    }
    return [int32]$shifted
}

function Skip-Field {
    param(
        [byte[]]$Buf,
        [ref]$Pos,
        [int]$End,
        [int]$WireType
    )
    switch ($WireType) {
        0 { [void](Read-Varint -Buf $Buf -Pos $Pos -End $End) }
        1 { $Pos.Value += 8 }
        2 {
            $len = [int](Read-Varint -Buf $Buf -Pos $Pos -End $End)
            $Pos.Value += $len
        }
        5 { $Pos.Value += 4 }
        default { throw "Unsupported wire type $WireType" }
    }
    if ($Pos.Value -gt $End) {
        throw [System.IO.EndOfStreamException]::new('Unexpected EOF while skipping field')
    }
}

function Decode-PackedVarints {
    param(
        [byte[]]$Buf,
        [int]$Start,
        [int]$End,
        [bool]$ZigZag
    )
    $list = New-Object System.Collections.Generic.List[int64]
    [int]$p = $Start
    while ($p -lt $End) {
        $v = Read-Varint -Buf $Buf -Pos ([ref]$p) -End $End
        if ($ZigZag) {
            $list.Add([int64](Decode-ZigZag $v))
        } else {
            $list.Add($v)
        }
    }
    return $list
}

function Decode-TextLog {
    param([byte[]]$Buf, [int]$Start, [int]$End)
    [int]$severity = 0
    [string]$message = ''
    [int]$p = $Start
    while ($p -lt $End) {
        $tag = [int](Read-Varint -Buf $Buf -Pos ([ref]$p) -End $End)
        $fieldNum = $tag -shr 3
        $wireType = $tag -band 0x07

        if ($fieldNum -eq 1 -and $wireType -eq 0) {
            $severity = [int](Read-Varint -Buf $Buf -Pos ([ref]$p) -End $End)
        } elseif ($fieldNum -eq 2 -and $wireType -eq 2) {
            $len = [int](Read-Varint -Buf $Buf -Pos ([ref]$p) -End $End)
            if (($p + $len) -gt $End) {
                throw [System.IO.EndOfStreamException]::new('Truncated TextLog.message')
            }
            $message = [System.Text.Encoding]::UTF8.GetString($Buf, $p, $len)
            $p += $len
        } else {
            Skip-Field -Buf $Buf -Pos ([ref]$p) -End $End -WireType $wireType
        }
    }
    $sevName = if ($SeverityNames.ContainsKey($severity)) { $SeverityNames[$severity] } else { "UNKNOWN($severity)" }
    return @{ Severity = $sevName; Message = $message }
}

function Decode-TelemetryFrame {
    param([byte[]]$Buf, [int]$Start, [int]$End)
    $gyro  = New-Object System.Collections.Generic.List[int64]
    $accel = New-Object System.Collections.Generic.List[int64]
    $motor = New-Object System.Collections.Generic.List[int64]
    [int64]$vbat = 0

    [int]$p = $Start
    while ($p -lt $End) {
        $tag = [int](Read-Varint -Buf $Buf -Pos ([ref]$p) -End $End)
        $fieldNum = $tag -shr 3
        $wireType = $tag -band 0x07

        if ($fieldNum -eq 1) {
            if ($wireType -eq 2) {
                $len = [int](Read-Varint -Buf $Buf -Pos ([ref]$p) -End $End)
                if (($p + $len) -gt $End) { throw [System.IO.EndOfStreamException]::new('Truncated gyro_mdps') }
                foreach ($v in (Decode-PackedVarints -Buf $Buf -Start $p -End ($p + $len) -ZigZag $true)) { $gyro.Add($v) }
                $p += $len
            } elseif ($wireType -eq 0) {
                $gyro.Add([int64](Decode-ZigZag (Read-Varint -Buf $Buf -Pos ([ref]$p) -End $End)))
            } else {
                Skip-Field -Buf $Buf -Pos ([ref]$p) -End $End -WireType $wireType
            }
        } elseif ($fieldNum -eq 2) {
            if ($wireType -eq 2) {
                $len = [int](Read-Varint -Buf $Buf -Pos ([ref]$p) -End $End)
                if (($p + $len) -gt $End) { throw [System.IO.EndOfStreamException]::new('Truncated accel_mg') }
                foreach ($v in (Decode-PackedVarints -Buf $Buf -Start $p -End ($p + $len) -ZigZag $true)) { $accel.Add($v) }
                $p += $len
            } elseif ($wireType -eq 0) {
                $accel.Add([int64](Decode-ZigZag (Read-Varint -Buf $Buf -Pos ([ref]$p) -End $End)))
            } else {
                Skip-Field -Buf $Buf -Pos ([ref]$p) -End $End -WireType $wireType
            }
        } elseif ($fieldNum -eq 3) {
            if ($wireType -eq 2) {
                $len = [int](Read-Varint -Buf $Buf -Pos ([ref]$p) -End $End)
                if (($p + $len) -gt $End) { throw [System.IO.EndOfStreamException]::new('Truncated motor') }
                foreach ($v in (Decode-PackedVarints -Buf $Buf -Start $p -End ($p + $len) -ZigZag $false)) { $motor.Add($v) }
                $p += $len
            } elseif ($wireType -eq 0) {
                $motor.Add((Read-Varint -Buf $Buf -Pos ([ref]$p) -End $End))
            } else {
                Skip-Field -Buf $Buf -Pos ([ref]$p) -End $End -WireType $wireType
            }
        } elseif ($fieldNum -eq 4 -and $wireType -eq 0) {
            $vbat = Read-Varint -Buf $Buf -Pos ([ref]$p) -End $End
        } else {
            Skip-Field -Buf $Buf -Pos ([ref]$p) -End $End -WireType $wireType
        }
    }

    return @{
        Gyro  = $gyro.ToArray()
        Accel = $accel.ToArray()
        Motor = $motor.ToArray()
        Vbat  = $vbat
    }
}

function Decode-LogPacket {
    param([byte[]]$Buf, [int]$Start, [int]$End)
    [int64]$tsUs = 0
    [string]$type = 'empty'
    $payload = $null

    [int]$p = $Start
    while ($p -lt $End) {
        $tag = [int](Read-Varint -Buf $Buf -Pos ([ref]$p) -End $End)
        $fieldNum = $tag -shr 3
        $wireType = $tag -band 0x07

        if ($fieldNum -eq 1 -and $wireType -eq 0) {
            $tsUs = Read-Varint -Buf $Buf -Pos ([ref]$p) -End $End
        } elseif ($fieldNum -eq 2 -and $wireType -eq 2) {
            $len = [int](Read-Varint -Buf $Buf -Pos ([ref]$p) -End $End)
            if (($p + $len) -gt $End) { throw [System.IO.EndOfStreamException]::new('Truncated LogPacket.text') }
            $type = 'text'
            $payload = Decode-TextLog -Buf $Buf -Start $p -End ($p + $len)
            $p += $len
        } elseif ($fieldNum -eq 3 -and $wireType -eq 2) {
            $len = [int](Read-Varint -Buf $Buf -Pos ([ref]$p) -End $End)
            if (($p + $len) -gt $End) { throw [System.IO.EndOfStreamException]::new('Truncated LogPacket.telemetry') }
            $type = 'telemetry'
            $payload = Decode-TelemetryFrame -Buf $Buf -Start $p -End ($p + $len)
            $p += $len
        } else {
            Skip-Field -Buf $Buf -Pos ([ref]$p) -End $End -WireType $wireType
        }
    }

    return @{
        TimestampUs = $tsUs
        Type        = $type
        Payload     = $payload
    }
}

if (-not (Test-Path -LiteralPath $Path -PathType Leaf)) {
    Write-Error "File not found: $Path"
    exit 1
}

$raw = [System.IO.File]::ReadAllBytes((Resolve-Path -LiteralPath $Path))
$total = $raw.Length
[int]$pos = 0
[int]$textCount = 0
[int]$telemCount = 0
$csvRows = New-Object System.Collections.Generic.List[string]
if ($Csv) {
    $csvRows.Add('timestamp_us,gyro_r_mdps,gyro_p_mdps,gyro_y_mdps,accel_x_mg,accel_y_mg,accel_z_mg,motor1,motor2,motor3,motor4,vbat_mv')
}

while ($pos -lt $total) {
    $offset = $pos
    try {
        $msgLen = [int](Read-Varint -Buf $raw -Pos ([ref]$pos) -End $total)
        if ($msgLen -eq 0) { continue }
        if (($pos + $msgLen) -gt $total) {
            throw [System.IO.EndOfStreamException]::new("Packet at offset $offset expects $msgLen bytes, only $($total - $pos) remaining")
        }
        $pkt = Decode-LogPacket -Buf $raw -Start $pos -End ($pos + $msgLen)
        $pos += $msgLen
    } catch [System.IO.EndOfStreamException] {
        Write-Warning "Stopped at EOF: $($_.Exception.Message)"
        break
    }

    $tsSec = $pkt.TimestampUs / 1000000.0
    if ($pkt.Type -eq 'text') {
        $textCount++
        if (-not $TelemetryOnly) {
            Write-Output ('[{0,9:F3}s] {1,-5} | {2}' -f $tsSec, $pkt.Payload.Severity, $pkt.Payload.Message)
        }
    } elseif ($pkt.Type -eq 'telemetry') {
        $telemCount++
        $d = $pkt.Payload
        if ($Csv) {
            $g = @($d.Gyro + @(0,0,0))[0..2]
            $a = @($d.Accel + @(0,0,0))[0..2]
            $m = @($d.Motor + @(0,0,0,0))[0..3]
            $csvRows.Add(('{0},{1},{2},{3},{4},{5},{6},{7},{8},{9},{10},{11}' -f $pkt.TimestampUs, $g[0], $g[1], $g[2], $a[0], $a[1], $a[2], $m[0], $m[1], $m[2], $m[3], $d.Vbat))
        }
        if (-not $TextOnly) {
            $gStr = '[' + ($d.Gyro -join ', ') + ']'
            $aStr = '[' + ($d.Accel -join ', ') + ']'
            $mStr = '[' + ($d.Motor -join ', ') + ']'
            Write-Output ('[{0,9:F3}s] TELEM | gyro_mdps={1}  accel_mg={2}  motor={3}  vbat={4:F2}V' -f $tsSec, $gStr, $aStr, $mStr, ($d.Vbat / 1000.0))
        }
    }
}

if ($Csv) {
    [System.IO.File]::WriteAllLines($Csv, $csvRows)
    Write-Output "Wrote $telemCount telemetry rows to $Csv"
}

$leaf = Split-Path -Leaf $Path
Write-Output "--- Decoded $($textCount + $telemCount) packets ($textCount text, $telemCount telemetry) from $leaf ($total bytes) ---"
