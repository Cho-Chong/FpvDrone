<#
.SYNOPSIS
    Decodes a Nanopb FPV Drone log (LOGxxx.BIN) and generates a standalone interactive HTML
    3D orientation + gyro/accel visualizer.
.EXAMPLE
    .\tools\visualize_log.ps1 H:\LOG002.BIN
    .\tools\visualize_log.ps1 H:\LOG002.BIN -OutHtml log_viz.html -Open
#>
param(
    [Parameter(Mandatory = $true, Position = 0)]
    [string]$Path,

    [string]$OutHtml,
    [switch]$Open
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

if (-not (Test-Path -LiteralPath $Path -PathType Leaf)) {
    Write-Error "File not found: $Path"
    exit 1
}

$resolvedIn = (Resolve-Path -LiteralPath $Path).Path
if (-not $OutHtml) {
    $base = [System.IO.Path]::GetFileNameWithoutExtension($resolvedIn)
    $OutHtml = Join-Path (Get-Location) "${base}_viz.html"
}

$SeverityNames = @{ 0 = 'INFO'; 1 = 'WARN'; 2 = 'ERROR' }

function Read-Varint([byte[]]$Buf, [ref]$Pos, [int]$End) {
    [int64]$result = 0
    [int]$shift = 0
    while ($true) {
        if ($Pos.Value -ge $End) { throw [System.IO.EndOfStreamException]::new('EOF in varint') }
        [int]$b = $Buf[$Pos.Value]; $Pos.Value++
        $result = $result -bor (([int64]($b -band 0x7F)) -shl $shift)
        if (($b -band 0x80) -eq 0) { return $result }
        $shift += 7
        if ($shift -gt 62) { throw 'Malformed varint' }
    }
}

function Decode-ZigZag([int64]$Val) {
    [uint32]$u = [uint32]($Val -band 0xFFFFFFFF)
    [int64]$s = [int64]($u -shr 1)
    if (($u -band 1) -ne 0) { return [int32](-$s - 1) }
    return [int32]$s
}

function Skip-Field([byte[]]$Buf, [ref]$Pos, [int]$End, [int]$WireType) {
    switch ($WireType) {
        0 { [void](Read-Varint $Buf $Pos $End) }
        1 { $Pos.Value += 8 }
        2 { $Pos.Value += [int](Read-Varint $Buf $Pos $End) }
        5 { $Pos.Value += 4 }
        default { throw "Unsupported wire type $WireType" }
    }
    if ($Pos.Value -gt $End) { throw [System.IO.EndOfStreamException]::new('EOF skipping field') }
}

function Decode-Packed([byte[]]$Buf, [int]$Start, [int]$End, [bool]$ZigZag) {
    $list = New-Object System.Collections.Generic.List[int64]
    [int]$p = $Start
    while ($p -lt $End) {
        $v = Read-Varint $Buf ([ref]$p) $End
        if ($ZigZag) { $list.Add([int64](Decode-ZigZag $v)) } else { $list.Add($v) }
    }
    return $list
}

$raw = [System.IO.File]::ReadAllBytes($resolvedIn)
$total = $raw.Length
[int]$pos = 0

$telemList = New-Object System.Collections.Generic.List[string]
$textList  = New-Object System.Collections.Generic.List[string]

while ($pos -lt $total) {
    try {
        $msgLen = [int](Read-Varint $raw ([ref]$pos) $total)
        if ($msgLen -eq 0) { continue }
        if (($pos + $msgLen) -gt $total) { throw [System.IO.EndOfStreamException]::new('Truncated packet') }
        $pktEnd = $pos + $msgLen

        [int64]$tsUs = 0
        [string]$type = 'empty'
        [int]$sev = 0
        [string]$msg = ''
        $gyro  = New-Object System.Collections.Generic.List[int64]
        $accel = New-Object System.Collections.Generic.List[int64]
        $motor = New-Object System.Collections.Generic.List[int64]
        [int64]$vbat = 0

        [int]$p = $pos
        while ($p -lt $pktEnd) {
            $tag = [int](Read-Varint $raw ([ref]$p) $pktEnd)
            $fn = $tag -shr 3; $wt = $tag -band 7
            if ($fn -eq 1 -and $wt -eq 0) {
                $tsUs = Read-Varint $raw ([ref]$p) $pktEnd
            } elseif ($fn -eq 2 -and $wt -eq 2) {
                $len = [int](Read-Varint $raw ([ref]$p) $pktEnd)
                $end2 = $p + $len
                $type = 'text'
                while ($p -lt $end2) {
                    $t2 = [int](Read-Varint $raw ([ref]$p) $end2)
                    $f2 = $t2 -shr 3; $w2 = $t2 -band 7
                    if ($f2 -eq 1 -and $w2 -eq 0) { $sev = [int](Read-Varint $raw ([ref]$p) $end2) }
                    elseif ($f2 -eq 2 -and $w2 -eq 2) {
                        $ml = [int](Read-Varint $raw ([ref]$p) $end2)
                        $msg = [System.Text.Encoding]::UTF8.GetString($raw, $p, $ml)
                        $p += $ml
                    } else { Skip-Field $raw ([ref]$p) $end2 $w2 }
                }
            } elseif ($fn -eq 3 -and $wt -eq 2) {
                $len = [int](Read-Varint $raw ([ref]$p) $pktEnd)
                $end3 = $p + $len
                $type = 'telemetry'
                while ($p -lt $end3) {
                    $t3 = [int](Read-Varint $raw ([ref]$p) $end3)
                    $f3 = $t3 -shr 3; $w3 = $t3 -band 7
                    if ($f3 -eq 1) {
                        if ($w3 -eq 2) { $l = [int](Read-Varint $raw ([ref]$p) $end3); foreach ($v in (Decode-Packed $raw $p ($p + $l) $true)) { $gyro.Add($v) }; $p += $l }
                        elseif ($w3 -eq 0) { $gyro.Add([int64](Decode-ZigZag (Read-Varint $raw ([ref]$p) $end3))) }
                        else { Skip-Field $raw ([ref]$p) $end3 $w3 }
                    } elseif ($f3 -eq 2) {
                        if ($w3 -eq 2) { $l = [int](Read-Varint $raw ([ref]$p) $end3); foreach ($v in (Decode-Packed $raw $p ($p + $l) $true)) { $accel.Add($v) }; $p += $l }
                        elseif ($w3 -eq 0) { $accel.Add([int64](Decode-ZigZag (Read-Varint $raw ([ref]$p) $end3))) }
                        else { Skip-Field $raw ([ref]$p) $end3 $w3 }
                    } elseif ($f3 -eq 3) {
                        if ($w3 -eq 2) { $l = [int](Read-Varint $raw ([ref]$p) $end3); foreach ($v in (Decode-Packed $raw $p ($p + $l) $false)) { $motor.Add($v) }; $p += $l }
                        elseif ($w3 -eq 0) { $motor.Add((Read-Varint $raw ([ref]$p) $end3)) }
                        else { Skip-Field $raw ([ref]$p) $end3 $w3 }
                    } elseif ($f3 -eq 4 -and $w3 -eq 0) {
                        $vbat = Read-Varint $raw ([ref]$p) $end3
                    } else { Skip-Field $raw ([ref]$p) $end3 $w3 }
                }
            } else { Skip-Field $raw ([ref]$p) $pktEnd $wt }
        }
        $pos = $pktEnd

        if ($type -eq 'telemetry') {
            $g = @($gyro.ToArray() + @(0,0,0))[0..2]
            $a = @($accel.ToArray() + @(0,0,0))[0..2]
            $m = @($motor.ToArray() + @(0,0,0,0))[0..3]
            $telemList.Add("[$tsUs,$($g[0]),$($g[1]),$($g[2]),$($a[0]),$($a[1]),$($a[2]),$($m[0]),$($m[1]),$($m[2]),$($m[3]),$vbat]")
        } elseif ($type -eq 'text') {
            $sevStr = if ($SeverityNames.ContainsKey($sev)) { $SeverityNames[$sev] } else { "UNK($sev)" }
            $escMsg = $msg.Replace('\','\\').Replace('"','\"').Replace("`r",'').Replace("`n",'\n')
            $textList.Add("{`"t`":$tsUs,`"s`":`"$sevStr`",`"m`":`"$escMsg`"}")
        }
    } catch [System.IO.EndOfStreamException] {
        Write-Warning "Truncated trailing packet at offset $pos ignored."
        break
    }
}

$leafName  = Split-Path -Leaf $resolvedIn
$telemJson = '[' + ($telemList -join ',') + ']'
$textJson  = '[' + ($textList -join ',') + ']'

$html = @'
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>FPV Drone IMU &amp; Orientation Visualizer — __LOG_NAME__</title>
<style>
  :root {
    --bg: #0f172a; --card: #1e293b; --border: #334155; --fg: #f1f5f9; --muted: #94a3b8;
    --c-x: #f43f5e; --c-y: #22c55e; --c-z: #38bdf8; --accent: #6366f1; --warn: #f59e0b; --err: #ef4444;
  }
  * { box-sizing: border-box; }
  body { margin: 0; padding: 16px; background: var(--bg); color: var(--fg); font-family: system-ui, -apple-system, sans-serif; font-size: 13px; }
  .wrap { max-width: 1280px; margin: 0 auto; display: flex; flex-direction: column; gap: 12px; }
  .header { display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between; gap: 10px; }
  h1 { margin: 0; font-size: 18px; }
  .sub { color: var(--muted); font-size: 12px; }
  .controls { display: flex; flex-wrap: wrap; align-items: center; gap: 8px; background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 10px 12px; }
  button, select { background: #0f172a; color: var(--fg); border: 1px solid var(--border); border-radius: 6px; padding: 5px 10px; font-size: 12px; cursor: pointer; }
  button.primary { background: var(--accent); border-color: var(--accent); font-weight: 600; }
  input[type=range] { flex: 1; min-width: 180px; accent-color: var(--accent); }
  .grid { display: grid; grid-template-columns: 380px 1fr; gap: 12px; }
  @media (max-width: 900px) { .grid { grid-template-columns: 1fr; } }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 12px; display: flex; flex-direction: column; gap: 8px; }
  .card-title { display: flex; justify-content: space-between; align-items: center; font-weight: 600; font-size: 13px; }
  .legend { display: flex; gap: 10px; font-size: 11px; font-family: ui-monospace, monospace; }
  .dot { display: inline-block; width: 8px; height: 8px; border-radius: 50%; margin-right: 4px; }
  canvas { width: 100%; display: block; border-radius: 6px; background: #0b1220; }
  .metrics { display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; font-family: ui-monospace, monospace; font-size: 12px; }
  .metric { background: #0b1220; border: 1px solid var(--border); border-radius: 6px; padding: 6px 8px; }
  .metric span { display: block; color: var(--muted); font-size: 10px; }
  .logs { max-height: 180px; overflow-y: auto; font-family: ui-monospace, monospace; font-size: 12px; background: #0b1220; border-radius: 6px; padding: 8px; }
  .log-row { padding: 2px 0; border-bottom: 1px solid #1e293b; }
  .sev-INFO { color: #38bdf8; } .sev-WARN { color: var(--warn); } .sev-ERROR { color: var(--err); font-weight: 700; }
</style>
</head>
<body>
<div class="wrap">
  <div class="header">
    <div>
      <h1>FPV Drone IMU &amp; Orientation Visualizer — <span id="fname">__LOG_NAME__</span></h1>
      <div class="sub" id="summary"></div>
    </div>
    <div style="display:flex;gap:8px;align-items:center;">
      <label class="sub">Estimator:
        <select id="estMode">
          <option value="comp">Complementary Filter (Gyro + Accel)</option>
          <option value="accel">Accel Tilt Only</option>
          <option value="gyro">Gyro Integration Only</option>
        </select>
      </label>
    </div>
  </div>

  <div class="controls">
    <button id="btnPlay" class="primary">Play</button>
    <button id="btnReset">Reset</button>
    <select id="speed">
      <option value="0.25">0.25x</option>
      <option value="0.5">0.5x</option>
      <option value="1" selected>1x</option>
      <option value="2">2x</option>
    </select>
    <input id="scrubber" type="range" min="0" max="0" value="0" />
    <span id="timeLabel" style="font-family:ui-monospace,monospace;min-width:95px;text-align:right;">0.000s</span>
  </div>

  <div class="grid">
    <div class="card">
      <div class="card-title">
        <span>3D Drone Attitude (FRD Frame)</span>
        <span class="sub">Red=Fwd Green=Right Blue=Down</span>
      </div>
      <canvas id="cv3d" width="360" height="320"></canvas>
      <div class="metrics">
        <div class="metric"><span>ROLL</span><strong id="mRoll" style="color:var(--c-x)">0.0°</strong></div>
        <div class="metric"><span>PITCH</span><strong id="mPitch" style="color:var(--c-y)">0.0°</strong></div>
        <div class="metric"><span>YAW</span><strong id="mYaw" style="color:var(--c-z)">0.0°</strong></div>
        <div class="metric"><span>GYRO (°/s)</span><strong id="mGyro">0, 0, 0</strong></div>
        <div class="metric"><span>ACCEL (g)</span><strong id="mAccel">0, 0, 0</strong></div>
        <div class="metric"><span>|ACCEL|</span><strong id="mGnorm">0.00 g</strong></div>
      </div>
    </div>

    <div style="display:flex;flex-direction:column;gap:12px;">
      <div class="card">
        <div class="card-title">
          <span>Estimated Orientation (deg)</span>
          <div class="legend">
            <span><i class="dot" style="background:var(--c-x)"></i>Roll</span>
            <span><i class="dot" style="background:var(--c-y)"></i>Pitch</span>
            <span><i class="dot" style="background:var(--c-z)"></i>Yaw</span>
          </div>
        </div>
        <canvas id="cvOrient" width="800" height="145"></canvas>
      </div>
      <div class="card">
        <div class="card-title">
          <span>Gyroscope (°/s)</span>
          <div class="legend">
            <span><i class="dot" style="background:var(--c-x)"></i>Gx (Roll)</span>
            <span><i class="dot" style="background:var(--c-y)"></i>Gy (Pitch)</span>
            <span><i class="dot" style="background:var(--c-z)"></i>Gz (Yaw)</span>
          </div>
        </div>
        <canvas id="cvGyro" width="800" height="145"></canvas>
      </div>
      <div class="card">
        <div class="card-title">
          <span>Accelerometer (g — FRD resting Z ≈ -1.00 g)</span>
          <div class="legend">
            <span><i class="dot" style="background:var(--c-x)"></i>Ax (Fwd)</span>
            <span><i class="dot" style="background:var(--c-y)"></i>Ay (Right)</span>
            <span><i class="dot" style="background:var(--c-z)"></i>Az (Down)</span>
          </div>
        </div>
        <canvas id="cvAccel" width="800" height="145"></canvas>
      </div>
    </div>
  </div>

  <div class="card">
    <div class="card-title"><span>System / Init Event Logs</span><span class="sub" id="logCount"></span></div>
    <div class="logs" id="logBox"></div>
  </div>
</div>

<script>
// Row layout: [ts_us, gx_mdps, gy_mdps, gz_mdps, ax_mg, ay_mg, az_mg, m1, m2, m3, m4, vbat_mv]
const RAW_TELEM = __TELEM_JSON__;
const TEXT_LOGS = __TEXT_JSON__;

const RAD2DEG = 180 / Math.PI;
const DEG2RAD = Math.PI / 180;

let samples = [];
let idx = 0;
let playing = false;
let lastFrameTs = 0;

function computeEstimates(mode) {
  samples = [];
  let roll = 0, pitch = 0, yaw = 0;
  const alpha = 0.98;

  for (let i = 0; i < RAW_TELEM.length; i++) {
    const r = RAW_TELEM[i];
    const t = r[0] / 1e6;
    const gx = r[1] / 1000, gy = r[2] / 1000, gz = r[3] / 1000; // deg/s
    const ax = r[4] / 1000, ay = r[5] / 1000, az = r[6] / 1000; // g
    const dt = i === 0 ? 0 : Math.min(0.1, Math.max(0, t - RAW_TELEM[i - 1][0] / 1e6));

    // FRD resting flat has accel = (0, 0, -1g), so gravity reaction vector is (-ax, -ay, -az)
    const accRoll  = Math.atan2(-ay, -az) * RAD2DEG;
    const accPitch = Math.atan2(ax, Math.sqrt(ay * ay + az * az)) * RAD2DEG;

    if (i === 0 && mode !== "gyro") {
      roll = isFinite(accRoll) ? accRoll : 0;
      pitch = isFinite(accPitch) ? accPitch : 0;
      yaw = 0;
    } else if (mode === "accel") {
      roll = accRoll; pitch = accPitch; yaw = 0;
    } else if (mode === "gyro") {
      roll += gx * dt; pitch += gy * dt; yaw += gz * dt;
    } else {
      roll  = alpha * (roll  + gx * dt) + (1 - alpha) * accRoll;
      pitch = alpha * (pitch + gy * dt) + (1 - alpha) * accPitch;
      yaw  += gz * dt;
    }

    samples.push({ t, gx, gy, gz, ax, ay, az, roll, pitch, yaw });
  }
}

function drawPlot(canvas, series, colors, unit) {
  const ctx = canvas.getContext("2d");
  const W = canvas.width, H = canvas.height;
  ctx.clearRect(0, 0, W, H);
  if (samples.length < 2) {
    ctx.fillStyle = "#94a3b8"; ctx.font = "13px system-ui";
    ctx.fillText("No telemetry samples in log", 16, H / 2);
    return;
  }

  let minV = Infinity, maxV = -Infinity;
  for (const s of series) for (const v of s) { if (v < minV) minV = v; if (v > maxV) maxV = v; }
  if (minV === maxV) { minV -= 1; maxV += 1; }
  const pad = (maxV - minV) * 0.1;
  minV -= pad; maxV += pad;

  const left = 52, right = 12, top = 12, bot = 18;
  const pw = W - left - right, ph = H - top - bot;
  const yOf = v => top + ph * (1 - (v - minV) / (maxV - minV));

  // Grid + zero line
  ctx.strokeStyle = "#1e293b"; ctx.lineWidth = 1;
  ctx.fillStyle = "#64748b"; ctx.font = "11px ui-monospace, monospace";
  for (let g = 0; g <= 4; g++) {
    const val = minV + (maxV - minV) * (g / 4);
    const y = yOf(val);
    ctx.beginPath(); ctx.moveTo(left, y); ctx.lineTo(W - right, y); ctx.stroke();
    ctx.fillText(val.toFixed(1), 4, y + 3);
  }
  if (minV < 0 && maxV > 0) {
    ctx.strokeStyle = "#475569";
    ctx.beginPath(); ctx.moveTo(left, yOf(0)); ctx.lineTo(W - right, yOf(0)); ctx.stroke();
  }

  // Lines
  const t0 = samples[0].t, tSpan = Math.max(1e-6, samples[samples.length - 1].t - t0);
  series.forEach((arr, si) => {
    ctx.strokeStyle = colors[si]; ctx.lineWidth = 1.6;
    ctx.beginPath();
    for (let i = 0; i < arr.length; i++) {
      const x = left + pw * ((samples[i].t - t0) / tSpan);
      const y = yOf(arr[i]);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    }
    ctx.stroke();
  });

  // Playhead cursor
  const cx = left + pw * ((samples[idx].t - t0) / tSpan);
  ctx.strokeStyle = "#f8fafc"; ctx.lineWidth = 1.5; ctx.setLineDash([4, 3]);
  ctx.beginPath(); ctx.moveTo(cx, top); ctx.lineTo(cx, H - bot); ctx.stroke();
  ctx.setLineDash([]);
}

function drawQuad3D(s) {
  const cv = document.getElementById("cv3d");
  const ctx = cv.getContext("2d");
  const W = cv.width, H = cv.height;
  ctx.clearRect(0, 0, W, H);

  const cr = Math.cos(s.roll * DEG2RAD),  sr = Math.sin(s.roll * DEG2RAD);
  const cp = Math.cos(s.pitch * DEG2RAD), sp = Math.sin(s.pitch * DEG2RAD);
  const cy = Math.cos(s.yaw * DEG2RAD),   sy = Math.sin(s.yaw * DEG2RAD);

  // ZYX (Yaw-Pitch-Roll) body-to-world rotation matrix in FRD
  function rot(v) {
    const [x, y, z] = v;
    const x1 = x * (cy * cp) + y * (cy * sp * sr - sy * cr) + z * (cy * sp * cr + sy * sr);
    const y1 = x * (sy * cp) + y * (sy * sp * sr + cy * cr) + z * (sy * sp * cr - cy * sr);
    const z1 = x * (-sp)     + y * (cp * sr)                + z * (cp * cr);
    return [x1, y1, z1];
  }

  // Camera view: looking from behind-right-above toward origin
  function project(p) {
    // Map FRD (x=fwd, y=right, z=down) to screen coordinates
    const vx =  p[1] * 0.85 - p[0] * 0.45;
    const vy =  p[2] * 0.85 - p[0] * 0.35 - p[1] * 0.15;
    const depth = 4.5 - (p[0] * 0.6 + p[1] * 0.4);
    const scale = 280 / Math.max(1.5, depth);
    return [W / 2 + vx * scale, H / 2 + vy * scale, depth];
  }

  function line3d(a, b, color, width) {
    const p1 = project(rot(a)), p2 = project(rot(b));
    ctx.strokeStyle = color; ctx.lineWidth = width; ctx.lineCap = "round";
    ctx.beginPath(); ctx.moveTo(p1[0], p1[1]); ctx.lineTo(p2[0], p2[1]); ctx.stroke();
  }

  // Reference horizon ring
  ctx.strokeStyle = "#1e293b"; ctx.lineWidth = 1;
  ctx.beginPath();
  for (let a = 0; a <= 64; a++) {
    const th = (a / 64) * Math.PI * 2;
    const pt = project([Math.cos(th) * 1.4, Math.sin(th) * 1.4, 0]);
    if (a === 0) ctx.moveTo(pt[0], pt[1]); else ctx.lineTo(pt[0], pt[1]);
  }
  ctx.stroke();

  // Body axes (FRD)
  line3d([0,0,0], [1.25,0,0], "#f43f5e", 2.5); // +X Forward
  line3d([0,0,0], [0,1.0,0],  "#22c55e", 2.0); // +Y Right
  line3d([0,0,0], [0,0,0.85], "#38bdf8", 2.0); // +Z Down

  // Quad-X arms (front motors highlighted amber/red, rear cyan)
  const L = 0.85;
  const motors = [
    { pos: [ L,  L, 0], color: "#f43f5e", label: "FR" },
    { pos: [ L, -L, 0], color: "#f43f5e", label: "FL" },
    { pos: [-L,  L, 0], color: "#94a3b8", label: "RR" },
    { pos: [-L, -L, 0], color: "#94a3b8", label: "RL" },
  ];
  line3d([-L, -L, 0], [ L,  L, 0], "#e2e8f0", 5);
  line3d([-L,  L, 0], [ L, -L, 0], "#e2e8f0", 5);

  // Center fuselage plate
  const plate = [[0.35,0.22,0],[0.35,-0.22,0],[-0.35,-0.22,0],[-0.35,0.22,0]].map(p => project(rot(p)));
  ctx.fillStyle = "rgba(99, 102, 241, 0.35)";
  ctx.strokeStyle = "#818cf8"; ctx.lineWidth = 1.5;
  ctx.beginPath();
  plate.forEach((p, i) => i === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1]));
  ctx.closePath(); ctx.fill(); ctx.stroke();

  // Prop discs
  for (const m of motors) {
    const c = project(rot(m.pos));
    ctx.beginPath(); ctx.arc(c[0], c[1], 18, 0, Math.PI * 2);
    ctx.fillStyle = m.color + "33"; ctx.fill();
    ctx.strokeStyle = m.color; ctx.lineWidth = 2; ctx.stroke();
    ctx.fillStyle = "#f8fafc"; ctx.font = "10px ui-monospace, monospace";
    ctx.fillText(m.label, c[0] - 6, c[1] + 3);
  }
}

function renderAll() {
  if (!samples.length) return;
  const s = samples[idx];
  document.getElementById("scrubber").value = idx;
  document.getElementById("timeLabel").textContent = s.t.toFixed(3) + "s";
  document.getElementById("mRoll").textContent  = s.roll.toFixed(1) + "°";
  document.getElementById("mPitch").textContent = s.pitch.toFixed(1) + "°";
  document.getElementById("mYaw").textContent   = s.yaw.toFixed(1) + "°";
  document.getElementById("mGyro").textContent  = `${s.gx.toFixed(1)}, ${s.gy.toFixed(1)}, ${s.gz.toFixed(1)}`;
  document.getElementById("mAccel").textContent = `${s.ax.toFixed(2)}, ${s.ay.toFixed(2)}, ${s.az.toFixed(2)}`;
  const gNorm = Math.sqrt(s.ax*s.ax + s.ay*s.ay + s.az*s.az);
  document.getElementById("mGnorm").textContent = gNorm.toFixed(2) + " g";

  drawQuad3D(s);
  drawPlot(document.getElementById("cvOrient"),
    [samples.map(x => x.roll), samples.map(x => x.pitch), samples.map(x => x.yaw)],
    ["#f43f5e", "#22c55e", "#38bdf8"]);
  drawPlot(document.getElementById("cvGyro"),
    [samples.map(x => x.gx), samples.map(x => x.gy), samples.map(x => x.gz)],
    ["#f43f5e", "#22c55e", "#38bdf8"]);
  drawPlot(document.getElementById("cvAccel"),
    [samples.map(x => x.ax), samples.map(x => x.ay), samples.map(x => x.az)],
    ["#f43f5e", "#22c55e", "#38bdf8"]);
}

function tick(now) {
  if (!playing || samples.length < 2) return;
  const spd = parseFloat(document.getElementById("speed").value);
  const dtWall = Math.min(0.05, (now - lastFrameTs) / 1000) * spd;
  lastFrameTs = now;
  const targetT = samples[idx].t + dtWall;
  while (idx < samples.length - 1 && samples[idx].t < targetT) idx++;
  if (idx >= samples.length - 1) { playing = false; document.getElementById("btnPlay").textContent = "Play"; }
  renderAll();
  if (playing) requestAnimationFrame(tick);
}

// Init UI
computeEstimates("comp");
const scrub = document.getElementById("scrubber");
scrub.max = Math.max(0, samples.length - 1);
const dur = samples.length > 1 ? (samples[samples.length - 1].t - samples[0].t).toFixed(2) : "0.00";
const hz  = samples.length > 1 ? (samples.length / Math.max(0.001, samples[samples.length - 1].t - samples[0].t)).toFixed(1) : "0";
document.getElementById("summary").textContent = `${samples.length} telemetry frames (${dur}s @ ~${hz} Hz) · ${TEXT_LOGS.length} text events`;

document.getElementById("logCount").textContent = `${TEXT_LOGS.length} events`;
const logBox = document.getElementById("logBox");
logBox.innerHTML = TEXT_LOGS.map(l =>
  `<div class="log-row"><span class="sub">[${(l.t/1e6).toFixed(3)}s]</span> <span class="sev-${l.s}">${l.s.padEnd(5)}</span> ${l.m}</div>`
).join("") || '<div class="sub">No text events recorded.</div>';

scrub.oninput = () => { idx = parseInt(scrub.value, 10); renderAll(); };
document.getElementById("estMode").onchange = (e) => { computeEstimates(e.target.value); renderAll(); };
document.getElementById("btnReset").onclick = () => { playing = false; idx = 0; document.getElementById("btnPlay").textContent = "Play"; renderAll(); };
document.getElementById("btnPlay").onclick = () => {
  if (samples.length < 2) return;
  if (idx >= samples.length - 1) idx = 0;
  playing = !playing;
  document.getElementById("btnPlay").textContent = playing ? "Pause" : "Play";
  if (playing) { lastFrameTs = performance.now(); requestAnimationFrame(tick); }
};

renderAll();
</script>
</body>
</html>
'@

$html = $html.Replace('__LOG_NAME__', $leafName).Replace('__TELEM_JSON__', $telemJson).Replace('__TEXT_JSON__', $textJson)
[System.IO.File]::WriteAllText($OutHtml, $html, [System.Text.Encoding]::UTF8)

Write-Output "Generated $OutHtml ($($telemList.Count) telemetry frames, $($textList.Count) text logs)"
if ($Open) {
    Start-Process $OutHtml
}
