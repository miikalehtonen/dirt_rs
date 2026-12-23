# Repack the linear scan data used by world.frag. The resulting raw buffer is
# shipped with the source so neither this step nor a network is needed to play.
# Poly Haven CC0. https://polyhaven.com/a/gravelly_sand and /a/brown_mud_03
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Drawing
$root = Split-Path -Parent $PSScriptRoot
$cache = Join-Path $root 'target'
[void][System.IO.Directory]::CreateDirectory($cache)
$channels = [ordered]@{
    'gravelly_sand/gravelly_sand_disp_1k.png' = '93805CEBCF5E360140AE2583167A6E64102C53DC48EE3BA52997AC3BB1191F52'
    'brown_mud_03/brown_mud_03_disp_1k.png'   = 'F2809248E8E11A6A43F89570732396E0C47BE4D0B471312C400DFD19447BFCCE'
    'gravelly_sand/gravelly_sand_ao_1k.png'   = '32AD45A635362CD262B75F3B0B0C4E1F6590BEA15B979A04173F9A1A6D294817'
}
$bytes = [byte[]]::new(1024 * 1024 * 3)
$source = [byte[]]::new($bytes.Length)
$channel = 0
foreach ($path in $channels.Keys) {
    $file = Join-Path $cache (Split-Path -Leaf $path)
    if (!(Test-Path -LiteralPath $file)) {
        Invoke-WebRequest "https://dl.polyhaven.org/file/ph-assets/Textures/png/1k/$path" -OutFile $file
    }
    if ((Get-FileHash -LiteralPath $file).Hash -ne $channels[$path]) { throw "Unexpected asset hash for $file" }
    $map = [System.Drawing.Bitmap]::new($file)
    try {
        if ($map.Width -ne 1024 -or $map.Height -ne 1024) { throw "Expected a 1K map" }
        $area = [System.Drawing.Rectangle]::new(0,0,1024,1024)
        $data = $map.LockBits($area, [System.Drawing.Imaging.ImageLockMode]::ReadOnly,
                              [System.Drawing.Imaging.PixelFormat]::Format24bppRgb)
        try {
            if ($data.Stride -ne 3072) { throw 'Unexpected scanline stride' }
            [System.Runtime.InteropServices.Marshal]::Copy($data.Scan0, $source, 0, $source.Length)
        } finally { $map.UnlockBits($data) }
    } finally { $map.Dispose() }
    for ($i = 0; $i -lt $source.Length; $i += 3) {
        $bytes[$i + $channel] = $source[$i]
    }
    $channel++
}
[System.IO.File]::WriteAllBytes((Join-Path $root 'assets/ground_relief.rgb'), $bytes)
