# Verificacion cinematica y geometrica de la transmision 40T/34T
$ErrorActionPreference = 'Stop'
$m = 0.5
$alphaDeg = 20.0
$alpha = $alphaDeg * [Math]::PI / 180.0
function Get-CR([int]$z1, [int]$z2) {
    $r1 = $m * $z1 / 2.0; $r2 = $m * $z2 / 2.0
    $rb1 = $r1 * [Math]::Cos($alpha); $rb2 = $r2 * [Math]::Cos($alpha)
    $ra1 = $r1 + $m; $ra2 = $r2 + $m
    $ad = $m * ($z1 + $z2) / 2.0
    $num = [Math]::Sqrt($ra1*$ra1 - $rb1*$rb1) + [Math]::Sqrt($ra2*$ra2 - $rb2*$rb2) - $ad * [Math]::Sin($alpha)
    $den = [Math]::PI * $m * [Math]::Cos($alpha)
    return $num / $den
}
'CR 40-40 = ' + (Get-CR 40 40)
'CR 40-34 = ' + (Get-CR 40 34)
'a 40-40 = ' + ($m*(40+40)/2.0) + ' mm (pinza)'
'a 40-34 = ' + ($m*(40+34)/2.0) + ' mm (antebrazo)'
'tren servo-eje en linea = ' + (($m*(40+34)/2.0) + ($m*(40+34)/2.0)) + ' mm'
'espesor diente con backlash 0.08 = ' + ([Math]::PI*$m/2.0 - 0.08) + ' mm (nominal ' + ([Math]::PI*$m/2.0) + ')'
'holgura fondoacyjnych = ' + ($m*(40+40)/2.0 - ($m*40/2.0+$m) - ($m*40/2.0-1.25*$m)) + ' mm (debe ser 0.25*m=0.125)'
# Verificacion STL: caja envolvente y radios
foreach ($f in @('C:\Users\dazar\brazo-robotico\CAD\engranajes\G40_m0p5_z40_b6_piloto2p0.stl','C:\Users\dazar\brazo-robotico\CAD\engranajes\G34_m0p5_z34_b6_M2.stl')) {
    Write-Output ('--- ' + $f)
    $minX=1e9;$maxX=-1e9;$minY=1e9;$maxY=-1e9;$minZ=1e9;$maxZ=-1e9;$maxR=0;$minRnz=1e9;$nv=0
    foreach ($ln in [System.IO.File]::ReadLines($f)) {
        $t = $ln.Trim()
        if ($t.StartsWith('vertex')) {
            $p = $t.Split(' ', [System.StringSplitOptions]::RemoveEmptyEntries)
            $x=[double]$p[1];$y=[double]$p[2];$z=[double]$p[3]
            if($x -lt $minX){$minX=$x}; if($x -gt $maxX){$maxX=$x}
            if($y -lt $minY){$minY=$y}; if($y -gt $maxY){$maxY=$y}
            if($z -lt $minZ){$minZ=$z}; if($z -gt $maxZ){$maxZ=$z}
            $rr=[Math]::Sqrt($x*$x+$y*$y)
            if($rr -gt $maxR){$maxR=$rr}
            if([Math]::Abs($z) -gt 2.9 -and $rr -lt $minRnz){$minRnz=$rr}
            $nv++
        }
    }
    'caja X=' + ($maxX-$minX) + ' Y=' + ($maxY-$minY) + ' Z=' + ($maxZ-$minZ)
    'tip radio max=' + $maxR + ' (esperado ' + ($(if($f -like '*z40*'){10.5}else{9.0})) + ')'
    'vertices=' + $nv
}
