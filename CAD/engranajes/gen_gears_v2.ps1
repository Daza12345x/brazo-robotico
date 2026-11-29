# Engranajes m0.8 diente grande: G25 (pinza x2 + muneca) y G21 (loco). Taladro 3.0.
$ErrorActionPreference = 'Stop'

function New-InvoluteGearSTL {
    param(
        [string]$Path,
        [double]$Module = 0.8,
        [int]$Teeth = 25,
        [double]$PressureAngleDeg = 20.0,
        [double]$Thickness = 6.0,
        [double]$BoreDia = 3.0,
        [double]$Backlash = 0.08,
        [int]$FlankSteps = 8
    )
    $alpha = $PressureAngleDeg * [Math]::PI / 180.0
    $r = $Module * $Teeth / 2.0
    $rb = $r * [Math]::Cos($alpha)
    $ra = $r + $Module
    $rf = $r - 1.25 * $Module
    if ($rf -lt 0.5) { $rf = 0.5 }
    $pitch = 2.0 * [Math]::PI / $Teeth
    $halfTooth = [Math]::PI / (2.0 * $Teeth) - ($Backlash / 2.0) / $r
    $outerX = New-Object System.Collections.Generic.List[double]
    $outerY = New-Object System.Collections.Generic.List[double]
    $addPt = { param([double]$a, [double]$rk)
        $x = [Math]::Cos($a) * $rk
        $y = [Math]::Sin($a) * $rk
        $outerX.Add($x); $outerY.Add($y)
    }.GetNewClosure()
    $r0 = [Math]::Max($rf, $rb * 1.0001)
    for ($k = 0; $k -lt $Teeth; $k++) {
        $c = $k * $pitch
        $tP = 0.0
        if ($r -gt $rb) { $tt = [Math]::Sqrt($r*$r - $rb*$rb)/$rb; $tP = $tt - [Math]::Atan($tt) }
        $tt2 = [Math]::Sqrt($ra*$ra - $rb*$rb)/$rb; $tT = $tt2 - [Math]::Atan($tt2)
        $rootHalf = $halfTooth + $tP
        $tipHalf = $halfTooth + ($tP - $tT)
        $aRootR = $c - $rootHalf
        $aRootL = $c + $rootHalf
        $aTipR = $c - $tipHalf
        $aTipL = $c + $tipHalf
        &$addPt $aRootR $rf
        for ($s = 1; $s -le $FlankSteps; $s++) {
            $f = $s / [double]$FlankSteps
            $rk = $r0 + ($ra - $r0) * $f
            $invk = 0.0
            if ($rk -gt $rb) { $tt = [Math]::Sqrt($rk*$rk - $rb*$rb)/$rb; $invk = $tt - [Math]::Atan($tt) }
            $a = $c - ($halfTooth + ($tP - $invk))
            &$addPt $a $rk
        }
        for ($s = 1; $s -le 2; $s++) {
            $a = $aTipR + ($aTipL - $aTipR) * ($s / 3.0)
            &$addPt $a $ra
        }
        for ($s = ($FlankSteps - 1); $s -ge 0; $s--) {
            $f = $s / [double]$FlankSteps
            $rk = $r0 + ($ra - $r0) * $f
            $invk = 0.0
            if ($rk -gt $rb) { $tt = [Math]::Sqrt($rk*$rk - $rb*$rb)/$rb; $invk = $tt - [Math]::Atan($tt) }
            $a = $c + ($halfTooth + ($tP - $invk))
            &$addPt $a $rk
        }
        &$addPt $aRootL $rf
        $aMid = $c + $pitch / 2.0
        &$addPt $aMid $rf
    }
    $N = $outerX.Count
    $rbore = $BoreDia / 2.0
    $hz = $Thickness / 2.0
    $sw = New-Object System.IO.StreamWriter($Path, $false, [System.Text.Encoding]::ASCII)
    $sw.WriteLine("solid gear_z$Teeth")
    function Write-Tri([double]$ax,[double]$ay,[double]$az,[double]$bx,[double]$by,[double]$bz,[double]$cx,[double]$cy,[double]$cz) {
        $ux = $bx - $ax; $uy = $by - $ay; $uz = $bz - $az
        $vx = $cx - $ax; $vy = $cy - $ay; $vz = $cz - $az
        $nx = $uy * $vz - $uz * $vy
        $ny = $uz * $vx - $ux * $vz
        $nz = $ux * $vy - $uy * $vx
        $len = [Math]::Sqrt($nx*$nx + $ny*$ny + $nz*$nz)
        if ($len -gt 0) { $nx = $nx/$len; $ny = $ny/$len; $nz = $nz/$len }
        $sw.WriteLine(("facet normal {0:e6} {1:e6} {2:e6}" -f $nx,$ny,$nz))
        $sw.WriteLine(" outer loop")
        $sw.WriteLine(("  vertex {0:e6} {1:e6} {2:e6}" -f $ax,$ay,$az))
        $sw.WriteLine(("  vertex {0:e6} {1:e6} {2:e6}" -f $bx,$by,$bz))
        $sw.WriteLine(("  vertex {0:e6} {1:e6} {2:e6}" -f $cx,$cy,$cz))
        $sw.WriteLine(" endloop")
        $sw.WriteLine("endfacet")
    }
    for ($i = 0; $i -lt $N; $i++) {
        $j = ($i + 1) % $N
        $oxi = $outerX[$i]; $oyi = $outerY[$i]
        $oxj = $outerX[$j]; $oyj = $outerY[$j]
        $ai = 2.0 * [Math]::PI * $i / $N
        $aj = 2.0 * [Math]::PI * $j / $N
        $bxi = [Math]::Cos($ai) * $rbore; $byi = [Math]::Sin($ai) * $rbore
        $bxj = [Math]::Cos($aj) * $rbore; $byj = [Math]::Sin($aj) * $rbore
        Write-Tri $bxi $byi $hz $oxi $oyi $hz $oxj $oyj $hz
        Write-Tri $bxi $byi $hz $oxj $oyj $hz $bxj $byj $hz
        Write-Tri $bxi $byi (-$hz) $oxj $oyj (-$hz) $oxi $oyi (-$hz)
        Write-Tri $bxi $byi (-$hz) $bxj $byj (-$hz) $oxj $oyj (-$hz)
        Write-Tri $oxi $oyi (-$hz) $oxi $oyi $hz $oxj $oyj $hz
        Write-Tri $oxi $oyi (-$hz) $oxj $oyj $hz $oxj $oyj (-$hz)
        Write-Tri $bxi $byi (-$hz) $bxi $byi $hz $bxj $byj $hz
        Write-Tri $bxi $byi (-$hz) $bxj $byj (-$hz) $bxj $byj $hz
    }
    $sw.WriteLine("endsolid gear_z$Teeth")
    $sw.Close()
    return [pscustomobject]@{ Z = $Teeth; Puntos = $N; Facetas = ($N*8); TipDia = (2*$ra); PitchDia = (2*$r); RootDia = (2*$rf) }
}

$outDir = 'C:\Users\dazar\brazo-robotico\CAD\engranajes'
$g25 = New-InvoluteGearSTL -Path "$outDir\G25_m0p8_z25_b6_bore3p0.stl" -Module 0.8 -Teeth 25 -Thickness 6.0 -BoreDia 3.0 -Backlash 0.08
$g25 | Format-Table -AutoSize | Out-String | Write-Output
$g21 = New-InvoluteGearSTL -Path "$outDir\G21_m0p8_z21_b6_bore3p0.stl" -Module 0.8 -Teeth 21 -Thickness 6.0 -BoreDia 3.0 -Backlash 0.08
$g21 | Format-Table -AutoSize | Out-String | Write-Output
Get-ChildItem "$outDir\G2*_m0p8*.stl" | Select-Object Name, Length
