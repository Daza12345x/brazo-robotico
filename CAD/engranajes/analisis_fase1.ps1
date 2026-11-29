# Fase 1: extrae ejes J1..J4, longitudes y TCP desde joints_raw.json + censo.
$ErrorActionPreference='Stop'
$outer = Get-Content -Raw 'C:\Users\dazar\brazo-robotico\CAD\engranajes\joints_raw.json' | ConvertFrom-Json
$j = $outer.result.result | ConvertFrom-Json
$cyl = $j.cyl; $pln = $j.pln
function DistPointLine($p,$l,$d){ $vx=$p[0]-$l[0];$vy=$p[1]-$l[1];$vz=$p[2]-$l[2];$t=$vx*$d[0]+$vy*$d[1]+$vz*$d[2];$dd=$vx*$vx+$vy*$vy+$vz*$vz; return [Math]::Sqrt([Math]::Max(0,$dd-$t*$t)),$t }
function DistLineLine($p1,$d1,$p2,$d2){
  $ux=$d1[0];$uy=$d1[1];$uz=$d1[2]
  $wx=@($p1[0]-$p2[0],$p1[1]-$p2[1],$p1[2]-$p2[2])
  $a=1.0; $b=$ux*$d2[0]+$uy*$d2[1]+$uz*$d2[2]; $cc=1.0
  $d=$ux*$wx[0]+$uy*$wx[1]+$uz*$wx[2]; $e=$d2[0]*$wx[0]+$d2[1]*$wx[1]+$d2[2]*$wx[2]
  $D=$a*$cc-$b*$b
  if ([Math]::Abs($D) -lt 1e-9) { return $null }
  $sc=($b*$e-$cc*$d)/$D; $tc=($a*$e-$b*$d)/$D
  $dx=$wx[0]+$sc*$ux-$tc*$d2[0]; $dy=$wx[1]+$sc*$uy-$tc*$d2[1]; $dz=$wx[2]+$sc*$uz-$tc*$d2[2]
  $dist=[Math]::Sqrt($dx*$dx+$dy*$dy+$dz*$dz)
  $c1=@($p1[0]+$sc*$ux,$p1[1]+$sc*$uy,$p1[2]+$sc*$uz)
  $c2=@($p2[0]+$tc*$d2[0],$p2[1]+$tc*$d2[1],$p2[2]+$tc*$d2[2])
  return @{dist=$dist;c1=$c1;c2=$c2;sc=$sc;tc=$tc}
}
# J1: eje vertical del anillo MB1R (r 2.8-5) y asiento MB1M r~4.87
$j1 = $cyl | Where-Object { $_.d[2] -eq 1 -and $_.r -ge 2.5 -and $_.r -le 6.0 -and $_.c -in @('MB1R','MB1M') } | Select-Object -First 8
Write-Output "=== J1 candidatos (vertical, base) ==="
$j1 | Format-Table i,c,r,p,a -AutoSize | Out-String | Write-Output
# Ejes de servo (r 0.28-0.32) por ocurrencia
Write-Output "=== Ejes de salida de cada servo (r~0.3) ==="
$cyl | Where-Object { ($_.c -eq 'mg996R') -and ($_.r -ge 0.25 -and $_.r -le 0.35) -and ($_.a -gt 1.5) } | Select-Object i,d,r,p,a | Format-Table -AutoSize | Out-String | Write-Output
# Horns: centros (r 0.28-0.32, idx 9,13,18) y 4pad idx 14
Write-Output "=== Horns (bore central) ==="
$cyl | Where-Object { ($_.c -eq 'mg996_arm_round' -or $_.c -eq 'mg996_arm_4pad') -and ($_.r -ge 0.25 -and $_.r -le 0.35) } | Select-Object i,d,r,p,a | Format-Table -AutoSize | Out-String | Write-Output
