# Envia execute_code al Add-in (lee codigo con .NET para evitar envoltorio PSObject).
$ErrorActionPreference = 'Stop'
$codePath = $args[0]
$outPath = $args[1]
$code = [System.IO.File]::ReadAllText($codePath)
$c = New-Object System.Net.Sockets.TcpClient
$c.Connect('127.0.0.1', 9876)
$c.ReceiveTimeout = 300000
$s = $c.GetStream()
$obj = @{ type = 'execute_code'; params = @{ code = $code } }
$req = ($obj | ConvertTo-Json -Depth 5 -Compress) + [char]10
$b = [System.Text.Encoding]::UTF8.GetBytes($req)
$s.Write($b, 0, $b.Length)
$r = New-Object System.IO.StreamReader($s, [System.Text.Encoding]::UTF8)
try {
    $line = $r.ReadLine()
    if ($outPath) { [System.IO.File]::WriteAllText($outPath, $line) }
    Write-Output $line
} catch {
    Write-Output ('SIN_RESPUESTA: ' + $_.Exception.Message)
} finally {
    $c.Close()
}
