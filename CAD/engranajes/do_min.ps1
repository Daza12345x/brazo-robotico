$ErrorActionPreference = 'Stop'
$codeFile = 'C:\Users\dazar\brazo-robotico\CAD\engranajes\t_min.py'
$code = Get-Content -Raw $codeFile
$c = New-Object System.Net.Sockets.TcpClient
$c.Connect('127.0.0.1', 9876)
$c.ReceiveTimeout = 40000
$s = $c.GetStream()
$obj = @{ type = 'execute_code'; params = @{ code = $code } }
$req = ($obj | ConvertTo-Json -Depth 5 -Compress) + [char]10
$b = [System.Text.Encoding]::UTF8.GetBytes($req)
$s.Write($b, 0, $b.Length)
$r = New-Object System.IO.StreamReader($s, [System.Text.Encoding]::UTF8)
try {
    $line = $r.ReadLine()
    Write-Output $line
} catch {
    Write-Output ('SIN_RESPUESTA: ' + $_.Exception.Message)
} finally {
    $c.Close()
}
