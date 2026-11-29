# Envia execute_code con timeout corto de lectura y vuelca el log del Add-in.
$ErrorActionPreference = 'Stop'
$code = Get-Content -Raw $args[0]
$req = @{ type = 'execute_code'; params = @{ code = $code } } | ConvertTo-Json -Depth 12 -Compress
$client = New-Object System.Net.Sockets.TcpClient
$client.Connect('127.0.0.1', 9876)
$client.ReceiveTimeout = 45000
$stream = $client.GetStream()
$bytes = [System.Text.Encoding]::UTF8.GetBytes($req + "`n")
$stream.Write($bytes, 0, $bytes.Length)
$reader = New-Object System.IO.StreamReader($stream, [System.Text.Encoding]::UTF8)
try {
    $line = $reader.ReadLine()
    Write-Output $line
} catch {
    Write-Output ('SIN_RESPUESTA: ' + $_.Exception.Message)
} finally {
    $client.Close()
}
