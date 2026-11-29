# Envia un archivo .py como execute_code al Add-in y guarda la respuesta.
$ErrorActionPreference = 'Stop'
$codePath = $args[0]
$outPath = $args[1]
$code = Get-Content -Raw $codePath
$req = @{ type = 'execute_code'; params = @{ code = $code } } | ConvertTo-Json -Depth 12 -Compress
$client = New-Object System.Net.Sockets.TcpClient
try {
    $client.Connect('127.0.0.1', 9876)
    $client.ReceiveTimeout = 300000
    $stream = $client.GetStream()
    $writer = New-Object System.IO.StreamWriter($stream, [System.Text.Encoding]::UTF8)
    $writer.NewLine = "`n"
    $writer.WriteLine($req)
    $writer.Flush()
    $reader = New-Object System.IO.StreamReader($stream, [System.Text.Encoding]::UTF8)
    $line = $reader.ReadLine()
} finally {
    $client.Close()
}
if ($outPath) { Set-Content -Path $outPath -Value $line -Encoding UTF8 }
Write-Output $line
