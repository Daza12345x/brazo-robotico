# Cliente TCP hacia el Add-in Fusion360MCP (127.0.0.1:9876, JSON por linea).
$ErrorActionPreference = 'Stop'

function Send-Fusion([string]$Type, [hashtable]$Params) {
    if (-not $Params) { $Params = @{} }
    $req = @{ type = $Type; params = $Params } | ConvertTo-Json -Depth 12 -Compress
    $client = New-Object System.Net.Sockets.TcpClient
    try {
        $client.Connect('127.0.0.1', 9876)
        $client.ReceiveTimeout = 120000
        $stream = $client.GetStream()
        $writer = New-Object System.IO.StreamWriter($stream, [System.Text.Encoding]::UTF8)
        $writer.NewLine = "`n"
        $writer.WriteLine($req)
        $writer.Flush()
        $reader = New-Object System.IO.StreamReader($stream, [System.Text.Encoding]::UTF8)
        $line = $reader.ReadLine()
        return $line
    } finally {
        $client.Close()
    }
}

$cmd = $args[0]
$p = @{}
for ($i = 1; $i -lt $args.Count; $i += 2) {
    $p[$args[$i]] = $args[$i + 1]
}
$res = Send-Fusion $cmd $p
Write-Output $res
