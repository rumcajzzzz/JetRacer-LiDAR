param([string[]]$Lines, [int]$Wait = 2000, [string]$Port = 'COM8')
$p = New-Object System.IO.Ports.SerialPort $Port,115200,None,8,One
$p.Encoding = [System.Text.Encoding]::UTF8
$p.Open()
$out = ''
foreach ($l in $Lines) {
  $p.Write("$l`n")
  Start-Sleep -Milliseconds $Wait
  $out += $p.ReadExisting()
}
Start-Sleep -Milliseconds 500
$out += $p.ReadExisting()
$p.Close()
$out -replace "`e\[[0-9;?]*[a-zA-Z]", ''
