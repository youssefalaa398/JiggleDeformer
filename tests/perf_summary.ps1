param([string]$LogFile)

# Average the "[jiggle timing]" lines per config (skips the first 5 frames of each as warm-up)
$config = ""
$rows = @{}
foreach ($line in Get-Content $LogFile) {
    if ($line -match "=== CONFIG (\S+) vertices (\d+)") { $config = $matches[1]; $rows[$config] = @(); Write-Output "config $config : $($matches[2]) vertices" }
    elseif ($line -match "\[jiggle timing\] (.*)") {
        $values = @{}
        foreach ($part in $matches[1] -split "\|") {
            $pair = $part.Trim() -split " "
            $values[$pair[0]] = [double]$pair[1]
        }
        $rows[$config] += ,$values
    }
}
foreach ($name in $rows.Keys) {
    $list = $rows[$name] | Select-Object -Skip 5
    $out = "$name ($($list.Count) frames)  "
    foreach ($section in "goal","check","maps","normals","simulate","fold","output","total") {
        $avg = ($list | ForEach-Object { $_[$section] } | Measure-Object -Average).Average
        $out += "$section {0:N2} | " -f $avg
    }
    Write-Output $out
}
