param(
  [Parameter(Mandatory=$true)][string]$CsvPath,
  [string]$OutputPath
)
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Windows.Forms.DataVisualization
if (-not $OutputPath) { $OutputPath = [System.IO.Path]::ChangeExtension($CsvPath,'.png') }
$rows = @(Import-Csv -LiteralPath $CsvPath)
if ($rows.Count -eq 0) { throw 'No captured samples' }
$livePath = Join-Path ([System.IO.Path]::GetDirectoryName([System.IO.Path]::GetFullPath($CsvPath))) ([System.IO.Path]::GetFileNameWithoutExtension($CsvPath)+'_live.csv')
if (Test-Path -LiteralPath $livePath) {
  $lastTime = [double]$rows[-1].time_ms
  $rows += @(Import-Csv -LiteralPath $livePath | Where-Object { $_.time_ms -ne '' -and [double]$_.time_ms -gt $lastTime })
}
$chart = New-Object System.Windows.Forms.DataVisualization.Charting.Chart
try {
  $chart.Width = 1200
  $chart.Height = 850
  $chart.BackColor = [System.Drawing.Color]::White
  $chart.Titles.Add('Paired in-place rotation: recorded on MCU, replayed after stopping') | Out-Null
  $chart.Legends.Add('Legend') | Out-Null
  foreach ($name in @('Speed','PWM')) {
    $area = New-Object System.Windows.Forms.DataVisualization.Charting.ChartArea $name
    $area.AxisX.Title = 'MCU time from step (ms)'
    $area.AxisY.Title = if ($name -eq 'Speed') {'Wheel speed (mm/s)'} else {'Signed duty (permille)'}
    $area.AxisX.MajorGrid.LineColor = [System.Drawing.Color]::LightGray
    $area.AxisY.MajorGrid.LineColor = [System.Drawing.Color]::LightGray
    $chart.ChartAreas.Add($area)
  }
  foreach ($side in @('left','right')) {
    foreach ($kind in @('actual','target','pwm')) {
      $series = New-Object System.Windows.Forms.DataVisualization.Charting.Series "$side $kind"
      $series.ChartArea = if ($kind -eq 'pwm') {'PWM'} else {'Speed'}
      $series.ChartType = 'Line'
      $series.BorderWidth = 2
      $series.Color = if ($side -eq 'left') {[System.Drawing.Color]::RoyalBlue} else {[System.Drawing.Color]::DarkOrange}
      if ($kind -eq 'target') { $series.BorderDashStyle = 'Dash' }
      foreach ($row in $rows) {
        $value = switch ($kind) {
          'actual' { [double]$row."${side}_mm_s" }
          'target' { [double]$row."target_${side}_milli" * .02917193178 }
          'pwm' { [double]$row."${side}_pwm" }
        }
        $series.Points.AddXY([double]$row.time_ms,$value) | Out-Null
      }
      $chart.Series.Add($series)
    }
  }
  $chart.SaveImage([System.IO.Path]::GetFullPath($OutputPath),'Png')
} finally {
  $chart.Dispose()
}
