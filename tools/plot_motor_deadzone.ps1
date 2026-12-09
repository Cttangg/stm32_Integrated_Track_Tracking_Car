param(
  [string]$DataDirectory = 'build/feedforward',
  [string]$OutputPath = 'build/feedforward/deadzone.png'
)

# 使用系统绘图库绘制原始测点，不安装额外Python依赖。
Add-Type -AssemblyName System.Windows.Forms.DataVisualization
$chart = New-Object System.Windows.Forms.DataVisualization.Charting.Chart
try {
  $chart.Width = 1100
  $chart.Height = 850
  $chart.BackColor = [System.Drawing.Color]::White
  $chart.Titles.Add('Forward dead zone: running versus start from rest') | Out-Null
  $chart.Legends.Add('Legend') | Out-Null
  foreach ($motorId in 1,2) {
    $area = New-Object System.Windows.Forms.DataVisualization.Charting.ChartArea "M$motorId"
    $area.AxisX.Title = "M$motorId PWM (%)"
    $area.AxisX.Minimum = 4
    $area.AxisX.Maximum = 12
    $area.AxisY.Title = 'Speed (mm/s)'
    $area.AxisY.Minimum = 0
    $area.AxisY.Maximum = 120
    $area.AxisX.MajorGrid.LineColor = [System.Drawing.Color]::LightGray
    $area.AxisY.MajorGrid.LineColor = [System.Drawing.Color]::LightGray
    $chart.ChartAreas.Add($area)
    foreach ($kind in @('Running','Start')) {
      $series = New-Object System.Windows.Forms.DataVisualization.Charting.Series "M$motorId $kind"
      $series.ChartArea = "M$motorId"
      $series.ChartType = 'Point'
      $series.MarkerStyle = if ($kind -eq 'Running') {'Circle'} else {'Cross'}
      $series.MarkerSize = 7
      $series.Color = if ($kind -eq 'Running') {[System.Drawing.Color]::RoyalBlue} else {[System.Drawing.Color]::DarkOrange}
      $files = if ($kind -eq 'Running') {@("fall_fine_m$motorId.json")} else {@("start_wide_m$motorId.json","start_fine_m$motorId.json","start_upper_m$motorId.json")}
      foreach ($file in $files) {
        $path = Join-Path $DataDirectory $file
        if (-not (Test-Path -LiteralPath $path)) {continue}
        $data = Get-Content -LiteralPath $path -Raw -Encoding UTF8 | ConvertFrom-Json
        if ($data.error) {throw "Incomplete measurement: $path"}
        foreach ($row in $data.levels) {
          $series.Points.AddXY(([double]$row.level / 10),[double]$row.mean_mm_s) | Out-Null
        }
      }
      $chart.Series.Add($series)
    }
  }
  $chart.SaveImage([System.IO.Path]::GetFullPath($OutputPath),'Png')
} finally {
  $chart.Dispose()
}
