# Builds both excavator sketches and uploads them over WiFi, ESP2 first.
# Double-click "Mettre a jour.cmd" to start it.
# Based on the "Build and upload" script of the wheel loader.
#
# If the search finds nothing, give both addresses in a PowerShell window:
#   -Address1 192.168.1.50 -Address2 192.168.1.51     (ESP1 and ESP2)
param(
  [string]$Address1,
  [string]$Address2,
  [int]$WaitSeconds = 300
)

# ---------- Settings ----------

$ExcavatorName = 'excavator'  # same as EXCAVATOR_NAME in Excavator.ino
$Options = 'PartitionScheme=min_spiffs'

# In upload order. ESP2 first: after the upload of ESP1 the excavator leaves WiFi mode.
$Boards = @(
  [pscustomobject]@{ Label = 'ESP2'; Folder = 'Excavator-ESP2'; Package = 'esp32'
    Binary = $null; Tool = $null }
  [pscustomobject]@{ Label = 'ESP1'; Folder = 'Excavator'; Package = 'esp32-bluepad32'
    Binary = $null; Tool = $null }
)

# ------------------------------

$ErrorActionPreference = 'Stop'

function Stop-Tool([string]$message) {
  Write-Host ''
  Write-Host "ARRÊT : $message" -ForegroundColor Red
  exit 1
}

function Find-ArduinoCli {
  $places = @(
    "$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe",
    "$env:ProgramFiles\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
  )
  foreach ($place in $places) { if (Test-Path -LiteralPath $place) { return (Get-Item -LiteralPath $place).FullName } }
  $command = Get-Command arduino-cli.exe -ErrorAction SilentlyContinue
  if ($command) { return $command.Source }
  Stop-Tool "arduino-cli est introuvable. L'IDE Arduino 2 est-il installé ?"
}

# The upload tool of the board package, the same one the Arduino IDE uses. Each ESP32 has its own,
# because recent versions of the esp32 package check the password in another way.
function Find-UploadTool([string]$package) {
  $data = & $cli config get directories.data | Where-Object { $_ -and $_.Trim() } | Select-Object -Last 1
  if (-not $data -or -not (Test-Path -LiteralPath $data)) { $data = "$env:LOCALAPPDATA\Arduino15" }
  $versions = Join-Path $data "packages\$package\hardware\esp32"
  $tool = Get-ChildItem -Path "$versions\*\tools\espota.exe" -ErrorAction SilentlyContinue |
    Sort-Object { [version]($_.Directory.Parent.Name -replace '[^0-9.].*$', '') } | Select-Object -Last 1
  if ($tool) { return $tool.FullName }
  if ($package -eq 'esp32') { $title = 'esp32 (par Espressif Systems)' } else { $title = 'esp32_bluepad32 (par Ricardo Quesada)' }
  Stop-Tool "Le paquet de cartes $title n'est pas installé. L'ajouter dans l'IDE Arduino : Outils > Carte > Gestionnaire de cartes."
}

# Reads UPDATE_PASSWORD from Secrets.h. The password is never shown.
function Get-UploadPassword([string]$file) {
  $text = [IO.File]::ReadAllText($file)
  $pattern = '(?m)^\s*const\s+char\s*\*\s*UPDATE_PASSWORD\s*=\s*"((?:\\.|[^"\\\r\n])*)"'
  if ($text -notmatch $pattern) { Stop-Tool "UPDATE_PASSWORD est introuvable dans $file." }
  $value = $Matches[1]
  if (($value -replace '\\["\\]', '') -match '\\') { Stop-Tool 'UPDATE_PASSWORD contient un code spécial avec \. Choisir un autre mot de passe.' }
  return $value -replace '\\(.)', '$1'
}

# Both sketches need the same Secrets.h
function Set-Secrets {
  $files = @($Boards | ForEach-Object { Join-Path (Join-Path $PSScriptRoot $_.Folder) 'Secrets.h' })
  $present = @($files | Where-Object { Test-Path -LiteralPath $_ })
  if ($present.Count -eq 1) {
    foreach ($file in $files) { if ($file -ne $present[0]) { Copy-Item -LiteralPath $present[0] -Destination $file } }
    Write-Host "Secrets.h copié dans l'autre dossier."
  } elseif ($present.Count -eq 0) {
    Write-Host ''
    Write-Host "Secrets.h manque : il contient le mot de passe des mises à jour WiFi." -ForegroundColor Yellow
    Write-Host 'Entrer le mot de passe qui est déjà sur l''excavateur, sinon l''envoi sera refusé.'
    do {
      $value = Read-Host 'Mot de passe (8 à 60 lettres, chiffres, - ou _)'
    } while ($value -notmatch '^[A-Za-z0-9_-]{8,60}$')
    foreach ($file in $files) { [IO.File]::WriteAllText($file, "const char *UPDATE_PASSWORD = `"$value`";`r`n") }
  }
  $first = Get-UploadPassword $files[0]
  if ($first -cne (Get-UploadPassword $files[1])) {
    Stop-Tool "Les deux fichiers Secrets.h n'ont pas le même mot de passe. Corriger celui qui est faux."
  }
  return $first
}

function Get-NetworkPorts {
  $json = & $cli board list --json --discovery-timeout 5s
  if ($LASTEXITCODE -ne 0 -or -not $json) { return }
  foreach ($item in ($json -join "`n" | ConvertFrom-Json).detected_ports) {
    if ($item.port -and $item.port.protocol -eq 'network') { $item.port }
  }
}

# ---------- Build ----------

function Build-Sketch($board) {
  $sketch = Join-Path $PSScriptRoot $board.Folder
  $ino = Join-Path $sketch "$($board.Folder).ino"
  if (-not (Test-Path -LiteralPath $ino)) { Stop-Tool "Programme introuvable : $ino" }
  $sketch = (Get-Item -LiteralPath $sketch).FullName

  # One build folder for each sketch, outside OneDrive
  $md5 = [Security.Cryptography.MD5]::Create()
  $hash = $md5.ComputeHash([Text.Encoding]::UTF8.GetBytes($sketch.ToLowerInvariant()))
  $id = [BitConverter]::ToString($hash).Replace('-', '').Substring(0, 8)
  $folder = Join-Path $env:LOCALAPPDATA "ExcavatorBuild\$id"
  [void](New-Item -ItemType Directory -Force -Path $folder)
  $folder = (Get-Item -LiteralPath $folder).FullName
  $binary = Join-Path $folder "$($board.Folder).ino.bin"

  # Without the old file, a failed build can never lead to an upload of an old version
  if (Test-Path -LiteralPath $binary) { Remove-Item -LiteralPath $binary -Force }

  Write-Host ''
  Write-Host "Compilation de $($board.Label). La première fois prend quelques minutes." -ForegroundColor Cyan
  & $cli compile --fqbn "$($board.Package):esp32:esp32:$Options" --build-path $folder $sketch | Out-Host
  if ($LASTEXITCODE -ne 0) { Stop-Tool "La compilation de $($board.Label) a échoué, voir les erreurs ci-dessus. Rien n'a été envoyé." }
  if (-not (Test-Path -LiteralPath $binary)) { Stop-Tool "La compilation de $($board.Label) n'a pas créé de fichier." }
  $board.Binary = $binary
}

# ---------- Upload ----------

# The excavators found, with the address of each ESP32
function Find-Excavators {
  $found = @{}
  foreach ($port in @(Get-NetworkPorts)) {
    $name = ([string]$port.properties.hostname) -replace '\.local\.?$', ''
    if ($name -notmatch "^($([regex]::Escape($ExcavatorName))-[0-9a-f]{4})(-2)?$") { continue }
    $base = $Matches[1]
    $label = if ($Matches[2]) { 'ESP2' } else { 'ESP1' }
    if (-not $found.ContainsKey($base)) { $found[$base] = @{} }
    $found[$base][$label] = $port.address
  }
  return $found
}

function Select-Excavator {
  if ($Address1 -and $Address2) { return @{ ESP1 = $Address1; ESP2 = $Address2 } }
  Write-Host ''
  Write-Host "Mettre maintenant l'excavateur en mode WiFi :" -ForegroundColor Yellow
  Write-Host '  tenir Share + Options pendant 3 secondes.'
  Write-Host "L'envoi commence tout seul quand les deux ESP32 sont trouvés."
  Write-Host "Recherche, pendant $WaitSeconds secondes au plus. Ctrl+C pour arrêter." -NoNewline
  $watch = [Diagnostics.Stopwatch]::StartNew()
  $found = @{}
  do {
    $found = Find-Excavators
    $complete = @($found.Keys | Where-Object { $found[$_].ESP1 -and $found[$_].ESP2 } | Sort-Object)
    if ($complete.Count -gt 0) { break }
    Write-Host '.' -NoNewline
    Start-Sleep -Milliseconds 500
  } while ($watch.Elapsed.TotalSeconds -lt $WaitSeconds)
  Write-Host ''

  if ($complete.Count -gt 1) { Stop-Tool "Plusieurs excavateurs sont en mode WiFi : $($complete -join ', '). N'en laisser qu'un." }
  if ($complete.Count -eq 1) {
    Write-Host "Trouvé : $($complete[0])" -ForegroundColor Green
    return $found[$complete[0]]
  }
  if ($found.Count -eq 0) {
    Write-Host 'AUCUN EXCAVATEUR TROUVÉ.' -ForegroundColor Red
    Write-Host "Vérifier que la LED d'ESP1 donne un éclat toutes les 2 secondes et que ce PC est sur le même WiFi."
  } else {
    Write-Host "UN SEUL DES DEUX ESP32 A ÉTÉ TROUVÉ ($(@($found.Values | ForEach-Object { $_.Keys }) -join ', '))." -ForegroundColor Red
    Write-Host "Si ESP2 manque : a-t-il le programme Excavator-ESP2, avec le même Secrets.h ?"
  }
  return $null
}

# Returns $true when the ESP32 confirmed the whole upload
function Send-Sketch($board, [string]$address) {
  Write-Host ''
  Write-Host "Envoi vers $($board.Label) ($address). Ne pas éteindre l'excavateur." -ForegroundColor Cyan
  # Started this way, because "& espota.exe" breaks passwords with quotes and spaces
  $values = '-r', '-i', $address, '-p', 3232, "--auth=$password", '-f', $board.Binary
  $quoted = $values | ForEach-Object { '"' + ("$_" -replace '(\\*)"', '$1$1\"' -replace '(\\+)$', '$1$1') + '"' }
  $start = New-Object Diagnostics.ProcessStartInfo $board.Tool, ($quoted -join ' ')
  $start.UseShellExecute = $false  # shows the progress in this window
  $process = [Diagnostics.Process]::Start($start)
  $process.WaitForExit()
  Write-Host ''
  return $process.ExitCode -eq 0
}

function Update-Excavator {
  $done = @{}
  for ($try = 1; $try -le 2; $try++) {
    $excavator = Select-Excavator
    if ($excavator) {
      $failed = $null
      foreach ($board in $Boards) {
        if ($done[$board.Label]) { continue }
        if (Send-Sketch $board $excavator[$board.Label]) {
          $done[$board.Label] = $true
          Write-Host "$($board.Label) est à jour." -ForegroundColor Green
        } else {
          $failed = $board.Label
          break  # ESP1 is never uploaded when ESP2 failed
        }
      }
      if (-not $failed) {
        Write-Host ''
        Write-Host "MISE À JOUR RÉUSSIE. L'excavateur redémarre et revient à la conduite." -ForegroundColor Green
        return
      }
      Write-Host "ÉCHEC DE L'ENVOI vers $failed. Un envoi incomplet laisse l'ancienne version en place." -ForegroundColor Red
      Write-Host "Rapprocher l'excavateur du WiFi et vérifier que son mot de passe est bien celui de Secrets.h."
      if ($done.Count -gt 0) { Write-Host "ESP2 est déjà à jour. Il reste ESP1 : recommencer avant de conduire." -ForegroundColor Yellow }
    }
    if ($try -eq 1) { [void](Read-Host 'Entrée pour essayer encore une fois, Ctrl+C pour arrêter') }
  }
  Stop-Tool "La mise à jour n'est pas terminée."
}

# ---------- Main ----------

$links = @($Boards | ForEach-Object { Join-Path (Join-Path $PSScriptRoot $_.Folder) 'ExcavatorLink.h' })
foreach ($link in $links) { if (-not (Test-Path -LiteralPath $link)) { Stop-Tool "Fichier introuvable : $link" } }
if ([IO.File]::ReadAllText($links[0]) -cne [IO.File]::ReadAllText($links[1])) {
  Stop-Tool 'ExcavatorLink.h est différent dans les deux dossiers. Reprendre les deux dossiers de la même version.'
}
if ([IO.File]::ReadAllText($links[0]) -notmatch 'EXCAVATOR_VERSION\s*=\s*"([^"]*)"') { Stop-Tool 'Numéro de version introuvable.' }
Write-Host "Excavateur $($Matches[1])" -ForegroundColor Green
Write-Host "Les changements non enregistrés dans l'IDE Arduino ne sont pas pris en compte."

$cli = Find-ArduinoCli
foreach ($board in $Boards) { $board.Tool = Find-UploadTool $board.Package }

$password = Set-Secrets
foreach ($board in $Boards) { Build-Sketch $board }
Write-Host ''
Write-Host 'Les deux programmes sont compilés.' -ForegroundColor Green
Update-Excavator
exit 0
