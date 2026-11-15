# ============================================================================
#  flash.ps1 - Kompiliert die Firmware und uebertraegt sie per USB auf den ESP32
# ----------------------------------------------------------------------------
#  Aufruf:   .\flash.ps1                  (COM-Port automatisch suchen)
#            .\flash.ps1 -Port COM5       (Port fest vorgeben)
#            .\flash.ps1 -NoBuild         (nur uebertragen, NICHT neu kompilieren -
#                                          nimmt die zuletzt gebaute firmware.bin)
#
#  Automatische Suche: bevorzugt werden COM-Ports typischer ESP32-USB-Seriell-
#  Wandler (CP210x, CH340/CH910x, FTDI, ESP32 native USB). Gibt es genau einen,
#  wird er genommen; bei mehreren wird gefragt. Ohne solchen Wandler werden
#  alle vorhandenen COM-Ports zur Auswahl angeboten.
#
#  Falls der Upload bei "Connecting...." haengt (haengt vom USB-Treiber des
#  ESP32-Boards ab, manche Boards resetten nicht automatisch): BOOT-Taste am
#  ESP32 gedrueckt HALTEN, bis "Connected to ESP32" erscheint, dann loslassen.
#  Das Skript weist an der richtigen Stelle automatisch darauf hin und bietet
#  bei Fehlschlag einen erneuten Versuch an.
# ============================================================================

param(
    [string]$Port       = "",          # leer = automatisch suchen
    [string]$ProjectDir = "C:\Users\huber\Documents\PlatformIO\Projects\260801-182019-esp32dev",
    [string]$Pio        = "C:\Users\huber\.platformio\penv\Scripts\pio.exe",
    [string]$Esptool    = "C:\Users\huber\.platformio\penv\Scripts\esptool.exe",
    [int]$MaxAttempts   = 3,
    [switch]$NoBuild                   # nur uebertragen, nicht kompilieren
)

# UTF-8 erzwingen - sonst stuerzt PlatformIO beim Anzeigen der Fortschrittsbalken
# (Blockzeichen in der Upload-Prozentanzeige) auf Windows-Konsolen (Codepage
# cp1252) ab.
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
$env:PYTHONIOENCODING = "utf-8"
$env:PYTHONUTF8       = "1"

function Write-Status {
    param([string]$Msg, [string]$Color = "Cyan")
    Write-Host "==> $Msg" -ForegroundColor $Color
}

# USB-Hersteller-IDs typischer ESP32-Board-Wandler
$EspVids = @{
    "10C4" = "Silicon Labs CP210x"
    "1A86" = "WCH CH340/CH910x"
    "0403" = "FTDI"
    "303A" = "Espressif (native USB)"
}

# Liefert alle COM-Ports als Objekte (Port, Name, Esp = typischer ESP32-Wandler)
function Get-ComPorts {
    $devices = Get-CimInstance -ClassName Win32_PnPEntity -ErrorAction SilentlyContinue |
        Where-Object { $_.Name -match '\((COM\d+)\)' }
    foreach ($d in $devices) {
        $null = $d.Name -match '\((COM\d+)\)'
        $com  = $Matches[1]
        $vid  = if ($d.PNPDeviceID -match 'VID_([0-9A-F]{4})') { $Matches[1] } else { "" }
        [pscustomobject]@{
            Port = $com
            Name = $d.Name
            Esp  = $EspVids.ContainsKey($vid)
            Num  = [int]($com -replace '\D', '')
        }
    }
}

function Select-ComPort {
    $all = @(Get-ComPorts | Sort-Object Num)
    if ($all.Count -eq 0) {
        Write-Host "FEHLER: Kein COM-Port gefunden. Ist der ESP32 per USB angeschlossen" -ForegroundColor Red
        Write-Host "und der Treiber (CP210x/CH340) installiert?" -ForegroundColor Red
        return $null
    }
    $esp = @($all | Where-Object Esp)
    if ($esp.Count -eq 1) {
        Write-Status "ESP32 gefunden: $($esp[0].Name)" "Green"
        return $esp[0].Port
    }
    $choices = if ($esp.Count -gt 1) { $esp } else { $all }
    if ($esp.Count -eq 0) {
        Write-Status "Kein typischer ESP32-USB-Wandler erkannt - vorhandene COM-Ports:" "Yellow"
    } else {
        Write-Status "Mehrere moegliche ESP32 gefunden:" "Yellow"
    }
    if ($choices.Count -eq 1) {
        Write-Status "Verwende $($choices[0].Name)" "Yellow"
        return $choices[0].Port
    }
    for ($i = 0; $i -lt $choices.Count; $i++) {
        Write-Host ("  [{0}] {1}" -f ($i + 1), $choices[$i].Name)
    }
    $sel = Read-Host "Nummer waehlen (Enter = 1)"
    if ([string]::IsNullOrWhiteSpace($sel)) { $sel = "1" }
    $idx = 0
    if (-not [int]::TryParse($sel, [ref]$idx) -or $idx -lt 1 -or $idx -gt $choices.Count) {
        Write-Host "FEHLER: ungueltige Auswahl '$sel'." -ForegroundColor Red
        return $null
    }
    return $choices[$idx - 1].Port
}

if (-not (Test-Path $Pio)) {
    Write-Host "FEHLER: pio.exe nicht gefunden unter '$Pio'." -ForegroundColor Red
    Write-Host "Pfad ggf. mit -Pio <Pfad> angeben." -ForegroundColor Red
    exit 1
}
if (-not (Test-Path $ProjectDir)) {
    Write-Host "FEHLER: Projektverzeichnis nicht gefunden: '$ProjectDir'." -ForegroundColor Red
    exit 1
}

# -NoBuild: esptool direkt mit den vorhandenen Images aufrufen. Der Weg ueber
# "pio run -t nobuild -t upload" geht mit der pioarduino-Plattform nicht - dort
# fehlen dann die Flash-Adressen ("Must be pairs of an address and the binary
# filename"). Adressen und Optionen wie beim normalen "pio run -t upload"
# (mit -v ausgelesen, Board esp32dev).
$buildDir    = Join-Path $ProjectDir ".pio\build\esp32dev"
$firmwareBin = Join-Path $buildDir "firmware.bin"
$flashImages = @(
    @("0x1000",  (Join-Path $buildDir "bootloader.bin")),
    @("0x8000",  (Join-Path $buildDir "partitions.bin")),
    @("0xe000",  "C:\Users\huber\.platformio\packages\framework-arduinoespressif32\tools\partitions\boot_app0.bin"),
    @("0x10000", $firmwareBin)
)
if ($NoBuild) {
    if (-not (Test-Path $Esptool)) {
        Write-Host "FEHLER: esptool.exe nicht gefunden unter '$Esptool'." -ForegroundColor Red
        exit 1
    }
    $missing = @($flashImages | Where-Object { -not (Test-Path $_[1]) } | ForEach-Object { $_[1] })
    if ($missing.Count -gt 0) {
        Write-Host "FEHLER: Kompilierte Firmware unvollstaendig, es fehlt:" -ForegroundColor Red
        $missing | ForEach-Object { Write-Host "  $_" -ForegroundColor Red }
        Write-Host "Erst einmal mit flash.bat (mit Kompilieren) uebertragen." -ForegroundColor Red
        exit 1
    }
    $built = (Get-Item $firmwareBin).LastWriteTime
    Write-Status "Nur uebertragen (ohne Kompilieren) - Firmware gebaut am $($built.ToString('dd.MM.yyyy HH:mm'))"
    $newer = Get-ChildItem (Join-Path $ProjectDir "src"), (Join-Path $ProjectDir "include") -File -ErrorAction SilentlyContinue |
        Where-Object { $_.LastWriteTime -gt $built }
    if ($newer) {
        Write-Status "HINWEIS: Der Quellcode ist neuer als diese Firmware - Aenderungen sind NICHT enthalten." "Yellow"
    }
}
$action  = if ($NoBuild) { "uebertrage vorhandene Firmware" } else { "baue Firmware und uebertrage" }

# Startet den Upload und liefert dessen Ausgabe zeilenweise
function Invoke-Upload {
    if ($NoBuild) {
        $espArgs = @("--chip", "esp32", "--port", $Port, "--baud", "460800",
                     "--before", "default-reset", "--after", "hard-reset",
                     "write-flash", "-z", "--flash-mode", "dio", "--flash-freq", "40m",
                     "--flash-size", "detect")
        foreach ($img in $flashImages) { $espArgs += $img[0]; $espArgs += $img[1] }
        & $Esptool @espArgs 2>&1
    } else {
        & $Pio run --target upload --upload-port $Port 2>&1
    }
}

if ([string]::IsNullOrWhiteSpace($Port)) {
    Write-Status "Suche COM-Port des ESP32 ..."
    $Port = Select-ComPort
    if (-not $Port) { exit 1 }
}

Push-Location $ProjectDir
try {
    $attempt = 1
    $success = $false

    while (-not $success -and $attempt -le $MaxAttempts) {
        Write-Status "Versuch $attempt von $MaxAttempts - $action auf $Port ..."
        $failed = $false

        Invoke-Upload | ForEach-Object {
            $line = $_.ToString()
            Write-Host $line

            switch -Regex ($line) {
                '^Processing '                       { Write-Status "Kompiliere Firmware ..." }
                'Looking for upload port'             { Write-Status "Suche ESP32 an $Port ..." }
                'Connecting\.'                        {
                    Write-Status "Verbinde mit ESP32 ... Haengt das laenger als 5-10 Sekunden: BOOT-Taste am ESP32 jetzt gedrueckt HALTEN." "Yellow"
                }
                'Connected to ESP32'                  { Write-Status "Verbunden - BOOT-Taste kann losgelassen werden." "Green" }
                "Writing '.*bootloader\.bin'"         { Write-Status "Schreibe Bootloader ..." }
                "Writing '.*partitions\.bin'"         { Write-Status "Schreibe Partitionstabelle ..." }
                "Writing '.*boot_app0\.bin'"          { Write-Status "Schreibe boot_app0 ..." }
                "Writing '.*firmware\.bin'"           { Write-Status "Schreibe Hauptfirmware (dauert ca. 15-20 Sekunden) ..." }
                'Hard resetting'                      { Write-Status "Starte ESP32 neu ..." }
                'Failed to connect|Timed out waiting for packet header|No serial data received' {
                    $failed = $true
                }
            }
        }

        if ($LASTEXITCODE -eq 0 -and -not $failed) {
            $success = $true
            Write-Status "Firmware erfolgreich uebertragen." "Green"
        } else {
            Write-Status "Uebertragung fehlgeschlagen (Versuch $attempt von $MaxAttempts)." "Red"
            if ($attempt -lt $MaxAttempts) {
                Write-Host ""
                Write-Host "BOOT-Taste am ESP32 gedrueckt HALTEN, dann Enter druecken, um es erneut zu versuchen ..." -ForegroundColor Yellow
                Read-Host | Out-Null
            }
        }
        $attempt++
    }

    if (-not $success) {
        Write-Host ""
        Write-Status "Uebertragung nach $MaxAttempts Versuchen fehlgeschlagen." "Red"
        exit 1
    }
}
finally {
    Pop-Location
}
