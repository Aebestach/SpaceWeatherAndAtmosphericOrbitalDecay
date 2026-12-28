#requires -Version 7.0
# Run in a fresh pwsh process. The game assemblies are read-only. All writes go to artifacts.
param(
    [Parameter(Mandatory)][string]$KspRoot,
    [string]$ModDll
)
$ErrorActionPreference = 'Stop'
$mod = 'SpaceWeatherAndAtmosphericOrbitalDecay'
$root = Split-Path -Parent $PSScriptRoot
$assets = Join-Path $root "GameData/$mod"
if (!$ModDll) { $ModDll = Join-Path $assets "Plugin/$mod.dll" }
$work = Join-Path $root "artifacts/defaults-tests/$([Guid]::NewGuid().ToString('N'))"
$managed = Join-Path $KspRoot 'KSP_x64_Data/Managed'
foreach ($lib in 'UnityEngine.CoreModule','UnityEngine.IMGUIModule','UnityEngine','Assembly-CSharp-firstpass','Assembly-CSharp') {
    [void][Reflection.Assembly]::LoadFrom((Join-Path $managed "$lib.dll"))
}
# Unity's native logging backend is unavailable outside the game.
[UnityEngine.Debug]::unityLogger.logEnabled = $false

function New-TestSession([string]$name, [string]$config) {
    $session = Join-Path $work $name
    $dll = Join-Path $session "Plugin/$mod.dll"
    $cfg = Join-Path $session 'PluginData/Settings.cfg'
    New-Item -ItemType Directory -Path (Split-Path $dll),(Split-Path $cfg) | Out-Null
    Copy-Item -LiteralPath $ModDll -Destination $dll
    Copy-Item -LiteralPath "$assets/PluginData/Settings.cfg.example" -Destination "$cfg.example"
    if ($config) { Set-Content -LiteralPath $cfg -Value $config -Encoding utf8NoBOM }
    # LoadFile isolates the static defaults cache, simulating a KSP restart.
    $asm = [Reflection.Assembly]::LoadFile($dll)
    $type = $asm.GetType("$mod.SwaodGameplayParameters", $true)
    return [Activator]::CreateInstance($type)
}

$stock = New-TestSession 'stock'
$stockPath = Join-Path $work 'stock/PluginData/Settings.cfg'
if ((Get-FileHash $stockPath).Hash -ne (Get-FileHash "$stockPath.example").Hash -or
    !$stock.naturalDecayEnabled -or $stock.naturalDecayMultiplier -ne 1) { throw 'First-run template' }

$custom = @'
ORBITAL_DECAY
{
    stormDecayRate = 3.27e-7
    naturalDecayEnabled = False
    naturalDecayMultiplier = 1.125
    naturalDecayAltitudeCutoff = 18.375
    warningThreshold = 0
    orbitAverageSamples = 42
    exosphereFitStart = NaN
    exosphereFitEnd = Infinity
    exosphereFitSamples = 33
    reentryDestroySeconds = invalid
    warningEnabled = invalid
}
'@
$game = New-TestSession 'custom' $custom
$cfg = Join-Path $work 'custom/PluginData/Settings.cfg'
if ($game.stormDecayRate -ne [single]3.27e-7 -or $game.naturalDecayEnabled -or
    $game.naturalDecayMultiplier -ne 1.125 -or $game.naturalDecayAltitudeCutoff -ne 18.375 -or
    $game.warningThreshold -ne 0 -or $game.orbitAverageSamples -ne 42) { throw 'Configured values' }
if ($game.exosphereFitStart -ne [single]0.8 -or $game.exosphereFitEnd -ne [single]0.9 -or
    $game.exosphereFitSamples -ne 8 -or $game.reentryDestroySeconds -ne 60 -or !$game.warningEnabled) {
    throw 'Invalid settings must fall back independently'
}

# Exercise the real KSP ParameterNode.Load/Save sequence, including a partial
# save without stormDecayRate (previously used as a migration sentinel).
$partial = [ConfigNode]::new('SwaodGameplayParameters')
$partial.AddValue('naturalDecayEnabled', 'True')
$partial.AddValue('naturalDecayMultiplier', '0')
$game.Load($partial)
if (!$game.naturalDecayEnabled -or $game.naturalDecayMultiplier -ne 0 -or
    $game.orbitAverageSamples -ne 42) { throw 'Per-field save priority' }
$game.naturalDecayMultiplier = 2.75
$saved = [ConfigNode]::new('SwaodGameplayParameters')
$game.Save($saved)
$other = [Activator]::CreateInstance($game.GetType())
if ($other.naturalDecayMultiplier -ne 1.125 -or $other.naturalDecayEnabled -or
    (Get-Content -Raw $cfg).Trim() -ne $custom.Trim()) { throw 'Save leaked into defaults' }

$export = $game.GetType().Assembly.GetType("$mod.GameplayDefaults").GetMethod('SaveForNewGames', [Reflection.BindingFlags]'NonPublic,Static')
$other.orbitAverageSamples = 0
if ($export.Invoke($null, @($other)) -or (Get-Content -Raw $cfg).Trim() -ne $custom.Trim()) {
    throw 'An invalid export replaced the previous defaults'
}
if (!$export.Invoke($null, @($game))) { throw 'Export failed' }
if ((Get-Content -Raw "$cfg.bak").Trim() -ne $custom.Trim()) { throw 'Original defaults not backed up' }
$next = New-TestSession 'restart' (Get-Content -Raw $cfg)
$roundTrip = [ConfigNode]::new('SwaodGameplayParameters')
$next.Save($roundTrip)
if ($roundTrip.ToString() -ne $saved.ToString()) { throw 'Export round trip' }
$next.Load($partial)
$next.Load($saved)
if ($next.naturalDecayMultiplier -ne 2.75) { throw 'Saved slider edit was lost' }
$stock.Load($saved)
if ($stock.naturalDecayMultiplier -ne 2.75 -or $stock.orbitAverageSamples -ne 42) { throw 'Existing save changed' }
'PASS: first run, scoped defaults, validation, save priority, isolation, export, backup and restart'
