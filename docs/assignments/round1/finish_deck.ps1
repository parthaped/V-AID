# Finish the Round I deck in PowerPoint: embed the videos, add slide transitions and entrance animations,
# save, and export every slide as a PNG for checking.
#
#   powershell -ExecutionPolicy Bypass -File docs/assignments/round1/finish_deck.ps1
#
# Input:  CHASE_Round_I_draft.pptx  (from build_deck.py)        Output: CHASE_Round_I_SP27-26.pptx, check/SlideN.PNG
# A shape named  VIDEO:<file>  is replaced by media/<file>, set to play when its slide appears.
# Shapes named  anim<N>_...  fade in as group N, one group after another, without clicks.
param([switch]$NoExport)
$ErrorActionPreference = "Stop"
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$in = Join-Path $here "CHASE_Round_I_draft.pptx"
$out = Join-Path $here "CHASE_Round_I_SP27-26.pptx"
$check = Join-Path $here "check"

$ppEffectFadeSmoothly = 3849
$ppEffectMorphByObject = 3954
$msoAnimEffectFade = 10
$msoAnimEffectMediaPlay = 83
$withPrevious = 2
$afterPrevious = 3

$ppt = New-Object -ComObject PowerPoint.Application
$pres = $null
# a presentation left open by an earlier failed run of this script would lock the output file
foreach ($open in @($ppt.Presentations)) { if ($open.FullName -eq $out) { $open.Close() } }
Copy-Item $in $out -Force
try {
    $pres = $ppt.Presentations.Open($out, $false, $false, $false)
    foreach ($slide in $pres.Slides) {
        $tr = $slide.SlideShowTransition
        # Morph keeps a repeated title still and cross-fades the rest; older PowerPoint versions play it as a fade
        if ($slide.SlideIndex -eq 1) { $tr.EntryEffect = $ppEffectFadeSmoothly } else { $tr.EntryEffect = $ppEffectMorphByObject }
        $tr.Duration = 0.6
        $tr.AdvanceOnClick = $true
        $tr.AdvanceOnTime = $false

        # videos
        $videos = @()
        foreach ($sh in $slide.Shapes) { if ($sh.Name -like "VIDEO:*") { $videos += $sh } }
        foreach ($sh in $videos) {
            $file = Join-Path (Join-Path $here "media") ($sh.Name.Substring(6))
            $l = $sh.Left; $t = $sh.Top; $w = $sh.Width; $h = $sh.Height
            $sh.Delete()
            $v = $slide.Shapes.AddMediaObject2($file, $false, $true, $l, $t, $w, $h)
            $v.Name = "video " + [System.IO.Path]::GetFileNameWithoutExtension($file)
            $v.AlternativeText = "Simulation video of the CHASE rope-drive robot dog: walking to a shelf on a trained gait, picking up a bottle with its arm, identifying a person, carrying the bottle and placing it on a table."
            $e = $slide.TimeLine.MainSequence.AddEffect($v, $msoAnimEffectMediaPlay, 0, $withPrevious)
            $v.MediaFormat.Muted = $true
        }

        # entrance animations, group by group
        $groups = @{}
        foreach ($sh in $slide.Shapes) {
            if ($sh.Name -match "^anim(\d+)_") {
                $n = [int]$Matches[1]
                if (-not $groups.ContainsKey($n)) { $groups[$n] = @() }
                $groups[$n] += $sh
            }
        }
        foreach ($n in ($groups.Keys | Sort-Object)) {
            $first = $true
            foreach ($sh in $groups[$n]) {
                $trigger = $withPrevious
                if ($first) { $trigger = $afterPrevious }
                $e = $slide.TimeLine.MainSequence.AddEffect($sh, $msoAnimEffectFade, 0, $trigger)
                $e.Timing.Duration = 0.35
                if ($first) { $e.Timing.TriggerDelayTime = 0.12 }
                $first = $false
            }
        }
    }
    $pres.Save()
    if (-not $NoExport) {
        New-Item -ItemType Directory -Force $check | Out-Null
        Get-ChildItem $check -File | Remove-Item -Force
        $pres.Export($check, "PNG", 1920, 1080)
    }
    "slides: " + $pres.Slides.Count
    foreach ($slide in $pres.Slides) {
        "  " + $slide.SlideIndex + "  transition " + $slide.SlideShowTransition.EntryEffect + "  effects " + $slide.TimeLine.MainSequence.Count + "  shapes " + $slide.Shapes.Count
    }
}
finally {
    if ($pres) { $pres.Close() }
    if ($ppt.Presentations.Count -eq 0) { $ppt.Quit() }      # leave PowerPoint alone if the user has other files open
    [void][System.Runtime.InteropServices.Marshal]::ReleaseComObject($ppt)
}
"saved " + $out
