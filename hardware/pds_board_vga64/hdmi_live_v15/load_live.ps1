# Standalone SRAM only. RGB and gray have distinct source and route audits.
param([Parameter(Mandatory)][ValidatePattern('^hdmi_(live|pair)_\d{8}_\d{6}_\d{6}$')][string]$Run,
      [switch]$Program)
$ErrorActionPreference='Stop'
$root=(Resolve-Path -LiteralPath "$PSScriptRoot/../../..").Path
$dir=Join-Path $root ".sim_out/v11/$Run"
$pair=$Run.StartsWith('hdmi_pair_')
if($pair){
    $row=python -s -B -X utf8 "$PSScriptRoot/../hdmi_ui_v16/duo_build.py" audit $Run
}else{
    $row=python -s -B -X utf8 "$PSScriptRoot/audit_live.py" $dir
}
if($LASTEXITCODE){throw 'Pin and timing checks failed'}
$data=$row|ConvertFrom-Json
if($data.run -ne $Run -or !$data.internal_only -or $data.screen_verified -or
   $data.pins_checked -ne 63 -or $data.lines -ne 720){throw 'Wrong image'}
if($pair -and ($data.view -ne 'direct_dual_rgb565' -or $data.simulation_sha256 -notmatch '^[0-9a-f]{64}$')){
    throw 'Missing RGB proof'
}
$bit=(Resolve-Path -LiteralPath $data.file).Path.Replace('\','/')
$expected=Join-Path $dir 'prj_tasks/pnr_1/generate_bitstream/hdmi_live_v15.sbit'
if($bit -ne $expected.Replace('\','/') -or
   (Get-FileHash -LiteralPath $bit).Hash -ne $data.bit_sha256){throw 'Bad hash'}
if(!$Program){$row;exit 0}
if(Get-Process -Name cdt_cfg_shell -ErrorAction SilentlyContinue){throw 'JTAG already in use'}
$bench="$root/board_test_kit/results_v11/eyes_program_$(Get-Date -Format yyyyMMdd_HHmmss_fff)"
New-Item -ItemType Directory $bench | Out-Null
$bin=if($env:PG200_PDS){$env:PG200_PDS}else{'D:/PDS_2025.2/PDS_2025.2-ads/bin'}
Set-Location $bench
$row|Set-Content verified.json -Encoding utf8
Write-Output $bench
foreach($name in 'scan','load'){
    $cmd=@('cfg_scan_chain')
    if($name -eq 'load'){
        if((Get-FileHash -LiteralPath $bit).Hash -ne $data.bit_sha256){throw 'Image changed'}
        $cmd+=@("cfg_assign_file -file {$bit}",'cfg_program')
    }
    $cmd+='exit'
    $cmd | Set-Content -LiteralPath "$bench/$name.tcl" -Encoding ascii
    $tcl=("$bench/$name.tcl").Replace('\','/')
    & "$bin/cdt_cfg_shell.exe" -ip 127.0.0.1 -port 65510 -file $tcl *> "$name.log"
    $rc=$LASTEXITCODE
    $out=Get-Content -LiteralPath "$name.log" -Raw
    if($rc -ne 0 -or $out -match '(?m)^E:'){
        $errorsFound=Select-String -LiteralPath "$name.log" -Pattern '^E:|No response from the server'
        if($errorsFound){$errorsFound.Line|Write-Output}
        throw "JTAG $name failed. See $bench/$name.log"
    }
    if($out -notmatch 'cfg_scan_chain successfully' -or
       [regex]::Matches($out,'(?m)^Cable index ').Count -ne 1 -or
       [regex]::Matches($out,'(?m)^PG2L200H\s*$').Count -ne 1 -or
       [regex]::Matches($out,'This device configure situation').Count -ne 1){throw 'Wrong cable or device'}
    if($name -eq 'load' -and ($out -notmatch 'cfg_program successfully' -or $out -notmatch 'The done bit is 1')){
        throw 'SRAM not confirmed'
    }
}
"$(Get-Date -Format o) $Run DONE=1" | Tee-Object result.txt
