$ErrorActionPreference="Stop"
Set-Location (Join-Path $PSScriptRoot "../..")
Get-Content hardware/pds_board_vga64/BASELINE_SHA256.txt|ForEach-Object {
 if($_ -match '^([A-F0-9]{64})\s+(.+)$'){
 $file=$Matches[2]; $exp=$Matches[1]; "$file $((Get-FileHash -LiteralPath $file).Hash -eq $exp)"
 }}
"01_code files currently present="+(Get-ChildItem 01_code -Force -File -Recurse|Measure-Object).Count
foreach($v in 'pds_v3_verify','pds_v4_verify','v5_audit/scale720'){
  $r=".sim_out/$v/prj_tasks"
  foreach($f in 'syn_1/synthesize/championship_synth_wrap.snr','pnr_1/place_route/championship_synth_wrap.ror','pnr_1/report_timing/championship_synth_wrap.rtr'){
    $p="$r/$f"
    if(Test-Path $p){
       "$p "+(Get-FileHash $p).Hash
       Select-String -Path $p -Pattern '^\| (championship_synth_wrap|  \+ u_.*?\(|\+ LUT |\+ FF |  \+ LUT as Memory|\+ DRM|DRM\(grid\)|\+ APM)|^ clk_core +([0-9]|clk_core)|^Design Summary|^Startpoint  :|^Endpoint    :'|Select-Object -First 27|ForEach-Object {"$($_.LineNumber) "+$_.Line.Substring(0,[Math]::Min(116,$_.Line.Length))}
    }
  }
  foreach($w in 'Adm-4096','Adm-4097','Sdm-2010'){ "$w "+(Select-String -Path ".sim_out/$v/flow.log" -Pattern $w|Measure-Object).Count }
}
Get-FileHash verification/v4_audit/oracle_probe.py,verification/v4_audit/blind_probe.py,verification/arch_review/short_baseline.py,verification/arch_review/run_rtl.ps1,hardware/fpga_core/sgm_5path_wta_fused.v,hardware/fpga_core/ccl_3d_locator.v,hardware/fpga_core/remap_bilinear.v,hardware/fpga_sys/stereo_vision_top.v,hardware/pds_championship/championship_synth_wrap.v,software/host_pc/workstation_3d.py|ForEach-Object { "$($_.Hash)  $($_.Path)" }
