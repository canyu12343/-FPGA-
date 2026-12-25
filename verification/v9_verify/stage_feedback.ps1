# Modify a newly created run snapshot only. The baseline source files stay on their default parameters.
function Set-V9FeedbackSnapshot([string]$Path,[int]$Choice) {
    $file=(Resolve-Path "$Path/fpga_core/sgm_feedback_v6.v").Path
    if($file -notmatch '[\\/]\.sim_out[\\/](pds_v9|v9)[\\/]'){throw "Snapshot expected"}
    $body=Get-Content -LiteralPath $file -Raw
    $needle='parameter MIN_CACHE = 0'
    if([regex]::Matches($body,$needle).Count -ne 1){throw "Cannot select cache variant"}
    if ($Choice -notin 0,1,2,3){throw "Invalid cache selection"}
    $enable=[int]($Choice -ne 0)
    $body=$body.Replace($needle,"parameter MIN_CACHE = $enable")
    $module='sgm_min_cache_v9'
    if($Choice -in 2,3) {
        $module=if($Choice -eq 2){'sgm_min_thermo_v9'}else{'sgm_min_octet_v9'}
        if([regex]::Matches($body,'sgm_min_cache_v9 aux').Count -ne 1){throw 'Missing instance'}
        $body=$body.Replace('sgm_min_cache_v9 aux',"$module aux")
    }
    $aux=Get-Content -LiteralPath "$Path/fpga_core/$module.v" -Raw
    Set-Content -LiteralPath $file -Value ($body + [Environment]::NewLine + $aux) -Encoding utf8NoBOM
}


# Both A3 and PDS consume exactly this concatenated file. No latency change.
function Set-V9CurveSnapshot([string]$Path) {
    $base=(Resolve-Path -LiteralPath $Path).Path
    if($base -notmatch '[\\/]\.sim_out[\\/](pds_v9|v9)[\\/][^\\/]+[\\/]src$'){throw "Snapshot expected"}
    $file="$base/fpga_core/sgm_5path_wta_fused.v"
    $body=Get-Content -LiteralPath $file -Raw
    $needle='parameter LOCAL_CURVE_V9 = 0'
    if([regex]::Matches($body,$needle).Count -ne 1){throw "Cannot select local curve"}
    $body=$body.Replace($needle,"parameter LOCAL_CURVE_V9 = 1")
    $aux=Get-Content -LiteralPath "$base/fpga_core/sgm_local_curve_v9.v" -Raw
    # Restore the published V10 splice after Git's line-ending conversion.
    $aux=$aux.Replace("`r`n","`n")
    if(!$aux.EndsWith("`n")){throw 'Missing local curve terminator'}
    $aux=$aux.Substring(0,$aux.Length-1)+"`r`n"
    Set-Content -LiteralPath $file -Value ($body + [Environment]::NewLine + $aux) -Encoding utf8NoBOM
}
