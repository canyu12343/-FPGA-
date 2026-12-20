# Optional retiming in an isolated simulation or PDS snapshot. No library changes.
function Set-V9VerticalSnapshot([string]$Path) {
    $base=(Resolve-Path -LiteralPath $Path).Path
    if($base -notmatch '[\\/]\.sim_out[\\/](pds_v9|v9)[\\/][^\\/]+[\\/]src$'){throw "Snapshot expected"}
    $file="$base/fpga_core/sgm_5path_wta_fused.v"
    $body=Get-Content -LiteralPath $file -Raw
    $hook='    integer cl_f;'
    if([regex]::Matches($body,$hook).Count -ne 1 -or $body.Contains('sgm_vertical_v9')){throw 'Unexpected SGM snapshot'}
    $front=@"
    wire [DMAX*PW-1:0] stage_ul,stage_u,stage_ur;
    sgm_vertical_v9 #(.DMAX(DMAX),.P1(P1)) pipe_ul(
        clk,rst_n,p0_v,(p0_y==0 || p0_x==0),ul_prev_eff,p2_ul,s1_cost,stage_ul);
    sgm_vertical_v9 #(.DMAX(DMAX),.P1(P1)) pipe_u(
        clk,rst_n,p0_v,(p0_y==0),u_rd_r,p2_u,s1_cost,stage_u);
    sgm_vertical_v9 #(.DMAX(DMAX),.P1(P1)) pipe_ur(
        clk,rst_n,p0_v,(p0_y==0 || p0_x==IMG_W-1),ur_rd_r,p2_ur,s1_cost,stage_ur);
"@
    $body=$body.Replace($hook,$front+[Environment]::NewLine+$hook)
    foreach($dir in 'ul','u','ur'){
        $pattern="p0d_$($dir)_vec\s+<= s1_$($dir)_vec;"
        if([regex]::Matches($body,$pattern).Count -ne 1){throw "Missing p0d $dir"}
        $body=[regex]::Replace($body,$pattern,"p0d_$($dir)_vec <= (USE_V6_FB != 0) ? stage_$dir : s1_$($dir)_vec;")
    }
    $aux=Get-Content -LiteralPath "$base/fpga_core/sgm_vertical_v9.v" -Raw
    Set-Content -LiteralPath $file -Value ($body+[Environment]::NewLine+$aux) -Encoding utf8NoBOM
}
