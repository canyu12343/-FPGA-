# Source selection only inside an otherwise new, disposable synthesis or simulation tree.
function Find-V10Snapshot([string]$Path) {
    $root=(Resolve-Path -LiteralPath "$PSScriptRoot/../..").Path
    $base=(Resolve-Path -LiteralPath $Path).Path
    if(!$base.StartsWith($root+'\',[StringComparison]::OrdinalIgnoreCase) -or
       $base.Substring($root.Length) -notmatch '^\\\.sim_out\\(pds_v10|v10)\\[a-zA-Z0-9_]+\\src$'){throw 'Expected isolated v10 tree'}
    return $base
}
function Set-V10RemapStore([string]$Path) {
    $base=Find-V10Snapshot $Path
    $file="$base/fpga_core/remap_bilinear.v"
    $body=Get-Content -LiteralPath $file -Encoding utf8 -Raw
    $fragment=Get-Content -LiteralPath "$base/fpga_core/remap_write_v10.vh" -Encoding utf8 -Raw
    $mem='(?ms)^            if \(wr_addr < BANK_DEPTH\) begin\r?\n                case \(wr_bank\).*?endcase\r?\n            end\r?\n'
    $hook='    integer ri;'
    if([regex]::Matches($body,$mem).Count -ne 1 -or !$body.Contains($hook) -or
       !$body.Contains('wire slot_coll_w  = q0_coll || slot_coll_s1;') -or
       !$body.Contains('q0_coll       <= q0_coll_in;')){throw 'Write path changed'}
    $body=[regex]::Replace($body,$mem,'')
    if($body.Contains('[wr_addr]') -or $body.Contains('store_enable')){throw 'Unexpected memory ports'}
    $body=$body.Replace($hook,$fragment+[Environment]::NewLine+$hook)
    Set-Content -LiteralPath $file -Value $body -NoNewline -Encoding utf8NoBOM
}

function Set-V10Feedback([string]$Path,[string]$Design) {
    $base=Find-V10Snapshot $Path
    if($Design -notin 'winner','split'){throw 'Unknown v10 feedback'}
    $file="$base/fpga_core/sgm_feedback_v6.v"
    $body=Get-Content -LiteralPath $file -Encoding utf8 -Raw
    $name="sgm_min_$($Design)_v10"
    $aux=Get-Content -LiteralPath "$base/fpga_core/$name.v" -Encoding utf8 -Raw
    if([regex]::Matches($body,'sgm_min_cache_v9 aux').Count -ne 1 -or
       [regex]::Matches($body,'parameter MIN_CACHE = 0').Count -ne 1 -or
       $body.Contains('module sgm_min_') -or !$aux.Contains("module $name(")){throw 'Unexpected feedback'}
    $body=$body.Replace('parameter MIN_CACHE = 0','parameter MIN_CACHE = 1').Replace('sgm_min_cache_v9 aux',"$name aux")
    Set-Content -LiteralPath $file -Value ($body+[Environment]::NewLine+$aux) -Encoding utf8NoBOM
}

function Set-V10ZnccBanks([string]$Path) {
    $base=Find-V10Snapshot $Path
    $file="$base/fpga_core/zncc11_refine_v6.v"
    $body=Get-Content -LiteralPath $file -Encoding utf8 -Raw
    $aux=Get-Content -LiteralPath "$base/fpga_core/zncc_bank_v10.v" -Encoding utf8 -Raw
    $decl='(?m)^    reg \[120:0\] rbank\s+\[0:15\]\[0:7\];[^\n]*\n'
    $store='                rbank[r_wptr[3:0]][r_wptr[6:4]] <= {a1b_col_ok_r, cr_sq_w, cr_sum_w, cr_col_pack};'
    $read='(?m)^                slot_sel = base_addr.*\n                r1_bank\[bi\] <= rbank\[bi\]\[slot_sel\];'
    if([regex]::Matches($body,$decl).Count -ne 1 -or [regex]::Matches($body,$read).Count -ne 1 -or
       !$body.Contains($store) -or !$body.Contains('reg [2:0]   slot_sel;') -or
       !$body.Contains("lag_oldest = d_cand_w[6:0] + 7'd11;") -or
       !$body.Contains('WIN_LAG = 5 * IMG_W + 5;')){throw 'Unexpected ZNCC storage'}
    if(Test-Path -LiteralPath "$base/production_config_v7.json") {
        $cfg=Get-Content -Raw -LiteralPath "$base/production_config_v7.json" | ConvertFrom-Json
        if((5*$cfg.IMG_W+5) -lt 128 -or $cfg.DMAX -ne 96){throw 'Require full ring warm-up and D96'}
    }
    $inst=@'
    wire [1935:0] selected_columns_v10;
    zncc_bank_v10 u_column_history(
        .clk(clk), .rst_n(rst_n), .flush(flush), .step(a1b_step),
        .write_lo(r_wptr[3:0]), .q6(a1b_q),
        .column({a1b_col_ok_r, cr_sq_w, cr_sum_w, cr_col_pack}),
        .picked(selected_columns_v10));
'@
    $body=[regex]::Replace($body,$decl,'').Replace($store,'')
    $body=$body.Replace('    reg [2:0]   slot_sel;',$inst)
    $body=[regex]::Replace($body,$read,'                r1_bank[bi] <= selected_columns_v10[121*bi+:121];')
    if($body.Contains('rbank[') -or $body.Contains('slot_sel') -or !$aux.Contains('module zncc_bank_v10')){throw 'Incomplete bank replacement'}
    Set-Content -LiteralPath $file -Value ($body+[Environment]::NewLine+$aux) -NoNewline -Encoding utf8NoBOM
}
