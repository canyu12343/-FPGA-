# Extend only the new, isolated grid-checked II1 project. The qualified
# profile and the board build never load this extension.
function Set-V10Hints([string]$Path) {
    $src=Find-V10Snapshot $Path
    $top="$src/fpga_sys/stereo_vision_top.v"
    $wrap="$src/pds_championship/championship_v6_wrap.v"
    $text=Get-Content -Raw -Encoding utf8 -LiteralPath $top
    $w=Get-Content -Raw -Encoding utf8 -LiteralPath $wrap
    foreach($p in 'output wire        out_pg_fg_valid,','wire all_credits_done =','(cr_obs_done  || obs_valid)) :','wire [79:0] obs_sec_dq4_u;') {
        if(($text.Split($p,[System.StringSplitOptions]::None)).Count -ne 2){throw "Wrong source anchor $p"}
    }
    if($text.Contains('out_hint_') -or $text -notmatch "32'h5a0a959d"){throw 'Unexpected source'}
    $ports=@"
    input  wire [48:0] in_hint_v10,
    output wire        out_hint_done_v10, out_hint_sample_v10,
    output wire [15:0] out_hint_mean_v10, out_hint_epoch_v10,
    output wire [31:0] out_hint_fid_v10,
    output wire [4:0]  out_hint_errors_v10,
    output wire [3:0]  out_hint_valid_v10,
    output wire [47:0] out_hint_x0_v10,out_hint_y0_v10,out_hint_x1_v10,out_hint_y1_v10,
    output wire [79:0] out_hint_area_v10,
    output wire [19:0] out_hint_count_v10,
"@
    $text=$text.Replace('output wire        out_pg_fg_valid,',"output wire        out_pg_fg_valid,"+[char]10+$ports)
    $text=$text.Replace('wire all_credits_done =','reg hint_credit; wire all_credits_done =')
    $text=$text.Replace('(cr_obs_done  || obs_valid)) :','(cr_obs_done  || obs_valid) && (hint_credit || out_hint_done_v10)) :')
    $attach=Get-Content "$src/fpga_core/tile_attach_v10.vh" -Raw -Encoding utf8
    $text=$text.Replace('wire [79:0] obs_sec_dq4_u;',$attach+[char]10+'    wire [79:0] obs_sec_dq4_u;')
    foreach($name in 'tile_votes_v10','tile_regions_v10','tile_search_v10'){
        $text+=[char]10+(Get-Content "$src/fpga_core/$name.v" -Raw -Encoding utf8)
    }
    foreach($p in '    stereo_vision_top #(','.out_pg_fg_valid(pg_fg)','led <= {obs_fold, led_ryg'){
        if(($w.Split($p,[System.StringSplitOptions]::None)).Count -ne 2){throw "Unexpected wrapper anchor $p"}
    }
    $bindings=@"
        .in_hint_v10(hcfg),.out_hint_done_v10(hdone),.out_hint_sample_v10(hpixel),
        .out_hint_mean_v10(hmean),.out_hint_epoch_v10(hepoch),.out_hint_fid_v10(hfid),
        .out_hint_errors_v10(herr),.out_hint_valid_v10(hvalid),.out_hint_x0_v10(hx0),
        .out_hint_x1_v10(hx1),.out_hint_y0_v10(hy0),.out_hint_y1_v10(hy1),
        .out_hint_area_v10(harea),.out_hint_count_v10(hcount)
"@
    $observable=@"
    // Only the PDS exerciser drives variable controls with its LFSR.
    reg [48:0] hcfg;
    wire hdone,hpixel;
    wire [4:0] herr;
    wire [3:0] hvalid;
    wire [15:0] hmean,hepoch;
    wire [31:0] hfid;
    wire [47:0] hx0,hy0,hx1,hy1;
    wire [79:0] harea;
    wire [19:0] hcount;
    reg [12:0] hcheck;
    reg hfold;
    always @(posedge clk) begin
        if(!rst_n) begin hcfg<=0; hcheck<=0; hfold<=0; end
        else begin
            hcfg<={lfsr[3],4'd0,lfsr[11:0],4'd0,lfsr[15:4],lfsr};
            hcheck<={(^hx0),(^hy0),(^hx1),(^hy1),(^harea[39:0]),(^harea[79:40]),
                     (^hfid),(^hmean),(^hepoch),(^herr),(^hvalid),(^hcount),hpixel^hdone};
            hfold<=^hcheck;
        end
    end
"@
    $w=$w.Replace('    stereo_vision_top #(',$observable+[char]10+'    stereo_vision_top #(')
    $w=$w.Replace('.out_pg_fg_valid(pg_fg)','.out_pg_fg_valid(pg_fg),'+[char]10+$bindings)
    $w=$w.Replace('led <= {obs_fold, led_ryg','led <= {obs_fold^hfold, led_ryg')
    Set-Content -LiteralPath $top -Value $text -Encoding utf8NoBOM -NoNewline
    Set-Content -LiteralPath $wrap -Value $w -Encoding utf8NoBOM -NoNewline
}
