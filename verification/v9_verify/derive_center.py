"""Derive a private CCL candidate, preserving the cross-checked production RTL.

Each generated top has constants tied to a camera. The current live build
continues to use the original ccl_3d_locator. Only the optional simulation
variant contaminates read/write collisions and records their counts.
"""
from test_center_xyz import Path,ROOT,RTL,check,digest,params,re,F,signed_round
HERE=Path(__file__).resolve()
CCL=ROOT/"hardware/fpga_core/ccl_3d_locator.v"
PIN="8851c4bac984b6b154f5dd4e4db1d0df8673e1721bdae0135d2e4d1cb48f3d36"
READS=[
 ("s1_up_raw","row_lbl[x_eff]","in_valid && row_we && row_waddr==x_eff"),
 ("rf_rdata","run_fifo[rf_rd_ptr[RUN_FIFO_AW-1:0]]","rf_we && rf_waddr==rf_rd_ptr[RUN_FIFO_AW-1:0]"),
 ("ef_rdata","eq_fifo[ef_rd_ptr[EQ_FIFO_AW-1:0]]","ef_we && ef_waddr==ef_rd_ptr[EQ_FIFO_AW-1:0]"),
 ("st_rdata","stats_ram[st_raddr_mux]","st_we && st_waddr==st_raddr_mux"),
 ("eq_rdata","eq_parent[eq_raddr]","eq_we && eq_waddr==eq_raddr")]


def replace_once(s,a,b):
    check(s.count(a)==1,"missing or ambiguous seam: "+a[:40])
    return s.replace(a,b,1)


def collision_model(s):
    counters=[]
    for i,(var,rhs,condition) in enumerate(READS):
        match=re.findall(r"^\s*"+var+r"\s*<=\s*"+re.escape(rhs)+r";",s,re.M)
        check(len(match)==1,"missing port "+var)
        s=replace_once(s,match[0],match[0].replace(rhs,"("+condition+") ? 'x : "+rhs))
        counters.append(f"    integer hit{i}=0;\n    always @(posedge clk) if(rst_n && {condition}) hit{i}<=hit{i}+1;")
    return replace_once(s,"endmodule","\n".join(counters)+"\nendmodule")


def integer_header(camera):
    fx,fy,cx,cy,B,bits=map(F,camera)
    return dict(FX_INT=signed_round(fx),FY_INT=signed_round(fy),CX_INT=signed_round(cx),
                CY_INT=signed_round(cy),FB_MM_Q4=signed_round(fx*B*(1<<int(bits))))


def convert(camera,*,module="ccl_3d_locator",poison=False):
    check(digest(CCL)==PIN,"restore exact CCL fixture before deriving a projection")
    check(re.fullmatch(r"[a-zA-Z_][a-zA-Z0-9_]*",module),"module name")
    p=params(camera)
    s=CCL.read_text(encoding="utf-8-sig")
    s="// Generated centroid variant. Original file SHA-256 "+PIN+"\n"+s[s.index("module ccl_3d_locator #("):]
    s=replace_once(s,"module ccl_3d_locator #(","module "+module+" #(")
    # Keep the original parameter ABI. The constants must come from the same
    # calibration as the top. A mismatch invalidates a result instead of
    # interpreting Q4 or a different baseline as Q6.
    match=" && ".join(f"({k}=={v})" for k,v in integer_header(camera).items())
    pieces=s.split("    reg [1:0]  calc_slot;")
    check(len(pieces)==2,"unexpected state declaration")
    s=pieces[0][:pieces[0].rfind("    //")]+"    reg [1:0]  calc_slot;"+pieces[1]
    s=replace_once(s,"    reg [31:0] c_avg_x, c_avg_y, c_z_mm;\n    reg        c_x_neg, c_y_neg;",f"""
    localparam PROJECTION_MATCH = {match};
    reg projection_fault;
    wire center_ready,center_valid,center_error;
    wire signed [31:0] center_x,center_y,center_z;
    wire center_start=(mst==M_DIV_LD) && !emit_pending && calc_op==3'd1 &&
                     top_lbl[calc_slot]!=0 && top_area[calc_slot]!=0;
    center_xyz_v9 #(
        .CX_256(20'd{p["CX"]}),.CY_256(20'd{p["CY"]}),
        .GAIN_X4096(24'd{p["GX"]}),.GAIN_Y4096(24'd{p["GY"]}),.GAIN_Z256(32'd{p["GZ"]})
    ) u_projection(.clk(clk),.rst_n(rst_n),.in_valid(center_start),.in_ready(center_ready),
        .area(calc_st_buf[115:96]),.sum_x(calc_st_buf[95:64]),.sum_y(calc_st_buf[63:32]),
        .sum_d({{calc_st_buf[165:164],calc_st_buf[31:0]}}),.out_valid(center_valid),
        .out_error(center_error),.x_mm(center_x),.y_mm(center_y),.z_mm(center_z));""")
    # Move the fault register before the aggregate error assignment.
    s=replace_once(s,"    reg projection_fault;\n","")
    s=replace_once(s,"    wire frame_invalid_w = ","    reg projection_fault;\n    wire frame_invalid_w = projection_fault | ")
    s=replace_once(s,"<= {uf_err_r, ef_overflow_r, rf_overflow_r, lbl_overflow_r};",
                         "<= {uf_err_r | projection_fault, ef_overflow_r, rf_overflow_r, lbl_overflow_r};")
    s=replace_once(s,"if (s1_sof) begin","if (s1_sof) begin\n                            projection_fault <= 1'b0;")
    s=replace_once(s,"            mst <= M_SCAN; emit_pending <= 1'b0;",
                "            mst <= M_SCAN; emit_pending <= 1'b0; projection_fault <= 1'b0;")
    s=s[:s.index("    reg [31:0] dx_abs, dy_abs;")]+s[s.index("    reg signed [31:0] s_val, sm_x, sm_y, sm_z;"):]
    s=replace_once(s,"s_val, sm_x, sm_y, sm_z;","sm_x, sm_y, sm_z;")
    for start in ("c_dx_abs <=","c_avg_x <=","div_cnt <="):
        s=re.sub(r"(?m)^            "+start+r"[^\n]*\n","",s)
    s=re.sub(r"(?m)^(    reg \[2:0\]  calc_op;).*",r"\1 // 0: read_stats, 1: project",s)
    s=re.sub(r"(?m)^                // ---- .*56-bit.*", "                // Shared moment projection, registered Top-4.",s)
    s=replace_once(s,"                        prev_valid[calc_slot] <= 1'b0;\n","")
    # Commit history only when the complete set succeeds. Also invalidate
    # all previous slots on an empty frame. Invalid frames leave it intact.
    s=replace_once(s,"                            out_found     <= res_valid[0];","""                            prev_valid <= res_valid;
                            for (k=0;k<4;k=k+1) begin
                                prev_xm[k] <= res_xm[k];prev_ym[k] <= res_ym[k];prev_zm[k] <= res_zm[k];
                            end
                            out_found     <= res_valid[0];""")
    take=s.index("                                res_valid[calc_slot]  <= 1'b1;")
    commit=s[take:s.index("                                prev_valid[calc_slot]",take)]
    step=s[s.index("                                if (calc_slot == 2'd3) begin",take):
           s.index("                            end\n                            default: mst <= M_SCAN;",take)]
    body=s[:s.index("                    end else begin\n                        div_rem <= 56'd0;")]
    body+="""
                    end else if (center_ready) begin
                        mst <= M_DIV_WT;
                    end
                end
                M_DIV_WT: if (center_valid) begin
                    if (center_error || !PROJECTION_MATCH) begin
                        projection_fault <= 1'b1;
                        res_valid <= 4'b0;
                        emit_pending <= 1'b1;
                        mst <= M_DIV_LD;
                    end else begin
                        sm_x=(cfg_iir_en && prev_valid[calc_slot]) ? iir_75_25(prev_xm[calc_slot],center_x) : center_x;
                        sm_y=(cfg_iir_en && prev_valid[calc_slot]) ? iir_75_25(prev_ym[calc_slot],center_y) : center_y;
                        sm_z=(cfg_iir_en && prev_valid[calc_slot]) ? iir_75_25(prev_zm[calc_slot],center_z) : center_z;
"""
    s=body+"\n".join(x[8:] for x in (commit+step).splitlines())+"""
                    end
                end
                default: mst <= M_SCAN;
            endcase
        end
    end
endmodule
"""
    check(not re.search(r"\b(c_dx_abs|div_quot|div_rem|div_den_r|s_val|c_avg_x|c_mul_prod)\b",s),
          "legacy divider was not removed")
    return collision_model(s) if poison else s


def write_new(dest,camera,*,module="ccl_3d_locator",poison=False):
    data=convert(camera,module=module,poison=poison)
    with dest.open("x",encoding="utf8",newline="\n") as f:f.write(data)

