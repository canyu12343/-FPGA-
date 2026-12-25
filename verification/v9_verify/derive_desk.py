"""Build the private, support-weighted CCL used by desk_locator_v9.

Connectivity follows the filtered mask. Every moment uses ONLY the subset with
measured positive Q6. 2*u+1 and 2*v+1 are restored before the final projection.
The four unscaled boxes remain in the sampled frame until the output adapter.
"""
from derive_center import convert,replace_once,integer_header,check,Path,re
from test_center_xyz import CASES


def count_replace(s,old,new,n):
    check(s.count(old)==n,"CCL source drift: "+old)
    return s.replace(old,new)


def weighted(camera,poison=False):
    s=convert(camera,module="desk_ccl_v9",poison=poison)
    s=replace_once(s,"    reg [11:0] run_area;", """    // 0 = topology-only bridge, never a measured Q6 point.
    wire [11:0] contribution = (s1_disp==0)?12'd0:12'd1;
    wire [21:0] measured_x = (s1_disp==0)?22'd0:{10'd0,s1_x};
    reg [11:0] run_area;""")
    s=replace_once(s,"s1_fg ? 20'd1 : 20'd0;","s1_fg ? {8'd0,contribution} : 20'd0;")
    s=replace_once(s,"fg_pix_cnt_r + 20'd1;","fg_pix_cnt_r + {8'd0,contribution};")
    s=replace_once(s,"12'd1, 22'd0, {12'd0, s1_disp}","contribution, 22'd0, {12'd0, s1_disp}")
    s=replace_once(s,"12'd1, {10'd0, s1_x}, {12'd0, s1_disp}","contribution, measured_x, {12'd0, s1_disp}")
    s=count_replace(s,"run_area <= 12'd1;","run_area <= contribution;",2)
    s=count_replace(s,"run_area + 12'd1","run_area + contribution",2)
    s=count_replace(s,"run_sumx + {10'd0, s1_x}","run_sumx + measured_x",2)
    s=replace_once(s,"run_sumx <= {10'd0, s1_x}","run_sumx <= measured_x")
    s=replace_once(s,"    center_xyz_v9 #(","""    wire [31:0] restored_x=(calc_st_buf[95:64]<<1)+{12'b0,calc_st_buf[115:96]};
    wire [31:0] restored_y=(calc_st_buf[63:32]<<1)+{12'b0,calc_st_buf[115:96]};
    center_xyz_v9 #(""")
    s=replace_once(s,".sum_x(calc_st_buf[95:64]),.sum_y(calc_st_buf[63:32])",
                     ".sum_x(restored_x),.sum_y(restored_y)")
    return s


def save_rtl(folder,camera,poison=False):
    path=folder/"desk_ccl_v9.v"
    with path.open("x",encoding="utf8",newline="\n") as out:out.write(weighted(camera,poison))
    return path
