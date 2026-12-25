"""Deterministic adapter for the unmodified 7x7 generator and D-lane backend."""
from pathlib import Path
import hashlib,re
ROOT=Path(__file__).resolve().parents[2]
HERE=Path(__file__).resolve().parent
CORE=ROOT/"hardware/fpga_core"
REF=CORE/"ad_census7_omni.v"
RTL=CORE/"aperture_descriptor_v10.v"
PIN="df0e905a37b12cb8359aab54c0263b1ed63beaf2f1cca366a87643027763a5da"

def digest(x):return hashlib.sha256(x).hexdigest()
def require(q,s):
    if not q:raise ValueError(s)

INSERT="""
    // The old candidate-valid, X, Y, luma, and signed gradients follow the exact
    // same three stages as the Census bits. Only valid descriptors commit a tap.
    wire [391:0] ap_l,ap_r;
    wire [47:0] ap_cl,ap_cr;
    genvar v10_i;
    generate for (v10_i=0;v10_i<49;v10_i=v10_i+1) begin: bind_window
        localparam Y=v10_i/7;
        localparam X=v10_i%7;
        wire inside_image = (cen_x_r+X>=3) && (cen_x_r+X<IMG_W+3) &&
                            (cen_y_r+Y>=3) && (cen_y_r+Y<IMG_H+3);
        assign ap_l[8*v10_i +: 8] = inside_image ? wl[Y][X] : 8'd0;
        assign ap_r[8*v10_i +: 8] = inside_image ? wr_w[Y][X] : 8'd0;
    end endgenerate
    aperture_descriptor_v10 #(.MODE(METHOD)) ap_left(
        .clk(clk),.samples(ap_l),.original(cl_w),.descriptor(ap_cl));
    aperture_descriptor_v10 #(.MODE(METHOD)) ap_right(
        .clk(clk),.samples(ap_r),.original(cr_w),.descriptor(ap_cr));
    reg [57:0] ap_meta0,ap_meta1,ap_meta2;
    reg [2:0] ap_valid;
    wire [11:0] ap_x,ap_y;
    wire ap_lok,ap_rok;
    wire [7:0] ap_yl,ap_yr;
    wire signed [7:0] ap_grad_l,ap_grad_r;
    assign {ap_x,ap_y,ap_lok,ap_rok,ap_yl,ap_yr,ap_grad_l,ap_grad_r}=ap_meta2;
    always @(posedge clk) begin
        if (!rst_n) ap_valid <= 3'b0;
        else ap_valid <= {ap_valid[1:0],cen_v_r};
        ap_meta0 <= {cen_x_r,cen_y_r,win_l_ok_w,win_r_ok_w,wl[3][3],wr_w[3][3],grad_l_w,grad_r_w};
        ap_meta1 <= ap_meta0;
        ap_meta2 <= ap_meta1;
    end

"""

QUEUE=CORE/"aperture_queue_v10.v"
HANDLE="""
    wire ap_in_valid,ap_in_sof,ap_in_eol,ap_in_left_ok,ap_in_right_ok;
    wire [7:0] ap_in_left,ap_in_right;
    wire ap_fault;
    // Any first inserted padded pixel consumes a column of the old frame.
    // Retain new input until the remaining old frame has retired completely.
    wire ap_partial=(drain_rem!=0) && (drain_rem!=WIN_LAG);
    aperture_queue_v10 #(.LAG(WIN_LAG),.INTERVAL(DRAIN_STRIDE),.WIDTH(20)) ap_ingress(
        .clk(clk),.rst_n(rst_n),.flushing(ap_partial),.s_valid(in_valid),
        .s_data({in_sof,in_eol,in_left_ok,in_right_ok,in_left,in_right}),
        .m_valid(ap_in_valid),.m_data({ap_in_sof,ap_in_eol,ap_in_left_ok,ap_in_right_ok,
             ap_in_left,ap_in_right}),.fault(ap_fault));
"""

def guard(s):
    start=s.index("    wire [11:0] rx_x_eff")
    body=re.sub(r"\bin_(?:valid|sof|eol|left|right|left_ok|right_ok)\b",lambda z:"ap_"+z[0],s[start:])
    branch="end else if (!ap_in_valid && drain_rem != 16'd0) begin"
    lock="step_cnt <= step_cnt + 32'd1;"
    require(body.count(branch)==body.count(lock)==1,"flush control")
    body=body.replace(branch,"""end else if (ap_in_valid && ap_in_sof) begin
                // A real next frame supersedes an unused drain reservation.
                drain_rem   <= 16'd0;
                drain_phase <= 1'b0;
            """+branch)
    body=body.replace(lock,"if (step_cnt < WIN_LAG) "+lock)
    return s[:start]+HANDLE+body

def make(mode,source=None):
    b=REF.read_bytes() if source is None else source
    require(digest(b)==PIN and mode in (0,1,2,3),"unexpected AD source or mode")
    s=b.decode("utf-8")
    i=s.index("    // ---- Stage P1:")
    k=s.index("    // ---- Stage P2:")
    p=s[i:k]
    for name,value in (("cen_v_r","ap_valid[2]"),("cen_x_r","ap_x"),("cen_y_r","ap_y"),
            ("win_l_ok_w","ap_lok"),("win_r_ok_w","ap_rok"),("wl[3][3]","ap_yl"),
            ("wr_w[3][3]","ap_yr"),("cl_w","ap_cl"),("cr_w","ap_cr"),
            ("grad_l_w","ap_grad_l"),("grad_r_w","ap_grad_r")):
        require(name in p,"missing "+name)
        p=p.replace(name,value)
    cost=guard(s[:i]+INSERT.replace("METHOD",str(mode))+p+s[k:])
    require(cost.count("ap_valid[2]")==1 and "ap_grad_r[7]" not in cost,
           "unexpected right history")
    return QUEUE.read_bytes()+b"\n"+RTL.read_bytes()+b"\n"+cost.encode("utf-8")
