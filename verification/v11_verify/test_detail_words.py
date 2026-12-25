"""No board. Verify the V17 native subpixel mask, gaps and page boundaries."""
import os
import subprocess
import tempfile
from itertools import permutations
from pathlib import Path

import detail_cells as spec
from hdmi_panel_scan import ROOT, OSS
from dev_pixels import np, require, sha


TEST = r"""
module verify;
    reg [31:0] input_words[0:307199];
    reg [14:0] gold[0:76799];
    reg [9:0] x; reg [8:0] y;
    reg clk=0, pix=0, en=0;
    reg [7:0] gray, c;
    reg [15:0] q;
    reg [16:0] wr=0, rd=0;
    wire [14:0] packed_out, check_out;
    wire save = en && x[0] && y[0];
    detail_cell_v17 c0(clk,en,x,y,gray,c,q,packed_out);
    detail_store_v17 p(clk,save,wr,packed_out,pix,rd,check_out);
    always #5 clk=!clk;
    always #7 pix=!pix;
    integer i, k, a, pass, gaps;
    initial begin
        $readmemh("pixels.hex", input_words);
        $readmemh("words.hex", gold);
        gaps=0;
        for (i=0;i<307200;i=i+1) begin
            @(negedge clk);
            if ((i%47)==0 || (i%1280)==641) begin
                // Poison disabled transfers, including gaps within a tile.
                en=0; x=1; y=0; c=8'h42; gray=255; q=5;
                gaps=gaps+1;
                @(negedge clk);
            end
            x=i%640; y=i/640; en=1;
            {q,c,gray}=input_words[i];
            @(posedge clk);
            if (save) begin
                if (packed_out!==gold[wr]) $fatal(1,"cell %d %h %h",wr,packed_out,gold[wr]);
                #1 wr=wr+1;
            end
        end
        @(negedge clk); en=0;
        if (wr!=76800) $fatal(1,"count");
        for (pass=0;pass<2;pass=pass+1) begin
            for (k=0;k<76800;k=k+1) begin
                // Co-prime stride in the second pass crosses banks out of order.
                a=pass==0?k:(k*8191)%76800;
                @(negedge pix); rd=a;
                @(posedge pix); #1;
                if (check_out!==gold[a]) $fatal(1,"word %d %h %h",a,check_out,gold[a]);
            end
        end
        $display("PASS 76800 cells 153600 reads %0d gaps",gaps);
        $finish;
    end
endmodule
"""


def patterns():
    rng = np.random.default_rng(47391)
    q = rng.integers(0, 6144, (76800, 1)) + rng.integers(-40, 41, (76800, 4))
    c = rng.choice([0, 2, 64, 66, 66, 66, 66, 66, 82, 255], size=q.shape)
    light = rng.integers(0, 256, q.shape)
    # Independently sweep all 16 permission patterns at every band edge.
    perm = np.arange(16)[:, None] & [1, 2, 4, 8]
    for i, v in enumerate(spec.LOW):
        loc = slice(16*i, 16*i+16)
        q[loc] = max(v, 1)
        c[loc] = np.where(perm, 66, 0)
    # All meaningful and all high-bit input codes. Invalids may never wrap.
    q[1920:1920+65536] = np.arange(65536)[:, None]
    c[1920:1920+65536] = 66
    q[68000:68256] = 6112
    c[68000:68256] = np.arange(256)[:, None]
    # Offsets of 31, 32 and 33 Q6 codes and two disjoint depth layers.
    cuts = [p for d in (31, 32, 33, 2000) for row in (
            (101, 101, 101+d, 101+d), (101, 101+d, 101+2*d, 0),
            (101, 101+d, 6143, 6144), (0, 0, 101, 101+d))
            for p in sorted(set(permutations(row)))]
    q[69000:69000+len(cuts)] = cuts
    c[69000:69000+len(cuts)] = 66

    def render(v):
        return spec.image(v.reshape(240, 320, 4)).astype("u4")
    pixels = dict(left=render(light), conf=render(c), disp_q=render(q)&0xffff)
    wire = pixels["disp_q"]*65536 + pixels["conf"]*256 + pixels["left"]
    words = spec.cells(pixels)
    require(set((words >> 8).ravel()) == set(range(121)), "bins")
    require(set((words & 15).ravel()) == set(range(16)), "gray")
    # Invalid, one adjacent pair, any three or all four. Diagonals rejected.
    require(set(((words >> 4) & 15).ravel()) == {0, 3, 5, 7, 10, 11, 12, 13, 14, 15}, "mask")
    return wire.ravel(), words.ravel()


def run():
    rtl = ROOT / "hardware/pds_board_vga64/hdmi_ui_v16"
    files = [rtl/f"detail_{k}_v17.v" for k in ("cell", "store")]
    signatures = [sha(f) for f in files]
    env = dict(os.environ, PATH=os.pathsep.join([str(OSS/"bin"), str(OSS/"lib"), os.environ["PATH"]]))
    pixels, words = patterns()
    with tempfile.TemporaryDirectory(dir=ROOT/".sim_out/v11") as td:
        p = Path(td)
        (p/"test.sv").write_text(TEST, "ascii")
        np.savetxt(p/"pixels.hex", pixels, fmt="%08x")
        np.savetxt(p/"words.hex", words, fmt="%04x")
        subprocess.run([OSS/"bin/iverilog.exe", "-g2012", "-s", "verify", "-o", "test.vvp",
                        *files, "test.sv"], cwd=td, env=env, timeout=30, check=True)
        result = subprocess.run([OSS/"bin/vvp.exe", "test.vvp"], cwd=td, env=env,
                                capture_output=True, text=True, timeout=90)
    require(result.returncode == 0 and "PASS 76800 cells 153600 reads" in result.stdout and
            all(x not in result.stdout+result.stderr for x in ("FATAL", "ERROR")) and
            signatures == [sha(f) for f in files], (result.stdout+result.stderr)[-640:])
    print(result.stdout.strip())
    print("v17", *signatures)


if __name__ == "__main__":
    run()
