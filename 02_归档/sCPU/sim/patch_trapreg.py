p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()

old = """    always @(posedge clk) begin
        trap_r <= trap && !trap_r;
        mret_r <= do_mret && !trap && !mret_r;
    end"""
new = """    always @(posedge clk) begin
        if (rst) begin
            trap_r <= 1'b0;
            mret_r <= 1'b0;
        end else begin
            trap_r <= trap && !trap_r;
            mret_r <= do_mret && !trap && !mret_r;
        end
    end"""
assert old in s, "reg block"
s = s.replace(old, new, 1)

old = "            trap_r<=0; mret_r<=0;"
assert old in s, "reset line"
s = s.replace(old, "            // trap_r/mret_r are reset in their own block", 1)

open(p, "w").write(s)
print("single-driver trap/mret fixed")
