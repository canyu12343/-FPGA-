p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()

old = """            // BTB / RAS at EX2
            if (e1_valid && ex_control && !redirect_r) begin
                btb_ret[e1_pc[8:2]] <= (ex_is_jalr && (e1_rd==0) && (e1_rs1==1) && (e1_imm==0));
                if (ex_is_jal && e1_reg_we && (e1_rd==1)) begin
                    ras_mem[ras_sp[2:0]] <= e1_pc + 32'd4;
                    if (ras_sp != 4'd8) ras_sp <= ras_sp + 4'd1;
                end else if (ex_is_jalr && (e1_rd==0) && (e1_rs1==1) && (e1_imm==0)) begin
                    if (ras_sp != 4'd0) ras_sp <= ras_sp - 4'd1;
                end
                if (ex_actual_taken) begin
                    btb_valid[e1_pc[8:2]]  <= 1'b1;
                    btb_tag[e1_pc[8:2]]    <= e1_pc[31:9];
                    btb_target[e1_pc[8:2]] <= ex_actual_target;
                    if (btb_cnt[e1_pc[8:2]] != 2'b11)
                        btb_cnt[e1_pc[8:2]] <= btb_cnt[e1_pc[8:2]] + 2'b01;
                end else if (btb_cnt[e1_pc[8:2]] != 2'b00) begin
                    btb_cnt[e1_pc[8:2]] <= btb_cnt[e1_pc[8:2]] - 2'b01;
                end
            end"""
new = """            // BTB / RAS: capture the update at EX2, write the arrays one cycle later
            bt_upd_en   <= e1_valid && ex_control && !redirect_r;
            bt_upd_idx  <= e1_pc[8:2];
            bt_upd_tag  <= e1_pc[31:9];
            bt_upd_tgt  <= ex_actual_target;
            bt_upd_tk   <= ex_actual_taken;
            bt_upd_ret  <= (ex_is_jalr && (e1_rd==0) && (e1_rs1==1) && (e1_imm==0));
            bt_upd_push <= (ex_is_jal && e1_reg_we && (e1_rd==1));
            bt_upd_pop  <= (ex_is_jalr && (e1_rd==0) && (e1_rs1==1) && (e1_imm==0));
            bt_upd_link <= e1_pc + 32'd4;
            if (bt_upd_en) begin
                btb_ret[bt_upd_idx] <= bt_upd_ret;
                if (bt_upd_push) begin
                    ras_mem[ras_sp[2:0]] <= bt_upd_link;
                    if (ras_sp != 4'd8) ras_sp <= ras_sp + 4'd1;
                end else if (bt_upd_pop) begin
                    if (ras_sp != 4'd0) ras_sp <= ras_sp - 4'd1;
                end
                if (bt_upd_tk) begin
                    btb_valid[bt_upd_idx]  <= 1'b1;
                    btb_tag[bt_upd_idx]    <= bt_upd_tag;
                    btb_target[bt_upd_idx] <= bt_upd_tgt;
                    if (btb_cnt[bt_upd_idx] != 2'b11)
                        btb_cnt[bt_upd_idx] <= btb_cnt[bt_upd_idx] + 2'b01;
                end else if (btb_cnt[bt_upd_idx] != 2'b00) begin
                    btb_cnt[bt_upd_idx] <= btb_cnt[bt_upd_idx] - 2'b01;
                end
            end"""
assert old in s, "btb update"
s = s.replace(old, new, 1)

# declarations (before the sequential always)
old = """    // ---------------- sequential ----------------"""
new = """    reg        bt_upd_en, bt_upd_tk, bt_upd_ret, bt_upd_push, bt_upd_pop;
    reg [6:0]  bt_upd_idx;
    reg [22:0] bt_upd_tag;
    reg [31:0] bt_upd_tgt, bt_upd_link;

    // ---------------- sequential ----------------"""
assert old in s, "decl"
s = s.replace(old, new, 1)

# reset
old = "            redirect_r<=0; redirect_target_r<=0;"
new = "            redirect_r<=0; redirect_target_r<=0;\n            bt_upd_en<=0; bt_upd_tk<=0; bt_upd_ret<=0; bt_upd_push<=0; bt_upd_pop<=0; bt_upd_idx<=0; bt_upd_tag<=0; bt_upd_tgt<=0; bt_upd_link<=0;"
assert old in s, "reset"
s = s.replace(old, new, 1)

open(p, "w").write(s)
print("BTB update registered")
