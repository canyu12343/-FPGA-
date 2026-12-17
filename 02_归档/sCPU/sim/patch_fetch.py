p = "/root/q7/vsrc/cpu_p200s1.v"
s = open(p).read()

old = "    assign ibus_rsp_ready = !front_hold && !flush_reg;"
new = "    assign ibus_rsp_ready = !flush_reg;"
assert old in s, "rsp_ready"
s = s.replace(old, new, 1)

old = """            end else if (!mem_stall) begin
                rsp_expect <= ibus_req_valid && ibus_req_ready;
                if (ibus_req_valid && ibus_req_ready) begin
                    req_pc_r   <= pc;
                    req_ptk_r  <= btb_pred_taken;
                    req_ptgt_r <= btb_pred_target;
                    pc <= btb_pred_taken ? btb_pred_target : (pc + 32'd4);
                end
                if (rsp_expect) begin
                    q_inst[q_tail] <= (req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    q_pc[q_tail]   <= req_pc_r;
                    q_ptk[q_tail]  <= req_ptk_r;
                    q_ptgt[q_tail] <= req_ptgt_r;
                    q_tail <= q_tail + 2'd1;
                end
                if (do_pop) begin"""
new = """            end else begin
                // pending fetch response must be enqueued even in a freeze cycle
                if (rsp_expect) begin
                    q_inst[q_tail] <= (req_pc_r >= 32'h0000_8000) ? 32'h00000013 : ibus_rsp_rdata;
                    q_pc[q_tail]   <= req_pc_r;
                    q_ptk[q_tail]  <= req_ptk_r;
                    q_ptgt[q_tail] <= req_ptgt_r;
                    q_tail <= q_tail + 2'd1;
                end
                rsp_expect <= ibus_req_valid && ibus_req_ready;
                if (!mem_stall) begin
                if (ibus_req_valid && ibus_req_ready) begin
                    req_pc_r   <= pc;
                    req_ptk_r  <= btb_pred_taken;
                    req_ptgt_r <= btb_pred_target;
                    pc <= btb_pred_taken ? btb_pred_target : (pc + 32'd4);
                end
                if (do_pop) begin"""
assert old in s, "block head"
s = s.replace(old, new, 1)

old = """                end else if (!d_valid || ld_stall) begin
                    d_valid <= d_valid && ld_stall; // hold D on ld_stall
                end else begin
                    d_valid <= 1'b0;
                end
                q_cnt <= q_next;
            end"""
new = """                end else if (!d_valid || ld_stall) begin
                    d_valid <= d_valid && ld_stall; // hold D on ld_stall
                end else begin
                    d_valid <= 1'b0;
                end
                q_cnt <= q_next;
                end else begin
                    q_cnt <= q_cnt + (rsp_expect ? 4'd1 : 4'd0);
                end
            end"""
assert old in s, "block tail"
s = s.replace(old, new, 1)

open(p, "w").write(s)
print("fetch handshake fix applied")
