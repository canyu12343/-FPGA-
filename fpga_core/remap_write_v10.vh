    // FPGA-local timing option. Defer only the physical write by one edge.
    // At the memory read edge T the write below is the input of T-1. q0_coll
    // already rejects any request from T-1 for either slot written at T-1.
    // slot_coll_s1 still protects slot changes at T. The request and the
    // epoch/poison path stay in the original pipeline. A reset invalidates
    // every slot independently of the contents of these uninitialised RAMs.
    reg [19:0] store_addr;
    reg [7:0]  store_pixel;
    reg [3:0]  store_enable;
    always @(posedge clk) begin
        if (!rst_n) begin
            store_enable <= 4'b0;
        end else begin
            store_enable <= (in_valid && (wr_addr < BANK_DEPTH))
                          ? (4'b0001 << wr_bank) : 4'b0;
            store_addr  <= wr_addr;
            store_pixel <= in_data;
        end
    end
    always @(posedge clk) begin
        if (store_enable[0]) bank00[store_addr] <= store_pixel;
        if (store_enable[1]) bank01[store_addr] <= store_pixel;
        if (store_enable[2]) bank10[store_addr] <= store_pixel;
        if (store_enable[3]) bank11[store_addr] <= store_pixel;
    end
