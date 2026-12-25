    // Extra diagnostic branch in the isolated v10 timing experiment.
    // Additional credit is independent of the existing full-frame locator.
    // This profile always uses the checked grid. Bind the proposal parameters
    // and plane descriptor to the exact same accepted camera SOF.
    reg [48:0] hint_pending;
    reg [48:0] hint_active;
    reg [15:0] hint_margin;
    always @(posedge clk) begin
        if (!pipe_rst_n) begin
            hint_credit<=0; hint_pending<=0; hint_active<=0; hint_margin<=0;
        end else begin
            if (cam_wr_accept && cam_in_valid && cam_in_sof)
                hint_pending<=in_hint_v10;
            if (sof_fire_ok) begin
                hint_credit<=0;
                hint_active<={use_pen_w && hint_pending[48] && pend_desc_v &&
                    (GRID_VERIFY_V9!=0) && !bypass_i,hint_pending[47:0]};
                hint_margin<=use_pm_w;
            end else if (frame_admit_busy && out_hint_done_v10) hint_credit<=1;
        end
    end
    wire hint_tile_v, hint_tile_s, hint_tile_e, hint_tile_hit;
    wire [15:0] hint_tile_q;
    tile_search_v10 #(.IMG_W(IMG_W),.IMG_H(IMG_H)) u_hint(
        .clk(clk),.rst_n(pipe_rst_n),.in_valid(pg_v),.in_sof(pg_sof),.in_eol(pg_eol),
        .in_q(pg_disp),.in_res(pg_res_u),.in_conf(pg_conf_u),.in_luma(pg_luma),
        .cfg_ok(hint_active[48]),.cfg_min_q6(hint_active[47:32]),
        .cfg_floor_q6(hint_active[31:16]),.cfg_margin_q6(hint_margin),
        .cfg_middle(hint_active[15:8]),.cfg_width(hint_active[7:0]),
        .frame_id(pg_fid_u),.cfg_epoch(pg_ep_u),
        .hint_frame(out_hint_fid_v10),.hint_epoch(out_hint_epoch_v10),
        .done(out_hint_done_v10),.errors(out_hint_errors_v10),.hint_valid(out_hint_valid_v10),
        .x0(out_hint_x0_v10),.y0(out_hint_y0_v10),.x1(out_hint_x1_v10),.y1(out_hint_y1_v10),
        .area_tiles(out_hint_area_v10),.fg_tiles(out_hint_count_v10),
        .tile_valid(hint_tile_v),.tile_sof(hint_tile_s),.tile_eol(hint_tile_e),
        .tile_hit(hint_tile_hit),.tile_q(hint_tile_q));
    assign out_hint_sample_v10=hint_tile_v && hint_tile_hit;
    assign out_hint_mean_v10=hint_tile_q;
