// One addressed MS7210 access. 27 MHz / (4*68) = 99.26 kHz nominal.
// Bits are MSB first, sub-address bytes are low first on this device.
// stretch timeout releases both open-drain pads, even if SCL stays low.
module probe_bus #(parameter Q=68, STRETCH=32767)(
    input clk, input rst, input start, input rd,
    input [15:0] addr, input [7:0] data,
    inout scl, inout sda, output reg done,
    output reg [1:0] error, output reg [7:0] value
);
    localparam IDLE=0, START=1, FALL=2, SEND=3, HIGH=4, HOLD=5, NEXT=6,
               RELEASE=7, ACK_HI=8, ACK_TEST=9, ACK_END=10, AGAIN=11,
               REP_HI=12, REP_START=13, STOP=14, STOP_HI=15, STOP_END=16, END_TX=17,
               START_HOLD=18, START_SETUP=19, STOP_SETUP=20, BUS_FREE=21;
    reg [4:0] state;
    reg [2:0] byte_no, bit_no;
    reg [31:0] shifter;
    reg [7:0] div;
    reg [15:0] wait_count;
    reg low_c, low_d, reading;
    reg [1:0] cs, ds;
    wire rx = byte_no==4;
    assign scl = low_c ? 1'b0 : 1'bz;
    assign sda = low_d ? 1'b0 : 1'bz;
    always @(posedge clk) begin
        cs <= {cs[0],scl};
        ds <= {ds[0],sda};
        done <= 0;
        if (rst) begin
            state <= IDLE;
            low_c <= 0;
            low_d <= 0;
            cs <= 0;
            ds <= 0;
            value <= 0;
            error <= 0;
            wait_count <= 0;
            div <= 0;
            shifter <= 0;
            reading <= 0;
            byte_no <= 0;
            bit_no <= 0;
        end else if (state==IDLE) begin
            if (start) begin
                state <= START;
                byte_no <= 0;
                bit_no <= 0;
                reading <= rd;
                shifter <= {8'hb2,addr[7:0],addr[15:8],rd ? 8'hb3 : data};
                value <= 0;
                error <= 0;
                wait_count <= 0;
                div <= Q-1;
            end
        end else if (div!=0) div <= div-1'b1;
        else begin
            div <= Q-1;
            if (!low_c && (!cs[1] || ((state==START || state==REP_START || state==END_TX) && !ds[1]))) begin
                if (wait_count>=STRETCH-1) begin
                    low_c <= 0;
                    low_d <= 0;
                    error <= 2;
                    done <= 1;
                    state <= IDLE;
                end else wait_count <= wait_count+1'b1;
            end else begin
                wait_count <= 0;
                case (state)
                    START, REP_START: begin low_d <= 1; state <= START_HOLD; end
                    START_HOLD: state <= FALL;
                    FALL: begin low_c <= 1; state <= SEND; end
                    SEND: begin low_d <= !rx && !shifter[31]; state <= HIGH; end
                    HIGH: begin low_c <= 0; state <= HOLD; end
                    HOLD: begin
                        if (rx) value <= {value[6:0],ds[1]};
                        state <= NEXT;
                    end
                    NEXT: begin
                        low_c <= 1;
                        shifter <= {shifter[30:0],1'b0};
                        bit_no <= bit_no+1'b1;
                        state <= bit_no==7 ? RELEASE : SEND;
                    end
                    RELEASE: begin low_d <= 0; state <= ACK_HI; end
                    ACK_HI: begin low_c <= 0; state <= ACK_TEST; end
                    ACK_TEST: begin
                        // For the final received byte the master leaves SDA high (NACK).
                        if (!rx && ds[1]) error <= 1;
                        if (rx && !ds[1]) error <= 3;
                        state <= ACK_END;
                    end
                    ACK_END: begin
                        low_c <= 1;
                        byte_no <= byte_no+1'b1;
                        if (error!=0 || rx || (byte_no==3 && !reading)) state <= STOP;
                        else if (byte_no==2 && reading) state <= AGAIN;
                        else state <= SEND;
                    end
                    AGAIN: state <= REP_HI;
                    REP_HI: begin low_c <= 0; state <= START_SETUP; end
                    START_SETUP: state <= REP_START;
                    STOP: begin low_d <= 1; state <= STOP_HI; end
                    STOP_HI: begin low_c <= 0; state <= STOP_SETUP; end
                    STOP_SETUP: state <= STOP_END;
                    STOP_END: begin low_d <= 0; state <= BUS_FREE; end
                    BUS_FREE: state <= END_TX;
                    END_TX: begin done <= 1; state <= IDLE; end
                    default: begin
                        low_c <= 0;
                        low_d <= 0;
                        error <= 3;
                        done <= 1;
                        state <= IDLE;
                    end
                endcase
            end
        end
    end
endmodule

// Follow the reference controller's write / read 0003 = 5A, 49 writes,
// then periodically sample 0502. Its value is raw, never an HPD verdict.
// Freeze on the first error. KEY0 starts a fresh transaction sequence.
module probe_control #(parameter Q=68, STRETCH=32767,
    RESET_LENGTH=1350000, SETTLE=3400000, POLL=5400000)(
    input clk, input rst, inout scl, inout sda, output reset_n,
    output reg [5:0] step, output reg [2:0] fault,
    output reg [7:0] echo_value, output reg [7:0] status,
    output reg [15:0] samples
);
    reg [23:0] delay_count;
    reg running, start, released;
    wire [23:0] item;
    wire [5:0] index = step-6'd2;
    ms7210_rom_v8 script(index,item);
    wire read_access = (step==1 || step==51);
    wire [15:0] address = step<2 ? 16'h0003 : step==51 ? 16'h0502 : item[23:8];
    wire [7:0] data = step==0 ? 8'h5a : item[7:0];
    wire done;
    wire [1:0] error;
    wire [7:0] result;
    assign reset_n = released;
    probe_bus #(.Q(Q),.STRETCH(STRETCH)) access(
        clk,rst,start,read_access,address,data,scl,sda,done,error,result);
    always @(posedge clk) begin
        start <= 0;
        if (rst) begin
            running <= 0;
            step <= 0;
            samples <= 0;
            fault <= 0;
            echo_value <= 0;
            status <= 0;
            released <= 0;
            delay_count <= RESET_LENGTH;
        end else if (fault==0) begin
            if (delay_count!=0) delay_count <= delay_count-1'b1;
            else if (!released) begin
                released <= 1;
                delay_count <= SETTLE;
            end else if (!running) begin
                running <= 1;
                start <= 1;
            end else if (done) begin
                running <= 0;
                if (step==1) echo_value <= result;
                if (error!=0) fault <= {1'b0,error};
                else if (step==1 && result!=8'h5a) fault <= 4;
                else if (step==51) begin
                    samples <= samples+1'b1;
                    status <= result;
                    delay_count <= POLL;
                end else begin
                    if (step==20) delay_count <= SETTLE;
                    step <= step+1'b1;
                end
            end
        end
    end
endmodule
