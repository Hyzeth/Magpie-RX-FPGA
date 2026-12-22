// Magpie RX: 63 ksps, symmetric Blackman window, 2016 complex points, 50 Hz.
// Positive RF offsets rotate clockwise in lo_mixer. Pixel 160 is DC.
// All logic runs at 70.56 MHz. clk_441k is a synchronous sample strobe.
module spectrum
(
    input wire clk_70M,
    input wire clk_441k,
    input wire signed [23:0]in_I,
    input wire signed [23:0]in_Q,
    output reg [8:0]pixel_x = 0,
    output reg [7:0]pixel_y = 0,
    output reg pixel_we = 0,
    output reg frame_done = 0
);

reg sample_prev = 0;
reg [2:0]div7 = 0;
wire tick = clk_441k && !sample_prev;
wire sample_ce = tick && div7 == 6;
reg [10:0]wr = 0;
reg [10:0]remaining = 2015;
reg [47:0]ring_mem[0:2047];
reg [10:0]rd;
reg [47:0]pair_in;

always @(posedge clk_70M)
begin
    sample_prev <= clk_441k;
    if(tick) div7 <= sample_ce ? 0 : div7 + 1'b1;
    if(sample_ce)
    begin
        ring_mem[wr] <= {in_I, in_Q};
        wr <= wr + 1'b1;
        remaining <= remaining == 0 ? 11'd1259 : remaining - 1'b1;
    end
    pair_in <= ring_mem[rd];
end

// In-place mixed radix DIT. Read a complete butterfly before overwriting it.
// Q1.23 input gains two fractional bits and one guard bit in the work RAM.
reg [53:0]work_mem[0:2047];
reg [10:0]addr;
reg [53:0]pair_rd;
reg signed [26:0]a_I[0:6], a_Q[0:6];
reg [2:0]stage = 0;
reg [10:0]stride, block_len, step;
reg [2:0]radix;
reg [1:0]scale;
always_comb
begin
    // Stage 1 combines four equally spaced window samples (sum ~2).
    // Omit its shift to restore coherent gain early.
    // m, m*r, N/(m*r), radix, normalization shift
    case(stage)
        0: begin stride=1;   block_len=2;    step=1008; radix=2; scale=1; end
        1: begin stride=2;   block_len=4;    step=504;  radix=2; scale=0; end
        2: begin stride=4;   block_len=8;    step=252;  radix=2; scale=1; end
        3: begin stride=8;   block_len=16;   step=126;  radix=2; scale=1; end
        4: begin stride=16;  block_len=32;   step=63;   radix=2; scale=1; end
        5: begin stride=32;  block_len=96;   step=21;   radix=3; scale=2; end
        6: begin stride=96;  block_len=288;  step=7;    radix=3; scale=1; end
        default: begin stride=288; block_len=2016; step=1; radix=7; scale=3; end
    endcase
end

// Divide by 2^23 (twiddle) and by the per-stage power of two.
// 10 bits FFT normalization plus one bit in the window. Round ties to even.
function automatic signed [26:0]norm(input signed [56:0]x,input [1:0]s);
    reg signed [56:0]v;
    begin
        case(s)
            0: v=x <<< 1;
            1: v=x;
            2: v=x >>> 1;
            default: v=x >>> 2;
        endcase
        norm=v[50:24]+{26'b0,v[23] && (v[24] || (|v[22:0]) ||
             (s>=2 && x[0]) || (s==3 && x[1]))};
    end
endfunction

localparam IDLE=0, COPY_REQ=1, COPY_WR=2, READ_REQ=3, READ_A=4,
           INIT=5, SIN_REQ=6, COS_REQ=7, COEFF=8, M0=9, M1=10,
           M2=11, M3=12, M4=13, M5=14, STORE=15, NEXT=16,
           POWER_REQ=17, POWER_I=18, POWER_Q=19, POWER_WAIT=20,
           POWER_ADD=21, PEAK=22, EMIT=23, FINISH=24, LOG_INIT=25, LOG_SCAN=26,
           WIN_I=27, WIN_Q=28, WIN_SAVE_I=29, WIN_SAVE_Q=30;
reg [4:0]state = IDLE;
reg [10:0]idx, base, j, angle0, delta, phase;
reg [2:0]term, lane;
reg signed [56:0]acc_I, acc_Q;
wire [53:0]result = {norm(acc_I,scale),norm(acc_Q,scale)};

// Natural input order has digits 2,2,2,2,2,3,3,7 (MSB first).
// Window and copy in 12096 clocks, before the ring's 32 spare samples expire.
reg [2:0]d7;
reg [1:0]d3a,d3b;
reg [4:0]d2;
wire [10:0]permuted = {d7,8'b0} + {3'b0,d7,5'b0} +
                      {2'b0,d3a,7'b0} - {4'b0,d3a,5'b0} +
                      {4'b0,d3b,5'b0} + {6'b0,d2[0],d2[1],d2[2],d2[3],d2[4]};
// Mirror the 1008-word half-window in chronological order, before permutation.
// Unsigned Q1.17, mean 0.5, maximum 1.1911. Recover 6 dB at stage 1.
reg [17:0]window_rom[0:1007];
initial $readmemh("src/fir_coeffs/spectrum_blackman.hex",window_rom);
wire [10:0]win_addr = idx<1008 ? idx : 11'd2015-idx;
reg [17:0]win_q;
always @(posedge clk_70M)
    if(state==COPY_REQ) win_q <= window_rom[win_addr[9:0]];
reg signed [26:0]win_I,win_Q;
wire [53:0]expanded = {win_I,win_Q};
wire [10:0]write_addr = state==COPY_WR ? permuted : addr;
wire [53:0]write_data = state==COPY_WR ? expanded : result;
always @(posedge clk_70M)
begin
    pair_rd <= work_mem[addr];
    if(state==COPY_WR || state==STORE) work_mem[write_addr] <= write_data;
end

// One quarter-wave synchronous table, endpoints included, signed Q1.23.
reg signed [23:0]sine_rom[0:504];
initial $readmemh("src/fir_coeffs/spectrum_sin.hex",sine_rom);
wire [11:0]arg0 = {1'b0,phase} + (state==COS_REQ ? 12'd504 : 12'd0);
wire [11:0]arg = arg0 >= 2016 ? arg0-12'd2016 : arg0;
wire [11:0]half_arg = arg>=1008 ? arg-12'd1008 : arg;
wire [11:0]rom_addr = half_arg>504 ? 12'd1008-half_arg : half_arg;
reg signed [23:0]rom_q, sn, cs;
reg negative;
always @(posedge clk_70M)
begin
    if(state==SIN_REQ || state==COS_REQ)
    begin
        rom_q <= sine_rom[rom_addr[8:0]];
        negative <= arg>=1008;
    end
end

// Shared registered multiplier for windowing, complex rotation and I^2 + Q^2.
reg signed [26:0]ma,mb;
reg signed [53:0]product;
always @(posedge clk_70M) product <= ma * mb;
// Keep two extra fractional bits and round ties to even.
wire signed [26:0]win_value = product[41:15] +
                              {26'b0,product[14] && (product[15] || (|product[13:0]))};
wire signed [56:0]p = {{3{product[53]}},product};
wire signed [26:0]cos_ext = {{3{cs[23]}},cs};
wire signed [26:0]sin_ext = {{3{sn[23]}},sn};
wire [11:0]next_phase = {1'b0,phase}+{1'b0,delta};
wire [11:0]reduced = next_phase>=2016 ? next_phase-12'd2016 : next_phase;
wire [10:0]lane_step = radix==2 ? 11'd1008 : radix==3 ? 11'd672 : 11'd288;

reg [53:0]power_I, power_sum, peak_power;
reg [1:0]subbin;
reg [8:0]column;
// 68 pixels. One bit of power is 3.0103 dB, split at sqrt(2).
// For k=8..40 use the highest set bit and the next seven bits.
// Code = clamp(2*k + half_bit - 15, 0, 67). P<256 is below the display.
// Scan from low to high, so the last hit wins. Fixed latency, no barrel
// shifter. The 4-bit power offset lowers the trace by 8 pixels.
reg [39:0]log_shift;
reg [6:0]log_base, log_height;
reg log_clip;

always @(posedge clk_70M)
begin
    pixel_we <= 0;
    frame_done <= 0;
    case(state)
        IDLE: if(sample_ce && remaining==0)
        begin
            rd <= wr + 11'd33;
            idx <= 0;
            d7 <= 0; d3a <= 0; d3b <= 0; d2 <= 0;
            state <= COPY_REQ;
        end
        COPY_REQ: state <= WIN_I;
        WIN_I:
        begin
            ma <= {{3{pair_in[47]}},pair_in[47:24]};
            mb <= {9'b0,win_q};
            state <= WIN_Q;
        end
        WIN_Q:
        begin
            ma <= {{3{pair_in[23]}},pair_in[23:0]};
            state <= WIN_SAVE_I;
        end
        WIN_SAVE_I: begin win_I<=win_value; state<=WIN_SAVE_Q; end
        WIN_SAVE_Q: begin win_Q<=win_value; state<=COPY_WR; end
        COPY_WR:
        begin
            rd <= rd+1'b1;
            idx <= idx+1'b1;
            if(d7==6)
            begin
                d7<=0;
                if(d3a==2)
                begin
                    d3a<=0;
                    if(d3b==2) begin d3b<=0; d2<=d2+1'b1; end
                    else d3b<=d3b+1'b1;
                end
                else d3a<=d3a+1'b1;
            end
            else d7<=d7+1'b1;
            if(idx==2015)
            begin
                stage<=0; base<=0; j<=0; addr<=0; term<=0; angle0<=0;
                state<=READ_REQ;
            end
            else state<=COPY_REQ;
        end
        READ_REQ: state<=READ_A;
        READ_A:
        begin
            {a_I[term],a_Q[term]} <= pair_rd;
            if(term==radix-1'b1)
            begin
                addr<=base+j;
                lane<=0; delta<=angle0;
                state<=INIT;
            end
            else
            begin
                addr<=addr+stride; term<=term+1'b1;
                state<=READ_REQ;
            end
        end
        INIT:
        begin
            term<=0; phase<=0; acc_I<=0; acc_Q<=0;
            state<=SIN_REQ;
        end
        // exp(-j*2*pi*term*(j + lane*stride)/block_len)
        SIN_REQ: state<=COS_REQ;
        COS_REQ: begin sn<=negative ? -rom_q : rom_q; state<=COEFF; end
        COEFF: begin cs<=negative ? -rom_q : rom_q; state<=M0; end
        M0: begin ma<=a_I[term]; mb<=cos_ext; state<=M1; end
        M1: begin ma<=a_Q[term]; mb<=sin_ext; state<=M2; end
        M2: begin acc_I<=acc_I+p; ma<=a_Q[term]; mb<=cos_ext; state<=M3; end
        M3: begin acc_I<=acc_I+p; ma<=a_I[term]; mb<=sin_ext; state<=M4; end
        M4: begin acc_Q<=acc_Q+p; state<=M5; end
        M5:
        begin
            acc_Q<=acc_Q-p;
            phase<=reduced[10:0];
            if(term==radix-1'b1) state<=STORE;
            else begin term<=term+1'b1; state<=SIN_REQ; end
        end
        STORE:
        begin
            if(lane==radix-1'b1) state<=NEXT;
            else
            begin
                lane<=lane+1'b1; addr<=addr+stride;
                delta<=delta+lane_step;
                state<=INIT;
            end
        end
        NEXT:
        begin
            term<=0;
            state<=READ_REQ;
            if(j+11'd1<stride)
            begin
                j<=j+1'b1; addr<=base+j+11'd1; angle0<=angle0+step;
            end
            else
            begin
                j<=0; angle0<=0;
                if(base+block_len<2016)
                begin
                    base<=base+block_len; addr<=base+block_len;
                end
                else if(stage!=7)
                begin
                    base<=0; addr<=0; stage<=stage+1'b1;
                end
                else
                begin
                    // RF offsets [4*(x-160)-2, 4*(x-160)+1] in FFT bins.
                    addr<=642; column<=0; subbin<=0; peak_power<=0;
                    state<=POWER_REQ;
                end
            end
        end
        POWER_REQ: state<=POWER_I;
        POWER_I: begin ma<=pair_rd[53:27]; mb<=pair_rd[53:27]; state<=POWER_Q; end
        POWER_Q: begin ma<=pair_rd[26:0]; mb<=pair_rd[26:0]; state<=POWER_WAIT; end
        POWER_WAIT: begin power_I<=product; state<=POWER_ADD; end
        POWER_ADD: begin power_sum<=power_I+$unsigned(product); state<=PEAK; end
        PEAK:
        begin
            if(power_sum>peak_power) peak_power<=power_sum;
            addr<=addr==0 ? 11'd2015 : addr-1'b1;
            subbin<=subbin+1'b1;
            state<=subbin==3 ? LOG_INIT : POWER_REQ;
        end
        LOG_INIT:
        begin
            log_shift <= peak_power[40:1];
            log_clip <= |peak_power[53:41];
            log_height <= 0;
            log_base <= 7'd1;
            state <= LOG_SCAN;
        end
        LOG_SCAN:
        begin
            if(log_shift[7])
                log_height <= log_base + {6'b0,(log_shift[7:0] >= 8'd181)};
            log_shift <= log_shift >> 1;
            log_base <= log_base + 7'd2;
            if(log_base==65) state <= EMIT;
        end
        EMIT:
        begin
            pixel_we<=1; pixel_x<=column; pixel_y<=log_clip ? 8'd67 : {1'b0,log_height};
            peak_power<=0; column<=column+1'b1;
            state<=column==319 ? FINISH : POWER_REQ;
        end
        FINISH: begin frame_done<=1; state<=IDLE; end
        default: state<=IDLE;
    endcase
end
endmodule
