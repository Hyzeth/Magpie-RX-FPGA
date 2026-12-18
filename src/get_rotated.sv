module get_rotated
(
    input  wire signed [23:0] I_in,
    input  wire signed [23:0] Q_in,
    input  wire signed [23:0] cos_in,
    input  wire signed [23:0] sin_in,
    output wire signed [23:0] I_rtd_out,
    output wire signed [23:0] Q_rtd_out,

    input wire samp_clk,
    input wire clk_H
);

// samp_clk is derived from clk_H. Align the carrier with I/Q upstream.
// Allow at least 6 clk_H cycles between starts.
reg [1:0] samp_clk_eg = 0;
reg [5:0] fsm_shreg = 0;
wire start = (samp_clk_eg == 2'b01);

reg signed [23:0] I_buf, Q_buf, cos_buf, sin_buf;
reg signed [47:0] mult, first_prod;
reg signed [48:0] sum_I, sum_Q;
reg signed [23:0] I_out = 0, Q_out = 0;

assign I_rtd_out = I_out;
assign Q_rtd_out = Q_out;

// Issue I*sin, Q*cos, Q*sin, I*cos in successive cycles.
wire signed [23:0] mult_in_1 = (fsm_shreg[0] | fsm_shreg[3]) ? I_buf   : Q_buf;
wire signed [23:0] mult_in_2 = (fsm_shreg[0] | fsm_shreg[2]) ? sin_buf : cos_buf;

// Unity gain for a unit Q1.23 carrier. Round once, ties to even.
// Saturate both polarities if a rotated component exceeds full scale.
function automatic signed [23:0] round_sat(input signed [48:0] x);
    reg increment;
    reg signed [25:0] rounded;
    begin
        increment = x[22] & (x[23] | (|x[21:0]));
        rounded = $signed(x[48:23]) + $signed({25'b0, increment});
        if (rounded > 26'sd8388607)
            round_sat = 24'sh7fffff;
        else if (rounded < -26'sd8388608)
            round_sat = 24'sh800000;
        else
            round_sat = rounded[23:0];
    end
endfunction

always @(posedge clk_H)
begin
    samp_clk_eg <= {samp_clk_eg[0], samp_clk};
    fsm_shreg <= {fsm_shreg[4:0], start};

    if(start)
    begin
        I_buf   <= I_in;
        Q_buf   <= Q_in;
        cos_buf <= cos_in;
        sin_buf <= sin_in;
    end

    mult <= mult_in_1 * mult_in_2;

    // mult holds the product issued on the preceding clock.
    if(fsm_shreg[1] | fsm_shreg[3])
        first_prod <= mult;

    if(fsm_shreg[2])
        sum_I <= first_prod + mult;  // I*sin + Q*cos

    if(fsm_shreg[4])
        sum_Q <= first_prod - mult;  // Q*sin - I*cos

    if(fsm_shreg[5])
    begin
        I_out <= round_sat(sum_I);
        Q_out <= round_sat(sum_Q);
    end
end

endmodule
