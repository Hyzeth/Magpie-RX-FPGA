module downsampler #(
    parameter integer TAU_BITS = 12
)
(
    input wire signed [15:0]het_I_in,
    input wire signed [15:0]het_Q_in,
    input wire clk_70M,

    output reg [23:0]downsamp_I_out,
    output reg [23:0]downsamp_Q_out,
    output reg clk_441k,
    output reg clk_44k

);

// ###################### FREQ DIVIDERS #########################

reg [7:0]div_441k;
reg [7:0]div_44k;

always @ (posedge clk_70M)
begin
    if(div_441k < 159) div_441k <= div_441k + 1;
    else div_441k <= 0;
    
    if(div_441k == 0) clk_441k <= 1;
    else clk_441k <= 0;
end

always @ (posedge clk_441k)
begin
    if(div_44k < 9) div_44k <= div_44k + 1;
    else div_44k <= 0;
    
    if(div_44k == 0) clk_44k <= 1;
    else clk_44k <= 0;
end


// ########################### CIC #############################

wire signed [23:0]cic_I_out;
wire signed [23:0]cic_Q_out;

CIC_decim
#(
    .ORDER(3),
    .DELAY(320),
    .IN_MSB(15),
    .OUT_MSB(23)
)
inst_cic_I
( 
    .in(het_I_in),  
    .samp_clk_L(clk_441k),
    .samp_clk_H(clk_70M),				 
    .out(cic_I_out)
);


CIC_decim
#(
    .ORDER(3),
    .DELAY(320),
    .IN_MSB(15),
    .OUT_MSB(23)
)
inst_cic_Q
( 
    .in(het_Q_in),  
    .samp_clk_L(clk_441k),
    .samp_clk_H(clk_70M),				 
    .out(cic_Q_out)
);

// ########################## FIR DECIM #############################


wire signed [23:0]fir_output_I;
wire signed [23:0]fir_output_Q;

fir
#(
	.ORDER(150),
	.IN_MSB(23),
	.OUT_MSB(23),
	.TAPS_MSB(23),
	.GAIN_BITS(3),
	.ROM_FILE("src/fir_coeffs/fir_decim.txt"),
	.SAMP_SKIP(0)
)
inst_fir_1
(
	.clk_H(clk_70M),
	.samp_clk(clk_441k),
	.in_1(cic_I_out),
	.in_2(cic_Q_out),
    .out_1(fir_output_I),
	.out_2(fir_output_Q)
);


// Post-FIR noise blanker. Capture the same pair seen by the serial CORDIC.
reg signed [23:0] sample_I = 0, sample_Q = 0;
reg signed [23:0] delayed_I = 0, delayed_Q = 0;
reg signed [23:0] center_I = 0, center_Q = 0;
reg [2:0] valid = 0;
reg [1:0] bad_history = 0;

wire [25:0] magnitude;
cordic_fullser_angmag #(
    .STAGES(15),       // 134 fast clocks per calculation, 160 available
    .IN_MSB(24),       // Sign extension gives full-scale I/Q a guard bit
    .ANG_MSB(20)
) nb_cordic (
    .cos_in({sample_I[23], sample_I}),
    .sin_in({sample_Q[23], sample_Q}),
    .mag_out(magnitude),
    .ang_out(),
    .samp_clk(clk_441k),
    .clk_H(clk_70M)
);

// One-pole mean, alpha = 2^(-TAU_BITS); 9.29 ms at 441 kHz for 12.
localparam NB_SHIFT_BITS = 2;
reg [25+TAU_BITS:0] mean_acc = 0;
wire [25:0] mean_mag = mean_acc >> TAU_BITS;
wire [25+NB_SHIFT_BITS:0] threshold = {mean_mag, {NB_SHIFT_BITS{1'b0}}};

wire bad_now = valid[1] && magnitude > threshold;

// At edge n+1 the CORDIC publishes the magnitude for pair n shortly
// after the sample edge. Both are available here at edge n+2.
always @(posedge clk_441k) begin
    sample_I <= fir_output_I;
    sample_Q <= fir_output_Q;
    delayed_I <= sample_I;
    delayed_Q <= sample_Q;
    center_I <= delayed_I;
    center_Q <= delayed_Q;
    valid <= {valid[1:0], 1'b1};
    bad_history <= {bad_history[0], bad_now};
    if (valid[1])
        mean_acc <= mean_acc - mean_mag + magnitude;

    // Clear during pipeline fill. Hold the last good I/Q pair while
    // any of the flags for n-1, n or n+1 marks the center invalid.
    if (!valid[2]) begin
        downsamp_I_out <= 0;
        downsamp_Q_out <= 0;
    end else if (!(|bad_history) && !bad_now) begin
        downsamp_I_out <= center_I;
        downsamp_Q_out <= center_Q;
    end
end

endmodule
