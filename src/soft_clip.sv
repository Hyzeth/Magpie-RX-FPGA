module soft_clip (
    input  logic               samp_clk,
    input  logic signed [23:0] audio_in,
    output logic signed [15:0] audio_out
);
    // One input code = one output code. FS refers to the 16-bit output.
    localparam logic [23:0] THRESHOLD = 24'd24576; // 0.75 FS
    localparam logic [23:0] KNEE_END  = 24'd40960; // 1.25 FS
    localparam logic [15:0] CEILING   = 16'd32768;

    // Unsigned magnitude also represents abs(-8388608).
    logic [23:0] abs_in, distance;
    assign abs_in = audio_in[23] ? -$unsigned(audio_in) : $unsigned(audio_in);
    assign distance = (abs_in < KNEE_END) ? (KNEE_END - abs_in) : 24'd0;

    logic sign_d1, sign_d2, knee_d1, knee_d2;
    logic [14:0] abs_d1, abs_d2;
    logic [13:0] q_d1;
    logic [27:0] square_d2;
    logic [15:0] correction, limited;

    // In the knee: y = 32768 - (40960 - |x|)^2 / 32768.
    // Round to nearest, with exact ties away from zero.
    assign correction = {3'd0, square_d2[27:15]}
                      + {15'd0, (square_d2[14:0] > 15'd16384)};
    assign limited = knee_d2 ? (CEILING - correction) : {1'b0, abs_d2};

    always_ff @(posedge samp_clk) begin
        // Stage 1: the linear path needs 15 bits, the knee distance 14.
        abs_d1  <= abs_in[14:0];
        sign_d1 <= audio_in[23];
        knee_d1 <= (abs_in > THRESHOLD);
        q_d1    <= (abs_in > THRESHOLD) ? distance[13:0] : 14'd0;

        // Stage 2: one unsigned 14 x 14 multiply.
        square_d2 <= q_d1 * q_d1;
        abs_d2    <= abs_d1;
        sign_d2   <= sign_d1;
        knee_d2   <= knee_d1;

        // Stage 3: signed saturation at -32768 and +32767.
        if (sign_d2)
            audio_out <= -$signed(limited);
        else
            audio_out <= limited[15] ? 16'sh7fff : $signed(limited);
    end
endmodule
