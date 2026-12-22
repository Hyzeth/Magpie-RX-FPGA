module top
(
	input wire clk_50M,
	
	input wire spi_sck,
	input wire spi_mosi,
	output wire spi_miso,
	input wire spi_cs,

	output wire sd_dac_out,

    input wire signed [13:0]adc_in,
    input wire adc_dry,

    output wire mcu_ss_clk,

    output wire spdif_out,

    input wire sd_miso,
    output wire sd_mosi,
    output wire sd_sck,
    output wire sd_cs,

    output wire probe_1,
    output wire probe_2
);


typedef enum integer {MOD_LSB = 0, MOD_USB = 1, MOD_SAM = 2, MOD_SAM_L = 3, MOD_SAM_U = 4} modulation_enum;


// ########################## MAIN CLOCK 70.56 MHz WITH STARTUP DELAY ##############################

wire clk_70M;              

reg [31:0]startup_delay;

always @ (posedge clk_50M)
begin
    if(startup_delay < 27000000) startup_delay <= startup_delay + 1;
end

assign clk_70M = (startup_delay == 27000000)? adc_dry : 0;




// ######################### SPI INTERFACE ###########################

wire [31:0] f0;
wire [2:0] modulation;
wire [1:0] bandwidth;
wire [5:0] volume_5bit;
wire [7:0] s_meter_value;

wire status_ovr;
wire status_sync_lock;
wire status_iq_rot_dir;

wire rec_start;
wire rec_stop;
wire rec_active;           
wire [271:0] file_name;

wire [8:0]spectrum_x;
wire [7:0]spectrum_y;
wire spectrum_we;
wire spectrum_done;

spi_interface inst_spi
(
    .spi_cs(spi_cs),
    .spi_mosi(spi_mosi),
    .spi_miso(spi_miso),
    .spi_sck(spi_sck),

    .f0_word_out(f0),
    .modulation_out(modulation),
    .bandwidth_out(bandwidth),
    .volume_out(volume_5bit),

    .rec_start(rec_start),
    .rec_stop(rec_stop),
    .file_name(file_name),

    .pixel_x(spectrum_x),
    .pixel_y(spectrum_y),
    .pixel_we(spectrum_we),
    .frame_done(spectrum_done),

    .s_meter_value_in(s_meter_value),
    .status_byte_in({4'b0, rec_active, status_iq_rot_dir, status_sync_lock, status_ovr}),

    .clk_70M(clk_70M)
);

// ############################# ADC OVR DETECTOR ##############################


ovr_detector inst_ovr_detector
(
    .adc_in(adc_in),
    .ovr_out(status_ovr),
    .clk_70M(clk_70M)
);



// ############################ LO ###########################

wire [15:0]het_I;
wire [15:0]het_Q;

lo_mixer inst_lo
(
    .adc_in(adc_in),
    .f0(f0),
    .clk_70M(clk_70M),

    .I_out(het_I),
    .Q_out(het_Q)
);


// ##################### DOWNSAMPLER ###########################

wire clk_441k;
wire clk_44k;
wire [23:0]downsamp_I;
wire [23:0]downsamp_Q;

downsampler inst_downsampler
(
    .het_I_in(het_I),
    .het_Q_in(het_Q),
    .downsamp_I_out(downsamp_I),
    .downsamp_Q_out(downsamp_Q),
    .clk_441k(clk_441k),
    .clk_70M(clk_70M),
    .clk_44k(clk_44k)
);


// ########################## SPECTRUM #############################

spectrum inst_spectrum
(
    .clk_70M(clk_70M),
    .clk_441k(clk_441k),
    .in_I(downsamp_I),
    .in_Q(downsamp_Q),
    .pixel_x(spectrum_x),
    .pixel_y(spectrum_y),
    .pixel_we(spectrum_we),
    .frame_done(spectrum_done)
);


// ########################### FIR BW ##############################

wire signed [23:0]bw_I_out;
wire signed [23:0]bw_Q_out;

fir_3roms
#(
	.ORDER(1022),
	.IN_MSB(23),
	.OUT_MSB(23),
	.TAPS_MSB(23),
	.GAIN_BITS(2),
	.ROM_FILE_0("src/fir_coeffs/fir_4k8.txt"),
    .ROM_FILE_1("src/fir_coeffs/fir_2k8.txt"),
    .ROM_FILE_2("src/fir_coeffs/fir_0k3.txt"),
	.SAMP_SKIP(0)
)
inst_fir_bw
(
	.clk_H(clk_70M),
	.samp_clk(clk_44k),
	.in_1(downsamp_I),
	.in_2(downsamp_Q),
    .out_1(bw_I_out),
	.out_2(bw_Q_out),
    .bw_in(bandwidth)
);



// ####################### SYNC LO ######################


wire signed [23:0]sync_car_cos;
wire signed [23:0]sync_car_sin;

lo_sync inst_lo_sync
(
    .in_I(downsamp_I),
    .in_Q(downsamp_Q),
    .clk_44k(clk_44k),
    .clk_70M(clk_70M),
    .sync_car_cos(sync_car_cos),
    .sync_car_sin(sync_car_sin),
    .lock_out(status_sync_lock),
    .iq_rot_dir(status_iq_rot_dir)
);

// ########################## SYNC CARRIER DELAY ##########################

localparam SYNC_CAR_DELAY = 256;

reg signed [23:0]sync_cos_fifo[0:SYNC_CAR_DELAY-1];
reg signed [23:0]sync_sin_fifo[0:SYNC_CAR_DELAY-1];
reg signed [23:0]sync_car_cos_dly;
reg signed [23:0]sync_car_sin_dly;

always @ (posedge clk_44k)
begin

    sync_car_cos_dly <= sync_cos_fifo[SYNC_CAR_DELAY-1];
    sync_car_sin_dly <= sync_sin_fifo[SYNC_CAR_DELAY-1];
    for(int i=1; i<SYNC_CAR_DELAY; i++)
    begin
        sync_cos_fifo[i] <= sync_cos_fifo[i-1];
        sync_sin_fifo[i] <= sync_sin_fifo[i-1];
    end
    sync_cos_fifo[0] <= sync_car_cos;
    sync_sin_fifo[0] <= sync_car_sin;
end


// ########################## SYNC AM DEMOD ##########################

reg signed [23:0]sync_I_in;
reg signed [23:0]sync_Q_in;
reg signed [23:0]sync_cos_in;
reg signed [23:0]sync_sin_in;

// Capture the same four operands as the old clk_44k multiplier stage.
always @ (posedge clk_44k)
begin
    sync_I_in <= bw_I_out;
    sync_Q_in <= bw_Q_out;
    sync_cos_in <= sync_car_cos_dly;
    sync_sin_in <= sync_car_sin_dly;
end

wire signed [23:0]sync_I_out;
wire signed [23:0]sync_Q_out;

get_rotated get_rotated_idiot
(
    .I_in(sync_I_in),
    .Q_in(sync_Q_in),
    .cos_in(sync_cos_in),
    .sin_in(sync_sin_in),
    .I_rtd_out(sync_I_out),
    .Q_rtd_out(sync_Q_out),
    .samp_clk(clk_44k),
    .clk_H(clk_70M)
);


// ######################### SSB DEMOD #############################

wire sync_ssb = (modulation == MOD_SAM_L || modulation == MOD_SAM_U);
wire ssb_flip = (modulation == MOD_LSB || modulation == MOD_SAM_L);

wire signed [23:0]ssb_I_in = sync_ssb ? sync_I_out : bw_I_out;
wire signed [23:0]ssb_Q_in = sync_ssb ? sync_Q_out : bw_Q_out;
wire signed [23:0]ssb_demod_out;

ssb_demod inst_ssb_demod
(
    .in_I(ssb_I_in),
    .in_Q(ssb_Q_in),
    .ssb_out(ssb_demod_out),
    .clk_44k(clk_44k),
    .clk_70M(clk_70M),

    .ssb_flip(ssb_flip)
);


// ######################### MOD SWITCH ############################

reg [23:0]mod_switch_out;

always @ (posedge clk_44k)
begin
    if(modulation == MOD_SAM) mod_switch_out <= sync_I_out;
    else
    if(sync_ssb)
    begin
        // Undo the SSB /2 for SAM-L/U, keeping the carrier level of SAM.
        if(ssb_demod_out > 24'sd4194303) mod_switch_out <= 24'sh7fffff;
        else
        if(ssb_demod_out < -24'sd4194304) mod_switch_out <= 24'sh800000;
        else mod_switch_out <= {ssb_demod_out[22:0], 1'b0};
    end
    else mod_switch_out <= ssb_demod_out;
end


// ################################ S-METER AND AGC WITH AM SQUELCH ####################################

s_meter inst_s_meter
(
    .amplitude_in(mod_switch_out),
    .s_meter_out(s_meter_value),
    .clk_44k(clk_44k)
);

wire signed [23:0]agc_out;

agc_feedforward inst_agc
(
    .audio_in(mod_switch_out),
    .audio_out(agc_out),
    .clk_44k(clk_44k),
    .clk_H(clk_70M) //,
    //.mode((modulation == MOD_SAM) ? 1 : 0),
    //.am_squelch(status_sync_lock)           // Good signal: 1
);


// ############################ AUDIO DC REMOVER #################################

wire [23:0]dc_remover_out;

dc_remover inst_dc_remover
(
    .in(agc_out),
    .out(dc_remover_out),
    .clk_44k(clk_44k)
);

// ############################ BASS BOOST ###############################

wire signed [23:0]bass_boost_out;

bass_booster inst_bass_boost
(
    .in(dc_remover_out),
    .out(bass_boost_out),
    .clk_44k(clk_44k)
);


// ########################### CLAMP, VOLUME CONTROL, SD DAC, SPDIF ##############################


wire signed [23:0]clamp_in;
reg signed [15:0]clamp_out;

assign clamp_in = /*dc_remover_out*/bass_boost_out;

always @ (posedge clk_44k)
begin
    
    if(clamp_in > 32767) clamp_out <= 32767;
    else
    if(clamp_in < -32767) clamp_out <= -32767;
    else clamp_out <= clamp_in[15:0];
    
end

wire [15:0]soft_clip_out;

soft_clip inst_soft_clip
(
    .samp_clk(clk_44k),
    .audio_in(clamp_out),
    .audio_out(soft_clip_out)
);


wire signed [15:0]mov_avg_out;

moving_average_6 inst_audio_cleanup
(
    .clk_44k(clk_44k),
    .audio_in(soft_clip_out),
    .audio_out(mov_avg_out)
);


wire signed [15:0]volume_audio_out;

volume_control inst_volume
(
    .volume_in(volume_5bit),
    .audio_in(mov_avg_out),
    .audio_out(volume_audio_out),
    .clk_44k(clk_44k),
    .clk_H(clk_70M)
);

wire signed [15:0]depop_bias_out;

depop inst_depop
(
    .clk_44k(clk_44k),
    .bias_out(depop_bias_out)
);

sd_dac_my inst_audio_dac
(
    .clk(clk_70M),
    .in(volume_audio_out - depop_bias_out),
    .out(sd_dac_out)
);

spdif_tx
#(
    .CLK_H(70.56)
)
inst_spdif
(
    .L_in(mov_avg_out),
    .R_in(mov_avg_out),
    .samp_clk_in(clk_44k),
    .clk_H(clk_70M),
    .spdif_out(spdif_out)
);




// ############################# RECORDER ###############################

// Select the same falling edges as bit 1 of the old /4 counter.
// The registered strobe is data, never a clock.
reg [1:0] rec_44_pipe = 0;
reg [1:0] rec_samp_clk_div = 0;
reg rec_samp_ce = 0;
always @(posedge clk_70M) begin
    rec_44_pipe <= {rec_44_pipe[0], clk_44k};
    rec_samp_ce <= (rec_44_pipe == 2'b10 && rec_samp_clk_div == 2'd1);
    if (rec_44_pipe == 2'b10)
        rec_samp_clk_div <= rec_samp_clk_div + 1'b1;
end

sd_wav_recorder
#(
    .CLK_HZ(70560000),
    .SAMPLE_AS_CE(1),
    .FIFO_ADDR_BITS(13),
    .MIN_SAMPLES(-1),
    .SAMPLE_RATE_HZ(11025),
    .USE_CMD25(1)
)
inst_recorder
(
    .samp_in(mov_avg_out),
    .samp_clk(rec_samp_ce),
    .clk_H(clk_70M),
    .file_name(file_name),
    .start(rec_start),
    .stop(rec_stop),
    .error_code(),
    .busy(),
    .active(rec_active),
    .sd_miso(sd_miso),
    .sd_mosi(sd_mosi),
    .sd_sck(sd_sck),
    .sd_cs(sd_cs)
);


endmodule