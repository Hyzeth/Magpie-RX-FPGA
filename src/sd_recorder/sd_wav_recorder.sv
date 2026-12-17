// Add this module to the receiver top. start, stop, file_name are synchronous
// to clk_H. Hold file_name stable from start through completion (busy=active=0).
// Default: capture on rising samp_clk. SAMPLE_AS_CE: pulse samp_clk for one clk_H cycle.
// sd_cs is active low. All pins must be constrained by the board top.
module sd_wav_recorder #(
    parameter integer CLK_HZ=27000000,
    parameter integer FIFO_ADDR_BITS=14,
    parameter integer MIN_SAMPLES=-1,
    parameter integer SAMPLE_RATE_HZ=11025,
    parameter bit USE_CMD25=1,
    parameter bit SAMPLE_AS_CE=0
)(
    input wire [15:0] samp_in, input wire samp_clk, clk_H,
    input wire [271:0] file_name, input wire start, stop,
    output reg [7:0] error_code=0, output reg busy=0, output reg active=0,
    input wire sd_miso, output wire sd_mosi,sd_sck,sd_cs,
    output reg error_clk=0
);
    reg old_start=0,old_stop=0;
    wire start_edge=start && !old_start, stop_edge=stop && !old_stop;
    wire accept_start=start_edge && !stop_edge && !busy && !active;
    reg capture=0, stop_pending=0, pending_start=0;
    wire empty,armed,halted,overflow,sample_ready,sample_valid,dropping;
    wire [15:0] sample_data;
    reg draining=0;
    rec_capture #(.SAMPLE_AS_CE(SAMPLE_AS_CE),.ADDR_BITS(FIFO_ADDR_BITS),.MIN_SAMPLES(MIN_SAMPLES<0 ? 2*SAMPLE_RATE_HZ : MIN_SAMPLES)) capture_fifo(
        .clk(clk_H),.samp_clk(samp_clk),.samp_in(samp_in),.enable(capture),
        .stop_req(stop_pending),.ready(sample_ready || draining),.valid(sample_valid),.data(sample_data),.empty(empty),
        .armed(armed),.halted(halted),.overflow(overflow),.dropping(dropping));

    reg launch=0;
    reg [1:0] mode=0;
    wire done,opened,sd_req,sd_done,sd_owns_ram,bank,fs_we,sd_we;
    wire [2:0] sd_op;
    wire [7:0] fs_error,sd_error,fs_wd,sd_wd,ram_rd;
    wire [31:0] lba,last_lba;
    wire [8:0] fs_addr,sd_addr;
    wire begin_file,sector_saved,allow_samples,pcm_writing,size_limit;
    wire [8:0] pcm_addr;
    wire [7:0] pcm_wd;
    wire [9:0] pcm_fill;
    wire [31:0] packed_payload;
    rec_wav_packer packer(.clk(clk_H),.begin_file(begin_file),.sector_saved(sector_saved),
        .allow_samples(allow_samples),.sample_valid(sample_valid),.sample_data(sample_data),
        .sample_ready(sample_ready),.writing(pcm_writing),.addr(pcm_addr),.wd(pcm_wd),
        .fill(pcm_fill),.payload(packed_payload),.size_limit(size_limit));
    rec_sector_ram sector_ram(.clk(clk_H),.addr(pcm_writing ? {1'b1,pcm_addr} : {bank,sd_owns_ram ? sd_addr : fs_addr}),
        .we(pcm_writing || (sd_owns_ram ? sd_we : fs_we)),.wd(pcm_writing ? pcm_wd : (sd_owns_ram ? sd_wd : fs_wd)),.rd(ram_rd));
    rec_sd_block #(.CLK_HZ(CLK_HZ)) disk(.clk(clk_H),.request(sd_req),.op(sd_op),
        .lba(lba),.done(sd_done),.error(sd_error),.last_lba(last_lba),.addr(sd_addr),
        .we(sd_we),.wd(sd_wd),.rd(ram_rd),.miso(sd_miso),.mosi(sd_mosi),.sck(sd_sck),.cs(sd_cs));
    rec_exfat_writer #(.USE_CMD25(USE_CMD25),.SAMPLE_RATE_HZ(SAMPLE_RATE_HZ)) filesystem(.clk(clk_H),.launch(launch),.cancel_probe(pending_start),.mode(mode),.filename(file_name),
        .done(done),.opened(opened),.error(fs_error),.stream_finished(halted && empty),
        .overflow(overflow),.sample_valid(sample_valid),.pcm_writing(pcm_writing),.size_limit(size_limit),
        .fill(pcm_fill),.packed_payload(packed_payload),.allow_samples(allow_samples),
        .begin_file(begin_file),.sector_saved(sector_saved),.sd_req(sd_req),.sd_op(sd_op),
        .lba(lba),.sd_done(sd_done),.sd_error(sd_error),.last_lba(last_lba),
        .sd_owns_ram(sd_owns_ram),.bank(bank),.addr(fs_addr),.we(fs_we),.wd(fs_wd),.rd(ram_rd));

    localparam IDLE=0, BACKGROUND=1, RECORD=2, RELEASE=3, DRAIN=4;
    reg [2:0] state=IDLE;
    reg [31:0] poll_ticks=0;
    reg mounted=0, report_locked=0;
    reg [7:0] result=0;
    reg previous_drop=0, notify_error=0;
    reg [7:0] previous_probe_error=0;
    task automatic publish_error(input [7:0] code);
        begin error_code<=code; notify_error<=1; end
    endtask
    always @(posedge clk_H) begin
        // Present the byte a full clk_H cycle before its strobe.
        error_clk<=notify_error; notify_error<=0;
        previous_drop<=dropping;
        old_start<=start; old_stop<=stop; launch<=0;
        if(accept_start) begin
            capture<=1; stop_pending<=0;
            busy<=1; pending_start<=1;
        end
        if(stop_edge && !start_edge && capture) begin
            stop_pending<=1; busy<=1;
        end
        case(state)
            IDLE: begin
                if(pending_start) begin
                    pending_start<=0; mode<=1; launch<=1; state<=RECORD;
                end else if(!accept_start && poll_ticks>=CLK_HZ/2-1) begin
                    poll_ticks<=0; mode<=mounted ? 2 : 0; launch<=1; state<=BACKGROUND;
                end else poll_ticks<=poll_ticks+1'b1;
            end
            BACKGROUND: if(done) begin
                mounted<=fs_error==0;
                if(!pending_start && !accept_start) begin
                    if(fs_error!=0 && (mounted || fs_error!=1)) begin
                        if(fs_error!=previous_probe_error) publish_error(fs_error);
                    end else if(!report_locked) error_code<=0;
                    previous_probe_error<=fs_error;
                end
                state<=IDLE;
            end
            RECORD: begin
                if(opened) begin
                    active<=1; busy<=stop_pending || (stop_edge && !start_edge);
                    if(!overflow) error_code<=0;
                end
                if(done) begin
                    busy<=1; result<=fs_error; report_locked<=fs_error!=0;
                    mounted<=fs_error==0; state<=RELEASE;
                end
            end
            RELEASE: if(armed) begin
                capture<=0; draining<=1; state<=DRAIN;
            end
            DRAIN: if(!armed && empty && !halted && !overflow) begin
                draining<=0; busy<=0; active<=0; stop_pending<=0;
                if(result!=0 && result!=8'h17) publish_error(result);
                else error_code<=result;
                previous_probe_error<=0; state<=IDLE; poll_ticks<=0;
            end
            default: state<=IDLE;
        endcase
        // Each run of discarded samples is one incident. Only report losses
        // for the current acquisition, never from the post-error drain.
        if(capture && dropping && !previous_drop && state!=RELEASE)
            publish_error(8'h17);
    end
endmodule
