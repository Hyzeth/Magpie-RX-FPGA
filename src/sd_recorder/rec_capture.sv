// The source holds a complete word until the next sample edge. Allow at
// least five clk cycles between sample edges, including clock/route margin.
module rec_capture #(parameter integer ADDR_BITS=14, MIN_SAMPLES=88200, parameter bit SAMPLE_AS_CE=0)(
    input wire clk, samp_clk, input wire [15:0] samp_in,
    input wire enable, stop_req, ready,
    output reg [15:0] data, output wire empty, output reg valid=0,
    output reg armed=0, output reg halted=0, output reg overflow=0, output reg dropping=0
);
    wire [15:0] source_word;
    wire sample_edge;
    generate
        if (SAMPLE_AS_CE) begin : synchronous_input
            assign source_word = samp_in;
            assign sample_edge = samp_clk;
        end else begin : external_input
            reg [15:0] held_word;
            reg source_toggle=0;
            reg toggle_meta=0, toggle_sync=0, toggle_seen=0;
            always @(posedge samp_clk) begin
                held_word<=samp_in;
                source_toggle<=!source_toggle;
            end
            always @(posedge clk) begin
                toggle_meta<=source_toggle;
                toggle_sync<=toggle_meta;
                toggle_seen<=toggle_sync;
            end
            assign source_word = held_word;
            assign sample_edge = toggle_sync!=toggle_seen;
        end
    endgenerate
    reg [15:0] sample_word;
    reg sample_valid=0;
    reg [2:0] enable_pipe=0;
    always @(posedge clk) begin
        enable_pipe<={enable_pipe[1:0],enable};
        sample_valid<=enable && enable_pipe[2] && sample_edge;
        if(sample_edge) sample_word<=source_word;
    end

    reg [15:0] ram[0:(1<<ADDR_BITS)-1];
    reg [ADDR_BITS:0] wp=0,rp=0;
    wire ram_empty=(wp==rp);
    wire full=(wp[ADDR_BITS]!=rp[ADDR_BITS]) &&
              (wp[ADDR_BITS-1:0]==rp[ADDR_BITS-1:0]);
    assign empty=ram_empty && !valid;
    reg [31:0] accepted=0;
    always @(posedge clk) begin
        armed<=enable;
        if(!enable) begin
            halted<=0;
            overflow<=0;
            dropping<=0;
            accepted<=0;
        end else if(sample_valid && !halted) begin
            dropping<=full;
            if(full) overflow<=1;
            else begin
                ram[wp[ADDR_BITS-1:0]]<=sample_word;
                wp<=wp+1'b1;
                if(accepted<MIN_SAMPLES) accepted<=accepted+1'b1;
            end
            if(stop_req && (accepted>=MIN_SAMPLES || (!full && accepted>=MIN_SAMPLES-1)))
                halted<=1;
        end

        if(!valid || ready) begin
            valid<=!ram_empty;
            if(!ram_empty) begin
                data<=ram[rp[ADDR_BITS-1:0]];
                rp<=rp+1'b1;
            end
        end
    end
endmodule
