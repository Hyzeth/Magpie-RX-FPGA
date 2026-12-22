
module spi_interface        // MODE 3
(
    input wire spi_cs,
    input wire spi_mosi,
    output reg spi_miso,
    input wire spi_sck,

    input wire clk_70M,

    output reg [31:0] f0_word_out,
    output wire [2:0] modulation_out,
    output wire [1:0] bandwidth_out,
    output reg [7:0] volume_out,
    output wire rec_start,
    output wire rec_stop,
    output reg [271:0] file_name,

    input wire [8:0] pixel_x,
    input wire [7:0] pixel_y,
    input wire pixel_we,
    input wire frame_done,

    input wire [7:0] s_meter_value_in,
    input wire [7:0] status_byte_in
);

// ============================================================
// SPI receive register (320 bits = 40 bytes).
// MOSI order: modes, volume, f0[31:24] ... f0[7:0], 34 ASCII bytes.
// The filename has no NUL terminator; its first character is file_name[271:264].
// The complete packet must be sent under one active-low CS.
// ============================================================

typedef struct packed
{
    logic [7:0]  modes;
    logic [7:0]  volume;
    logic [31:0] f0;
    logic [271:0] file_name;

} spi_rx_t;

spi_rx_t spi_rx;

reg [7:0] modes = 0;
assign modulation_out = modes[2:0];
assign bandwidth_out = modes[4:3];
assign rec_start = modes[5];
assign rec_stop = modes[6];

// Mode 3. Either 40 or 324 bytes per CS. Extra MOSI bytes are ignored.
// Commit just the first 40 bytes. A truncated control packet has no effect.
reg [11:0]count = 0;
reg packet_toggle = 0;
always @(posedge spi_sck or posedge spi_cs)
begin
    if(spi_cs) count <= 0;
    else if(count < 2592) count <= count + 1'b1;
end

always @(posedge spi_sck)
begin
    if(!spi_cs && count<320) spi_rx <= {spi_rx[318:0],spi_mosi};
    if(!spi_cs && count==319) packet_toggle <= ~packet_toggle;
end

// The master leaves at least 1 us between packets. The parallel RX bus
// stays stable through synchronization and the following capture.
reg [2:0]packet_sync = 0;
reg [2:0]cs_sync = 3'b111;
always @(posedge clk_70M)
begin
    packet_sync <= {packet_sync[1:0],packet_toggle};
    cs_sync <= {cs_sync[1:0],spi_cs};
    if(packet_sync[2] != packet_sync[1])
    begin
        f0_word_out <= spi_rx.f0;
        volume_out <= spi_rx.volume;
        modes <= spi_rx.modes;
        file_name <= spi_rx.file_name;
    end
end

// The master waits >=1 us from CS falling to first SCK. Publish only
// between transactions. A stalled reader never sees its bank overwritten.
reg [7:0]frames[0:1023];
reg front = 0;
reg pending = 0;
reg valid = 0;
reg [7:0]frame_id = 0;
reg [7:0]status = 0, meter = 0;
reg writing = 0;
wire start_line = pixel_we && pixel_x==0;
wire accept = start_line ? !pending : writing;
always @(posedge clk_70M)
begin
    if(start_line) writing <= !pending;
    if(pixel_we && accept) frames[{~front,pixel_x}] <= pixel_y;
    if(frame_done && writing)
    begin
        pending <= 1;
        writing <= 0;
    end
    if(cs_sync[2])
    begin
        status <= status_byte_in;
        meter <= s_meter_value_in;
        if(pending)
        begin
            front <= ~front;
            frame_id <= frame_id + 1'b1;
            valid <= 1;
            pending <= 0;
        end
    end
end

// Prefetch pixel n during the preceding byte. Latch each byte on its
// first falling edge. The next rising edge is the master's sample edge.
wire [8:0]prefetch = count[11:3]-9'd3;
reg [7:0]pixel;
always @(posedge spi_sck)
begin
    if(!spi_cs) pixel <= frames[{front,prefetch}];
end

reg [7:0]next_byte;
always_comb
begin
    case(count[11:3])
        0: next_byte=status;
        1: next_byte=meter;
        2: next_byte=valid ? 8'ha5 : 8'h00;
        3: next_byte=frame_id;
        default: next_byte=pixel;
    endcase
end

reg [6:0]tx;
always @(negedge spi_sck)
begin
    if(!spi_cs)
    begin
        if(count[2:0]==0) {spi_miso,tx} <= next_byte;
        else {spi_miso,tx} <= {tx,1'b0};
    end
end

endmodule
