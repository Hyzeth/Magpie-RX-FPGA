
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


// ============================================================
// SPI transmit register (16 bits)
// ============================================================

typedef struct packed
{
    logic [7:0] s_meter;
    logic [7:0] status;

} spi_tx_t;

spi_tx_t spi_tx;



// ============================================================
// Output registers
// ============================================================

reg [7:0] modes = 8'd0;

assign modulation_out = modes[2:0];
assign bandwidth_out  = modes[4:3];
assign rec_start = modes[5];
assign rec_stop  = modes[6];
// Connect recorder feedback to status_byte_in[3] in the top-level module.


// ============================================================
// SPI reception
// ============================================================

always @(posedge spi_sck)
begin
    if (~spi_cs)
    begin
        spi_rx <= {spi_rx[318:0], spi_mosi};
    end
end


// ============================================================
// SPI CS synchronization
// ============================================================

reg [2:0] spi_cs_sync;

always @(posedge clk_70M)
begin
    spi_cs_sync <= {spi_cs_sync[1:0], spi_cs};
end

wire spi_cs_rise;

assign spi_cs_rise =
    spi_cs_sync[1] & ~spi_cs_sync[2];


// ============================================================
// Synchronized output registers
// ============================================================

always @(posedge clk_70M)
begin
    if (spi_cs_rise)
    begin
        f0_word_out <= spi_rx.f0;
        volume_out  <= spi_rx.volume;
        modes       <= spi_rx.modes;
        file_name   <= spi_rx.file_name;
    end
end


// ============================================================
// SPI transmission
// ============================================================

always @(negedge spi_sck or posedge spi_cs)
begin
    if (spi_cs)
    begin
        spi_tx <= {
            s_meter_value_in,
            status_byte_in
        };
    end
    else
    begin
        spi_tx <= {spi_tx[14:0], 1'b0};

        spi_miso <= spi_tx.s_meter[7];
    end
end

endmodule
