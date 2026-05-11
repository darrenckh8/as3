module uart_tx #(
    parameter CLK_FREQ = 50000000,
    parameter BAUD = 115200
)(
    input wire clk,
    input wire tx_start,
    input wire [7:0] data,
    output reg tx = 1'b1,
    output reg busy = 1'b0
);

    localparam integer BAUD_TICK = CLK_FREQ / BAUD;

    reg [15:0] counter = 16'd0;
    reg [3:0] bit_index = 4'd0;
    reg [9:0] frame = 10'b1111111111;

    always @(posedge clk) begin
        if (!busy) begin
            tx <= 1'b1;

            if (tx_start) begin
                frame <= {1'b1, data, 1'b0};
                busy <= 1'b1;
                bit_index <= 4'd0;
                counter <= BAUD_TICK - 1;
                tx <= 1'b0;
            end
        end else begin
            if (counter == 16'd0) begin
                if (bit_index == 4'd9) begin
                    busy <= 1'b0;
                    tx <= 1'b1;
                end else begin
                    bit_index <= bit_index + 4'd1;
                    tx <= frame[bit_index + 4'd1];
                    counter <= BAUD_TICK - 1;
                end
            end else begin
                counter <= counter - 16'd1;
            end
        end
    end
endmodule

module uart_rx #(
    parameter CLK_FREQ = 50000000,
    parameter BAUD = 115200
)(
    input wire clk,
    input wire rx,
    output reg [7:0] data = 8'd0,
    output reg data_valid = 1'b0
);

    localparam integer BAUD_TICK = CLK_FREQ / BAUD;
    localparam integer HALF_BAUD_TICK = BAUD_TICK / 2;

    localparam [1:0] RX_IDLE  = 2'd0;
    localparam [1:0] RX_START = 2'd1;
    localparam [1:0] RX_DATA  = 2'd2;
    localparam [1:0] RX_STOP  = 2'd3;

    reg [1:0] state = RX_IDLE;
    reg [15:0] counter = 16'd0;
    reg [3:0] bit_index = 4'd0;
    reg [7:0] shift_reg = 8'd0;
    reg rx_meta = 1'b1;
    reg rx_sync = 1'b1;

    always @(posedge clk) begin
        data_valid <= 1'b0;
        rx_meta <= rx;
        rx_sync <= rx_meta;

        case (state)
            RX_IDLE: begin
                if (!rx_sync) begin
                    state <= RX_START;
                    counter <= HALF_BAUD_TICK;
                end
            end

            RX_START: begin
                if (counter == 16'd0) begin
                    if (!rx_sync) begin
                        state <= RX_DATA;
                        counter <= BAUD_TICK - 1;
                        bit_index <= 4'd0;
                    end else begin
                        state <= RX_IDLE;
                    end
                end else begin
                    counter <= counter - 16'd1;
                end
            end

            RX_DATA: begin
                if (counter == 16'd0) begin
                    shift_reg[bit_index] <= rx_sync;
                    counter <= BAUD_TICK - 1;

                    if (bit_index == 4'd7) begin
                        state <= RX_STOP;
                    end else begin
                        bit_index <= bit_index + 4'd1;
                    end
                end else begin
                    counter <= counter - 16'd1;
                end
            end

            RX_STOP: begin
                if (counter == 16'd0) begin
                    data <= shift_reg;
                    data_valid <= 1'b1;
                    state <= RX_IDLE;
                end else begin
                    counter <= counter - 16'd1;
                end
            end
        endcase
    end
endmodule
