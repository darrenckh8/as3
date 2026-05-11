`timescale 1ns/1ps

module tb_pwmtest;

    reg clk = 1'b0;
    reg rx = 1'b1;
    reg tach_in = 1'b0;
    reg enable_in = 1'b0;
    wire pwm_out;
    wire tx;

    localparam integer CLK_PERIOD_NS = 20;
    localparam integer UART_BIT_NS = 8680;

    pwmtest #(
        .RPM_SAMPLE_TICKS(50000),
        .TACH_MIN_GAP_TICKS(20)
    ) uut (
        .clk(clk),
        .rx(rx),
        .tach_in(tach_in),
        .enable_in(enable_in),
        .pwm_out(pwm_out),
        .tx(tx)
    );

    always #(CLK_PERIOD_NS / 2) clk = ~clk;

    task uart_send_byte;
        input [7:0] data;
        integer i;
        begin
            rx = 1'b0;
            #(UART_BIT_NS);

            for (i = 0; i < 8; i = i + 1) begin
                rx = data[i];
                #(UART_BIT_NS);
            end

            rx = 1'b1;
            #(UART_BIT_NS);
        end
    endtask

    task uart_send_string;
        input [8*32-1:0] text;
        integer i;
        reg [7:0] ch;
        begin
            for (i = 31; i >= 0; i = i - 1) begin
                ch = text[i*8 +: 8];
                if (ch != 8'd0) begin
                    uart_send_byte(ch);
                end
            end
        end
    endtask

    initial begin
        $display("Starting PWM UART hardware-enable simulation...");

        #(UART_BIT_NS * 4);
        uart_send_string("PWM 20000 350\n");
        enable_in = 1'b1;

        repeat (8) begin
            #(100000);
            tach_in = 1'b1;
            #(1000);
            tach_in = 1'b0;
        end

        enable_in = 1'b0;

        #1000000;
        $display("enabled=%0d period=%0d high=%0d pwm_out=%0d",
                 uut.pwm_enabled,
                 uut.pwm_period_ticks,
                 uut.pwm_high_ticks,
                 pwm_out);
        $finish;
    end

endmodule
