module pwmtest #(
    parameter CLK_FREQ = 50000000,
    parameter UART_BAUD = 115200,
    parameter DEFAULT_PWM_FREQ = 1000,
    parameter MAX_PWM_FREQ = 40000,

    // 0.5 second sample time at 50 MHz
    parameter RPM_SAMPLE_TICKS = 25000000,

    // Your encoder disk has 20 slots
    parameter TACH_PULSES_PER_REV = 20,

    // Tach filter:
    // 400,000 ticks / 50 MHz = 8 ms
    // At ~190 RPM with 20 slots, real pulse spacing is about 15.8 ms,
    // so 8 ms is safe and blocks extra noisy edges.
    parameter TACH_MIN_GAP_TICKS = 400000
)(
    input wire clk,
    input wire rx,
    input wire tach_in,
    input wire enable_in,

    output reg pwm_out = 1'b0,
    output wire tx
);

    // ============================================================
    // UART command parser states
    // ============================================================
    localparam [3:0] CMD_IDLE       = 4'd0;
    localparam [3:0] CMD_P          = 4'd1;
    localparam [3:0] CMD_W          = 4'd2;
    localparam [3:0] CMD_AFTER_PWM  = 4'd3;
    localparam [3:0] CMD_FREQ       = 4'd4;
    localparam [3:0] CMD_DUTY_WAIT  = 4'd5;
    localparam [3:0] CMD_DUTY       = 4'd6;

    // RPM_SCALE = 60 / sample_time_seconds
    // With 0.5 s sample time:
    // RPM_SCALE = 120
    localparam integer RPM_SCALE =
        (60 * (CLK_FREQ / 1000)) / (RPM_SAMPLE_TICKS / 1000);

    // ============================================================
    // UART RX/TX wires
    // ============================================================
    wire [7:0] uart_rx_data;
    wire uart_rx_valid;

    reg tx_start = 1'b0;
    reg [7:0] tx_data = 8'd0;
    wire tx_busy;

    uart_rx #(
        .CLK_FREQ(CLK_FREQ),
        .BAUD(UART_BAUD)
    ) UART_RX (
        .clk(clk),
        .rx(rx),
        .data(uart_rx_data),
        .data_valid(uart_rx_valid)
    );

    uart_tx #(
        .CLK_FREQ(CLK_FREQ),
        .BAUD(UART_BAUD)
    ) UART_TX (
        .clk(clk),
        .tx_start(tx_start),
        .data(tx_data),
        .tx(tx),
        .busy(tx_busy)
    );

    // ============================================================
    // PWM registers
    // ============================================================
    reg [31:0] pwm_period_ticks = CLK_FREQ / DEFAULT_PWM_FREQ;
    reg [31:0] pwm_high_ticks = 32'd0;
    reg [31:0] pwm_counter = 32'd0;
    reg enable_meta = 1'b0;
    reg pwm_enabled = 1'b0;

    // ============================================================
    // UART command parsing registers
    // ============================================================
    reg [3:0] cmd_state = CMD_IDLE;
    reg [31:0] parsed_freq = 32'd0;
    reg [15:0] parsed_duty_x10 = 16'd0;

    reg [31:0] freq_clamped = DEFAULT_PWM_FREQ;
    reg [31:0] period_calc = CLK_FREQ / DEFAULT_PWM_FREQ;
    reg [15:0] duty_clamped = 16'd0;
    reg [47:0] high_calc = 48'd0;

    // ============================================================
    // Tachometer / RPM registers
    // ============================================================
    reg tach_meta = 1'b0;
    reg tach_sync = 1'b0;
    reg tach_prev = 1'b0;

    reg [31:0] tach_pulse_count = 32'd0;
    reg [31:0] rpm_sample_counter = 32'd0;

    // New filter counter
    reg [31:0] tach_gap_counter = TACH_MIN_GAP_TICKS;

    wire tach_rise_raw;
    wire tach_rise_valid;

    assign tach_rise_raw = tach_sync & ~tach_prev;

    assign tach_rise_valid =
        tach_rise_raw &&
        (tach_gap_counter >= TACH_MIN_GAP_TICKS);

    wire [31:0] rpm_raw;
    wire [31:0] rpm_limited;

    assign rpm_raw =
        (tach_pulse_count * RPM_SCALE) / TACH_PULSES_PER_REV;

    assign rpm_limited =
        (rpm_raw > 32'd99999) ? 32'd99999 : rpm_raw;

    // ============================================================
    // UART RPM message buffer
    // ============================================================
    reg [7:0] tx_msg [0:14];
    reg [3:0] tx_len = 4'd0;
    reg [3:0] tx_index = 4'd0;
    reg tx_active = 1'b0;

    // ============================================================
    // Apply PWM command task
    // Command format:
    // PWM <frequency> <duty_x10>
    //
    // Example:
    // PWM 1000 500
    // means 1000 Hz, 50.0% duty.
    // The enable_in pin controls whether pwm_out is driven.
    // ============================================================
    task apply_pwm_command;
    begin
        if (parsed_freq < 32'd1) begin
            freq_clamped = 32'd1;
        end else if (parsed_freq > MAX_PWM_FREQ) begin
            freq_clamped = MAX_PWM_FREQ;
        end else begin
            freq_clamped = parsed_freq;
        end

        if (parsed_duty_x10 > 16'd1000) begin
            duty_clamped = 16'd1000;
        end else begin
            duty_clamped = parsed_duty_x10;
        end

        period_calc = CLK_FREQ / freq_clamped;
        high_calc = period_calc * duty_clamped;

        pwm_period_ticks <= period_calc;
        pwm_high_ticks <= high_calc / 16'd1000;
    end
    endtask

    // ============================================================
    // Reset command parser task
    // ============================================================
    task reset_command_parser;
    begin
        cmd_state <= CMD_IDLE;
        parsed_freq <= 32'd0;
        parsed_duty_x10 <= 16'd0;
    end
    endtask

    // ============================================================
    // Load RPM message task
    // Sends:
    // RPM 00190 EN 1\n
    // ============================================================
    task load_rpm_message;
    input [31:0] rpm_value;
    begin
        tx_msg[0] <= "R";
        tx_msg[1] <= "P";
        tx_msg[2] <= "M";
        tx_msg[3] <= " ";
        tx_msg[4] <= 8'd48 + ((rpm_value / 32'd10000) % 32'd10);
        tx_msg[5] <= 8'd48 + ((rpm_value / 32'd1000) % 32'd10);
        tx_msg[6] <= 8'd48 + ((rpm_value / 32'd100) % 32'd10);
        tx_msg[7] <= 8'd48 + ((rpm_value / 32'd10) % 32'd10);
        tx_msg[8] <= 8'd48 + (rpm_value % 32'd10);
        tx_msg[9] <= " ";
        tx_msg[10] <= "E";
        tx_msg[11] <= "N";
        tx_msg[12] <= " ";
        tx_msg[13] <= 8'd48 + pwm_enabled;
        tx_msg[14] <= 8'h0A;

        tx_len <= 4'd15;
        tx_index <= 4'd0;
        tx_active <= 1'b1;
    end
    endtask

    // ============================================================
    // Main logic
    // ============================================================
    always @(posedge clk) begin
        // Default: do not start UART TX unless triggered later
        tx_start <= 1'b0;

        // ========================================================
        // PWM generator
        // ========================================================
        if (pwm_counter >= pwm_period_ticks - 32'd1) begin
            pwm_counter <= 32'd0;
        end else begin
            pwm_counter <= pwm_counter + 32'd1;
        end

        enable_meta <= enable_in;
        pwm_enabled <= enable_meta;
        pwm_out <= pwm_enabled && (pwm_counter < pwm_high_ticks);

        // ========================================================
        // Tach input synchronizer
        // Prevents metastability from external tach signal
        // ========================================================
        tach_meta <= tach_in;
        tach_sync <= tach_meta;
        tach_prev <= tach_sync;

        // ========================================================
        // Tach minimum-gap filter
        // This prevents noisy repeated edges from being counted.
        // ========================================================
        if (tach_gap_counter < 32'hFFFFFFFF) begin
            tach_gap_counter <= tach_gap_counter + 32'd1;
        end

        if (tach_rise_valid) begin
            tach_pulse_count <= tach_pulse_count + 32'd1;
            tach_gap_counter <= 32'd0;
        end

        // ========================================================
        // RPM sample timer
        // Every 0.5 seconds:
        // - calculate RPM from pulse count
        // - send RPM over UART
        // - reset pulse count
        // ========================================================
        if (rpm_sample_counter >= RPM_SAMPLE_TICKS - 32'd1) begin
            rpm_sample_counter <= 32'd0;
            tach_pulse_count <= 32'd0;

            if (!tx_active) begin
                load_rpm_message(rpm_limited);
            end
        end else begin
            rpm_sample_counter <= rpm_sample_counter + 32'd1;
        end

        // ========================================================
        // UART transmit state machine
        // Sends one byte at a time from tx_msg[]
        // ========================================================
        if (tx_active && !tx_busy && !tx_start) begin
            tx_data <= tx_msg[tx_index];
            tx_start <= 1'b1;

            if (tx_index == tx_len - 4'd1) begin
                tx_active <= 1'b0;
            end else begin
                tx_index <= tx_index + 4'd1;
            end
        end

        // ========================================================
        // UART command parser
        // Expected command:
        // PWM <frequency> <duty_x10>
        //
        // Example:
        // PWM 1000 500
        // 1000 Hz, 50.0% duty
        // ========================================================
        if (uart_rx_valid) begin
            case (cmd_state)

                CMD_IDLE: begin
                    if (uart_rx_data == "P") begin
                        cmd_state <= CMD_P;
                    end
                end

                CMD_P: begin
                    if (uart_rx_data == "W") begin
                        cmd_state <= CMD_W;
                    end else begin
                        reset_command_parser();
                    end
                end

                CMD_W: begin
                    if (uart_rx_data == "M") begin
                        cmd_state <= CMD_AFTER_PWM;
                    end else begin
                        reset_command_parser();
                    end
                end

                CMD_AFTER_PWM: begin
                    if (uart_rx_data == " ") begin
                        cmd_state <= CMD_AFTER_PWM;
                    end else if (uart_rx_data >= "0" && uart_rx_data <= "9") begin
                        parsed_freq <= uart_rx_data - "0";
                        cmd_state <= CMD_FREQ;
                    end else begin
                        reset_command_parser();
                    end
                end

                CMD_FREQ: begin
                    if (uart_rx_data >= "0" && uart_rx_data <= "9") begin
                        parsed_freq <= (parsed_freq * 32'd10) +
                                       (uart_rx_data - "0");
                    end else if (uart_rx_data == " ") begin
                        cmd_state <= CMD_DUTY_WAIT;
                    end else begin
                        reset_command_parser();
                    end
                end

                CMD_DUTY_WAIT: begin
                    if (uart_rx_data == " ") begin
                        cmd_state <= CMD_DUTY_WAIT;
                    end else if (uart_rx_data >= "0" && uart_rx_data <= "9") begin
                        parsed_duty_x10 <= uart_rx_data - "0";
                        cmd_state <= CMD_DUTY;
                    end else begin
                        reset_command_parser();
                    end
                end

                CMD_DUTY: begin
                    if (uart_rx_data >= "0" && uart_rx_data <= "9") begin
                        parsed_duty_x10 <= (parsed_duty_x10 * 16'd10) +
                                           (uart_rx_data - "0");
                    end else if (uart_rx_data == 8'h0A ||
                                 uart_rx_data == 8'h0D) begin
                        apply_pwm_command();
                        reset_command_parser();
                    end else begin
                        reset_command_parser();
                    end
                end

                default: begin
                    reset_command_parser();
                end

            endcase
        end
    end

endmodule
