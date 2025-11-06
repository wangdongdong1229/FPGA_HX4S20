`timescale 1ns / 1ns

module uart_rx
#(
    parameter CLK_FRE = 50,      // 时钟频率(MHz)
    parameter BAUD_RATE = 9600   // 波特率
)
(
    input                        clk,              // 时钟
    input                        rst_n,            // 复位（低有效）
    output reg [7:0]             rx_data,          // 接收数据
    output reg                   rx_data_valid,    // 数据有效
    input                        rx_data_ready,    // 接收准备好
    input                        rx_pin            // 串口输入
);

localparam CYCLE = CLK_FRE * 1000000 / BAUD_RATE-1;  // 波特率周期
localparam S_IDLE = 1, S_START = 2, S_REC_BYTE = 3, S_STOP = 4, S_DATA = 5;

reg [2:0] state;
reg [2:0] next_state;
reg rx_d0, rx_d1;
wire rx_negedge = rx_d1 && ~rx_d0;
reg [7:0] rx_bits;
reg [15:0] cycle_cnt;
reg [2:0] bit_cnt;

// 同步rx_pin，消除亚稳态
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        rx_d0 <= 1'b1;
        rx_d1 <= 1'b1;
    end else begin
        rx_d0 <= rx_pin;
        rx_d1 <= rx_d0;
    end
end

// 状态机跳转
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        state <= S_IDLE;
    else
        state <= next_state;
end

// 状态机逻辑
always @(*) begin
    case (state)
        S_IDLE:      next_state = rx_negedge ? S_START : S_IDLE;
        S_START:     next_state = (cycle_cnt == CYCLE - 1) ? S_REC_BYTE : S_START;
        S_REC_BYTE:  next_state = (cycle_cnt == CYCLE - 1 && bit_cnt == 7) ? S_STOP : S_REC_BYTE;
        S_STOP:      next_state = (cycle_cnt == CYCLE/2 - 1) ? S_DATA : S_STOP;
        S_DATA:      next_state = rx_data_ready ? S_IDLE : S_DATA;
        default:     next_state = S_IDLE;
    endcase
end

// 数据有效信号
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        rx_data_valid <= 1'b0;
    else if (state == S_STOP && next_state != state)
        rx_data_valid <= 1'b1;
    else if (state == S_DATA && rx_data_ready)
        rx_data_valid <= 1'b0;
end

// 锁存接收数据
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        rx_data <= 8'd0;
    else if (state == S_STOP && next_state != state)
        rx_data <= rx_bits;
end

// 位计数器
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        bit_cnt <= 3'd0;
    else if (state == S_REC_BYTE && cycle_cnt == CYCLE - 1)
        bit_cnt <= bit_cnt + 3'd1;
    else if (next_state != state)
        bit_cnt <= 3'd0;
end

// 波特率计数器
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        cycle_cnt <= 16'd0;
    else if ((state == S_REC_BYTE && cycle_cnt == CYCLE - 1) || next_state != state)
        cycle_cnt <= 16'd0;
    else
        cycle_cnt <= cycle_cnt + 16'd1;
end

// 接收数据位
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        rx_bits <= 8'd0;
    else if (state == S_REC_BYTE && cycle_cnt == CYCLE/2 - 1)
        rx_bits[bit_cnt] <= rx_pin;
end

endmodule

module uart_tx
#(
    parameter CLK_FRE = 50,      // 时钟频率(MHz)
    parameter BAUD_RATE = 9600   // 波特率
)
(
    input                        clk,
    input                        rst_n,
    input [7:0]                  tx_data,          // 8位打包数据
    input                        tx_data_valid,
    output reg                   tx_data_ready,
    output reg                   tx_pin
);

localparam CYCLE = CLK_FRE * 1000000 / BAUD_RATE;  // 波特率周期
reg [15:0] cnt;  // 打包计数器（16位向量）
reg [3:0] bit_num;  // 0~9（1起始+8数据+1停止）

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        cnt <= 16'd0;
        bit_num <= 4'd0;
        tx_pin <= 1'b1;
        tx_data_ready <= 1'b1;
    end else begin
        if (tx_data_valid) begin
            tx_data_ready <= 1'b0;
            if (cnt < CYCLE - 1) begin
                cnt <= cnt + 16'd1;
            end else begin
                cnt <= 16'd0;
                bit_num <= bit_num + 4'd1;
                case (bit_num)
                    4'd0: tx_pin <= 1'b0;  // 起始位
                    4'd1: tx_pin <= tx_data[0];
                    4'd2: tx_pin <= tx_data[1];
                    4'd3: tx_pin <= tx_data[2];
                    4'd4: tx_pin <= tx_data[3];
                    4'd5: tx_pin <= tx_data[4];
                    4'd6: tx_pin <= tx_data[5];
                    4'd7: tx_pin <= tx_data[6];
                    4'd8: tx_pin <= tx_data[7];
                    4'd9: begin  // 停止位
                        tx_pin <= 1'b1;
                        bit_num <= 4'd0;
                        tx_data_ready <= 1'b1;
                    end
                endcase
            end
        end else begin
            tx_pin <= 1'b1;
            bit_num <= 4'd0;
            cnt <= 16'd0;
            tx_data_ready <= 1'b1;
        end
    end
end

endmodule

module uart_control_timer_pwm(
    input                        clk,         // 50MHz时钟
    input                        rst_n,       // 低电平复位
    input                        uart_rx,     // 串口接收
    output                       uart_tx,     // 串口发送
    input [15:0]                 light_real_data,  // 实时光照数据输入
    input [15:0]                 temp_real_data,   // 实时温度数据输入
    input [15:0]                 humi_real_data,    // 实时湿度数据输入
    input [15:0]                 co2_real_data,    // 实时二氧化碳数据输入
    // 灯带PWM输出
    output                       pwm0,        // L1
    output                       pwm1,        // L2
    output                       pwm2,        // L3
    // 继电器输出
    output reg                   relay1,      // 单路开关
    output reg                   relay2,      // 水泵
    output reg                   relay3       // 通风
);

parameter CLK_FRE = 50;                // 时钟频率（MHz）
parameter BAUD_RATE = 9600;            // 波特率
parameter SEND_INTERVAL = 2;           // 总发送间隔(秒)
localparam WAIT_MAX_CNT = CLK_FRE * 1000000 * SEND_INTERVAL;
localparam FRAME_INTERVAL_CNT = 200_000; // 帧间间隔（4ms）
localparam PWM_PERIOD = 1000;          // PWM周期
localparam MAX_FRAME_LEN = 30;         // 最大接收帧长
localparam MIN_TO_CYCLE = 50_000_000 * 60;  // 1分钟周期

// 状态机定义
localparam IDLE             = 4'd0;
localparam SEND_TEMP        = 4'd1;
localparam SEND_LIGHT       = 4'd2;
localparam SEND_HUMI        = 4'd3;
localparam SEND_CO2         = 4'd4;
localparam FRAME_INTERVAL   = 4'd5;
localparam WAIT             = 4'd6;

// 帧固定结构
localparam PLACEHOLDER  = 8'h00;  // 头1：占位
localparam FRAME_HEAD1  = 8'hEE;  // 头2：帧头1
localparam FRAME_HEAD2  = 8'hB1;  // 头3：帧头2
localparam SEND_DIR     = 8'h10;  // 头4：发送方向
localparam PAGE_ID_H    = 8'h00;  // 头5：页面ID高
localparam PAGE_ID_L    = 8'h02;  // 头6：页面ID低
localparam CTRL_H       = 8'h00;  // 头7：控件ID高（统一）
// 控件ID低（头8）
localparam TEMP_CTRL_L  = 8'h02;
localparam LIGHT_CTRL_L = 8'h03;
localparam HUMI_CTRL_L  = 8'h04;
localparam CO2_CTRL_L   = 8'h05;
// 帧尾（固定4字节）
localparam FRAME_TAIL1  = 8'hFF;
localparam FRAME_TAIL2  = 8'hFC;
localparam FRAME_TAIL3  = 8'hFF;
localparam FRAME_TAIL4  = 8'hFF;

// 原有控制头/尾
localparam CTRL_HEAD = 8'hFA;
localparam CTRL_TAIL = 8'hFB;
localparam SCREEN_TO_FPGA = 8'h11;
localparam DEV_RELAY1 = 8'h01;
localparam DEV_RELAY2 = 8'h02;
localparam DEV_RELAY3 = 8'h03;
localparam DEV_PWM1    = 8'h04;
localparam DEV_PWM2    = 8'h05;
localparam DEV_PWM3    = 8'h06;
localparam DEV_TIMER   = 8'h07;
localparam TIMER_ON    = 8'h03;
localparam TIMER_OFF   = 8'h04;

// 内部信号声明
reg[7:0]                         tx_data;
reg                              tx_data_valid;
wire                             tx_data_ready;
reg[7:0]                         tx_cnt;
reg[31:0]                        wait_cnt;
reg[3:0]                         state;
reg[3:0]                         next_state;

// 动态数据（使用实时输入）
wire[15:0] TEMP_DATA  = temp_real_data;   // 温度：实际值×10
wire[15:0] HUMI_DATA  = humi_real_data;   // 湿度：实际值×10
wire[15:0] LIGHT_DATA = light_real_data;  // 光照：实际值
wire[15:0] CO2_DATA   = co2_real_data;    // 二氧化碳：实际采集数据
wire[7:0]                        temp_ascii[0:3];
wire[7:0]                        humi_ascii[0:3];
wire[7:0]                        light_ascii[0:4];
wire[7:0]                        co2_ascii[0:4];
wire[2:0]                        temp_data_len;
wire[2:0]                        light_start_idx;
wire[2:0]                        light_data_len;
wire[2:0]                        co2_start_idx;
wire[2:0]                        co2_data_len;

// 控制逻辑信号
wire[7:0]                        rx_data;
wire                             rx_data_valid;
wire                             rx_data_ready;
reg[7:0]                         frame_buf [0:MAX_FRAME_LEN-1];
reg[5:0]                         recv_cnt;
reg[7:0]                         frame_type;
reg                              frame_valid;
reg[7:0]                         tail_buf [0:3];
reg[9:0]                         pwm_duty0 = 10'd505;
reg[9:0]                         pwm_duty1 = 10'd505;
reg[9:0]                         pwm_duty2 = 10'd505;
reg[9:0]                         pwm_new_duty0 = 10'd807;
reg[9:0]                         pwm_new_duty1 = 10'd807;
reg[9:0]                         pwm_new_duty2 = 10'd807;
reg[9:0]                         pwm_cnt;
reg                              manual_relay1 = 1'b0;
reg                              manual_relay2 = 1'b0;
reg                              manual_relay3 = 1'b0;
reg                              timer_en = 1'b0;
reg[31:0]                        timer_on_time;
reg[31:0]                        timer_off_time;
reg[31:0]                        timer_cnt;
reg                              timer_state = 1'b0;
reg                              timer_rst;
reg[3:0]                         tens, units;
reg[6:0]                         input_val, min;

assign rx_data_ready = 1'b1;

// 动态数据生成
// 温度ASCII转换
wire[15:0] temp_integer = TEMP_DATA / 10;
wire[3:0]  temp_decimal = TEMP_DATA % 10;
wire[3:0]  temp_ten = (temp_integer / 10) % 10;
wire[3:0]  temp_one = temp_integer % 10;
assign temp_ascii[0] = temp_ten + 8'h30;
assign temp_ascii[1] = temp_one + 8'h30;
assign temp_ascii[2] = 8'h2E;
assign temp_ascii[3] = temp_decimal + 8'h30;
assign temp_data_len = (temp_ten != 4'd0) ? 4'd4 : 4'd3;

// 湿度ASCII转换
assign humi_ascii[0] = (HUMI_DATA / 100) + 8'h30;
assign humi_ascii[1] = ((HUMI_DATA / 10) % 10) + 8'h30;
assign humi_ascii[2] = 8'h2E;
assign humi_ascii[3] = (HUMI_DATA % 10) + 8'h30;

// 光照ASCII转换
wire[3:0] light_ten_thou = (LIGHT_DATA / 10000) % 10;
wire[3:0] light_thou = (LIGHT_DATA / 1000) % 10;
wire[3:0] light_hund = (LIGHT_DATA / 100) % 10;
wire[3:0] light_ten = (LIGHT_DATA / 10) % 10;
wire[3:0] light_one = LIGHT_DATA % 10;
assign light_ascii[0] = light_ten_thou + 8'h30;
assign light_ascii[1] = light_thou + 8'h30;
assign light_ascii[2] = light_hund + 8'h30;
assign light_ascii[3] = light_ten + 8'h30;
assign light_ascii[4] = light_one + 8'h30;
assign light_start_idx = (light_ten_thou != 0) ? 3'd0 :
                        (light_thou != 0) ? 3'd1 :
                        (light_hund != 0) ? 3'd2 :
                        (light_ten != 0) ? 3'd3 : 3'd4;
assign light_data_len = 5 - light_start_idx;

// CO2 ASCII转换
wire[3:0] co2_ten_thou = (CO2_DATA / 10000) % 10;
wire[3:0] co2_thou = (CO2_DATA / 1000) % 10;
wire[3:0] co2_hund = (CO2_DATA / 100) % 10;
wire[3:0] co2_ten = (CO2_DATA / 10) % 10;
wire[3:0] co2_one = CO2_DATA % 10;
assign co2_ascii[0] = co2_ten_thou + 8'h30;
assign co2_ascii[1] = co2_thou + 8'h30;
assign co2_ascii[2] = co2_hund + 8'h30;
assign co2_ascii[3] = co2_ten + 8'h30;
assign co2_ascii[4] = co2_one + 8'h30;
assign co2_start_idx = (co2_ten_thou != 0) ? 3'd0 :
                      (co2_thou != 0) ? 3'd1 :
                      (co2_hund != 0) ? 3'd2 :
                      (co2_ten != 0) ? 3'd3 : 3'd4;
assign co2_data_len = 5 - co2_start_idx;

// 主状态机
always@(posedge clk or negedge rst_n) begin
    if(rst_n == 1'b0) begin
        wait_cnt <= 32'd0;
        tx_data <= 8'd0;
        state <= IDLE;
        next_state <= SEND_TEMP;
        tx_cnt <= 8'd0;
        tx_data_valid <= 1'b0;
        recv_cnt <= 6'd0;
        frame_valid <= 1'b0;
        pwm_new_duty0 <= 10'd807;
        manual_relay1 <= 1'b0;
        timer_en <= 1'b0;
        timer_on_time <= MIN_TO_CYCLE * 1;
        timer_off_time <= MIN_TO_CYCLE * 1;
        timer_rst <= 1'b0;
        tens <= 4'd0;
        units <= 4'd0;
        input_val <= 7'd0;
        min <= 7'd0;
        frame_type <= 8'd0;
        for (integer i=0; i<MAX_FRAME_LEN; i=i+1) frame_buf[i] <= 8'd0;
        for (integer j=0; j<4; j=j+1) tail_buf[j] <= 8'd0;
    end else begin
        timer_rst <= 1'b0;
        case(state)
            IDLE: begin
                tx_cnt <= 8'd0;
                state <= next_state;
                frame_valid <= 1'b0;
            end

            SEND_TEMP: begin
                tx_data_valid <= 1'b1;
                if(tx_cnt <= 7) begin
                    case(tx_cnt)
                        8'd0: tx_data <= PLACEHOLDER;
                        8'd1: tx_data <= FRAME_HEAD1;
                        8'd2: tx_data <= FRAME_HEAD2;
                        8'd3: tx_data <= SEND_DIR;
                        8'd4: tx_data <= PAGE_ID_H;
                        8'd5: tx_data <= PAGE_ID_L;
                        8'd6: tx_data <= CTRL_H;
                        8'd7: tx_data <= TEMP_CTRL_L;
                    endcase
                end
                else if(tx_cnt < 8 + temp_data_len) begin
                    case(tx_cnt - 8)
                        0: tx_data <= (temp_data_len == 4) ? temp_ascii[0] : temp_ascii[1];
                        1: tx_data <= (temp_data_len == 4) ? temp_ascii[1] : temp_ascii[2];
                        2: tx_data <= (temp_data_len == 4) ? temp_ascii[2] : temp_ascii[3];
                        3: tx_data <= (temp_data_len == 4) ? temp_ascii[3] : 8'h00;
                    endcase
                end
                else begin
                    case(tx_cnt - (8 + temp_data_len))
                        0: tx_data <= FRAME_TAIL1;
                        1: tx_data <= FRAME_TAIL2;
                        2: tx_data <= FRAME_TAIL3;
                        3: tx_data <= FRAME_TAIL4;
                    endcase
                end
                if(tx_data_valid && tx_data_ready) begin
                    if(tx_cnt >= (8 + temp_data_len + 4 - 1)) begin
                        tx_cnt <= 8'd0;
                        tx_data_valid <= 1'b0;
                        next_state <= SEND_LIGHT;
                        state <= FRAME_INTERVAL;
                    end else tx_cnt <= tx_cnt + 8'd1;
                end
            end

            SEND_LIGHT: begin
                tx_data_valid <= 1'b1;
                if(tx_cnt <= 7) begin
                    case(tx_cnt)
                        8'd0: tx_data <= PLACEHOLDER;
                        8'd1: tx_data <= FRAME_HEAD1;
                        8'd2: tx_data <= FRAME_HEAD2;
                        8'd3: tx_data <= SEND_DIR;
                        8'd4: tx_data <= PAGE_ID_H;
                        8'd5: tx_data <= PAGE_ID_L;
                        8'd6: tx_data <= CTRL_H;
                        8'd7: tx_data <= LIGHT_CTRL_L;
                    endcase
                end
                else if(tx_cnt < 8 + light_data_len) begin
                    case(tx_cnt - 8)
                        0: tx_data <= light_ascii[light_start_idx];
                        1: tx_data <= (light_data_len >= 2) ? light_ascii[light_start_idx+1] : 8'h00;
                        2: tx_data <= (light_data_len >= 3) ? light_ascii[light_start_idx+2] : 8'h00;
                        3: tx_data <= (light_data_len >= 4) ? light_ascii[light_start_idx+3] : 8'h00;
                        4: tx_data <= (light_data_len >= 5) ? light_ascii[light_start_idx+4] : 8'h00;
                    endcase
                end
                else begin
                    case(tx_cnt - (8 + light_data_len))
                        0: tx_data <= FRAME_TAIL1;
                        1: tx_data <= FRAME_TAIL2;
                        2: tx_data <= FRAME_TAIL3;
                        3: tx_data <= FRAME_TAIL4;
                    endcase
                end
                if(tx_data_valid && tx_data_ready) begin
                    if(tx_cnt >= (8 + light_data_len + 4 - 1)) begin
                        tx_cnt <= 8'd0;
                        tx_data_valid <= 1'b0;
                        next_state <= SEND_HUMI;
                        state <= FRAME_INTERVAL;
                    end else tx_cnt <= tx_cnt + 8'd1;
                end
            end

            SEND_HUMI: begin
                tx_data_valid <= 1'b1;
                if(tx_cnt <= 7) begin
                    case(tx_cnt)
                        8'd0: tx_data <= PLACEHOLDER;
                        8'd1: tx_data <= FRAME_HEAD1;
                        8'd2: tx_data <= FRAME_HEAD2;
                        8'd3: tx_data <= SEND_DIR;
                        8'd4: tx_data <= PAGE_ID_H;
                        8'd5: tx_data <= PAGE_ID_L;
                        8'd6: tx_data <= CTRL_H;
                        8'd7: tx_data <= HUMI_CTRL_L;
                    endcase
                end
                else if(tx_cnt < 8 + 4) begin
                    case(tx_cnt - 8)
                        0: tx_data <= humi_ascii[0];
                        1: tx_data <= humi_ascii[1];
                        2: tx_data <= humi_ascii[2];
                        3: tx_data <= humi_ascii[3];
                    endcase
                end
                else begin
                    case(tx_cnt - (8 + 4))
                        0: tx_data <= FRAME_TAIL1;
                        1: tx_data <= FRAME_TAIL2;
                        2: tx_data <= FRAME_TAIL3;
                        3: tx_data <= FRAME_TAIL4;
                    endcase
                end
                if(tx_data_valid && tx_data_ready) begin
                    if(tx_cnt >= 8'd15) begin
                        tx_cnt <= 8'd0;
                        tx_data_valid <= 1'b0;
                        next_state <= SEND_CO2;
                        state <= FRAME_INTERVAL;
                    end else tx_cnt <= tx_cnt + 8'd1;
                end
            end

            SEND_CO2: begin
                tx_data_valid <= 1'b1;
                if(tx_cnt <= 7) begin
                    case(tx_cnt)
                        8'd0: tx_data <= PLACEHOLDER;
                        8'd1: tx_data <= FRAME_HEAD1;
                        8'd2: tx_data <= FRAME_HEAD2;
                        8'd3: tx_data <= SEND_DIR;
                        8'd4: tx_data <= PAGE_ID_H;
                        8'd5: tx_data <= PAGE_ID_L;
                        8'd6: tx_data <= CTRL_H;
                        8'd7: tx_data <= CO2_CTRL_L;
                    endcase
                end
                else if(tx_cnt < 8 + co2_data_len) begin
                    case(tx_cnt - 8)
                        0: tx_data <= co2_ascii[co2_start_idx];
                        1: tx_data <= (co2_data_len >= 2) ? co2_ascii[co2_start_idx+1] : 8'h00;
                        2: tx_data <= (co2_data_len >= 3) ? co2_ascii[co2_start_idx+2] : 8'h00;
                        3: tx_data <= (co2_data_len >= 4) ? co2_ascii[co2_start_idx+3] : 8'h00;
                        4: tx_data <= (co2_data_len >= 5) ? co2_ascii[co2_start_idx+4] : 8'h00;
                    endcase
                end
                else begin
                    case(tx_cnt - (8 + co2_data_len))
                        0: tx_data <= FRAME_TAIL1;
                        1: tx_data <= FRAME_TAIL2;
                        2: tx_data <= FRAME_TAIL3;
                        3: tx_data <= FRAME_TAIL4;
                    endcase
                end
                if(tx_data_valid && tx_data_ready) begin
                    if(tx_cnt >= (8 + co2_data_len + 4 - 1)) begin
                        tx_cnt <= 8'd0;
                        tx_data_valid <= 1'b0;
                        next_state <= SEND_TEMP;
                        state <= WAIT;
                    end else tx_cnt <= tx_cnt + 8'd1;
                end
            end

            FRAME_INTERVAL: begin
                wait_cnt <= wait_cnt + 32'd1;
                if(wait_cnt >= FRAME_INTERVAL_CNT) begin
                    wait_cnt <= 32'd0;
                    state <= IDLE;
                end
            end

            WAIT: begin
                wait_cnt <= wait_cnt + 32'd1;

                if (rx_data_valid) begin
                    if (recv_cnt == 6'd0) begin
                        if (rx_data == CTRL_HEAD) frame_type <= CTRL_HEAD;
                        else if (rx_data == FRAME_HEAD1) frame_type <= FRAME_HEAD1;
                    end
                    frame_buf[recv_cnt] <= rx_data;
                    recv_cnt <= recv_cnt + 6'd1;
                    tail_buf[0] <= tail_buf[1];
                    tail_buf[1] <= tail_buf[2];
                    tail_buf[2] <= tail_buf[3];
                    tail_buf[3] <= rx_data;

                    tx_data_valid <= 1'b1;
                    tx_data <= rx_data;
                end

                if (!frame_valid) begin
                    case (frame_type)
                        CTRL_HEAD: begin
                            if (recv_cnt >= 15 && frame_buf[recv_cnt-1] == CTRL_TAIL) frame_valid <= 1'b1;
                        end
                        FRAME_HEAD1: begin
                            if (recv_cnt >= 2 && frame_buf[1] != FRAME_HEAD2) recv_cnt <= 6'd0;
                            else if (recv_cnt >= 15 && tail_buf[0] == FRAME_TAIL1 && tail_buf[1] == FRAME_TAIL2 && tail_buf[2] == FRAME_TAIL3 && tail_buf[3] == FRAME_TAIL4) frame_valid <= 1'b1;
                        end
                    endcase
                end

                if (frame_valid) begin
                    case (frame_type)
                        CTRL_HEAD: begin
                            case (frame_buf[1])
                                DEV_RELAY1: manual_relay1 <= frame_buf[2];
                                DEV_RELAY2: manual_relay2 <= frame_buf[2];
                                DEV_RELAY3: manual_relay3 <= frame_buf[2];
                                DEV_PWM1: pwm_duty0 <= pwm_new_duty0;
                                DEV_PWM2: pwm_duty1 <= pwm_new_duty1;
                                DEV_PWM3: pwm_duty2 <= pwm_new_duty2;
                                DEV_TIMER: begin timer_en <= frame_buf[2]; timer_rst <= 1'b1; end
                            endcase
                        end
                        FRAME_HEAD1: begin
                            if (frame_buf[2] == SCREEN_TO_FPGA) begin
                                case ({frame_buf[5], frame_buf[6]})
                                    {8'h00, DEV_PWM1}: begin tens=frame_buf[8]-8'h30; units=frame_buf[9]-8'h30; input_val=tens*10+units; pwm_new_duty0<=(input_val*999)/99; end
                                    {8'h00, DEV_PWM2}: begin tens=frame_buf[8]-8'h30; units=frame_buf[9]-8'h30; input_val=tens*10+units; pwm_new_duty1<=(input_val*999)/99; end
                                    {8'h00, DEV_PWM3}: begin tens=frame_buf[8]-8'h30; units=frame_buf[9]-8'h30; input_val=tens*10+units; pwm_new_duty2<=(input_val*999)/99; end
                                    {8'h00, TIMER_ON}: begin tens=frame_buf[8]-8'h30; units=frame_buf[9]-8'h30; min=(tens*10+units)>99?99:(tens*10+units); timer_on_time<=MIN_TO_CYCLE*min; end
                                    {8'h00, TIMER_OFF}: begin tens=frame_buf[8]-8'h30; units=frame_buf[9]-8'h30; min=(tens*10+units)>99?99:(tens*10+units); timer_off_time<=MIN_TO_CYCLE*min; end
                                endcase
                            end
                        end
                    endcase
                    frame_valid <= 1'b0;
                    recv_cnt <= 6'd0;
                end

                if(tx_data_valid && tx_data_ready) tx_data_valid <= 1'b0;

                if(wait_cnt >= WAIT_MAX_CNT) begin
                    wait_cnt <= 32'd0;
                    state <= IDLE;
                end
            end

            default: state <= IDLE;
        endcase
    end
end

// 控制模块
// PWM计数器
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) pwm_cnt <= 10'd0;
    else pwm_cnt <= (pwm_cnt >= PWM_PERIOD - 1) ? 10'd0 : pwm_cnt + 10'd1;
end

// PWM输出
assign pwm0 = (timer_en && timer_state == 1'b0) ? 1'b0 : (pwm_cnt < pwm_duty0);
assign pwm1 = (timer_en && timer_state == 1'b0) ? 1'b0 : (pwm_cnt < pwm_duty1);
assign pwm2 = (timer_en && timer_state == 1'b0) ? 1'b0 : (pwm_cnt < pwm_duty2);

// 定时器逻辑
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin 
        timer_cnt <= 32'd0; 
        timer_state <= 1'b1;
    end 
    else if (timer_rst) begin 
        timer_cnt <= 32'd0; 
        timer_state <= 1'b1;
    end 
    else if (timer_en) begin
        if (timer_state == 1'b1) begin
            if (timer_cnt >= timer_on_time - 1) begin 
                timer_cnt <= 32'd0; 
                timer_state <= 1'b0;
            end 
            else timer_cnt <= timer_cnt + 32'd1;
        end 
        else begin
            if (timer_cnt >= timer_off_time - 1) begin 
                timer_cnt <= 32'd0; 
                timer_state <= 1'b1;
            end 
            else timer_cnt <= timer_cnt + 32'd1;
        end
    end 
    else begin
        timer_cnt <= 32'd0; 
        timer_state <= 1'b0; 
    end
end

// 继电器控制
always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin relay1 <= 1'b0; relay2 <= 1'b0; relay3 <= 1'b0; end
    else begin relay1 <= manual_relay1; relay2 <= manual_relay2; relay3 <= manual_relay3; end
end

// UART模块实例化
uart_rx#(
    .CLK_FRE(CLK_FRE),
    .BAUD_RATE(BAUD_RATE)
) uart_rx_inst(
    .clk          (clk),
    .rst_n        (rst_n),
    .rx_pin       (uart_rx),
    .rx_data      (rx_data),
    .rx_data_valid(rx_data_valid),
    .rx_data_ready(rx_data_ready)
);

uart_tx#(
    .CLK_FRE(CLK_FRE),
    .BAUD_RATE(BAUD_RATE)
) uart_tx_inst(
    .clk          (clk),
    .rst_n        (rst_n),
    .tx_pin       (uart_tx),
    .tx_data      (tx_data),
    .tx_data_valid(tx_data_valid),
    .tx_data_ready(tx_data_ready)
);

endmodule