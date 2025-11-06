`timescale 1ns / 1ns

module uiuart_tx#(
    parameter integer BAUD_DIV = 50_000_000/9600 - 1  // 波特率分频参数
)
(
    input        I_clk,
    input        I_uart_rstn,
    input        I_uart_wreq,
    input [7:0]  I_uart_wdata,
    output       O_uart_wbusy,
    output       O_uart_tx
);

localparam UART_LEN = 4'd10; // 1起始位+8数据位+1停止位

wire bps_en;
reg uart_wreq_r;
reg bps_start_en;
reg [13:0] baud_div;
reg [9:0] uart_wdata_r;
reg [3:0] tx_cnt;

assign O_uart_tx = uart_wdata_r[0];
assign O_uart_wbusy = bps_start_en;
assign bps_en = (baud_div == BAUD_DIV);

// 波特率计数器
always @(posedge I_clk) begin
    if (!I_uart_rstn || (I_uart_wreq && !uart_wreq_r))
        baud_div <= 14'd0;
    else if (bps_start_en && baud_div < BAUD_DIV)
        baud_div <= baud_div + 1'b1;
    else
        baud_div <= 14'd0;
end

// 发送请求打拍
always @(posedge I_clk) uart_wreq_r <= I_uart_wreq;

// 发送启动控制
always @(posedge I_clk) begin
    if (!I_uart_rstn)
        bps_start_en <= 1'b0;
    else if (I_uart_wreq && !uart_wreq_r)
        bps_start_en <= 1'b1;
    else if (tx_cnt == UART_LEN)
        bps_start_en <= 1'b0;
end

// 发送位计数器
always @(posedge I_clk) begin
    if (!I_uart_rstn || (I_uart_wreq && !uart_wreq_r) || tx_cnt == UART_LEN)
        tx_cnt <= 4'd0;
    else if (bps_en && tx_cnt < UART_LEN)
        tx_cnt <= tx_cnt + 1'b1;
end

// 并串转换
always @(posedge I_clk) begin
    if (I_uart_wreq && !uart_wreq_r)
        uart_wdata_r <= {1'b1, I_uart_wdata, 1'b0}; // 停止位+数据+起始位
    else if (bps_en && tx_cnt < UART_LEN - 1)
        uart_wdata_r <= {uart_wdata_r[0], uart_wdata_r[9:1]};
end

endmodule

module uiuart_rx#(
    parameter integer BAUD_DIV = 50_000_000/9600 - 1  // 波特率分频参数
)
(
    input        I_clk,
    input        I_uart_rx_rstn,
    input        I_uart_rx,
    output [7:0] O_uart_rdata,
    output       O_uart_rvalid
);

localparam BAUD_DIV_SAMP = (BAUD_DIV / 8) - 1; // 8倍过采样分频

wire bps_en, samp_en, bit_cap_done, uart_rx_done, bit_data, I_uart_rxnt;
reg [13:0] baud_div, samp_cnt;
reg [4:0] I_uart_rx_r;
reg [3:0] bit_cnt, cap_cnt;
reg [4:0] rx_bit_tmp;
reg [7:0] rx_data;
reg bps_start_en;

assign bps_en       = (baud_div == BAUD_DIV - 1);
assign samp_en      = (samp_cnt == BAUD_DIV_SAMP - 1);
assign bit_cap_done = (cap_cnt == 3'd7);
assign uart_rx_done = (bit_cnt == 9) && (baud_div == BAUD_DIV >> 1);
assign bit_data     = (rx_bit_tmp < 5'd15) ? 0 : 1;
assign I_uart_rxnt  = I_uart_rx_r[4] | I_uart_rx_r[3] | I_uart_rx_r[2] | I_uart_rx_r[1] | I_uart_rx_r[0];
assign O_uart_rdata = rx_data;
assign O_uart_rvalid= uart_rx_done;

// 波特率计数器
always @(posedge I_clk) begin
    if (bps_start_en && baud_div < BAUD_DIV)
        baud_div <= baud_div + 1'b1;
    else
        baud_div <= 14'd0;
end

// 8倍过采样计数器
always @(posedge I_clk) begin
    if (bps_start_en && samp_cnt < BAUD_DIV_SAMP)
        samp_cnt <= samp_cnt + 1'b1;
    else
        samp_cnt <= 14'd0;
end

// 异步信号同步化
always @(posedge I_clk) begin
    I_uart_rx_r <= {I_uart_rx_r[3:0], I_uart_rx};
end

// 接收启动检测
reg bps_start_en_r, start_check_done, start_check_failed;
always @(posedge I_clk) begin
    if (!I_uart_rx_rstn || uart_rx_done || start_check_failed)
        bps_start_en <= 1'b0;
    else if (I_uart_rxnt == 1'b0 && bps_start_en == 1'b0)
        bps_start_en <= 1'b1;
    bps_start_en_r <= bps_start_en;
end

always @(posedge I_clk) begin
    if (!I_uart_rx_rstn || start_check_failed) begin
        start_check_done <= 1'b0;
        start_check_failed <= 1'b0;
    end else if (bps_start_en && bps_start_en_r == 1'b0) begin
        start_check_done <= 1'b0;
        start_check_failed <= 1'b0;
    end else if (bit_cap_done && bit_cap_done_r == 1'b0 && !start_check_done) begin
        start_check_failed <= bit_data;
        start_check_done <= 1'b1;
    end
end
reg bit_cap_done_r;
always @(posedge I_clk) bit_cap_done_r <= bit_cap_done;

// 位计数器
always @(posedge I_clk) begin
    if (!I_uart_rx_rstn || uart_rx_done || bps_start_en == 1'b0)
        bit_cnt <= 4'd0;
    else if (bps_en)
        bit_cnt <= bit_cnt + 1'b1;
end

// 过采样抗干扰
always @(posedge I_clk) begin
    if (!I_uart_rx_rstn || bps_en || bps_start_en == 1'b0) begin
        cap_cnt <= 4'd0;
        rx_bit_tmp <= 5'd15;
    end else if (samp_en) begin
        cap_cnt <= cap_cnt + 1'b1;
        rx_bit_tmp <= I_uart_rx_r[4] ? rx_bit_tmp + 1'b1 : rx_bit_tmp - 1'b1;
    end
end

// 串并转换
always @(posedge I_clk) begin
    if (!I_uart_rx_rstn || bps_start_en == 1'b0)
        rx_data <= 8'd0;
    else if (start_check_done && bit_cap_done && bit_cap_done_r == 1'b0 && bit_cnt < 9)
        rx_data <= {bit_data, rx_data[7:1]};
end

endmodule

module rs485_top#(
    parameter integer SYSCLKHZ = 50_000_000,    // 系统时钟（50MHz）
    parameter RX_TIMEOUT = 2000_000,            // 接收超时（40ms）
    parameter PKG_DELAY = 25_000_000,           // 解析后延迟（500ms）
    parameter CYCLE_DELAY = 25_000_000,         // 轮次间隔（500ms）
    parameter QUERY_TO_RX_DELAY = 10000,        // 原查询到接收延迟（5ms）
    parameter BUS_DELAY = 500,                  // 总线稳定延迟
    parameter PKG_POST_DELAY = 5_000_000,       // EE帧发送后延时100ms（50MHz：5e6=100ms）
    parameter CO2_QUERY_DELAY = 25_000,         // 二氧化碳查询后切换接收延时0.5ms（25e3=0.5ms）
    parameter CO2_POST_DELAY = 5_000_000        // 二氧化碳解析后延时100ms
)
(
    input       clk,            // 系统时钟
    input       rst_n,          // 系统复位
    output      rs485_de_re,    // RS485 DE/RE控制
    input       rs485_rx,       // RS485接收引脚
    output      rs485_tx,       // RS485发送引脚
    output      led_a3,         // LED输出
    output reg [15:0] light_real_data,  // 实时光照数据输出
    output reg [15:0] temp_real_data,   // 实时温度数据输出
    output reg [15:0] humi_real_data,    // 实时湿度数据输出
    output reg [15:0] co2_real_data      // 实时二氧化碳数据输出
);

// 内部信号定义
wire        reset_n;          // 上电延迟复位
wire        rs485_rx_int;     // 内部接收总线
wire        rs485_rvalid;     // 接收数据有效
wire [7:0]  rs485_rdata;      // 接收数据
wire [7:0]  tx_data;          // 发送数据
wire        rs485_wbusy;      // UART发送忙标志
reg         rs485_de;         // DE控制寄存器
reg         rs485_wreq;       // UART发送请求
reg [11:0]  rstn_cnt;         // 上电复位延迟计数器
reg [31:0]  timeout_cnt;      // 接收超时计数器
reg [31:0]  pkg_delay_cnt;    // 解析后延迟计数器
reg [31:0]  cycle_delay_cnt;  // 轮次间隔计数器
reg [31:0]  query_delay_cnt;  // 查询到接收延迟计数器
reg [9:0]   bus_delay_cnt;    // 总线稳定延迟计数器
reg [31:0]  pkg_post_delay_cnt;  // EE帧发送后延时计数器
reg [31:0]  co2_post_delay_cnt;  // 二氧化碳解析后延时计数器
integer     i;                // 循环变量

// 发送控制标志
localparam SEND_QUERY = 2'b00;     // 发送原传感器查询帧
localparam SEND_CO2_QUERY = 2'b01; // 发送二氧化碳查询帧
localparam SEND_PKG = 2'b10;       // 发送封装帧
reg [1:0]   send_mode;         // 发送模式选择
reg [3:0]   tx_idx;            // 发送字节索引
reg [15:0]  sensor_data;       // 解析后的光照数据
reg [15:0]  humi_data;         // 解析后的湿度数据
reg [15:0]  temp_data;         // 解析后的温度数据
reg [15:0]  co2_data;          // 解析后的二氧化碳数据
reg         parse_ok;          // 原传感器解析成功标志
reg         co2_parse_ok;      // 二氧化碳解析成功标志

// 发送子状态
localparam S_TX_IDLE = 2'd0;   // 发送空闲
localparam S_TX_REQ = 2'd1;    // 发送请求
localparam S_TX_WAIT = 2'd2;   // 等待发送完成
reg [1:0]   tx_state;          // 发送子状态机

// 轮次锁定标志
reg         cycle_lock;       // 1=轮次进行中，0=轮次空闲

// LED控制
reg         led;              // LED状态（1=灭，0=亮）
localparam  THRESHOLD = 16'h00BB;  // 光照阈值

// 接收缓存
reg [7:0]   rx_buf[0:17];      // 原传感器接收帧缓存（18字节）
reg [4:0]   rx_idx;            // 原传感器接收字节索引（0-17）
reg [7:0]   rx_co2_buf[0:5];   // 二氧化碳接收帧缓存（6字节）
reg [2:0]   rx_co2_idx;        // 二氧化碳接收字节索引（0-5）

// 封装帧缓存（16字节，移除二氧化碳数据）
reg [7:0]   pkg_frame[0:15];

// 帧数据定义（查询指令）
reg [7:0]   query_cmd[0:7];       // 原传感器查询指令
reg [7:0]   co2_query_cmd[0:7];   // 二氧化碳查询指令

initial begin
    // 原传感器查询指令（地址04）
    query_cmd[0] = 8'h04; query_cmd[1] = 8'h03; query_cmd[2] = 8'h00; query_cmd[3] = 8'h00;
    query_cmd[4] = 8'h00; query_cmd[5] = 8'h07; query_cmd[6] = 8'h04; query_cmd[7] = 8'h5D;
    
    // 二氧化碳查询指令（地址03）
    co2_query_cmd[0] = 8'h03; co2_query_cmd[1] = 8'h03; co2_query_cmd[2] = 8'h00; co2_query_cmd[3] = 8'h02;
    co2_query_cmd[4] = 8'h00; co2_query_cmd[5] = 8'h01; co2_query_cmd[6] = 8'h24; co2_query_cmd[7] = 8'h28;
    
    // 初始化缓存
    for (i=0; i<18; i=i+1) rx_buf[i] <= 8'h00;
    for (i=0; i<6; i=i+1) rx_co2_buf[i] <= 8'h00;
    for (i=0; i<16; i=i+1) pkg_frame[i] <= 8'h00;
end

// 封装帧格式：EE B1 10 00 02 00 02 湿度高 湿度低 温度高 温度低 光照高 光照低 FF FC FF（16字节）
always @(*) begin
    pkg_frame[0] = 8'hEE;  pkg_frame[1] = 8'hB1;  pkg_frame[2] = 8'h10;  pkg_frame[3] = 8'h00;
    pkg_frame[4] = 8'h02;  pkg_frame[5] = 8'h00;  pkg_frame[6] = 8'h02;
    pkg_frame[7] = humi_data[15:8];   // 湿度高字节
    pkg_frame[8] = humi_data[7:0];    // 湿度低字节
    pkg_frame[9] = temp_data[15:8];   // 温度高字节
    pkg_frame[10] = temp_data[7:0];   // 温度低字节
    pkg_frame[11] = sensor_data[15:8];// 光照高字节
    pkg_frame[12] = sensor_data[7:0]; // 光照低字节
    pkg_frame[13] = 8'hFF; pkg_frame[14] = 8'hFC; pkg_frame[15] = 8'hFF;
end

// 基础逻辑
assign rs485_rx_int = (rs485_de == 1'b0) ? rs485_rx : 1'b1;
assign rs485_de_re = rs485_de;  // 映射到约束中的rs485_de_re
assign led_a3 = led;            // 映射到约束中的led_a3
assign reset_n = rstn_cnt[11];
// 发送数据选择逻辑
assign tx_data = (send_mode == SEND_QUERY) ? query_cmd[tx_idx] : 
                 (send_mode == SEND_CO2_QUERY) ? co2_query_cmd[tx_idx] : 
                 pkg_frame[tx_idx];

// 上电复位延迟
always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
        rstn_cnt <= 12'd0;
    else if (!rstn_cnt[11])
        rstn_cnt <= rstn_cnt + 1'b1;
end

// RS485 DE控制
always @(posedge clk or negedge reset_n) begin
    if (!reset_n) begin
        rs485_de <= 1'b0;
    end else begin
        // 发送状态置1，其他状态置0
        rs485_de <= (state == S_SEND_QUERY || state == S_SEND_CO2_QUERY || state == S_SEND_PKG) ? 1'b1 : 1'b0;
    end
end

// 核心状态机（新增3个延时状态）
localparam S_INIT = 4'd0;             // 初始化
localparam S_SEND_QUERY = 4'd1;       // 发送原传感器查询帧
localparam S_QUERY_DELAY = 4'd8;      // 原查询帧发送后延迟
localparam S_WAIT_RX = 4'd2;          // 等待原传感器接收
localparam S_PARSE = 4'd3;            // 解析原传感器数据
localparam S_UPDATE_LED = 4'd4;       // 更新LED
localparam S_PKG_DELAY = 4'd5;        // 解析后延迟
localparam S_SEND_PKG = 4'd6;         // 发送封装帧
localparam S_PKG_POST_DELAY = 4'd13;  // EE帧发送后延时100ms
localparam S_SEND_CO2_QUERY = 4'd9;   // 发送二氧化碳查询帧
localparam S_CO2_QUERY_DELAY = 4'd10; // 二氧化碳查询后延时0.5ms
localparam S_WAIT_CO2_RX = 4'd11;     // 等待二氧化碳接收
localparam S_PARSE_CO2 = 4'd12;       // 解析二氧化碳数据
localparam S_CO2_POST_DELAY = 4'd14;  // 二氧化碳解析后延时100ms
localparam S_CYCLE_DELAY = 4'd7;      // 轮次间隔

reg [3:0] state;  // 主状态机

always @(posedge clk or negedge reset_n) begin
    if (!reset_n) begin
        // 复位初始化
        state <= S_INIT;
        rs485_wreq <= 1'b0;
        tx_idx <= 4'd0;
        rx_idx <= 5'd0;
        rx_co2_idx <= 3'd0;
        send_mode <= SEND_QUERY;
        tx_state <= S_TX_IDLE;
        parse_ok <= 1'b0;
        co2_parse_ok <= 1'b0;
        pkg_delay_cnt <= 32'd0;
        cycle_delay_cnt <= 32'd0;
        timeout_cnt <= 32'd0;
        query_delay_cnt <= 32'd0;
        bus_delay_cnt <= 10'd0;
        pkg_post_delay_cnt <= 32'd0;
        co2_post_delay_cnt <= 32'd0;
        sensor_data <= 16'h0000;
        temp_data <= 16'h0000;
        humi_data <= 16'h0000;
        co2_data <= 16'h0000;
        light_real_data <= 16'h0000;
        temp_real_data <= 16'h0000;
        humi_real_data <= 16'h0000;
        co2_real_data <= 16'h0000;
        led <= 1'b1;
        cycle_lock <= 1'b0;
    end else begin
        case (state)
            S_INIT: begin
                if (!cycle_lock) begin  // 轮次空闲时启动
                    cycle_lock <= 1'b1;
                    send_mode <= SEND_QUERY;
                    tx_idx <= 4'd0;
                    tx_state <= S_TX_REQ;
                    state <= S_SEND_QUERY;
                end
            end

            // 发送原传感器查询帧（8字节）
            S_SEND_QUERY: begin
                case (tx_state)
                    S_TX_REQ: begin
                        rs485_wreq <= 1'b1;
                        if (rs485_wbusy) begin  // 确认UART启动
                            rs485_wreq <= 1'b0;
                            tx_state <= S_TX_WAIT;
                        end
                    end
                    S_TX_WAIT: begin
                        if (!rs485_wbusy) begin  // 字节发送完成
                            if (tx_idx < 4'd7) begin  // 未发送完8字节
                                tx_idx <= tx_idx + 1'b1;
                                tx_state <= S_TX_REQ;
                            end else begin  // 8字节发送完成
                                tx_idx <= 4'd0;
                                tx_state <= S_TX_IDLE;
                                state <= S_QUERY_DELAY;
                                query_delay_cnt <= 32'd0;
                            end
                        end
                    end
                endcase
            end

            S_QUERY_DELAY: begin
                query_delay_cnt <= query_delay_cnt + 1'b1;
                if (query_delay_cnt >= QUERY_TO_RX_DELAY) begin
                    state <= S_WAIT_RX;
                    timeout_cnt <= 32'd0;
                end
            end

            S_WAIT_RX: begin
                if (rs485_rvalid) begin
                    rx_buf[rx_idx] <= rs485_rdata;
                    rx_idx <= rx_idx + 1'b1;
                    if (rx_idx == 5'd17) begin  // 18字节接收完成
                        rx_idx <= 5'd0;
                        state <= S_PARSE;
                    end
                end else if (timeout_cnt >= RX_TIMEOUT) begin  // 超时处理
                    timeout_cnt <= 32'd0;
                    state <= S_UPDATE_LED;
                end else begin
                    timeout_cnt <= timeout_cnt + 1'b1;
                end
            end

            S_PARSE: begin
                // 校验帧头（地址04、功能03、数据长度0E）
                parse_ok <= (rx_buf[0]==8'h04 && rx_buf[1]==8'h03 && rx_buf[2]==8'h0E);
                if (parse_ok) begin
                    humi_data <= {rx_buf[3], rx_buf[4]};    // 湿度：索引3-4
                    temp_data <= {rx_buf[5], rx_buf[6]};    // 温度：索引5-6
                    sensor_data <= {rx_buf[15], rx_buf[16]};// 光照：索引15-16
                    light_real_data <= sensor_data;
                    temp_real_data <= temp_data;
                    humi_real_data <= humi_data;
                end
                state <= S_UPDATE_LED;
            end

            S_UPDATE_LED: begin
                led <= parse_ok ? (sensor_data > THRESHOLD ? 1'b1 : 1'b0) : 1'b1;
                state <= S_PKG_DELAY;
                pkg_delay_cnt <= 32'd0;
            end

            S_PKG_DELAY: begin
                pkg_delay_cnt <= pkg_delay_cnt + 1'b1;
                if (pkg_delay_cnt >= PKG_DELAY) begin
                    pkg_delay_cnt <= 32'd0;
                    send_mode <= SEND_PKG;
                    tx_idx <= 4'd0;
                    tx_state <= S_TX_REQ;
                    state <= S_SEND_PKG;
                end
            end

            // 发送EE封装帧（16字节）
            S_SEND_PKG: begin
                case (tx_state)
                    S_TX_REQ: begin
                        rs485_wreq <= 1'b1;
                        if (rs485_wbusy) begin  // 确认UART启动
                            rs485_wreq <= 1'b0;
                            tx_state <= S_TX_WAIT;
                        end
                    end
                    S_TX_WAIT: begin
                        if (!rs485_wbusy) begin  // 字节发送完成
                            if (tx_idx < 4'd15) begin  // 未发送完16字节（0-15）
                                tx_idx <= tx_idx + 1'b1;
                                tx_state <= S_TX_REQ;
                            end else begin  // 16字节发送完成
                                tx_idx <= 4'd0;
                                tx_state <= S_TX_IDLE;
                                // 进入EE帧后100ms延时
                                state <= S_PKG_POST_DELAY;
                                pkg_post_delay_cnt <= 32'd0;
                            end
                        end
                    end
                endcase
            end

            // EE帧发送后延时100ms，结束后发送二氧化碳查询
            S_PKG_POST_DELAY: begin
                pkg_post_delay_cnt <= pkg_post_delay_cnt + 1'b1;
                if (pkg_post_delay_cnt >= PKG_POST_DELAY) begin
                    pkg_post_delay_cnt <= 32'd0;
                    send_mode <= SEND_CO2_QUERY;
                    tx_idx <= 4'd0;
                    tx_state <= S_TX_REQ;
                    state <= S_SEND_CO2_QUERY;
                end
            end

            // 发送二氧化碳查询帧（8字节）
            S_SEND_CO2_QUERY: begin
                case (tx_state)
                    S_TX_REQ: begin
                        rs485_wreq <= 1'b1;
                        if (rs485_wbusy) begin  // 确认UART启动
                            rs485_wreq <= 1'b0;
                            tx_state <= S_TX_WAIT;
                        end
                    end
                    S_TX_WAIT: begin
                        if (!rs485_wbusy) begin  // 字节发送完成
                            if (tx_idx < 4'd7) begin  // 未发送完8字节
                                tx_idx <= tx_idx + 1'b1;
                                tx_state <= S_TX_REQ;
                            end else begin  // 8字节发送完成
                                tx_idx <= 4'd0;
                                tx_state <= S_TX_IDLE;
                                // 进入0.5ms延时后切换接收
                                state <= S_CO2_QUERY_DELAY;
                                query_delay_cnt <= 32'd0;
                            end
                        end
                    end
                endcase
            end

            // 二氧化碳查询后延时0.5ms，切换到接收状态
            S_CO2_QUERY_DELAY: begin
                query_delay_cnt <= query_delay_cnt + 1'b1;
                if (query_delay_cnt >= CO2_QUERY_DELAY) begin
                    query_delay_cnt <= 32'd0;
                    state <= S_WAIT_CO2_RX;
                    timeout_cnt <= 32'd0;
                    rx_co2_idx <= 3'd0;
                end
            end

            // 等待二氧化碳数据接收（6字节）
            S_WAIT_CO2_RX: begin
                if (rs485_rvalid) begin
                    rx_co2_buf[rx_co2_idx] <= rs485_rdata;
                    rx_co2_idx <= rx_co2_idx + 1'b1;
                    if (rx_co2_idx == 3'd5) begin  // 6字节接收完成
                        rx_co2_idx <= 3'd0;
                        state <= S_PARSE_CO2;
                    end
                end else if (timeout_cnt >= RX_TIMEOUT) begin  // 超时处理
                    timeout_cnt <= 32'd0;
                    co2_parse_ok <= 1'b0;
                    state <= S_CO2_POST_DELAY;
                    co2_post_delay_cnt <= 32'd0;
                end else begin
                    timeout_cnt <= timeout_cnt + 1'b1;
                end
            end

            // 解析二氧化碳数据
            S_PARSE_CO2: begin
                // 校验二氧化碳帧头（地址03、功能03、数据长度02）
                co2_parse_ok <= (rx_co2_buf[0]==8'h03 && rx_co2_buf[1]==8'h03 && rx_co2_buf[2]==8'h02);
                if (co2_parse_ok) begin
                    co2_data <= {rx_co2_buf[3], rx_co2_buf[4]};  // 二氧化碳数据：索引3-4
                    co2_real_data <= co2_data;
                end
                // 解析完成后进入100ms延时
                state <= S_CO2_POST_DELAY;
                co2_post_delay_cnt <= 32'd0;
            end

            // 二氧化碳解析后延时100ms，结束后进入下一轮
            S_CO2_POST_DELAY: begin
                co2_post_delay_cnt <= co2_post_delay_cnt + 1'b1;
                if (co2_post_delay_cnt >= CO2_POST_DELAY) begin
                    co2_post_delay_cnt <= 32'd0;
                    state <= S_CYCLE_DELAY;
                    cycle_delay_cnt <= 32'd0;
                end
            end

            S_CYCLE_DELAY: begin
                cycle_delay_cnt <= cycle_delay_cnt + 1'b1;
                if (cycle_delay_cnt >= CYCLE_DELAY) begin
                    cycle_delay_cnt <= 32'd0;
                    cycle_lock <= 1'b0;  // 解锁轮次
                    state <= S_INIT;     // 启动下一轮
                end
            end
        endcase
    end
end

// UART模块例化
uiuart_tx#(
    .BAUD_DIV(SYSCLKHZ/9600 - 1)
)
uart_tx_u (
    .I_clk(clk),
    .I_uart_rstn(reset_n),
    .I_uart_wreq(rs485_wreq),
    .I_uart_wdata(tx_data),
    .O_uart_wbusy(rs485_wbusy),
    .O_uart_tx(rs485_tx)
);

uiuart_rx#(
    .BAUD_DIV(SYSCLKHZ/9600 - 1)
)
uart_rx_u (
    .I_clk(clk),
    .I_uart_rx_rstn(reset_n),
    .I_uart_rx(rs485_rx_int),
    .O_uart_rdata(rs485_rdata),
    .O_uart_rvalid(rs485_rvalid)
);

endmodule