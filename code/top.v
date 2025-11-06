`timescale 1ns / 1ns

module top(
    // 公共时钟与复位
    input               clk,
    input               rst_n,
    
    // 项目1：UART控制定时器与PWM
    input               uart_rx,
    output              uart_tx,
    output              pwm0,
    output              pwm1,
    output              pwm2,
    output              relay1,
    output              relay2,
    output              relay3,
    
    // 项目2：RS485通信
    input               rs485_rx,
    output              rs485_tx,
    output              rs485_de_re,
    output              led_a3
);

// 数据交互线（含CO₂实时数据）
wire [15:0] light_real_data;
wire [15:0] temp_real_data;
wire [15:0] humi_real_data;
wire [15:0] co2_real_data;

// 实例化项目1（UART控制模块，接入CO₂数据）
uart_control_timer_pwm uart_control_inst(
    .clk              (clk),
    .rst_n            (rst_n),
    .uart_rx          (uart_rx),
    .uart_tx          (uart_tx),
    .light_real_data  (light_real_data),
    .temp_real_data   (temp_real_data),
    .humi_real_data   (humi_real_data),
    .co2_real_data    (co2_real_data),  // 新增CO₂数据输入
    .pwm0             (pwm0),
    .pwm1             (pwm1),
    .pwm2             (pwm2),
    .relay1           (relay1),
    .relay2           (relay2),
    .relay3           (relay3)
);

// 实例化项目2（RS485模块，输出CO₂数据）
rs485_top rs485_inst(
    .clk              (clk),
    .rst_n            (rst_n),
    .rs485_de_re      (rs485_de_re),
    .rs485_rx         (rs485_rx),
    .rs485_tx         (rs485_tx),
    .led_a3           (led_a3),
    .light_real_data  (light_real_data),
    .temp_real_data   (temp_real_data),
    .humi_real_data   (humi_real_data),
    .co2_real_data    (co2_real_data)   // 新增CO₂数据输出
);

endmodule