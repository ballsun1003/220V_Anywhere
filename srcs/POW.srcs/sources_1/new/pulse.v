`timescale 1ns / 1ps

module top_sat_test (
    input clk,              // Basys3 기본 100MHz 클럭
    input btnC,             // [발사 버튼] 중앙 버튼 (단발 트리거)
    input [9:0] sw,         // [시간 설정] 스위치 0~9 (0 ~ 1023 us)
    output reg IN1,         // L298N IN1 연결 (펄스 출력)
    output reg IN2,         // L298N IN2 연결 (항상 0)
    output reg led_active   // 동작 확인용 LED (LED0)
);

    // ==========================================
    // 1. 버튼 디바운스 (한 번 누를 때 한 번만 동작)
    // ==========================================
    wire trig;
    debounce dbC(.clk(clk), .btn(btnC), .pulse(trig));

    // ==========================================
    // 2. FSM (유한 상태 기계) 및 타이머 제어
    // ==========================================
    parameter IDLE     = 2'b00;
    parameter PULSING  = 2'b01;
    parameter COOLDOWN = 2'b10;

    reg [1:0] state = IDLE;
    reg [31:0] timer = 0;
    reg [31:0] target_cycles = 0;

    always @(posedge clk) begin
        case (state)
            IDLE: begin
                IN1 <= 0;
                IN2 <= 0;
                led_active <= 0;
                
                if (trig) begin
                    // 스위치 값(us)을 100MHz 클럭 사이클 수로 변환 (1us = 100클럭)
                    // [안전장치 1] 아무리 스위치를 다 올려도 최대 1000us(1ms)까지만 허용
                    target_cycles <= (sw > 1000) ? (1000 * 100) : (sw * 100);
                    
                    if (sw > 0) begin
                        state <= PULSING;
                        timer <= 0;
                        IN1 <= 1;        // 펄스 ON!
                        led_active <= 1; // LED ON!
                    end
                end
            end
            
            PULSING: begin
                if (timer >= target_cycles) begin
                    IN1 <= 0;            // 지정된 시간이 되면 펄스 OFF!
                    timer <= 0;
                    state <= COOLDOWN;
                end else begin
                    timer <= timer + 1;
                end
            end
            
            COOLDOWN: begin
                // [안전장치 2] 버튼 연타로 인한 인덕터/L298N 과열 방지 (0.5초 강제 대기)
                if (timer >= 50_000_000) begin 
                    state <= IDLE;
                    led_active <= 0;
                end else begin
                    timer <= timer + 1;
                end
            end
        endcase
    end
endmodule

// ==========================================
// 유틸리티: 버튼 디바운서
// ==========================================
module debounce(input clk, input btn, output pulse);
    reg [15:0] cnt;
    reg state, prev_state;
    always @(posedge clk) begin
        if (btn) begin
            if (cnt < 16'hFFFF) cnt <= cnt + 1;
        end else cnt <= 0;
        state <= (cnt == 16'hFFFF);
        prev_state <= state;
    end
    assign pulse = state & ~prev_state;
endmodule