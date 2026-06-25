`timescale 1ns / 1ps

/* ==============================================================================
 * Project: FPGA 기반 고성능 60kHz 시그마-델타 정현파 인버터 (Ultimate Inverter)
 * Description: 
 * - 역류 전류(Regen) 구분을 위한 동기 정류(Signed Active Current) 및 0.95Hz IIR LPF 적용
 * - 대수적 분배법칙을 활용한 DSP 곱셈기 자원 최적화 및 비례 제어(Envelope AVR) 구현
 * - [신규] SDM 밀도(Noise Shaping)를 보존하는 최종 출력단 턴오프(Turn-off) 물리적 지연 보상
 * ============================================================================== */

module top_inverter #(
    parameter integer ADC_ZERO_OFFSET = 1772, // 센서 무부하 0A 영점 전압
    parameter integer MAX_COMP_DUTY = 750,    // 피드백이 개입할 수 있는 최대 보상 한계
    parameter integer OCP_LIMIT = 702         // 하드웨어 보호용 과전류 차단(OCP) 임계값
)(
    input clk,              // 100MHz 시스템 클럭
    input btnU, btnD,       // 스위칭 주파수 제어 (Default: 100kHz, 최소 10kHz)
    input btnR, btnL,       // 기본 변조비(Modulation Index) 제어
    input [15:0] sw,        // sw[7:0]: AVR 게인 / sw[14:8]: 10ns 단위 턴오프 연장 틱 수
    input vauxp6, vauxn6,   // ACS712 전류 센서 XADC 아날로그 입력
    output reg IN1, IN2,    // BTS7960 PDM(Pulse Density Modulation) 시그널 라우팅 출력
    output reg EN1, EN2,    // BTS7960 Enable 핀
    output tx               // UART 상태 모니터링 출력
);

    // ==========================================
    // 1. 입력 처리 및 파라미터 제어 (Debounce & FSM)
    // ==========================================
    wire c_freq_up, c_freq_dn, m_up, m_dn;
    debounce dbU(.clk(clk), .btn(btnU), .pulse(c_freq_up));
    debounce dbD(.clk(clk), .btn(btnD), .pulse(c_freq_dn));
    debounce dbR(.clk(clk), .btn(btnR), .pulse(m_up));
    debounce dbL(.clk(clk), .btn(btnL), .pulse(m_dn));

    reg [7:0] sample_khz = 100;  
    reg [7:0] mod_index = 100;   
    reg [15:0] sample_limit = 1000;

    // 사용자 입력에 따른 캐리어 주파수 및 변조비 실시간 업데이트
    always @(posedge clk) begin
        if (c_freq_up && sample_khz < 200) sample_khz <= sample_khz + 5;
        if (c_freq_dn && sample_khz > 10)  sample_khz <= sample_khz - 5;
        if (m_up && mod_index < 128) mod_index <= mod_index + 5;
        if (m_dn && mod_index > 10)  mod_index <= mod_index - 5;

        // 주파수(kHz)를 FPGA 클럭(100MHz) 카운트 리밋으로 완벽 변환
        case (sample_khz)
            8'd10: sample_limit <= 16'd10000;  8'd15: sample_limit <= 16'd6666;
            8'd20: sample_limit <= 16'd5000;   8'd25: sample_limit <= 16'd4000;
            8'd30: sample_limit <= 16'd3333;   8'd35: sample_limit <= 16'd2857;
            8'd40: sample_limit <= 16'd2500;   8'd45: sample_limit <= 16'd2222;
            8'd50: sample_limit <= 16'd2000;   8'd55: sample_limit <= 16'd1818;
            8'd60: sample_limit <= 16'd1666;   8'd65: sample_limit <= 16'd1538;
            8'd70: sample_limit <= 16'd1428;   8'd75: sample_limit <= 16'd1333;
            8'd80: sample_limit <= 16'd1250;   8'd85: sample_limit <= 16'd1176;
            8'd90: sample_limit <= 16'd1111;   8'd95: sample_limit <= 16'd1052;
            8'd100: sample_limit <= 16'd1000;  8'd105: sample_limit <= 16'd952;
            8'd110: sample_limit <= 16'd909;   8'd115: sample_limit <= 16'd869;
            8'd120: sample_limit <= 16'd833;   8'd125: sample_limit <= 16'd800;
            8'd130: sample_limit <= 16'd769;   8'd135: sample_limit <= 16'd740;
            8'd140: sample_limit <= 16'd714;   8'd145: sample_limit <= 16'd689;
            8'd150: sample_limit <= 16'd666;   8'd155: sample_limit <= 16'd645;
            8'd160: sample_limit <= 16'd625;   8'd165: sample_limit <= 16'd606;
            8'd170: sample_limit <= 16'd588;   8'd175: sample_limit <= 16'd571;
            8'd180: sample_limit <= 16'd555;   8'd185: sample_limit <= 16'd540;
            8'd190: sample_limit <= 16'd526;   8'd195: sample_limit <= 16'd512;
            8'd200: sample_limit <= 16'd500;
            default: sample_limit <= 16'd1000;
        endcase
    end

    // ==========================================
    // 2. XADC 인스턴시에이션 (전류 센서 고속 리딩)
    // ==========================================
    wire [15:0] adc_data;
    wire eoc_out, drdy;
    reg [11:0] adc_val = 0;

    XADC #(
        .INIT_40(16'h0000), .INIT_41(16'h210F), .INIT_42(16'h0400), 
        .INIT_48(16'h0000), .INIT_49(16'h0040)
    ) xadc_inst (
        .DI(16'h0), .DADDR(7'h16), .DEN(eoc_out), .DWE(1'b0),
        .DO(adc_data), .DRDY(drdy), .DCLK(clk), .RESET(1'b0),
        .VAUXP({9'b0, vauxp6, 6'b0}), 
        .VAUXN({9'b0, vauxn6, 6'b0}), 
        .VP(1'b0), .VN(1'b0),
        .CONVST(1'b0), .CONVSTCLK(1'b0), .EOC(eoc_out), .EOS()
    );

    always @(posedge clk) begin
        if (drdy) adc_val <= adc_data[15:4]; // 12-bit 데이터 추출
    end

    // ==========================================
    // 3 & 4. 0.95Hz LPF 기반 AVR 연산 루프
    // ==========================================
    reg [31:0] phase_acc = 0;
    always @(posedge clk) phase_acc <= phase_acc + 2577; // 60Hz 위상 생성기

    wire polarity = phase_acc[31];             
    wire quadrant = phase_acc[30];             
    wire [6:0] lut_index = phase_acc[29:23];
    wire [6:0] read_index = (quadrant == 0) ? lut_index : ~lut_index;

    // 1사분면 기준 128-point 고해상도 사인파 LUT (컴파일 타임 수학 함수 생성 적용)
    reg [11:0] SINE_LUT [0:127];
    integer i;
    initial begin
        for (i = 0; i < 128; i = i + 1) begin
            SINE_LUT[i] = 3752.0 * $sin((i * 3.14159265359) / (2.0 * 127.0));
        end
    end

    // --- 변수 선언부 ---
    reg [11:0] abs_current_r = 0;
    wire ocp_trip = (abs_current_r > OCP_LIMIT); // 상시 과전류 보호 모드

    reg signed [12:0] active_current_r = 0;
    reg [11:0] current_sine_r = 0;
    
    reg signed [36:0] i_acc = 0;
    wire signed [12:0] i_avg = i_acc[36:24];     // 2^24 비트 시프트를 통한 0.95Hz LPF 구현
    
    reg signed [20:0] slow_boost_r = 0;
    reg signed [15:0] effective_mod_index_r = 0;
    reg [27:0] mult_res_r = 0;
    
    reg signed [15:0] target_val_r = 0;      
    reg [11:0] safe_target_val_r = 0;

    always @(posedge clk) begin
        // 하드웨어 셧다운용 절댓값 추출
        abs_current_r <= (adc_val > ADC_ZERO_OFFSET) ? (adc_val - ADC_ZERO_OFFSET) : (ADC_ZERO_OFFSET - adc_val);

        // [핵심 기술 1] 동기 정류 (Synchronous Rectification) 추출 - 무효전력 배제
        if (polarity == 0)
            active_current_r <= $signed({1'b0, adc_val}) - $signed({1'b0, ADC_ZERO_OFFSET[11:0]});
        else
            active_current_r <= $signed({1'b0, ADC_ZERO_OFFSET[11:0]}) - $signed({1'b0, adc_val});

        current_sine_r <= SINE_LUT[read_index];

        // [핵심 기술 2] 1차 IIR LPF (차단 주파수 0.95Hz)
        i_acc <= i_acc + active_current_r - i_avg; 

        // 느린 전압 강하 보상(AVR) 게인 곱셈
        slow_boost_r <= i_avg * $signed({1'b0, sw[7:0]});

        // [핵심 기술 3] 대수적 분배법칙을 활용한 DSP 곱셈기 자원 최적화
        if ($signed({1'b0, mod_index}) + (slow_boost_r >>> 9) > 16'sd4095)
            effective_mod_index_r <= 16'sd4095;
        else if ($signed({1'b0, mod_index}) + (slow_boost_r >>> 9) < 0)
            effective_mod_index_r <= 0;
        else
            effective_mod_index_r <= $signed({1'b0, mod_index}) + (slow_boost_r >>> 9);

        mult_res_r <= current_sine_r * effective_mod_index_r;

        // 최종 타겟 진폭 계산 (사전 오프셋 꼼수 완전 제거, 순수 진폭 전달)
        target_val_r <= $signed({1'b0, (mult_res_r >> 7)});

        // 물리적인 값(0 ~ 3752) 이탈 방지용 하드웨어 클램핑
        if (target_val_r < 0) safe_target_val_r <= 0;
        else if (target_val_r > 15'd3752) safe_target_val_r <= 12'd3752;
        else safe_target_val_r <= target_val_r[11:0];
    end

    // ==========================================
    // 5. 1차 시그마-델타 변조기 (Sigma-Delta Modulator)
    // ==========================================
    reg [15:0] sample_cnt = 0;
    reg sd_tick = 0;
    always @(posedge clk) begin
        if (sample_cnt >= sample_limit - 1) begin
            sample_cnt <= 0;
            sd_tick <= 1'b1;
        end else begin
            sample_cnt <= sample_cnt + 1;
            sd_tick <= 1'b0;
        end
    end

    reg signed [23:0] int1 = 0;
    reg raw_sd_out = 0;
    
    wire signed [23:0] X = {12'b0, safe_target_val_r}; 
    wire signed [23:0] Y_fb = raw_sd_out ? 24'sd3752 : 24'sd0; 
    wire signed [23:0] err1 = X - Y_fb;
    wire signed [23:0] next_int1 = int1 + err1;

    always @(posedge clk) begin
        if (sd_tick) begin
            int1 <= next_int1;
            raw_sd_out <= (next_int1 >= 0) ? 1'b1 : 1'b0; // PDM Raw Data 생성
        end
    end
    
    // ==========================================
    // [핵심 기술 4] 5-1. 하강 에지 지연 보상기 (Turn-off Extension)
    // PDM의 연속된 펄스(밀도)는 건드리지 않고, 꺼지는 순간만 물리적으로 늦춰 보상
    // ==========================================
    wire [15:0] ext_ticks = {8'b0, sw[14:8]} * 10; // 10ns(100MHz) 단위 지연 틱 계산
    reg raw_sd_d1 = 0;
    reg [15:0] ext_timer = 0;
    reg pdm_sig = 0;

    always @(posedge clk) begin
        raw_sd_d1 <= raw_sd_out;

        if (raw_sd_out == 1'b1) begin
            // 펄스가 HIGH 상태일 때는 출력 유지 및 타이머 대기
            ext_timer <= 0;
            pdm_sig <= 1'b1;
        end else if (raw_sd_d1 == 1'b1 && raw_sd_out == 1'b0 && ext_ticks > 0) begin
            // 하강 에지(Falling Edge) 감지 시: 출력을 내리지 않고 타이머 시작
            ext_timer <= 1;
            pdm_sig <= 1'b1; 
        end else if (ext_timer > 0) begin
            // 설정된 지연 시간(ext_ticks)만큼 강제로 HIGH 연장
            if (ext_timer < ext_ticks) begin
                ext_timer <= ext_timer + 1;
                pdm_sig <= 1'b1; 
            end else begin
                // 지연 시간이 끝난 후 비로소 LOW로 떨어짐 (완벽한 하드웨어 손실 상쇄)
                ext_timer <= 0;
                pdm_sig <= 1'b0; 
            end
        end else begin
            // 그 외의 LOW 구간 유지
            pdm_sig <= 1'b0;
        end
    end

    // ==========================================
    // 6. 극성 라우팅 & 과전류 셧다운(OCP)
    // ==========================================
    always @(*) begin
        if (ocp_trip) begin
            EN1 = 1'b0; EN2 = 1'b0; IN1 = 1'b0; IN2 = 1'b0;
        end else begin
            EN1 = 1'b1; EN2 = 1'b1;
            if (polarity == 0) begin
                IN1 = pdm_sig; // [수정됨]
                IN2 = 1'b0;
            end else begin
                IN1 = 1'b0;
                IN2 = pdm_sig; // [수정됨]
            end
        end
    end

    // ==========================================
    // 7. 파이프라이닝 UART 상태 송신 (Telemetry)
    // ==========================================
    // (기존 코드와 동일)
    reg [26:0] uart_timer = 0;
    reg start_bcd = 0;

    always @(posedge clk) begin
        if (uart_timer >= 50_000_000) begin 
            uart_timer <= 0; start_bcd <= 1; 
        end else begin 
            uart_timer <= uart_timer + 1; start_bcd <= 0; 
        end
    end

    wire [7:0] mod_pct = (mod_index * 100) >> 7;
    wire [7:0] disp_m  = (mod_pct > 99) ? 8'd99 : mod_pct;

    wire [11:0] bcd_khz; wire rdy_khz;
    bcd_sequential #(.BITS(8), .DIGITS(3)) bcd_inst_khz (
        .clk(clk), .start(start_bcd), .bin(sample_khz), .ready(rdy_khz), .bcd(bcd_khz)
    );

    wire [11:0] bcd_mod; wire rdy_mod;
    bcd_sequential #(.BITS(8), .DIGITS(3)) bcd_inst_mod (
        .clk(clk), .start(start_bcd), .bin(disp_m), .ready(rdy_mod), .bcd(bcd_mod)
    );

    wire [15:0] bcd_adc; wire rdy_adc;
    bcd_sequential #(.BITS(12), .DIGITS(4)) bcd_inst_adc (
        .clk(clk), .start(start_bcd), .bin(adc_val), .ready(rdy_adc), .bcd(bcd_adc)
    );

    reg send_trig = 0;
    reg [1:0] send_state = 0;
    
    always @(posedge clk) begin
        if (start_bcd) begin
            send_state <= 1; send_trig <= 0;
        end else if (send_state == 1 && rdy_khz && rdy_mod && rdy_adc) begin
            send_trig <= 1; send_state <= 2;
        end else begin
            send_trig <= 0;
        end
    end

    wire [7:0] t_khz_100 = 8'h30 + bcd_khz[11:8];
    wire [7:0] t_khz_10  = 8'h30 + bcd_khz[7:4];
    wire [7:0] t_khz_1   = 8'h30 + bcd_khz[3:0];
    wire [7:0] t_mod_10  = 8'h30 + bcd_mod[7:4];
    wire [7:0] t_mod_1   = 8'h30 + bcd_mod[3:0];
    wire [7:0] t_adc_1000 = 8'h30 + bcd_adc[15:12];
    wire [7:0] t_adc_100  = 8'h30 + bcd_adc[11:8];
    wire [7:0] t_adc_10   = 8'h30 + bcd_adc[7:4];
    wire [7:0] t_adc_1    = 8'h30 + bcd_adc[3:0];

    wire [159:0] tx_data = {
        8'h53, 8'h3A, // "S:"
        t_khz_100, t_khz_10, t_khz_1, 
        8'h6B, 8'h20, // "k "
        8'h4D, 8'h3A, // "M:"
        t_mod_10, t_mod_1, 
        8'h20,        // " "
        8'h41, 8'h3A, // "A:"
        t_adc_1000, t_adc_100, t_adc_10, t_adc_1, 
        8'h0D, 8'h0A  // "\r\n"
    };

    uart_simple #( .BYTES(20) ) uart_inst (
        .clk(clk), .trigger(send_trig), .data(tx_data), .tx(tx)
    );
endmodule

// ==========================================
// [Sub Module] Double Dabble 순차 처리 변환기
// 거대한 조합 나눗셈 회로 없이 여러 클럭(BITS 수)에 걸쳐 이진수를 10진수(BCD)로 바꿔주는 FSM 모듈
// ==========================================
module bcd_sequential #(
    parameter BITS = 12,    
    parameter DIGITS = 4    
)(
    input clk,
    input start,
    input [BITS-1:0] bin,
    output reg ready,
    output reg [(DIGITS*4)-1:0] bcd
);
    reg [4:0] count = 0; 
    reg [(DIGITS*4)+BITS-1:0] shift_reg;

    // 시프트 하기 전에 5 이상이면 3을 더해주는 핵심 논리 (Shift-and-Add-3)
    function [(DIGITS*4)+BITS-1:0] add3_and_shift;
        input [(DIGITS*4)+BITS-1:0] current_shift;
        reg [(DIGITS*4)+BITS-1:0] temp;
        integer j;
        begin
            temp = current_shift;
            for (j = 0; j < DIGITS; j = j + 1) begin
                if (temp[BITS + j*4 +: 4] >= 5)
                    temp[BITS + j*4 +: 4] = temp[BITS + j*4 +: 4] + 3;
            end
            add3_and_shift = temp << 1;
        end
    endfunction

    always @(posedge clk) begin
        if (start) begin
            shift_reg <= { {(DIGITS*4){1'b0}}, bin };
            count <= BITS;
            ready <= 0;
        end else if (count > 0) begin
            shift_reg <= add3_and_shift(shift_reg);
            count <= count - 1;
        end else begin
            bcd <= shift_reg[(DIGITS*4)+BITS-1 : BITS];
            ready <= 1;
        end
    end
endmodule

// ==========================================
// [Sub Module] 버튼 디바운서 (Debouncer)
// 물리적 스위치 조작 시 발생하는 채터링(Chattering) 현상을 제거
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
    assign pulse = state & ~prev_state; // 버튼이 눌린 첫 순간만 1클럭 펄스 발생
endmodule

// ==========================================
// [Sub Module] 심플 UART TX (9600 Baudrate)
// ==========================================
module uart_simple #(
    parameter BYTES = 20 
)(
    input clk, input trigger, input [(BYTES*8)-1:0] data, output reg tx
);
    reg [13:0] baud_cnt = 0; 
    reg [3:0] bit_idx = 0;
    reg [4:0] byte_idx = 0; 
    reg [(BYTES*8)-1:0] shift_reg = 0;
    reg transmitting = 0;

    initial tx = 1; // UART Idle 상태는 High(1)

    always @(posedge clk) begin
        if (trigger && !transmitting) begin
            shift_reg <= data;
            transmitting <= 1;
            byte_idx <= BYTES - 1; 
            bit_idx <= 0;
            baud_cnt <= 0;
        end else if (transmitting) begin
            if (baud_cnt >= 10415) begin // 100MHz / 9600 ≈ 10416 (Baudrate 맞춤)
                baud_cnt <= 0;
                case (bit_idx)
                    0: tx <= 0; // Start Bit
                    1,2,3,4,5,6,7,8: tx <= shift_reg[(byte_idx * 8) + (bit_idx - 1)]; // Data Bits (LSB First)
                    9: tx <= 1; // Stop Bit
                    default: begin
                        tx <= 1; bit_idx <= 0;
                        if (byte_idx == 0) transmitting <= 0; // 모든 바이트 전송 완료
                        else byte_idx <= byte_idx - 1; // 다음 바이트로 이동
                    end
                endcase
                if (bit_idx <= 9) bit_idx <= bit_idx + 1;
            end else begin
                baud_cnt <= baud_cnt + 1;
            end
        end
    end
endmodule