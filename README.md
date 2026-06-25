# 어디서든 220V

USB-PD 20V 전원을 AC 220V 출력으로 변환하는 FPGA 기반 DC-AC 인버터 프로젝트이다. 기존 USB-PD 보조배터리나 차량용 PD 전원을 활용해 220V AC 기기를 구동하는 것을 목표로 했다.

핵심은 FPGA에서 정현파 기준 신호를 만드는 데서 끝나지 않는다. 실제 H-브리지 드라이버의 지연, LC 필터의 리플 전류, 인덕터 포화, 부하 변동까지 출력 파형에 직접 영향을 주기 때문에 디지털 제어 로직과 아날로그 파워단을 함께 다룬 프로젝트이다.

[![시연 영상](https://img.youtube.com/vi/kBbxmHdPQOA/hqdefault.jpg)](https://youtu.be/kBbxmHdPQOA)

> [시연 영상 보기](https://youtu.be/kBbxmHdPQOA)

---

## 목차

- [개요](#개요)
- [배경 및 문제 정의](#배경-및-문제-정의)
- [구현](#구현)
- [문제 해결](#문제-해결)
- [한계점](#한계점)
- [검증 및 산출물](#검증-및-산출물)
- [저장소 구성](#저장소-구성)

---

## 개요

### 목표

이 프로젝트는 USB-PD의 20V DC 출력을 입력으로 받아 H-브리지 드라이버, LC 필터, 저주파 변압기를 거쳐 AC 220V 출력을 생성하는 인버터이다. FPGA는 100MHz 클럭을 기준으로 60Hz 정현파 envelope를 만들고, 시그마-델타 변조 기반 PDM 신호로 BTS7960 H-브리지를 제어한다.

### 제어 핵심

부하가 바뀌면 출력 전압도 흔들린다. 이를 억제하기 위해 ACS712 전류 센서 값을 XADC로 읽고, 동기 정류 방식으로 유효 전류를 추출한 뒤 0.95Hz IIR LPF와 AVR 보상 루프에 사용한다. 과전류가 감지되면 BTS7960의 Enable 핀을 차단해 파워단을 보호한다.

---

## 배경 및 문제 정의

### 문제

일반적인 USB 보조배터리는 DC 출력만 제공하므로 220V AC 기기를 직접 사용할 수 없다. AC 220V 출력이 필요하면 별도의 파워뱅크를 구매해야 한다.

### 접근

이 프로젝트는 20V USB-PD 입력을 받는 휴대용 DC-AC 인버터를 직접 구현해 그 문제를 해결하려는 시도이다. 20V PD를 지원하는 보조배터리나 차량용 PD 충전기를 입력 전원으로 쓰고, FPGA가 고속 스위칭 제어와 전류 피드백 처리를 담당한다.

---

## 구현

### 전체 시스템

```mermaid
graph LR
    subgraph FPGA ["디지털 제어 영역 (FPGA)"]
        direction TB
        ADC_In("센서 데이터 (ADC)")

        subgraph ControlLoop ["메인 제어 루프"]
            direction TB
            Feedback_Proc("피드백 연산<br/>(유효전력 추출 & 0.95Hz LPF)")
            Sine_Envelope("60Hz 정현파 생성 &<br/>비례 제어(Envelope)")
            SD_Mod("60kHz 시그마-델타 변조<br/>(SDM 밀도 변환)")
            Edge_Ext("하강 에지 지연 보상기<br/>(최종 출력 턴오프 0.7uS 연장)")

            Feedback_Proc --> Sine_Envelope
            Sine_Envelope --> SD_Mod
            SD_Mod --> Edge_Ext
        end

        OCP_Logic("과전류 보호 로직<br/>(OCP Limit 감시)")

        ADC_In --> Feedback_Proc
        ADC_In --> OCP_Logic

        Routing("극성 라우팅<br/>(IN1 / IN2 출력)")
        Edge_Ext --> Routing
    end

    subgraph PowerStage ["아날로그 전력 영역 (파워단)"]
        direction TB
        PD_In("USB-PD 20V<br/>전력 입력")
        BTS("H-브리지 드라이버<br/>(BTS7960)")
        LC_Filter("LC 필터<br/>(스위칭 노이즈 제거)")
        Sensor("전류 센서<br/>(ACS712)")
        Trans("저주파 변압기<br/>(전압 승압)")
        AC_Out("최종 AC 220V 출력")

        PD_In -->|"20V 직류 전력"| BTS
        BTS -->|"고주파 스위칭 펄스"| LC_Filter
        LC_Filter -->|"60Hz 교류 전류"| Sensor
        Sensor -->|"60Hz 교류 전류"| Trans
        Trans -->|"220V 승압 전압"| AC_Out
    end

    Routing -- "PDM 스위칭 신호<br/>(IN 핀)" --> BTS
    OCP_Logic -- "강제 셧다운 신호<br/>(EN 핀 차단)" --> BTS
    Sensor -- "아날로그 전류 피드백" --> ADC_In

    classDef fpga fill:#e3f2fd,stroke:#1565c0,stroke-width:2px;
    classDef power fill:#fff3e0,stroke:#e65100,stroke-width:2px;
    classDef alert fill:#ffebee,stroke:#c62828,stroke-width:2px,color:#c62828;

    class ADC_In,Feedback_Proc,Sine_Envelope,SD_Mod,Edge_Ext,Routing fpga;
    class OCP_Logic alert;
    class PD_In,BTS,LC_Filter,Sensor,Trans,AC_Out power;
```

#### 전력 흐름

`USB-PD 20V 입력 → BTS7960 H-브리지 → LC 필터 → ACS712 전류 센서 → 저주파 변압기 → AC 220V 출력` 순서로 전력이 전달된다.

#### 피드백 흐름

ACS712에서 읽은 전류 피드백은 FPGA로 되돌아가 envelope 보상과 과전류 보호에 사용된다.

### FPGA 제어 로직

FPGA 제어 코드는 `srcs/POW.srcs/sources_1/new/inv_top.v`에 있다.

| 구분 | 구현 내용 |
| --- | --- |
| 입력 처리 | Basys3 버튼 입력을 디바운싱하고, 스위칭 주파수와 변조비를 실시간으로 조정한다. |
| 60Hz 기준파 생성 | 32-bit 위상 누적기와 128-point 1/4 사인 LUT로 정현파 기준 값을 만든다. |
| 전류 측정 | ACS712 전류 센서를 XADC의 VAUXP6/VAUXN6 입력으로 읽고 12-bit ADC 값으로 처리한다. |
| 유효 전류 추출 | 출력 극성에 맞춰 ADC 값을 보정해 무효 성분을 배제하고 유효 전류 성분을 얻는다. |
| AVR 보상 | 0.95Hz IIR LPF를 거친 전류 평균값과 `sw[7:0]` 게인을 이용해 변조비를 보상한다. |
| 시그마-델타 변조 | 목표 진폭을 1차 시그마-델타 변조기에 넣어 PDM 스위칭 신호로 변환한다. |
| 하강 에지 보상 | BTS7960의 Turn-on/off 지연 비대칭을 보정하기 위해 최종 출력의 하강 에지를 연장한다. |
| OCP | 전류 절댓값이 임계값을 넘으면 EN1/EN2와 IN1/IN2를 모두 차단한다. |
| UART 모니터링 | 주파수, 변조비, ADC 값을 9600 baud UART로 송신한다. |

코드상 스위칭 주파수는 10kHz부터 200kHz까지 5kHz 단위로 조정 가능하다. 구현 설명은 60kHz 시그마-델타 변조 흐름을 중심으로 전개된다.

### 아날로그 전력부

BTS7960은 FPGA에서 나온 PDM 신호에 맞춰 20V 전력을 고속으로 단속한다. LC 필터는 고주파 스위칭 성분을 걸러 60Hz 교류 성분을 복원하고, 저주파 변압기는 이를 220V 출력으로 승압한다.

LC 필터의 차단 주파수는 약 1385Hz이다. 최종 구성에서는 포화전류가 높은 0.44uH 인덕터와 ESR이 낮은 30uF MKP 콘덴서를 사용했다.

---

## 문제 해결

### L298N의 낮은 효율

초기 H-브리지 드라이버로 사용한 L298N은 전압 강하와 발열이 컸고, 인버터 효율을 크게 떨어뜨렸다. 파워 스테이지의 손실을 감당하기 어렵다고 판단해 H-브리지 드라이버를 BTS7960으로 교체했다.

### BTS7960의 Turn-on/off 비대칭

BTS7960의 Turn-on 지연과 Turn-off 지연이 달라 PDM 신호가 그대로 출력되지 않고 파형이 찌그러졌다. FPGA 최종 출력 단계에서 하강 에지를 약 0.7us 연장하는 보상기를 구현해 드라이버의 물리적 지연 차이를 보정했다.

이 보상은 시그마-델타 변조기의 펄스 밀도 자체를 다시 계산하는 방식이 아니다. 변조 결과는 유지하고, 실제 드라이버로 나가기 직전의 꺼지는 시점만 보정해 파워단 비이상성에 대응했다.

### 출력 필터의 리플 전류

초기 47uH 인덕터와 1000uF 전해 콘덴서 조합에서는 리플 전류와 콘덴서 ESR 발열이 크게 발생했다. 이후 포화전류가 높은 0.44uH 인덕터와 ESR이 낮은 30uF MKP 콘덴서로 바꿔 필터 구성을 다시 잡았다.

### 출력 필터 인덕터 포화

리플 전류를 더 강하게 걸러내려면 인덕턴스를 키워야 하지만, 인덕턴스가 커질수록 철심 포화 문제가 빨리 발생했다. 이를 해결하기 위해 1mm 두께의 에나멜선과 큰 토로이달 센더스트 코어로 인덕터를 직접 제작했다.

---

## 한계점

| 한계 | 내용 |
| --- | --- |
| 큰 크기 | 저주파 DC-AC 토폴로지를 사용해 출력 트랜스가 크고 무거워졌고, 소형화는 달성하지 못했다. |
| 작은 출력 용량 | 20V USB-PD 입력 한계로 인해 출력 전력은 약 80W 수준에 머물렀다. |
| 실시간 파형 보정 미구현 | 변압기 2차측 전압을 안전하게 절연 센싱할 부품을 확보하지 못해 출력 전압 피드백을 구현하지 못했다. |

DC-DC-AC 토폴로지를 사용하면 출력 트랜스를 소형화할 수 있지만, 제어 난이도와 회로 복잡도가 커져 이번 구현 범위에는 포함하지 못했다. 출력 용량은 48V PD 입력으로 보완할 수 있으나, 입력 파워뱅크도 그에 맞는 출력을 제공해야 한다.

실시간 파형 보정을 위해서는 변압기 2차측의 고전압 출력을 절연된 방식으로 센싱해야 한다. 후속 방향은 신호 변압기나 옵토커플러 등을 활용한 절연 피드백 구성이다.

---

## 검증 및 산출물

Vivado 구현 리포트는 FPGA 내부 제어 로직이 목표 보드에서 배치·배선되고, 100MHz 클럭 제약을 만족했음을 보여준다. 이는 디지털 제어부가 Basys3 타깃에서 timing closure를 통과했다는 의미이다.

### 타깃 환경

| 항목 | 내용 |
| --- | --- |
| FPGA 보드 | Digilent Basys 3 |
| FPGA 디바이스 | Xilinx Artix-7 `xc7a35tcpg236-1` |
| 개발 도구 | Vivado 2024.2 |
| 주요 HDL | Verilog |
| 인버터 제어 모듈 | `top_inverter` |
| 구현 산출물 | `top_ultimate_inverter.bit` |

### 구현 리포트 요약

| 리포트 항목 | 결과 |
| --- | ---: |
| WNS | 2.248ns |
| TNS | 0.000ns |
| Slice LUTs | 406 / 20,800 |
| Slice Registers | 505 / 41,600 |
| Block RAM Tile | 0.5 / 50 |
| DSPs | 3 / 90 |
| Bonded IOB | 28 / 106 |
| Total On-Chip Power | 0.090 W |

### 검증 범위

`srcs/POW.runs/impl_1/runme.log`에서 bitstream 생성 성공을 확인할 수 있다. 저장소에는 출력 파형, 효율, THD 같은 정량 측정 리포트가 없다.

---

## 저장소 구성

### 프로젝트 구조

```text
.
├── docs
│   ├── clean.mmd              # 상위 시스템 다이어그램
│   ├── big.mmd                # 세부 제어 플로우 다이어그램
│   ├── 박종선.pptx             # 발표자료 원본
│   └── 어디서든 220V_박종선.pdf  # 발표자료 PDF
└── srcs
    ├── POW.xpr                # Vivado 프로젝트
    ├── POW.srcs
    │   ├── sources_1/new/inv_top.v
    │   ├── sources_1/new/pulse.v
    │   └── constrs_1/imports/fpga/Basys-3-Master.xdc
    └── POW.runs
        ├── synth_1
        └── impl_1
```

### 주요 파일

| 파일 | 역할 |
| --- | --- |
| `srcs/POW.srcs/sources_1/new/inv_top.v` | FPGA 인버터 제어 로직. XADC, 정현파 생성, AVR, 시그마-델타 변조, OCP, UART 포함 |
| `srcs/POW.srcs/sources_1/new/pulse.v` | 단발 펄스 테스트용 FSM. 펄스 출력, 쿨다운 보호 로직 포함 |
| `srcs/POW.srcs/constrs_1/imports/fpga/Basys-3-Master.xdc` | Basys3 클럭, 버튼, 스위치, PMOD, XADC, UART 핀 매핑 |
| `docs/clean.mmd` | README에 삽입한 상위 시스템 다이어그램 |
| `docs/big.mmd` | 100MHz 클럭 기준 세부 제어 플로우 |
