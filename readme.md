# imu_canfd_test

Project STM32H743 dùng để thử nghiệm các phần chính sau:

- Log debug qua UART1.
- Đọc IMU MPU6050 qua I2C1.
- Test giao thức CAN-FD điều khiển motor theo tài liệu `Docs/canfd_dog_protocol.md`.
- Test CAN-FD bằng `Internal Loopback`, phù hợp khi chưa có phần cứng motor thật.

## Phần cứng và chân sử dụng

| Chức năng | Pin MCU | Ngoại vi | Cấu hình | Ghi chú |
|---|---:|---|---|---|
| UART log TX | PA9 | USART1_TX | AF7 | Nối tới RX của USB-UART |
| UART log RX | PA10 | USART1_RX | AF7 | Nối tới TX của USB-UART |
| I2C SDA | PB7 | I2C1_SDA | AF4 open-drain | Nối tới SDA của MPU6050 |
| I2C SCL | PB8 | I2C1_SCL | AF4 open-drain | Nối tới SCL của MPU6050 |
| Debug LED | PC13 | GPIO Output | Push-pull | Toggle trong `App_Run()` |
| CAN-FD RX | PI9 | FDCAN1_RX | AF9 | Chưa cần đấu khi dùng Internal Loopback |
| CAN-FD TX | PA12 | FDCAN1_TX | AF9 | Chưa cần đấu khi dùng Internal Loopback |

MPU6050:

- `VCC` -> `3.3V`
- `GND` -> `GND`
- `SDA` -> `PB7`
- `SCL` -> `PB8`
- `AD0` -> `GND` để dùng địa chỉ `0x68`

UART log:

- Baudrate: `115200`
- Data bits: `8`
- Parity: `None`
- Stop bits: `1`
- Flow control: `None`

## Kiến trúc code

Project tuân thủ rule CubeMX:

- Không đặt business logic trực tiếp trong vùng generated code.
- `main.c` chỉ gọi app trong các `USER CODE` block.
- Logic ứng dụng nằm trong các module riêng dưới `Core/Src` và `Core/Inc`.

Luồng chính:

```text
main.c
└── App_Init()

while (1)
└── App_Run()
    ├── CanfdProto_Task()
    └── đọc MPU6050 mỗi 3000 ms
```

## Các module đã thêm

### `app.c` / `app.h`

File:

- `Core/Src/app.c`
- `Core/Inc/app.h`

Chức năng:

- Khởi tạo UART log.
- Khởi tạo CAN-FD Internal Loopback.
- Khởi tạo MPU6050.
- Gọi task CAN-FD test liên tục.
- Đọc IMU mỗi `3000 ms`.

Các điểm gọi trong `main.c`:

```c
App_Init();
```

```c
App_Run();
```

### `debug_log.c` / `debug_log.h`

File:

- `Core/Src/debug_log.c`
- `Core/Inc/debug_log.h`

Chức năng:

- Cung cấp hàm:

```c
void log_printf(const char *fmt, ...);
```

- Log qua USART1, baudrate `115200`.
- Hiện tại dùng transmit blocking bằng thanh ghi USART1, không dùng interrupt.
- Không dùng log blocking trong interrupt.

Ví dụ:

```c
log_printf("MPU6050 ready at 0x68\n");
```

### `imu.c` / `imu.h`

File:

- `Core/Src/imu.c`
- `Core/Inc/imu.h`

Chức năng:

- Giao tiếp MPU6050 qua I2C1.
- Địa chỉ 7-bit: `0x68`.
- Kiểm tra `WHO_AM_I`.
- Wake MPU6050 khỏi sleep mode.
- Cấu hình:
  - Accelerometer: `+/-2g`
  - Gyroscope: `+/-250 deg/s`
  - DLPF config: `0x03`
  - Sample divider: `0x07`
- Đọc 14 byte từ `ACCEL_XOUT_H`.
- Log ra:
  - Gia tốc `x/y/z` đơn vị `mg`.
  - Gia tốc góc `x/y/z` đơn vị `mdps`.

Chu kỳ đọc hiện tại:

```c
#define APP_IMU_PERIOD_MS 3000U
```

Log mẫu:

```text
ACC mg x=12 y=-8 z=998 | GYRO mdps x=152 y=-91 z=30
```

### `canfd_proto.c` / `canfd_proto.h`

File:

- `Core/Src/canfd_proto.c`
- `Core/Inc/canfd_proto.h`

Chức năng:

- Define các lệnh CAN-FD theo tài liệu `Docs/canfd_dog_protocol.md`.
- Reconfigure `FDCAN1` sang `Internal Loopback`.
- Gửi frame 12 byte.
- Đọc lại frame từ RX FIFO0.
- So sánh RX với TX byte-by-byte.
- Log TX, RX và kết quả `MATCH` / `MISMATCH`.

Internal Loopback được khởi tạo trong:

```c
(void)CanfdProto_InitInternalLoopback();
```

Task test được gọi trong:

```c
CanfdProto_Task();
```

## CAN-FD Internal Loopback

Mục tiêu hiện tại là test code khi chưa có phần cứng motor thật.

Trong Internal Loopback:

- Frame gửi đi qua FDCAN1 sẽ được chính FDCAN1 nhận lại.
- RX frame phải giống TX frame byte-by-byte.
- RX ID là ID vừa gửi, ví dụ `0x001`, `0x002`, ...
- Đây không phải phản hồi thật của motor về ID `0x000`.

Cấu hình test hiện tại:

- Frame format: `FDCAN_FRAME_FD_NO_BRS`
- Mode: `FDCAN_MODE_INTERNAL_LOOPBACK`
- DLC: `12 bytes`
- Rx FIFO0 elements: `8`
- Tx FIFO elements: `8`
- Element size: `FDCAN_DATA_BYTES_12`

## Danh sách lệnh CAN-FD đã define

Các lệnh system command 12 byte:

| Lệnh | Command byte | Payload |
|---|---:|---|
| Ping | `0xF0` | `F0 00 00 00 00 00 00 00 00 00 00 F0` |
| Handshake | `0xF2` | `F0 09 00 00 00 00 00 00 00 00 00 F2` |
| Calib Encoder | `0xF4` | `F0 04 4C 00 00 00 00 00 00 00 00 F4` |
| Motor Enable | `0xFC` | `F0 00 00 00 00 00 00 00 00 00 00 FC` |
| Motor Disable | `0xFD` | `F0 00 00 00 00 00 00 00 00 00 00 FD` |

Setup Limits theo kịch bản B:

| Motor | CAN ID | Payload |
|---:|---:|---|
| 1 | `0x001` | `F0 86 5B 74 77 80 AC 00 00 00 00 F5` |
| 2 | `0x002` | `F0 8E DE 60 A4 80 AC 00 00 00 00 F5` |
| 3 | `0x003` | `F0 91 B3 80 14 80 AC 00 00 00 00 F5` |
| 4 | `0x004` | `F0 8B 99 79 A5 80 AC 00 00 00 00 F5` |
| 5 | `0x005` | `F0 9F 5C 71 23 80 AC 00 00 00 00 F5` |
| 6 | `0x006` | `F0 7F EC 6E 4D 80 AC 00 00 00 00 F5` |

PD test frame:

| Lệnh | Payload |
|---|---|
| `PD_SOFT_ZERO` | `00 80 00 7F FE 00 32 00 64 7F FF 00` |
| `PD_STANDARD_ZERO` | `00 80 00 7F FE 01 2C 02 58 7F FF 00` |

## Thứ tự test CAN-FD tự động

`CanfdProto_Task()` gửi 1 frame mỗi `1000 ms`, theo vòng lặp:

1. `PING`, Motor 1
2. `HANDSHAKE`, Motor 1
3. `SETUP_LIMITS_M1`
4. `CALIB_ENCODER`, Motor 1
5. `MOTOR_ENABLE`, Motor 1
6. `PD_SOFT_ZERO`, Motor 1
7. `PD_STANDARD_ZERO`, Motor 1
8. `MOTOR_DISABLE`, Motor 1
9. `SETUP_LIMITS_M2`
10. `SETUP_LIMITS_M3`
11. `SETUP_LIMITS_M4`
12. `SETUP_LIMITS_M5`
13. `SETUP_LIMITS_M6`

Log kỳ vọng:

```text
CANFD TX ID=0x001 DLC=12 DATA=F0 00 00 00 00 00 00 00 00 00 00 F0
CANFD TX CMD=PING ID=0x001
CANFD RX ID=0x001 DLC=12 DATA=F0 00 00 00 00 00 00 00 00 00 00 F0
CANFD LOOPBACK MATCH CMD=PING
```

Nếu RX không giống TX:

```text
CANFD LOOPBACK MISMATCH CMD=...
```

Nếu không nhận được frame:

```text
CANFD RX timeout CMD=...
```

## Trạng thái hiện tại

Đã hoàn thành:

- Tạo cấu trúc app module riêng.
- Thêm UART `log_printf()`.
- Thêm driver đọc MPU6050 qua I2C1.
- Đọc IMU mỗi `3000 ms`.
- Thêm module CAN-FD protocol.
- Define các command chính theo tài liệu.
- Thêm test CAN-FD Internal Loopback.
- Log TX/RX CAN-FD và so sánh byte chính xác.

Chưa thực hiện:

- Chưa test với motor thật.
- Chưa xử lý response thật từ motor về CAN ID `0x000`.
- Chưa thêm state machine recovery/hot-plug đầy đủ.
- Chưa build trong môi trường hiện tại vì toolchain ARM không có trong PATH ở phiên làm việc này.

## Ghi chú CubeMX

Các file generated như `Core/Src/main.c` chỉ nên sửa trong `USER CODE` block.

Khi cần đổi cấu hình chân, clock, peripheral, DMA, interrupt:

- Ưu tiên chỉnh trong `.ioc`.
- Generate lại code bằng CubeMX/CubeIDE.
- Không đặt business logic trong generated init function.

Các module user-owned hiện tại:

- `Core/Src/app.c`
- `Core/Src/debug_log.c`
- `Core/Src/imu.c`
- `Core/Src/canfd_proto.c`
- Header tương ứng trong `Core/Inc`.

## CAN FD Loopback Test Log

The following log shows a successful CAN FD loopback validation sequence, including:

- IMU sensor data acquisition (Accelerometer + Gyroscope)
- Motor enable/disable commands
- Position zero calibration commands
- Motor limit configuration commands
- CAN FD TX/RX loopback verification

### Sample Output

```text
ACC mg x=-62 y=152 z=999 | GYRO mdps x=-3374 y=-15 z=-450

CANFD TX ID=0x001 DLC=12 DATA=F0 00 00 00 00 00 00 00 00 00 00 FC
CANFD TX CMD=MOTOR_ENABLE ID=0x001
CANFD RX ID=0x001 DLC=12 DATA=F0 00 00 00 00 00 00 00 00 00 00 FC
CANFD LOOPBACK MATCH CMD=MOTOR_ENABLE

ACC mg x=-64 y=151 z=996 | GYRO mdps x=-3572 y=-83 z=-259

CANFD TX ID=0x001 DLC=12 DATA=00 80 00 7F FE 00 32 00 64 7F FF 00
CANFD TX CMD=PD_SOFT_ZERO ID=0x001
CANFD RX ID=0x001 DLC=12 DATA=00 80 00 7F FE 00 32 00 64 7F FF 00
CANFD LOOPBACK MATCH CMD=PD_SOFT_ZERO

CANFD TX ID=0x001 DLC=12 DATA=00 80 00 7F FE 01 2C 02 58 7F FF 00
CANFD TX CMD=PD_STANDARD_ZERO ID=0x001
CANFD RX ID=0x001 DLC=12 DATA=00 80 00 7F FE 01 2C 02 58 7F FF 00
CANFD LOOPBACK MATCH CMD=PD_STANDARD_ZERO

CANFD TX ID=0x001 DLC=12 DATA=F0 00 00 00 00 00 00 00 00 00 00 FD
CANFD TX CMD=MOTOR_DISABLE ID=0x001
CANFD RX ID=0x001 DLC=12 DATA=F0 00 00 00 00 00 00 00 00 00 00 FD
CANFD LOOPBACK MATCH CMD=MOTOR_DISABLE

CANFD TX ID=0x002 DLC=12 DATA=F0 8E DE 60 A4 80 AC 00 00 00 00 F5
CANFD TX CMD=SETUP_LIMITS_M2 ID=0x002
CANFD RX ID=0x002 DLC=12 DATA=F0 8E DE 60 A4 80 AC 00 00 00 00 F5
CANFD LOOPBACK MATCH CMD=SETUP_LIMITS_M2

CANFD TX ID=0x003 DLC=12 DATA=F0 91 B3 80 14 80 AC 00 00 00 00 F5
CANFD TX CMD=SETUP_LIMITS_M3 ID=0x003
CANFD RX ID=0x003 DLC=12 DATA=F0 91 B3 80 14 80 AC 00 00 00 00 F5
CANFD LOOPBACK MATCH CMD=SETUP_LIMITS_M3

CANFD TX ID=0x004 DLC=12 DATA=F0 8B 99 79 A5 80 AC 00 00 00 00 F5
CANFD TX CMD=SETUP_LIMITS_M4 ID=0x004
CANFD RX ID=0x004 DLC=12 DATA=F0 8B 99 79 A5 80 AC 00 00 00 00 F5
CANFD LOOPBACK MATCH CMD=SETUP_LIMITS_M4

CANFD TX ID=0x005 DLC=12 DATA=F0 9F 5C 71 23 80 AC 00 00 00 00 F5
CANFD TX CMD=SETUP_LIMITS_M5 ID=0x005
CANFD RX ID=0x005 DLC=12 DATA=F0 9F 5C 71 23 80 AC 00 00 00 00 F5
CANFD LOOPBACK MATCH CMD=SETUP_LIMITS_M5

CANFD TX ID=0x006 DLC=12 DATA=F0 7F EC 6E 4D 80 AC 00 00 00 00 F5
CANFD TX CMD=SETUP_LIMITS_M6 ID=0x006
CANFD RX ID=0x006 DLC=12 DATA=F0 7F EC 6E 4D 80 AC 00 00 00 00 F5
CANFD LOOPBACK MATCH CMD=SETUP_LIMITS_M6
```

### Expected Result

All transmitted CAN FD frames should be received back through the RX FIFO in loopback mode.

Successful verification is indicated by messages of the form:

```text
CANFD LOOPBACK MATCH CMD=<COMMAND_NAME>
```

No frame mismatches, RX FIFO overflows, or transmission errors should occur during the test.