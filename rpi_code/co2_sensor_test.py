import serial
import time

PORT = "/dev/ttyAMA3"   # dtoverlay=uart3 활성화 후 생기는 장치
BAUD = 9600

# Host → Sensor: Read CO2 Command (상수)
REQ = bytes([0x42, 0x4D, 0xE3, 0x00, 0x00, 0x01, 0x72])

def calc_checksum_bytes(co2_h, co2_l, cala_h, cala_l, calb_h, calb_l):
    # CHKSUM_High/Low 계산식 그대로:
    # sum = 0x42+0x4D+0x00+0x08+CO2_H+CO2_L+CalA_H+CalA_L+CalB_H+CalB_L
    total = (0x42 + 0x4D + 0x00 + 0x08 +
             co2_h + co2_l + cala_h + cala_l + calb_h + calb_l)
    chk_high = (total // 256) & 0xFF
    chk_low  = total % 256
    return chk_high, chk_low

def find_frame(buf: bytes):
    # 응답 프레임 총 12바이트: [42 4D 00 08 CO2H CO2L CalAH CalAL CalBH CalBL CHKH CHKL]
    for i in range(0, len(buf) - 11):
        if buf[i] == 0x42 and buf[i+1] == 0x4D and buf[i+2] == 0x00 and buf[i+3] == 0x08:
            return buf[i:i+12]
    return None

def parse_co2_frame(frame: bytes):
    # 길이/헤더 검증
    if len(frame) != 12: 
        return None
    if not (frame[0] == 0x42 and frame[1] == 0x4D and frame[2] == 0x00 and frame[3] == 0x08):
        return None

    co2_h, co2_l   = frame[4], frame[5]
    cala_h, cala_l = frame[6], frame[7]
    calb_h, calb_l = frame[8], frame[9]
    rcv_h, rcv_l   = frame[10], frame[11]

    # CHKSUM 검증
    exp_h, exp_l = calc_checksum_bytes(co2_h, co2_l, cala_h, cala_l, calb_h, calb_l)
    if (rcv_h, rcv_l) != (exp_h, exp_l):
        return None

    # CO2 ppm = CO2_H * 256 + CO2_L
    co2_ppm = co2_h * 256 + co2_l
    return co2_ppm

def main():
    with serial.Serial(PORT, BAUD, timeout=0.5, bytesize=serial.EIGHTBITS,
                       parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE) as ser:
        while True:
            try:
                # 요청 전송
                ser.write(REQ)
                time.sleep(0.1)

                # 여유 있게 읽고 프레임 동기화
                raw = ser.read(64)
                frame = find_frame(raw)
                if not frame:
                    print("프레임 없음/동기화 실패:", raw)
                    time.sleep(0.9)
                    continue

                co2 = parse_co2_frame(frame)
                if co2 is None:
                    print("체크섬/형식 불일치:", frame)
                else:
                    print(f"CO2: {co2} ppm")

            except KeyboardInterrupt:
                break
            except Exception as e:
                print("Error:", e)
            finally:
                # 센서가 1 Hz라 과폴링 방지
                time.sleep(1.0)

if __name__ == "__main__":
    main()

