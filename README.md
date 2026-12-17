# BE211BluetoothDiag

Intel BE211 PCIe 블루투스(8086:E476, Scorpius Peak)를 macOS에서 **펌웨어 부팅까지만** 해 보는 진단 kext.
bluetoothd, Apple 블루투스 클래스, Wi-Fi 쪽(8086:E440)은 건드리지 않는다. PLDR(_PRR)도 안 쓴다.

부팅 후 약 10초 뒤 한 번만:
ROM 버전 읽기 → IML 업로드/부팅 → DSBR → OP 펌웨어 업로드/부팅 → DDC 적용 → BD_ADDR, Local Version 읽기 → 리셋하고 깨끗하게 놓기.
단계마다 결과를 ioreg 속성과 커널 로그(`BE211BTDiag:`)에 남긴다.

## 저장소 구성

```
.github/workflows/build.yml   Actions 빌드 (macos-15-intel)
scripts/build.py              kext 빌드 스크립트
src/BE211BluetoothDiag.cpp    진단 본체
src/kmod.cpp                  kmod 엔트리
```

빌드 때 Actions가 고정 커밋으로 가져오는 것:
- acidanthera/MacKernelSDK `3f750085caa17ec3a7880f11c11bf4f48cd6a164`
- jkbuha/BE201Bluetooth `6957649a1554b6baef30798078c36b5f3e0875fa` (PCIe 전송 헤더만 사용, GPL-2.0-or-later)
- linux-firmware `af1629cc577b2c04e16fffe5b930ae9a6a0b0a83`: `intel/ibt-00a0-01a1-iml.sfi`, `-pci.sfi`, `-pci.ddc` (sha256 고정 확인)

## 부트 인자 (전부 선택)

| 인자 | 뜻 |
|---|---|
| `be211bt_off=1` | 하드웨어 안 건드림 (PCI config만 덤프). 문제 생기면 이걸로 끄기 |
| `be211bt_delay=N` | 시작 지연 초 (기본 10, 최대 120) |
| `be211bt_dsbr=0xNN` | DSBR 값 강제. 기본은 NVRAM `UefiCnvCommonDSBR`를 직접 읽고, 없으면 0xB1 |
| `be211bt_force=1` | 시작 시 컨트롤러가 idle이 아니어도 리셋하고 진행 |
| `be211bt_dbgwifi=1` | 펌웨어 디버그 출력을 Wi-Fi 쪽으로 보내고 호스트 디버그 버퍼를 안 줌 (현재 Linux 기본값) |

DSBR 해석은 Linux `btintel_uefi_get_dsbr`/`btintel_set_dsbr`와 같다: 5바이트 `{u8 header; le32 dsbr}`,
명령 0xfc0a = `{dsbr & 1, (dsbr >> 4) & 0xF}`. 이 노트북 값 `00 b1 00 00 00` → dsbr 0xB1 → `{0x01, 0x0B}`.

## 결과 보기

```
ioreg -rlw0 -c BE211BluetoothDiag
```

이 머신에선 IOLog가 dmesg나 log show에 안 잡혀서, 로그 마지막 64줄을 ioreg `DiagLog` 속성에 같이 넣는다.

`HCIQueueSnapshot`은 u32 16개: tr_hia tx/rx, tr_tia tx/rx, cr_hia tx/rx, cr_tia tx/rx, 호스트 txHead, rxPost, rxTail, FH 원인(0x2800), HW 원인(0x2808), MBOX 상태(0x180), IPC 상태(0x110), 이미지 응답(0x12c).

`FirmwarePhase`가 `PASS-operational-firmware-and-HCI-queries`이고 `BDAddress`가 나오면 성공.
실패하면 `FirmwarePhase`, `HCIError`, `DeviceWantsFirmware`, `ROMBootStage`, `ROMAliveSource`, `GP0History`, `DiagLog`가 원인을 알려준다.

## 라이선스

전송 코드는 jkbuha/BE201Bluetooth에서 온 GPL-2.0-or-later. 펌웨어는 Intel 라이선스(kext Resources에 LICENSE.intel 포함).
