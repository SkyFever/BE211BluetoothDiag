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
src/be211ctl.cpp              라이브 모드 테스트 도구 (사용자 공간, DIAG-5)
```

Actions 결과물(zip)에 `BE211BluetoothDiag.kext`와 `be211ctl`이 같이 들어 있다.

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
| `be211bt_stage=N` | 어디까지 갈지. 0 = 레지스터만 읽음 (리셋·ROM 시작 없음, 컨트롤러에 아무것도 안 씀), 1(기본) = ROM 버전만 읽고 끝, 2 = IML 올리고 DSBR까지, 3 = 운영 펌웨어까지 전부, 4 = 3까지 한 뒤 펌웨어를 켜 둔 채 `be211ctl`을 기다림 (DIAG-5) |
| `be211bt_live=N` | stage 4에서 `be211ctl` 없이 기다릴 최대 초 (기본 600, 30~3600). 지나면 리셋하고 놓음 |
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

## Wi-Fi 영향 확인

1 단계부터는 BT 기능의 FUNC_CTRL 리셋(Linux가 "shared hardware reset"이라 부르는 것)과 ROM 시작을 한다. Linux는 iwlwifi가 돌 때도 이걸 하지만, itlwm의 BE211 지원은 새거라 따로 확인한다. 유선을 빼고 같은 방법으로 세 번 부팅해서 비교한다.

1. `be211bt_off=1`
2. `be211bt_stage=0`
3. 인자 없음 (stage 1)

각 부팅에서 2분쯤 지나 `ping -c 60 <공유기 주소>`의 손실률을 본다. 2나 3에서만 끊기면 kext 영향이다. `be211bt_delay=60`을 더하면 itlwm 초기화가 끝난 뒤에 돈다.

### 시점 맞추기 (DIAG-4c)

DiagLog 각 줄 앞의 `[초.밀리초]`는 부팅 후 경과 시간이야. airportd 로그의 `@[7.813]` 같은 값과 같은 기준이라 바로 비교할 수 있어.
ioreg에 `StartUptimeMs`(kext 시작), `FirstWriteUptimeMs`(컨트롤러에 처음 쓰기), `InitialResetUptimeMs`(리셋), `ShutdownResetUptimeMs`(마지막 리셋)도 남아.

## 라이브 HCI 테스트 (DIAG-5)

stage 4는 운영 펌웨어를 올린 뒤 컨트롤러를 끄지 않고 그대로 둔다. bluetoothd는 여전히 안 건드리고,
관리자 권한 `be211ctl`만 붙을 수 있다 (한 번에 하나).

부트 인자: `be211bt_stage=4 be211bt_dbgwifi=1 be211bt_delay=120`

부팅하고 2분쯤 지나 `ioreg -rlw0 -c BE211BluetoothDiag | grep -E '"DiagPhase"|"LiveMode"'`가
`"DiagPhase" = "live (sudo ./be211ctl test)"`, `"LiveMode" = Yes`를 보여주면 Actions zip을 푼 폴더에서:

```
chmod +x be211ctl
xattr -d com.apple.quarantine be211ctl 2>/dev/null
sudo ./be211ctl test
```

`test`는 kext가 라이브가 될 때까지 최대 5분 기다렸다가 순서대로 한다:
1. HCI 왕복 40번 (Read Local Version / Read Local Supported Commands 번갈아)
2. Read Local Supported Features (LE 지원 비트 확인)
3. HCI Reset → Read Local Version 다시
4. 이벤트 마스크, LE 이벤트 마스크, Inquiry Mode 설정
5. 클래식 Inquiry 약 5초
6. 패시브 LE 스캔 약 8초

끝나면 개수만 요약하고 (기기 주소는 출력하지 않음) `RESULT PASS`/`RESULT FAIL`을 찍은 뒤 kext에 정지를 보내서
컨트롤러를 리셋하고 놓는다. 테스트 중엔 잠자기를 막는다.

- `sudo ./be211ctl status`: 상태만 본다. 라이브 모드를 끝내지 않는다.
- `sudo ./be211ctl stop`: 바로 끝낸다.
- 라이브 모드는 `be211ctl test`가 끝날 때, `be211bt_live`초 동안 아무도 안 붙을 때, 잠자기·재시작·종료 직전에 끝난다.
- 결과는 `be211ctl` 출력 전체와 ioreg의 `DiagPhase`, `FirmwarePhase`, `LiveStopReason`, `HCIError`, `LiveRXDropped`, `LiveRXOversize`.
- 문제가 생기면 `be211bt_off=1`로 부팅.

## 라이선스

전송 코드는 jkbuha/BE201Bluetooth에서 온 GPL-2.0-or-later. 펌웨어는 Intel 라이선스(kext Resources에 LICENSE.intel 포함).
