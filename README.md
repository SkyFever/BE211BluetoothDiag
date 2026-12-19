# BE211BluetoothDiag

Intel BE211 PCIe 블루투스(8086:E476, Scorpius Peak)를 macOS 블루투스로 쓰게 하는 kext.
펌웨어를 올린 뒤 `/dev/cu.BLTH` 시리얼 포트를 열어서, macOS의 bluetoothd가 이 칩을 맥 내장 블루투스(BCM_4364B3, UART)로 알고 쓰게 한다.
Wi-Fi 쪽(8086:E440)은 건드리지 않는다. PLDR(_PRR)도 안 쓴다.

**빌드 8부터는 부트 인자가 필요 없다.** 부팅 후 약 5초 뒤:
ROM 버전 읽기 → IML 업로드/부팅 → DSBR → OP 펌웨어 업로드/부팅 → DDC 적용 → `/dev/cu.BLTH` 열기.
단계마다 결과를 ioreg 속성과 커널 로그(`BE211BTDiag:`)에 남긴다. 예전 진단 모드는 아래 부트 인자로 그대로 쓸 수 있다.
예전 부트 인자 `be211bt_stage=5 be211bt_dbgwifi=1 be211bt_delay=120 be211bt_chip=150`은 이제 빼도 된다 (넣어 둬도 같은 동작, 지연만 120초).

## 부트 인자 (전부 선택)

| 인자 | 뜻 |
|---|---|
| `be211bt_off=1` | 하드웨어 안 건드림 (PCI config만 덤프). 문제 생기면 이걸로 끄기 |
| `be211bt_delay=N` | 시작 지연 초 (빌드 8부터 기본 5, 최대 120) |
| `be211bt_dsbr=0xNN` | DSBR 값 강제. 기본은 NVRAM `UefiCnvCommonDSBR`를 직접 읽고, 없으면 0xB1 |
| `be211bt_force=0` | 시작 시 컨트롤러 상태를 모르면 리셋하지 않고 멈춤 (빌드 8부터 기본은 1 = 리셋하고 진행, Linux와 같음) |
| `be211bt_stage=N` | 어디까지 갈지. 0 = 레지스터만 읽음 (리셋·ROM 시작 없음, 컨트롤러에 아무것도 안 씀), 1 = ROM 버전만 읽고 끝, 2 = IML 올리고 DSBR까지, 3 = 운영 펌웨어까지 전부, 4 = 3까지 한 뒤 펌웨어를 켜 둔 채 `be211ctl`을 기다림 (DIAG-5), 5(빌드 8부터 기본) = 3까지 한 뒤 `/dev/cu.BLTH`로 bluetoothd에 넘김 (DIAG-6) |
| `be211bt_live=N` | stage 4에서 `be211ctl` 없이 기다릴 최대 초 (기본 600, 30~3600). 지나면 리셋하고 놓음 |
| `be211bt_vsc=1` | stage 5에서 브로드컴 전용 명령에 성공(기본) 대신 "모르는 명령"(0x01)으로 답함 |
| `be211bt_chip=N` | stage 5에서 0xfc79(Read Verbose Config) 답의 칩 ID 바이트 (DIAG-7부터 기본 150 = 0x96 = BCM_4364B3, 0~255). bluetoothd가 칩 종류를 고르는 값 |
| `be211bt_portlog=1` | PortLog에 모든 명령을 남김 (LE 스캔 반복 0x200b/0x200c와 0xfce9 포함). 기본은 이 반복 명령을 뺌 |
| `be211bt_lv=1` | stage 5에서 컨트롤러의 Read Local Version(0x1001) 답을 bluetoothd에 넘기기 전에 바꿈. 켜면 제조사가 기본 0x000f(Broadcom)로 바뀌고, 나머지는 아래 값을 줄 때만 바뀜 |
| `be211bt_mfr=N` | `be211bt_lv=1`일 때 제조사 ID (기본 0x000f = 15) |
| `be211bt_hciver=N` / `be211bt_hcirev=N` | HCI 버전(1바이트) / HCI revision(2바이트). 안 주면 컨트롤러 값 그대로 |
| `be211bt_lmpver=N` / `be211bt_subver=N` | LMP 버전(1바이트) / LMP subversion(2바이트). 안 주면 컨트롤러 값 그대로 |
| `be211bt_dbgwifi=0` | 펌웨어 디버그 출력을 호스트 버퍼로 받음. 빌드 8부터 기본은 1 = Wi-Fi 쪽으로 보내고 호스트 버퍼를 안 줌 (현재 Linux 기본값) |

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

## bluetoothd 연결 (DIAG-6)

bluetoothd(15.8.2)는 이 노트북에서 이미 UART 경로("H4BC")를 골라 `/dev/cu.BLTH`를 15초씩 기다리다 다시 시작한다. stage 5는 펌웨어를 올린 뒤 그 이름의 시리얼 포트를 만들어 bluetoothd가 컨트롤러를 쓰게 한다.

- bluetoothd가 보내는 H4 바이트를 프레임으로 잘라 컨트롤러로 보내고, 컨트롤러 패킷은 H4 바이트로 돌려준다.
- 브로드컴 전용 명령(0xfcXX)은 인텔 컨트롤러로 절대 안 보낸다. 인텔에선 같은 번호가 다른 명령이라서(0xfc01 = 인텔 리셋, 브로드컴 주소 쓰기) kext가 직접 성공으로 답한다.
- 명령마다 번호·길이, 응답 상태, 보드레이트 변경, 열기·닫기를 `PortLog`에 남긴다. 일반 명령의 파라미터는 안 남기고, 주소일 수 있는 것(0xfc01, 6바이트짜리)은 가린다.
- 이번 단계 목표는 "bluetoothd가 뭘 보내고 어디서 멈추는지" 보는 것. 블루투스가 바로 켜지면 덤.
- DIAG-6b: 브로드컴 명령 답에 bluetoothd 파서가 읽는 길이만큼 리턴 값을 붙인다 (0xfc79 6바이트, 0xfcfe 3바이트 `<타입> 01 02`, 나머지 4바이트). `PortLog`의 `returns ...`가 실제로 돌려준 바이트.
- DIAG-6c: 0x1001 답을 `PortLog`에 `version: hci .. rev .. lmp .. mfr .. subver ..`로 남긴다 (주소 없음). `be211bt_lv=1`이면 바로 아래 `sent as: ...` 줄이 bluetoothd에 실제로 넘긴 값. `PortLocalVersionRewrite`가 1이면 바꾸기가 켜진 것.
- DIAG-7: 칩 ID 기본값 150이라 `be211bt_chip` 없이도 BCM_4364B3로 켜짐. 포트 타이머를 커널 높은 우선순위로 돌리고, 카운터는 포트 잠금 밖에서 올림. PortLog는 스캔 반복을 빼고 `acl tx gap N ms` (블루투스로 보내는 음악 흐름이 100 ms 넘게 멈춘 순간), `disconnected, reason`, `flush occurred`를 남김. 새 카운터: `PortACLBuffers`(칩 ACL 버퍼 수), `PortACLInControllerMax`, `PortACLCreditFull`(칩 버퍼가 꽉 찬 횟수), `PortCompletedPackets`, `PortACLGaps40ms`/`PortACLGaps100ms`/`PortACLGapMaxMs`.
- 빌드 8: 부트 인자 없이 포트 모드로 켜짐 (기본 stage 5, dbgwifi 1, 지연 5초, chip 150, 상태를 모르는 컨트롤러는 리셋). `acl tx gap` 줄 끝에 `waited in port N ms: port/bluetoothd`가 붙음. `port`면 우리 포트가 20 ms 넘게 붙잡고 있었던 것, `bluetoothd`면 bluetoothd가 그동안 아무것도 안 보낸 것. 카운터 `PortACLGapsBluetoothd`, `PortACLGapsPort`, `PortACLPortWaitMaxMs`.

미리 확인 (지금 부팅에서 해도 됨, kext 의존성 버전):

```
plutil -p /System/Library/Extensions/IOSerialFamily.kext/Contents/Info.plist | grep -E "CFBundleVersion|OSBundleCompatibleVersion"
```

`OSBundleCompatibleVersion`이 1.0.4 이하면 그대로 된다.

부트 인자: `be211bt_stage=5 be211bt_dbgwifi=1 be211bt_delay=120` (`be211ctl`은 이번엔 필요 없음)

부팅 후 2분쯤 지나서:

```
ls -l /dev/cu.BLTH
ioreg -lw0 -c BE211BluetoothDiag | grep -E '"(DiagPhase|FirmwarePhase|PortState|PortOpenCount|PortBaudRate|PortTX[A-Za-z]*|PortRX[A-Za-z]*|PortVendorAnswered|PortBadTXByteCount|PortBusyWaits|PortCommandSummary|PortEventSummary|PortUnknownSerialEvents|HCIError|LiveStopReason)"'
ioreg -lw0 -c BE211BluetoothDiag | grep '"PortLog"' | perl -pe 's/","/"\n"/g'
log show --last 10m --predicate 'process == "bluetoothd"' | grep -iE "transport|uart|H4|BLTH|baud|patch|firmware|chip|error|fail" | tail -n 80
system_profiler SPBluetoothDataType | grep -iE "state|chipset|firmware|transport|vendor" | head
```

- 잘 되는 모습: `DiagPhase` = `port (/dev/cu.BLTH for bluetoothd)`, `PortState` = `open`, `PortLog`에 `port opened` 다음 `cmd 0x0c03 ... -> controller`, `<- complete 0x0c03 status 0x00` 같은 줄이 이어짐.
- `PortOpenCount`가 31초마다 계속 늘고 `PortState`가 열렸다 닫혔다 하면 bluetoothd가 초기화 중에 포기하는 것. 그때 `PortLog`의 마지막 줄들과 bluetoothd 로그가 다음 단계의 단서.
- `PortBadTXByteCount`가 0이 아니면 bluetoothd가 순수 H4가 아닌 틀(H4BC 고유 형식)을 쓰는 것. `PortBadTXBytes`를 붙여 주면 된다.
- 결과 붙일 때 블루투스 주소가 보이는 줄은 빼기 (`system_profiler`의 Address 줄 등). kext 쪽 출력엔 주소가 없다.
- 끝내기: `sudo ./be211ctl stop` (컨트롤러 리셋 후 포트 사라짐) 또는 재부팅. 잠자기 후엔 포트가 사라지니 재부팅해야 다시 생긴다.
- 문제가 생기면 `be211bt_off=1`로 부팅.

## 라이선스

전송 코드는 jkbuha/BE201Bluetooth에서 온 GPL-2.0-or-later. 펌웨어는 Intel 라이선스(kext Resources에 LICENSE.intel 포함).
