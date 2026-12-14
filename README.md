# GNSS Recorder

Android Chrome에서 USB OTG로 연결한 u-blox F9P의 위치, 휴대폰 자체 위치, RTK 보정(RTCM) 원본을 함께 녹화해 파일로 받는 웹 페이지.

페이지: https://mia2583.github.io/gnss-recorder/

같은 기능의 **Android 앱**(`android/`)도 있다. 앱은 브라우저 제약이 없어 http 캐스터 · VRS(GGA 전송)에 바로 접속하고, 화면이 꺼져도 녹화가 계속된다.

## Android 앱

1. 휴대폰에서 https://github.com/mia2583/gnss-recorder/releases/download/android-latest/gnss-recorder.apk 를 받아 설치한다 (Chrome의 "알 수 없는 앱 설치" 허용 필요).
2. 앱에서 위치 · 알림 권한을 허용한다.
3. F9P를 OTG로 꽂고 **F9P 연결** → USB 권한 허용.
4. (선택) 캐스터 정보를 넣고 **보정 연결**. 처음에는 서울시 캐스터(`gnss.eseoul.go.kr:2101`, `SONP-RTCM32`, `seoul`/`seoul`)가 채워져 있다.
5. **녹화 시작** → **녹화 종료**. 파일은 녹화 중 바로 `내 파일 > 다운로드 > gnss-recorder`에 쓰인다 (형식은 아래 파일 표와 같다).
6. 휴대폰 원시 측정값을 같이 기록했으면, 녹화를 끝낸 뒤 앱이 그 녹화(원시 측정값 · 궤도 메시지 · RTCM)만으로 최종 위치를 계산해 보여 준다. 계산에 걸린 시간도 함께 나온다. **GT 위도, 경도**를 넣어 두면 GT와의 수평 오차와 휴대폰 칩셋 위치의 오차도 함께 나온다. 방법: GPS · Galileo · BeiDou · GLONASS 의사거리 + RTCM 의사거리 보정으로 epoch마다 위치를 구하고, 처음 1분을 버린 뒤 수평 기하 중앙값을 최종 위치로 쓴다.

`android/`가 바뀌어 `main`에 푸시되면 GitHub Actions가 APK를 빌드해 `android-latest` 릴리스를 바꾼다.
서명 키 비밀값(`KEYSTORE_B64`, `KEYSTORE_PASSWORD`)이 없으면 디버그 키로 서명되어, 업데이트할 때 기존 앱을 지우고 다시 설치해야 한다.

## 사용법

1. F9P를 OTG로 연결하고 Android **Chrome**에서 페이지를 연다.
2. **F9P 연결** → u-blox 장치를 고른다.
3. (선택) NTRIP 정보를 넣고 **보정 연결**. RTK 적용 / 미적용을 고른다.
4. **녹화 시작** → **녹화 종료** → 파일 버튼으로 내려받는다.

## 파일

| 파일 | 내용 |
| --- | --- |
| `f9p_<rtk\|nortk>_<시각>.csv` | F9P 위치 `t,lat,lon,accuracy,speed,heading` |
| `phone_<시각>.csv` | 휴대폰 위치 (같은 형식) |
| `raw_<시각>.txt` | (앱만) 휴대폰 GNSS 원시 측정값. GnssLogger `Raw` 열 형식이라 의사거리 · ADR(반송파 위상) · 도플러가 들어 있다 |
| `nav_<시각>.txt` | (앱만) 휴대폰이 받은 위성 궤도 메시지 원본 (GnssLogger `Nav` 형식). 기기가 지원할 때만 채워진다 |
| `rtcm_<시각>.rtcm` | NTRIP으로 받은 RTCM 원본 바이트 |
| `nmea_<시각>.nmea` | F9P NMEA 원본 (RTK 고정 여부 등 확인용) |

열 정의:

- `t`: epoch 초 (소수점 3자리). F9P는 RMC 시각, 휴대폰은 위치 timestamp
- `lat`, `lon`: 도 (WGS84)
- `accuracy`: m. F9P는 GST 위도·경도 표준편차의 DRMS, 휴대폰은 브라우저가 주는 accuracy
- `speed`: m/s, `heading`: 도 (북 기준 시계방향). 값이 없으면 빈 칸

## F9P 필요 설정

USB 출력에 NMEA **RMC · GST** (위치 · 속도 · 방향 · 정확도), **GGA** (화면 상태 표시)가 켜져 있어야 한다.
RTK 적용 시 USB 입력에 RTCM3가 켜져 있어야 한다.

## 제약 (웹 페이지)

- **NTRIP**: 브라우저는 https 주소이면서 CORS를 허용하는 캐스터에만 접속할 수 있다. 대부분의 캐스터(http, 2101 포트)는 직접 접속이 안 된다. GGA를 캐스터로 보내지 않으므로 VRS 마운트포인트는 동작하지 않는다.
- **RTK 미적용**: 보정 데이터를 F9P에 보내지 않을 뿐이다. 직전에 받은 보정이 F9P에 남아 있으면 잠시 RTK 상태가 유지될 수 있다.
- **화면**: 녹화 중 화면 꺼짐을 막지만, 다른 앱으로 넘어가거나 화면을 직접 끄면 Chrome이 페이지를 멈춰 그 사이 데이터가 빠진다.
- **휴대폰 위치**: 브라우저 위치 API 값이라 GPS 외 Wi-Fi·기지국 보정이 섞일 수 있다.

## 테스트

```
node --test                         # 웹 페이지 nmea.js
cd android && gradle test           # 앱 Nmea.java (GitHub Actions에서도 실행)
```
