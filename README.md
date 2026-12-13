# ADAS LKAS / FCW / CSW

MATLAB 기반 ADAS 경고 기능 분석 프로젝트입니다.

## 구현 기능

- LKAS 차선 이탈 경고
- FCW 전방 충돌 위험 경고
- CSW 커브 감속 부족 경고
- DDS 운전자 점수 계산
- 10ms 기준 신호 분석
- 경고 이벤트 병합 및 중복 제거

## 실행 방법

`CSW_LKAS_fixed.m`를 MATLAB에서 실행합니다.

실행에는 별도의 테스트 데이터 파일이 필요합니다.

```matlab
load('testset1.mat')