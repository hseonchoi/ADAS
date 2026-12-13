% 수정 범위: CSW 입력 유효성/기준 속도 구간 결측 + LKAS-002 1초 경고 이벤트 병합. FCW/DDS 산식은 변경하지 않음.
%% MAT 파일 자동길이 ADAS + LKAS + CSW + FCW + DDS (100점 / 10ms 판단/실차 로그/GUI)
% 검정 차량 = 녹화된 실차 기준. 가상 조향 모델은 내부 계산에만 사용하고 차량 표시는 하지 않습니다.
% 조향 토크 +/-3은 실제 Nm 입력이 아닌 교육용 제어 요청값입니다.
% LKAS / CSW / FCW 판단은 10ms 기준, GUI만 적은 프레임으로 갱신합니다.
% FCW 검증 Figure 5, 운전자 점수 Figure 6; 기존 Figure 1/3/4 유지, Figure 2 미사용.
% FCW 시험용 신호 미수신 주입은 enableFCWTestInjection=true일 때만 적용됩니다.
clearvars
close all
clc

load('testset1.mat');   % <<< 이 줄의 파일명만 수정

c0_l = LaneMarkPosition_Lh_ME;
c1_l = LaneMarkHeadAngle_Lh_ME;
c2_l = LaneMarkModelA_Lh_ME;
c3_l = LaneMarkModelDerivA_Lh_ME;
qual_l = LaneMarkQuality_Lh_ME;
vr_l = LaneMarkViewRange_Lh_ME;

c0_r = LaneMarkPosition_Rh_ME;
c1_r = LaneMarkHeadAngle_Rh_ME;
c2_r = LaneMarkModelA_Rh_ME;
c3_r = LaneMarkModelDerivA_Rh_ME;
qual_r = LaneMarkQuality_Rh_ME;
vr_r = LaneMarkViewRange_Rh_ME;

x_temp = 0:0.25:120;    % 화면용 차선 샘플 간격만 줄여 렌더링 최적화
x_temp_back = -120:0.1:0;

i_start     = 1;    % 선택한 파일의 첫 샘플부터 자동 분석
i_step      = 6;        % 그래프용 다운샘플 간격. 10ms LKAS 판단에는 영향 없음.
frame_delay = 0.005;  % 각 프레임 최소 대기시간. drawnow와 함께 움직임 표시
maxPlayFrames = 2200;  % 화면에 그릴 프레임 수. LKAS 10ms 판단은 그대로 유지
runPlayback = true;     % 반드시 true여야 Figure 1에서 애니메이션 실행
gpsFollow = false;     % false(기본): 전체 GPS 지도 고정 / true: 차량 주변 추적
gpsMapPadRatio = 0.10; % 전체 지도 가장자리 여백 (10%; 커질수록 더 멀리 보임)
gpsViewSeconds = 30;   % 추적 모드(true)에서 축 갱신 간격 및 전방 표시 시간(s)
gpsFollowMarginM = 250; % 추적 모드(true)에서 차량 경로 주변 여백(m)
Ts          = 0.01;

%% 데이터 길이 자동 산정: 모든 기능이 공유하는 유효 샘플의 교집합
% 입력마다 수집 길이가 달라질 수 있으므로 가장 짧은 필수 신호를 기준으로 합니다.
dataLengths = [ ...
    numel(Time), numel(LaneMarkPosition_Lh_ME), numel(LaneMarkHeadAngle_Lh_ME), numel(LaneMarkModelA_Lh_ME), ...
    numel(LaneMarkModelDerivA_Lh_ME), numel(LaneMarkQuality_Lh_ME), numel(LaneMarkViewRange_Lh_ME), numel(LaneMarkPosition_Rh_ME), ...
    numel(LaneMarkHeadAngle_Rh_ME), numel(LaneMarkModelA_Rh_ME), numel(LaneMarkModelDerivA_Rh_ME), numel(LaneMarkQuality_Rh_ME), ...
    numel(LaneMarkViewRange_Rh_ME), numel(SAS_Angle), numel(CAN_TX_VEHICLE_SPEED_CALC), numel(CAN_TX_YAW_RATE_CALC), ...
    numel(CF_Gway_TurnSigLh), numel(CF_Gway_TurnSigRh), numel(SF_Dst_TGT_AEB), numel(SF_Vel_TGT_AEB), ...
    numel(SF_Acl_TGT_AEB), numel(SF_Lps_TGT_AEB), numel(SF_AliveA_TGT_AEB), numel(SF_AliveB_TGT_AEB), ...
    numel(FCW_Status), numel(PosX01), numel(PosX02), numel(PosX03), ...
    numel(PosX04), numel(PosX05), numel(PosX06), numel(PosX07), ...
    numel(PosX08), numel(PosY01), numel(PosY02), numel(PosY03), ...
    numel(PosY04), numel(PosY05), numel(PosY06), numel(PosY07), ...
    numel(PosY08), numel(CurRoad_Class), numel(NextWarn_Type), numel(NextWarn_Spd), ...
    numel(NextWarn_Dist) ];
N = min(dataLengths);
if N < 2
    error('선택한 데이터의 공통 샘플 수가 %d개여서 분석할 수 없습니다.', N);
end

% 중요: testset2는 GPS/Speed2D/AccelLateral가 24,301개인 반면
% 카메라 차선/주변 차량/CAN/Time은 약 208,000개다.
% 짧은 GPS 신호 때문에 LKAS/FCW/CSW를 243초 지점에서 잘라서는 안 된다.
% 실제 GPS가 없는 후반부에는 위치를 추측하지 않고 NaN으로 명확하게 표시한다.
gpsOriginalN = min(numel(PosLat),numel(PosLon));
PosLat = double(PosLat(:));
PosLon = double(PosLon(:));
if numel(PosLat) < N, PosLat(end+1:N,1) = NaN; end
if numel(PosLon) < N, PosLon(end+1:N,1) = NaN; end
PosLat = PosLat(1:N);
PosLon = PosLon(1:N);
if gpsOriginalN < N
    fprintf('[DATA] GPS %d/%d샘플: GPS 미기록 구간에서는 검은 GPS 마커를 숨깁니다.\n',gpsOriginalN,N);
end

% FCW의 차속은 기본적으로 Speed2D를 쓰되, 길이가 부족하면
% 동일한 10ms 축의 CAN 계산 차속(m/s)을 대체 신호로 선택한다.
if numel(Speed2D) < N
    fprintf('[DATA] Speed2D %d/%d샘플: FCW 차속에 CAN_TX_VEHICLE_SPEED_CALC를 사용합니다.\n',numel(Speed2D),N);
    Speed2D = double(CAN_TX_VEHICLE_SPEED_CALC(1:N));
else
    Speed2D = double(Speed2D(1:N));
end
Speed2D = Speed2D(:);

% CSW의 횡가속도도 길이가 짧으면 CAN LAT_ACCEL 신호를 사용한다.
% 원본 AccelLateral과는 측정원/축 부호가 다를 수 있어 별도 검증이 필요하다.
if numel(AccelLateral) < N
    if exist('LAT_ACCEL','var') && numel(LAT_ACCEL) >= N
        fprintf('[DATA] AccelLateral %d/%d샘플: CSW에 CAN LAT_ACCEL을 사용합니다(센서 차이 확인 필요).\n',numel(AccelLateral),N);
        AccelLateral = double(LAT_ACCEL(1:N));
    else
        fprintf('[DATA] AccelLateral %d/%d샘플: 데이터 부족 부분은 NaN으로 무효 처리합니다.\n',numel(AccelLateral),N);
        AccelLateral = [double(AccelLateral(:));nan(N-numel(AccelLateral),1)];
    end
else
    AccelLateral = double(AccelLateral(1:N));
end
AccelLateral = AccelLateral(:);

i_start = 1;
i_end = N;
idx = find(isfinite(PosLat) & isfinite(PosLon) & ...
           PosLat ~= 0 & PosLon ~= 0, 1, 'first');
if isempty(idx)
    % GPS가 완전히 비어 있더라도 차선/주변 차량과 ADAS 검증은 계속 수행한다.
    idx = 1;
    fprintf('[DATA] 유효 GPS가 없습니다. GPS 화면만 비워 두고 나머지 모듈은 실행합니다.\n');
end

% 객체 좌표도 N개까지만 결합하여 MAT 파일별 길이 차이를 허용
PosX = [reshape(PosX01(1:N),[],1) reshape(PosX02(1:N),[],1) ...
        reshape(PosX03(1:N),[],1) reshape(PosX04(1:N),[],1) ...
        reshape(PosX05(1:N),[],1) reshape(PosX06(1:N),[],1) ...
        reshape(PosX07(1:N),[],1) reshape(PosX08(1:N),[],1)];
PosY = [reshape(PosY01(1:N),[],1) reshape(PosY02(1:N),[],1) ...
        reshape(PosY03(1:N),[],1) reshape(PosY04(1:N),[],1) ...
        reshape(PosY05(1:N),[],1) reshape(PosY06(1:N),[],1) ...
        reshape(PosY07(1:N),[],1) reshape(PosY08(1:N),[],1)];
nTgt = size(PosX,2);

% 첫 유효 차선이 들어오는 시점부터 재생해 초반의 긴 빈 화면을 건너뛴다.
% testset1: 약 640초 / testset2: 약 284초 / testset3: 약 9초.
% 조기 검출 자료가 없는 경우에만 1번 샘플부터 시작한다.
laneBoot = (qual_l(1:N) >= 2) & (qual_r(1:N) >= 2) & ...
           isfinite(c0_l(1:N)) & isfinite(c0_r(1:N)) & ...
           (c0_l(1:N) < c0_r(1:N));
firstLane = find(laneBoot,1,'first');
if ~isempty(firstLane)
    i_start = firstLane;
    fprintf('[DATA] 최초 유효 차선: %d번째 샘플 (%.2f초)부터 재생\n',i_start,Time(i_start));
else
    fprintf('[DATA] 양쪽 Quality>=2인 차선이 없어 처음부터 재생합니다.\n');
end

veh_L = 4.5;
veh_W = 2;      % 시각화 기준 폭. 실제 차량 폭 확인 후 수정 필요.
vx = [-veh_L/2 veh_L/2 veh_L/2 -veh_L/2];
vy = [-veh_W/2 -veh_W/2 veh_W/2 veh_W/2];

fprintf('[ADAS] 공통 데이터 길이 N=%d개, 총 %.2f초 (%.2f ~ %.2fs)\n', ...
    N, double(Time(i_end)-Time(i_start)), Time(i_start), Time(i_end));
playStep = max(i_step, ceil((i_end-i_start+1)/maxPlayFrames));
fprintf('[LKAS] 구간 %.2f ~ %.2f s / %.0f개 샘플 / GUI %d샘플 간격\n', ...
    Time(i_start), Time(i_end), i_end-i_start+1, playStep);

% 속도가 0에 가까울 때 0/0 방지
c2_radar = zeros(N,1);
v = CAN_TX_VEHICLE_SPEED_CALC(1:N);
useV = isfinite(v) & abs(v) > 0.5;
yaw = CAN_TX_YAW_RATE_CALC(1:N);
c2_radar(useV) = (yaw(useV)*pi/180)./(2*v(useV));

%% 운전자 점수: DDS-001~005 확정 기준으로 아래 CSW 계산 뒤 통합 산출
score = nan(N,1);  % 초기화: CSW 및 FCW 계산 후 100점에서 시작

%% LKAS 설계 파라미터 (근거 확정 필요: 프로젝트 초기값)
LKAS_warnLow    = 0.20;  % 100 km/h 미만 경고 여유 거리 (m)
LKAS_warnHigh   = 0.30;  % 100 km/h 이상 경고 여유 거리 (m)
LKAS_torqueDist = 0.10;  % 조향 요청 시작 여유 거리 (m)
LKAS_centerTol  = 0.10;  % 조향 요청 종료용 차로 중심 오차 (m): 임시값
LKAS_torqueAmp  = 3;     % 조향 요청 크기(단위 미확정). +: 오른쪽, -: 왼쪽
LKAS_turnHold   = 0.50;  % 방향지시등 점멸 중 OFF 구간 유지시간 (s): 임시값
LKAS_rmsLimit   = 1.2;   % 조향 흔들림 RMS 기준 (deg)

% 10ms 원본 샘플에서 판단할 결과 저장
LKAS_valid       = false(N,1);
LKAS_warningL    = false(N,1);
LKAS_warningR    = false(N,1);
LKAS_sensorWarn  = false(N,1);
LKAS_torqueReq   = zeros(N,1);
LKAS_dL          = nan(N,1);
LKAS_dR          = nan(N,1);
LKAS_centerErr   = nan(N,1);
LKAS_warnDist    = nan(N,1);
LKAS_turnLeft    = false(N,1);
LKAS_turnRight   = false(N,1);
LKAS_warnMergeSec = 1.00; % LKAS-002: 같은 방향 경고가 1초 이내 재발생하면 이벤트 횟수만 병합
% 실제 경고 ON/OFF 신호는 유지하고, 별도의 병합 이벤트에서만 횟수를 계산합니다.

% 카메라 기준점이 차체 중심과 다르면 횡방향 카메라 오프셋 보정 필요
LKAS_valid = (qual_l(1:N) >= 2) & (qual_r(1:N) >= 2) ...
             & isfinite(c0_l(1:N)) & isfinite(c0_r(1:N)) ...
             & isfinite(CAN_TX_VEHICLE_SPEED_CALC(1:N)) ...
             & (CAN_TX_VEHICLE_SPEED_CALC(1:N) >= 0) ...
             & (c0_l(1:N) < c0_r(1:N));
LKAS_dL(LKAS_valid) = -c0_l(LKAS_valid) - veh_W/2;
LKAS_dR(LKAS_valid) =  c0_r(LKAS_valid) - veh_W/2;
LKAS_centerErr(LKAS_valid) = (c0_l(LKAS_valid) + c0_r(LKAS_valid))/2;
LKAS_sensorWarn = ~LKAS_valid;

% CAN_TX_VEHICLE_SPEED_CALC는 m/s (실차 휠 속도와 대조), km/h로 변환
LKAS_speedKmh = double(CAN_TX_VEHICLE_SPEED_CALC(1:N))*3.6;
LKAS_warnDist(:) = LKAS_warnLow;
LKAS_warnDist(LKAS_speedKmh >= 100) = LKAS_warnHigh;

% 방향지시등: 마지막 ON 이후 0.5초 유지. 반복문 대신 벡터 연산 사용.
% 마지막 ON 인덱스 cummax (처음 ON 전은 0)
sampleIdx = (1:N)';
sigLeft  = CF_Gway_TurnSigLh(1:N) > 0;
sigRight = CF_Gway_TurnSigRh(1:N) > 0;
lastTurnLeftIdx  = cummax(sampleIdx .* sigLeft(:));
lastTurnRightIdx = cummax(sampleIdx .* sigRight(:));
turnHoldSamples = round(LKAS_turnHold/Ts);
LKAS_turnLeft  = lastTurnLeftIdx > 0  & (sampleIdx-lastTurnLeftIdx  <= turnHoldSamples);
LKAS_turnRight = lastTurnRightIdx > 0 & (sampleIdx-lastTurnRightIdx <= turnHoldSamples);
fprintf('[LKAS 2/5] 차선 유효성/거리/방향지시등 계산 완료 (유효 %.1f%%)\n', ...
    100*mean(LKAS_valid(i_start:i_end)));

% LKAS-002 경고 + LKAS-004 중심 방향 조향 요청 (차량 모델 없이 요청만 계산)
LKAS_steerDir = 0; % +1: 오른쪽으로, -1: 왼쪽으로, 0: 요청 없음
for k = i_start:i_end
    if ~LKAS_valid(k)
        LKAS_steerDir = 0; % LKAS-005: 인식 실패 -> 조향 요청 즉시 0
        continue
    end

    % 방향지시등이 꺼져 있고 차선에 접근하면 경고
    % 좌측 또는 우측 신호가 활성일 때, 같은 방향만 억제
    LKAS_warningL(k) = (LKAS_dL(k) <= LKAS_warnDist(k)) && ~LKAS_turnLeft(k);
    LKAS_warningR(k) = (LKAS_dR(k) <= LKAS_warnDist(k)) && ~LKAS_turnRight(k);

    % 이미 작동 중이면 중심에 가까워질 때까지 요청 유지
    if LKAS_steerDir ~= 0
        if abs(LKAS_centerErr(k)) <= LKAS_centerTol ...
                || (LKAS_steerDir == 1 && LKAS_turnLeft(k)) ...
                || (LKAS_steerDir == -1 && LKAS_turnRight(k))
            LKAS_steerDir = 0;
        end
    end

    % 조향 요청 시작: 해당 차선 경계 0.1m 이하에서 차로 중심 방향
    if LKAS_steerDir == 0 && abs(LKAS_centerErr(k)) > LKAS_centerTol
        reqL = (LKAS_dL(k) <= LKAS_torqueDist) && ~LKAS_turnLeft(k);
        reqR = (LKAS_dR(k) <= LKAS_torqueDist) && ~LKAS_turnRight(k);
        if reqL && (~reqR || LKAS_dL(k) < LKAS_dR(k))
            LKAS_steerDir = 1;  % 왼쪽 경계 접근 -> 오른쪽 조향 요청
        elseif reqR
            LKAS_steerDir = -1; % 오른쪽 경계 접근 -> 왼쪽 조향 요청
        end
    end
    LKAS_torqueReq(k) = LKAS_torqueAmp*LKAS_steerDir;
end
fprintf('[LKAS 3/5] 실차 로그 기준 경고/조향 요청 계산 완료\n');

%% LKAS 폐루프 차량 반응 모델 (교육용 근사 시뮬레이션)
% 핵심: 기존 기록 차량은 바꾸지 않고, 이 차량에 대한 모델의 횡방향 상대 이동량을 추정.
% 조향 토크 요청은 기본 +/-3 고정 명령으로 사용. 3이라는 값의 Nm 단위는 미확인.
% torque -> 조향각 변환은 임의 가정이므로 실제 차량 거동 검증에는 사용 불가.
% 센서 유효 구간에서 현재 모델 차량의 여유 거리/중심 오차로 다시 제어 요청을 계산함.
% simYaw: 기록 차량 진행방향에 대한 시뮬레이션 차량의 추가 헤딩 편차(rad)
% simY: 기록 차량 위치를 기준으로 시뮬레이션 차량이 왼쪽(+)으로 움직인 양(m)
% 자전거 모델(조향각 -> 요레이트 -> 횡방향 이동)의 단순화된 상대 운동.

LKAS_simWheelbase = 2.70;  % 가정한 축거(m) -- 실제 차량 제원으로 수정
LKAS_simMaxLatAcc = 1.50;  % 토크 절댓값 3에서 목표 횡가속도 상한(m/s^2), 가정
LKAS_simSteerTau  = 0.20;  % 조향각 응답 시정수(s), 가정
LKAS_simYawDamp   = 1.50;  % 로그 기준 헤딩 편차 안정화 근사(1/s), 가정
LKAS_simKp        = 8.00;  % 차로 중심 편차 -> 토크 요청 비례이득(임시)
LKAS_simKd        = 100.0;  % 헤딩 편차 -> 토크 요청 감쇠이득(임시)
LKAS_simFixedTorque = true;  % true: +/-3 고정 요청 / false: 최대 +/-3 연속 요청
LKAS_simHeadTol   = 0.50*pi/180;  % 종료 시 헤딩 편차 허용값 0.5deg, 가정
LKAS_simResetGap  = round(0.50/Ts); % 품질 유효하지 않은 상태가 0.5초 지속되면 새 구간 시작

LKAS_logTorqueReq = LKAS_torqueReq;   % 기존 로그 기반 요청은 비교용으로 보존
LKAS_torqueReq   = zeros(N,1);        % 실제 모델에 입력할 피드백 토크 요청
LKAS_simY        = nan(N,1);          % 원래 실차 차량 대비 모델 차량의 좌우 이동량(m)
LKAS_simYaw      = nan(N,1);          % 추가 헤딩 편차(rad)
LKAS_simCenterErr= nan(N,1);          % 모델 차량의 차로 중심 오차(m)
LKAS_simDL       = nan(N,1);          % 모델 차량 왼쪽 여유 거리(m)
LKAS_simDR       = nan(N,1);          % 모델 차량 오른쪽 여유 거리(m)
LKAS_simActive   = false(N,1);
LKAS_simWarningL = false(N,1);
LKAS_simWarningR = false(N,1);
LKAS_simReset    = false(N,1);

simY = 0;
simYaw = 0;
simRoadWheel = 0;
simActive = false;
simInvalidCount = 0;
simNeedReset = false;

for k = i_start:i_end
    if ~LKAS_valid(k)
        simInvalidCount = simInvalidCount + 1;
        simActive = false;
        torqueCmd = 0;
        if simInvalidCount >= LKAS_simResetGap
            simNeedReset = true;
        end
    else
        if simNeedReset
            % 카메라 좌표와 실제 차량 경로가 바뀐 긴 무효 구간에서는
            % 모델의 누적 오프셋을 유지할 근거가 없으므로 새 주행 에피소드 시작
            simY = 0;
            simYaw = 0;
            simRoadWheel = 0;
            simActive = false;
            LKAS_simReset(k) = true;
        end
        simNeedReset = false;
        simInvalidCount = 0;

        % 차로 좌측이 시각화 y 양수, 차량의 왼쪽 이동이 simY 양수
        simDL = LKAS_dL(k) - simY;
        simDR = LKAS_dR(k) + simY;
        simErr = LKAS_centerErr(k) + simY;

        LKAS_simY(k) = simY;
        LKAS_simYaw(k) = simYaw;
        LKAS_simDL(k) = simDL;
        LKAS_simDR(k) = simDR;
        LKAS_simCenterErr(k) = simErr;
        LKAS_simWarningL(k) = (simDL <= LKAS_warnDist(k)) && ~LKAS_turnLeft(k);
        LKAS_simWarningR(k) = (simDR <= LKAS_warnDist(k)) && ~LKAS_turnRight(k);

        if simActive
            % 차로 중심과 헤딩이 둘 다 안정되면 개입 종료
            if (abs(simErr) <= LKAS_centerTol && abs(simYaw) <= LKAS_simHeadTol) ...
                 || (simErr > 0 && LKAS_turnLeft(k)) ...
                 || (simErr < 0 && LKAS_turnRight(k))
                simActive = false;
            end
        end

        % 차선에 다가갈 때 최초 개입: 왼쪽 접근이면 오른쪽, 오른쪽 접근이면 왼쪽
        if ~simActive && abs(simErr) > LKAS_centerTol
            if (simDL <= LKAS_torqueDist && simErr > 0 && ~LKAS_turnLeft(k)) ...
               || (simDR <= LKAS_torqueDist && simErr < 0 && ~LKAS_turnRight(k))
                simActive = true;
            end
        end

        if simActive
            % 양수 토크: 오른쪽 조향, 음수 토크: 왼쪽 조향
            % 진행 중 헤딩 편차가 커지면 반대 토크로 자연스럽게 감쇠.
            torqueRaw = LKAS_simKp*simErr + LKAS_simKd*simYaw;
            if LKAS_simFixedTorque
                % 요구사항 '조향 보조토크 3'에 맞춘 이산 명령
                torqueCmd = LKAS_torqueAmp*sign(torqueRaw);
            else
                % 비교용: 최대 절댓값 3의 연속 명령
                torqueCmd = max(-LKAS_torqueAmp, min(LKAS_torqueAmp, torqueRaw));
            end
        else
            torqueCmd = 0;
        end
    end

    LKAS_torqueReq(k) = torqueCmd;
    LKAS_simActive(k) = simActive;
    if k>i_start && mod(k-i_start,40000)==0
        fprintf('  - 차량 모델 %.0f%% 처리됨\n', 100*(k-i_start)/(i_end-i_start));
    end

    % 모델 차량의 동역학 업데이트 (10ms)
    speedMS = max(0, double(CAN_TX_VEHICLE_SPEED_CALC(k)));
    % 고속에서 같은 조향각이 지나친 횡가속도를 만들지 않도록 상한 반영
    speedForSteer = max(speedMS, 5.0);
    wheelTarget = -atan(LKAS_simMaxLatAcc*LKAS_simWheelbase / ...
                        (speedForSteer^2)) * (torqueCmd/LKAS_torqueAmp);
    simRoadWheel = simRoadWheel + ...
                   (wheelTarget-simRoadWheel)*min(1,Ts/LKAS_simSteerTau);
    simYaw = simYaw + Ts*((speedMS/LKAS_simWheelbase)*tan(simRoadWheel) ...
                             - LKAS_simYawDamp*simYaw);
    simY = simY + Ts*speedMS*sin(simYaw);
end
fprintf('[LKAS 4/5] 가상 차량 조향 모델 계산 완료\n');

% 경고/차선 여유 거리 비교: 원본 신호(LKAS_dL/dR)와 모델 반응(LKAS_simDL/DR)
% 주의: 추정한 모델 차량의 위치는 원본 GPS나 카메라 c0를 덮어쓰지 않습니다.

%% LKAS-003 횡방향 평가: 조향각 0.5~3Hz 대역 2초 RMS
% MATLAB Signal Processing Toolbox가 있으면 정확한 Butterworth 대역통과 사용
% 없으면 기본 MATLAB filter()로 2차 대역통과 근사
Fs = 1/Ts;
if exist('butter','file') == 2
    [bBP,aBP] = butter(2,[0.5 3]/(Fs/2),'bandpass');
else
    f0 = sqrt(0.5*3);
    Q = f0/(3-0.5);
    w0 = 2*pi*f0/Fs;
    alpha = sin(w0)/(2*Q);
    bBP = [alpha 0 -alpha]/(1+alpha);
    aBP = [1 -2*cos(w0)/(1+alpha) (1-alpha)/(1+alpha)];
end
% LKAS-003: 0도를 조향 기준으로 삼지 않고, 0.5~3Hz의 흔들림 성분만 추출.
% SAS_Angle은 실차 로그 값이며 가상 LKAS의 조향 결과는 아니다.
sasValue = double(SAS_Angle(1:N));
sasValue = sasValue(:);
sasFinite = isfinite(sasValue);
if any(~sasFinite)
    % 필터의 NaN 전파 방지: 결측은 직전 관측값으로 임시 채우되,
    % 결측이 포함된 2초 창은 아래 유효성 판정에서 완전히 제외한다.
    firstSas = find(sasFinite,1,'first');
    if isempty(firstSas)
        sasValue(:) = 0;
    else
        sasValue(1:firstSas-1) = sasValue(firstSas);
        for kk = firstSas+1:N
            if ~sasFinite(kk), sasValue(kk) = sasValue(kk-1); end
        end
    end
end
LKAS_steerBP = filter(bBP,aBP,sasValue);
LKAS_rmsWin = round(2/Ts);
LKAS_steerRMS = sqrt(movmean(LKAS_steerBP.^2,[LKAS_rmsWin-1 0]));
LKAS_steerRMS(1:min(LKAS_rmsWin-1,N)) = NaN;
% 원래 코드는 LKAS_valid(Quality>=2)일 때만 RMS 판정했지만,
% 요구사항은 '주행 중 조향각'이므로 차선 Quality와 독립적으로 평가한다.
LKAS_moving = isfinite(LKAS_speedKmh(:)) & (LKAS_speedKmh(:) > 0);
LKAS_rmsEligible = (movsum(double(sasFinite),[LKAS_rmsWin-1 0]) == LKAS_rmsWin) ...
                   & (movsum(double(LKAS_moving),[LKAS_rmsWin-1 0]) == LKAS_rmsWin) ...
                   & isfinite(LKAS_steerRMS);
LKAS_rmsOver = LKAS_rmsEligible & (LKAS_steerRMS > LKAS_rmsLimit);
LKAS_rmsVisible = LKAS_steerRMS;
LKAS_rmsVisible(~LKAS_rmsEligible) = NaN;

%% FCW 기능 통합: 원본 FCW 자료의 THW/TTC/위험도/검증 규칙 보존
% FCW는 Speed2D(m/s), 퓨전 타깃 데이터를 사용. LKAS/CSW용 차속은 수정하지 않음.
% 중요: 시험용 이상 신호 주입은 오직 FCW 내부 복사본에만 적용.
% 원본 파일의 시험 주입: 66800(80ms alive), 72500(150ms alive),
%                     75000(1000ms speed NaN), 77200(200ms alive).
enableFCWTestInjection = false;  % true: 신호 미수신 인위 주입 테스트
fv_inj = [66800 80 1; 72500 150 1; 75000 1000 2; 77200 200 1];

fcw_N      = N;
fcw_speed  = double(Speed2D(1:N)); fcw_speed = fcw_speed(:);
fcw_dist   = double(SF_Dst_TGT_AEB(1:N)); fcw_dist = fcw_dist(:);
fcw_spd    = double(SF_Vel_TGT_AEB(1:N)); fcw_spd = fcw_spd(:);
fcw_aeb    = double(SF_Acl_TGT_AEB(1:N)); fcw_aeb = fcw_aeb(:);
fcw_latPos = double(SF_Lps_TGT_AEB(1:N)); fcw_latPos = fcw_latPos(:);
fcw_ali_a  = double(SF_AliveA_TGT_AEB(1:N)); fcw_ali_a = fcw_ali_a(:);
fcw_ali_b  = double(SF_AliveB_TGT_AEB(1:N)); fcw_ali_b = fcw_ali_b(:);
fcw_prodStatus = double(FCW_Status(1:N)); fcw_prodStatus = fcw_prodStatus(:);

if enableFCWTestInjection
    fv_ch = find(diff(fcw_ali_a) ~= 0) + 1;
    for fv_r = 1:size(fv_inj,1)
        fv_n = round(fv_inj(fv_r,2)/1000/Ts);
        if fv_inj(fv_r,3) == 1
            fv_i0 = fv_ch(find(fv_ch >= fv_inj(fv_r,1),1,'first'));
            if ~isempty(fv_i0)
                fv_i1 = min(N,fv_i0+fv_n-1);
                fcw_ali_a(fv_i0:fv_i1) = fcw_ali_a(fv_i0);
            end
        else
            fv_i0 = fv_inj(fv_r,1);
            fv_i1 = min(N,fv_i0+fv_n-1);
            if fv_i0 <= N, fcw_speed(fv_i0:fv_i1) = NaN; end
        end
    end
    fprintf('[FCW] 시험용 신호 오류 주입 ON. LKAS/CSW 입력에는 영향 없음.\n');
else
    fprintf('[FCW] 원본 데이터 사용 (시험용 신호 오류 주입 OFF).\n');
end

fcw_thw = fcw_dist ./ fcw_speed;
fcw_ttc = fcw_dist ./ (-fcw_spd);
fcw_ttc(fcw_spd >= 0) = Inf;  % 상대속도 접근하지 않는 타깃

% 원본 FCW 코드의 임계값
fcw_q_min    = 2;
fcw_lat_max  = 1.5;        % 같은 차로 타깃 좌우 폭 (m)
fcw_dist_max = 200;       % 204: 타깃 없음
fcw_v_min    = 30/3.6;    % 30 km/h
fcw_hold_n   = round(1.0/Ts);
fcw_notcnt_n = round(3.0/Ts);
fcw_win      = round(10/Ts);
fcw_rx_bad_n = round(0.1/Ts);
fcw_rx_ok_n  = round(0.3/Ts);
fcw_rng_dist = [0 204]; fcw_rng_vel = [-100 100];
fcw_rng_lat = [-50 50]; fcw_rng_q = [0 3]; fcw_rng_spd = [0 80];
fcw_inrng = @(x,r) (x >= r(1)) & (x <= r(2));

fcw_idx_all = (1:N)';
fcw_stl_a = fcw_idx_all - cummax(fcw_idx_all .* [true; diff(fcw_ali_a) ~= 0]);
fcw_stl_b = fcw_idx_all - cummax(fcw_idx_all .* [true; diff(fcw_ali_b) ~= 0]);
fcw_bad = ~fcw_inrng(fcw_dist,fcw_rng_dist) | ~fcw_inrng(fcw_spd,fcw_rng_vel) ...
        | ~fcw_inrng(fcw_latPos,fcw_rng_lat) ...
        | ~fcw_inrng(double(qual_l(1:N)),fcw_rng_q) ...
        | ~fcw_inrng(double(qual_r(1:N)),fcw_rng_q) ...
        | ~fcw_inrng(fcw_speed,fcw_rng_spd) ...
        | (fcw_stl_a >= fcw_rx_bad_n) | (fcw_stl_b >= fcw_rx_bad_n);
% 원본 코드 [fcw_rx_ok_n 0]은 미래 300ms를 먼저 읽는 비인과 필터.
% '고장 인지 후 정상 300ms 유지'가 되도록 후행 윈도우로 바로잡음.
fcw_nrx = movmax(double(fcw_bad), [fcw_rx_ok_n-1 0]) > 0;
fcw_nrx_s = find(diff([false; fcw_nrx]) == 1);
fcw_nrx_e = find(diff([fcw_nrx; false]) == -1);

fcw_tgt = (qual_l(1:N) >= fcw_q_min) & (qual_r(1:N) >= fcw_q_min) ...
        & isfinite(fcw_latPos) & (abs(fcw_latPos) <= fcw_lat_max) ...
        & isfinite(fcw_dist) & (fcw_dist < fcw_dist_max);
fcw_tgt = fcw_tgt(:);
fcw_act = fcw_tgt & (fcw_speed >= fcw_v_min) & ~fcw_nrx;
fcw_act(1:i_start-1) = false;
fcw_act(i_end+1:end) = false;

fcw_risk = zeros(N,1);
fcw_risk(fcw_act & (fcw_thw < 1.5)) = 1;
fcw_risk(fcw_act & ((fcw_thw < 1.0) | (fcw_ttc < 5.0))) = 2;
fcw_risk(fcw_act & ((fcw_ttc < 3.5) | (fcw_dist < 5))) = 3;

fcw_c = fcw_act & (fcw_thw < 1.5);
fcw_s = find(diff([false; fcw_c]) == 1);
fcw_e = find(diff([fcw_c; false]) == -1);
fcw_ok = (fcw_e - fcw_s + 1) >= fcw_notcnt_n;
fcw_notcnt_ev = zeros(N,1);
fcw_notcnt_ev(fcw_s(fcw_ok) + fcw_notcnt_n - 1) = 1;
fcw_notcnt_cum = cumsum(fcw_notcnt_ev);
fcw_distNotCnt = fcw_notcnt_cum(i_end);

fcw_warn = movmax(fcw_risk,[fcw_hold_n-1 0]);
% 미수신으로 종료한 경고가 복구 직후 낡은 값으로 재발생하지 않게 함.
for fcw_j = 1:numel(fcw_nrx_e)
    fcw_seg = fcw_nrx_e(fcw_j)+1 : min(fcw_nrx_e(fcw_j)+fcw_hold_n-1,N);
    if ~isempty(fcw_seg)
        fcw_warn(fcw_seg) = cummax(fcw_risk(fcw_seg));
    end
end
fcw_warn(fcw_nrx) = 0;
fcw_warn(1:i_start-1) = 0;
fcw_warn(i_end+1:end) = 0;
fcw_w = fcw_warn > 0;
fcw_ep_s = find(diff([false; fcw_w]) == 1);
fcw_ep_e = find(diff([fcw_w; false]) == -1);
fcw_nEp = numel(fcw_ep_s);

% 양산 FCW 시작 대비 자체 판단 시작 비교(기존 FCW 기준 ±1초).
fcw_prod = (fcw_prodStatus > 0);
fcw_prod(1:i_start-1) = false; fcw_prod(i_end+1:end) = false;
fcw_prod_s = find(diff([false;fcw_prod])==1);
fcw_our_s = find(diff([false; (fcw_risk >= 2)])==1);
fcw_match = false(numel(fcw_prod_s),1);
for k = 1:numel(fcw_prod_s)
    fcw_match(k) = any(abs(fcw_our_s-fcw_prod_s(k)) <= fcw_hold_n);
end

% 기존 코드와 동일한 카메라-퓨전 거리 비교(앞쪽 7개 객체)
fcw_camX = PosX(1:N,1:7); fcw_camY = PosY(1:N,1:7);
fcw_camX(abs(fcw_camY) > fcw_lat_max | fcw_camX <= 0) = NaN;
fcw_camDist = min(fcw_camX,[],2,'omitnan');
fcw_cmp = fcw_act & isfinite(fcw_camDist);
if nnz(fcw_cmp) > 0
    fcw_distMatch = mean(abs(fcw_dist(fcw_cmp)-fcw_camDist(fcw_cmp)) <= 5);
else
    fcw_distMatch = NaN; % 비교 가능한 프레임이 없는 경우 판정 보류
end

% FCW EventTable: 1회 = 경고가 0에서 ON으로 바뀐 연속 구간
fcw_EventRisk = zeros(fcw_nEp,1);
for k = 1:fcw_nEp
    fcw_EventRisk(k) = max(fcw_warn(fcw_ep_s(k):fcw_ep_e(k)));
end
FCW_EventTable = table(Time(fcw_ep_s), Time(fcw_ep_e), ...
    (Time(fcw_ep_e)-Time(fcw_ep_s)+Ts),fcw_EventRisk, ...
    'VariableNames',{'Start_s','End_s','Duration_s','MaxLevel'});

fprintf('\n================ FCW 평가 결과 ================\n');
fprintf('FCW 경고 ON 이벤트 %d회 / 안전거리 3초 미준수 %d회\n',fcw_nEp,fcw_distNotCnt);
fprintf('주의 %d / 경고 %d / 위험 %d 프레임 (기록 구간)\n', ...
    nnz(fcw_risk(i_start:i_end)==1),nnz(fcw_risk(i_start:i_end)==2),nnz(fcw_risk(i_start:i_end)==3));
fprintf('양산 FCW 시작 ±1초 이내 일치: %d / %d\n',nnz(fcw_match),numel(fcw_match));
fprintf('카메라-퓨전 거리 5m 이내 일치율: %.1f%% (비교 %d프레임)\n', ...
    100*fcw_distMatch,nnz(fcw_cmp));
fprintf('미수신 구간: %d회 (분석 구간과 겹치는 구간만)\n', ...
    nnz(fcw_nrx_e>=i_start & fcw_nrx_s<=i_end));
fprintf('전체 FCW 경고 이벤트: Workspace -> FCW_EventTable\n');
fprintf('================================================\n');

%% CSW-001~005: 커브 접근 감속 평가 (원본 실차 로그 / 10ms 계산)
% 원본 단위: AccelLateral = 횡가속도(m/s^2), CAN_TX_VEHICLE_SPEED_CALC = m/s (기존 코드 가정)
% 센서 단위는 실제 MAT 데이터 사양과 대조할 것. 이 기능은 경고/평가이며 자동 감속 명령이 아님.
% CSW-003 작은 커브 필요 감속량은 원문 그대로 -5 km/h 사용.
% '감속 필요'와 부호가 모순될 수 있어 +5로 임의 수정하지 않음; 요구사항 확인 필요.
% CSW_score는 이벤트 판정 전 NaN으로 초기화하고, DDS-003에서 완료된 커브에만 0/-1점을 기록.
CSW_avgSec         = 0.50;        % 횡가속도 이동평균 시간(s)
CSW_confirmSec     = 1.00;        % 횡가속도 >= 0.6 연속 유지 시간(s)
CSW_startTh        = 0.60;        % 커브 시작 임계(m/s^2)
CSW_endTh          = 0.40;        % 커브 끝 임계(m/s^2): 미만(<)에서 종료
CSW_minSpeedMS     = 5.00;        % 커브 판정 최소 속도(m/s)
CSW_preSec         = 3.00;        % 커브 시작 전 기준 차속 시점(s)
CSW_needDropKmh    = [-5 5 10];   % 원문 준수. 작은 커브 -5는 요구사항 확인 필요
CSW_avgN           = max(1,round(CSW_avgSec/Ts));
CSW_confirmN       = max(1,round(CSW_confirmSec/Ts));
CSW_preN           = round(CSW_preSec/Ts);

CSW_latRaw         = double(AccelLateral(1:N));
CSW_speedMS        = double(CAN_TX_VEHICLE_SPEED_CALC(1:N));
CSW_speedKmh       = CSW_speedMS*3.6;
CSW_time           = double(Time(1:N));
CSW_latRaw         = CSW_latRaw(:);
CSW_speedMS        = CSW_speedMS(:);
CSW_speedKmh       = CSW_speedKmh(:);
CSW_time           = CSW_time(:);

% 0.5초 후행 이동평균(미래 샘플 미사용). '평균 후 절댓값' 순서 적용.
% NaN, Inf 및 기록 시간 단절을 포함하는 창은 유효한 평균으로 취급하지 않음.
CSW_latFinite = isfinite(CSW_latRaw);
CSW_latSafe = CSW_latRaw;
CSW_latSafe(~CSW_latFinite) = 0;
CSW_ay = abs(movmean(CSW_latSafe,[CSW_avgN-1 0]));
CSW_timeOK = false(N,1);
CSW_timeOK(1) = isfinite(CSW_time(1));
CSW_dt = diff(CSW_time);
CSW_timeOK(2:N) = isfinite(CSW_dt) & (CSW_dt > 0) ...
                    & (abs(CSW_dt - Ts) <= 0.5*Ts);
CSW_avgValid = (movsum(double(CSW_latFinite),[CSW_avgN-1 0]) == CSW_avgN) ...
                & (movsum(double(~CSW_timeOK),[CSW_avgN-1 0]) == 0);
CSW_avgValid(1:min(CSW_avgN-1,N)) = false;  % 초기 불완전 창은 무효
CSW_ay(~CSW_avgValid) = NaN;

% CSW-005: CSW는 차선 Quality>=2만 사용합니다. LKAS의 c0 좌우 순서 및
% 차량 폭/카메라 중심 계산 실패까지 CSW 평가 실패로 확대하지 않습니다.
CSW_laneQualityValid = isfinite(double(qual_l(1:N))) & isfinite(double(qual_r(1:N))) ...
                       & (qual_l(1:N) >= 2) & (qual_r(1:N) >= 2);
CSW_laneQualityValid = CSW_laneQualityValid(:);
CSW_speedSignalValid = isfinite(CSW_speedMS) & (CSW_speedMS >= 0);
CSW_inputValid = CSW_avgValid & CSW_laneQualityValid & CSW_speedSignalValid ...
                 & (CSW_speedMS >= CSW_minSpeedMS) & CSW_timeOK;
CSW_gapCum = cumsum(double(~CSW_timeOK));  % 시작 전 3초간 시간 연속성 확인용
CSW_speedBadCum = cumsum(double(~CSW_speedSignalValid)); % 3초 기준 속도 구간 결측 검사

% 'curve'는 1초 조건을 통과하고 끝까지 검증된 구간만 기록한다.
% 종료 순간(ay < 0.4) 1샘플을 커브 마지막 표본으로 포함하여 종료 경고를 출력.
CSW_curve     = false(N,1);
CSW_grade     = zeros(N,1);  % 0=평가 제외, 1=작은, 2=중간, 3=큰 커브
CSW_warning   = false(N,1); % 종료 10ms 시점의 감속 부족 경고 펄스
CSW_eventEnd  = false(N,1); % 커브 평가 완료 시점
CSW_score     = nan(N,1);   % DDS-003 적용 전 초기화: 완료된 유효 커브 외 NaN
CSW_actualDropKmh = nan(N,1);
CSW_requiredDropKmh = nan(N,1);
CSW_deficitKmh = nan(N,1);

% 완료된 유효 커브만 담는 분석 결과 테이블
CSW_stIndex = zeros(0,1);
CSW_enIndex = zeros(0,1);
CSW_startS = zeros(0,1);
CSW_endS = zeros(0,1);
CSW_durationS = zeros(0,1);
CSW_gradeCol = zeros(0,1);
CSW_peakCol = zeros(0,1);
CSW_speedBeforeCol = zeros(0,1);
CSW_speedMinCol = zeros(0,1);
CSW_actualCol = zeros(0,1);
CSW_requiredCol = zeros(0,1);
CSW_deficitCol = zeros(0,1);
CSW_warnCol = false(0,1);
CSW_discarded = 0;

% 0: 대기, 1: 0.6 이상 연속 1초 확인 중, 2: 확정 커브(0.4 미만까지 유지)
cswState = 0;
cswStart = 0;
cswHighCount = 0;
cswPeak = 0;
cswMinSpeed = inf;
cswBeforeIndex = 0;
for k = i_start:i_end
    if ~CSW_inputValid(k)
        if cswState == 2
            % 커브 중 저속/Quality 저하/NaN/시간 단절 -> 해당 커브 전체 무효
            CSW_curve(cswStart:k-1) = false;
            CSW_discarded = CSW_discarded + 1;
        end
        cswState = 0;
        cswHighCount = 0;
        continue
    end

    ayNow = CSW_ay(k);
    if cswState == 0
        if ayNow >= CSW_startTh
            preK = k-CSW_preN;
            % 시작 3초 전 차속 데이터가 없거나 중간에 시간 단절이 있으면 평가 제외
            if preK >= 1 && CSW_speedSignalValid(preK) ...
                    && CSW_speedBadCum(k) == CSW_speedBadCum(preK) ...
                    && CSW_gapCum(k) == CSW_gapCum(preK) ...
                    && abs((CSW_time(k)-CSW_time(preK))-CSW_preSec) <= 1.5*Ts
                cswState = 1;
                cswStart = k;          % 1초가 지나도 최초 0.6 도달 시점을 시작으로 사용
                cswBeforeIndex = preK;
                cswHighCount = 1;
                cswPeak = ayNow;
                cswMinSpeed = CSW_speedMS(k);
            end
        end
    elseif cswState == 1
        if ayNow >= CSW_startTh
            cswHighCount = cswHighCount + 1;
            cswPeak = max(cswPeak,ayNow);
            cswMinSpeed = min(cswMinSpeed,CSW_speedMS(k));
            if cswHighCount >= CSW_confirmN
                cswState = 2;
                CSW_curve(cswStart:k) = true;  % 과거 1초도 커브 구간으로 소급 표시
            end
        else
            cswState = 0;
            cswHighCount = 0;
        end
    else
        % 커브 확정 후 0.4~0.6 구간은 끝이 아님(히스테리시스)
        cswPeak = max(cswPeak,ayNow);
        cswMinSpeed = min(cswMinSpeed,CSW_speedMS(k));
        CSW_curve(k) = true;
        if ayNow < CSW_endTh
            if cswPeak < 1.0
                gradeNow = 1;
            elseif cswPeak < 1.5
                gradeNow = 2;
            else
                gradeNow = 3;
            end
            requiredNow = CSW_needDropKmh(gradeNow);
            beforeKmh = CSW_speedKmh(cswBeforeIndex);
            minKmh = cswMinSpeed*3.6;
            actualNow = beforeKmh-minKmh;
            deficitNow = requiredNow-actualNow;
            warnNow = (deficitNow > 0);

            CSW_grade(cswStart:k) = gradeNow;
            CSW_eventEnd(k) = true;
            CSW_warning(k) = warnNow;
            CSW_requiredDropKmh(k) = requiredNow;
            CSW_actualDropKmh(k) = actualNow;
            CSW_deficitKmh(k) = deficitNow;
            % 커브 감점/0점은 CSW 종료 결과 확정 후 DDS-003 블록에서 기록.

            CSW_stIndex(end+1,1) = cswStart;
            CSW_enIndex(end+1,1) = k;
            CSW_startS(end+1,1) = CSW_time(cswStart);
            CSW_endS(end+1,1) = CSW_time(k);
            CSW_durationS(end+1,1) = CSW_time(k)-CSW_time(cswStart)+Ts;
            CSW_gradeCol(end+1,1) = gradeNow;
            CSW_peakCol(end+1,1) = cswPeak;
            CSW_speedBeforeCol(end+1,1) = beforeKmh;
            CSW_speedMinCol(end+1,1) = minKmh;
            CSW_actualCol(end+1,1) = actualNow;
            CSW_requiredCol(end+1,1) = requiredNow;
            CSW_deficitCol(end+1,1) = deficitNow;
            CSW_warnCol(end+1,1) = warnNow;
            cswState = 0;
            cswHighCount = 0;
        end
    end
end
if cswState == 2
    % 데이터가 커브 진행 중 끝난 경우 완료된 커브로 집계하지 않는다.
    CSW_curve(cswStart:i_end) = false;
    CSW_discarded = CSW_discarded + 1;
end

CSW_EventTable = table(CSW_stIndex,CSW_enIndex,CSW_startS,CSW_endS, ...
    CSW_durationS,CSW_gradeCol,CSW_peakCol,CSW_speedBeforeCol,CSW_speedMinCol, ...
    CSW_actualCol,CSW_requiredCol,CSW_deficitCol,CSW_warnCol, ...
    'VariableNames',{'Start_Index','End_Index','Start_s','End_s','Duration_s', ...
    'Grade','PeakAy_mps2','BeforeSpeed_kmh','MinSpeed_kmh', ...
    'ActualDrop_kmh','RequiredDrop_kmh','Deficit_kmh','Warning'});
CSW_completedCount = height(CSW_EventTable);
CSW_warnCount = nnz(CSW_warning(i_start:i_end));
CSW_gradeNames = {'작은 커브','중간 커브','큰 커브'};
% 검증용 불변식: 커브 외부 경고 금지 / 유효 평가 이벤트 수 일치 / 입력 무효 구간 결과 제거
assert(~any(CSW_warning & ~CSW_curve),'CSW: 커브 구간 밖 경고가 존재합니다.');
assert(~any(CSW_curve & ~CSW_inputValid),'CSW: 무효 입력 구간이 커브로 기록됐습니다.');
assert(nnz(CSW_eventEnd) == CSW_completedCount,'CSW: 커브 완료 횟수가 결과 표와 다릅니다.');
assert(all(CSW_deficitKmh(CSW_warning) > 0),'CSW: 부족량 0 이하에서 경고가 발생했습니다.');
assert(all(isnan(CSW_score(~CSW_curve))),'CSW: 커브 밖 점수는 NaN이어야 합니다.');
% 추가 요구사항 불변식: 마지막 0.4 미만, 감속 부족 계산, 3초 전 차속 정의, 등급 경계.
if CSW_completedCount > 0
    assert(all(CSW_ay(CSW_enIndex) < CSW_endTh), 'CSW-001: 커브 종료 임계 불일치');
    assert(all(CSW_durationS >= (CSW_confirmSec-Ts)), 'CSW-001: 지속시간 불충족');
    assert(all(abs(CSW_actualCol - (CSW_speedBeforeCol-CSW_speedMinCol)) < 1e-8), ...
           'CSW-003: 실제 감속량 산식 불일치');
    assert(all(abs(CSW_deficitCol - (CSW_requiredCol-CSW_actualCol)) < 1e-8), ...
           'CSW-004: 부족량 산식 불일치');
    assert(all(CSW_warnCol == (CSW_deficitCol > 0)), 'CSW-004: 경고 조건 불일치');
    expectedGrade = ones(CSW_completedCount,1);
    expectedGrade(CSW_peakCol >= 1.0) = 2;
    expectedGrade(CSW_peakCol >= 1.5) = 3;
    assert(all(CSW_gradeCol == expectedGrade), 'CSW-002: 커브 등급 판정 불일치');
end
fprintf('[CSW 점검] 이벤트 경계/등급/감속량/경고/유효성 내부 검사 통과 (실차 검증과 별개)\n');
fprintf('\n================ CSW 평가 결과 ================\n');
fprintf('유효하게 완료된 커브: %d회, 감속 부족 경고: %d회\n', ...
    CSW_completedCount,CSW_warnCount);
fprintf('등급별: 작은 %d / 중간 %d / 큰 %d회\n', ...
    sum(CSW_gradeCol==1),sum(CSW_gradeCol==2),sum(CSW_gradeCol==3));
fprintf('커브 진행 중 입력 무효/데이터 종료로 폐기: %d회\n',CSW_discarded);
fprintf('CSW-003 작은 커브 필요 감속량은 원문 -5 km/h로 처리: 부호 확인 권장.\n');
fprintf('CSW_score는 DDS-003 단계에서 완료된 커브에 0점/-1점으로 연결됩니다.\n');
if ~isempty(CSW_EventTable)
    disp(CSW_EventTable(1:min(height(CSW_EventTable),30),:));
end
fprintf('전체 결과는 Workspace -> CSW_EventTable 에서 확인.\n');
fprintf('=================================================\n\n');

%% DDS-001~005: 100점 만점 통합 운전자 점수 (LKAS/FCW/CSW 원본 판정 사용)
% 감점은 1점 / 가점은 0.5점, 점수는 매 10ms 기준 0~100점 범위로 제한.
% 이벤트마다 1회 부여. 정상 상태가 길게 유지되어도 같은 연속 구간에서 가점은 1회만.
% DDS-001의 '텀 2초'는 초과 이벤트 간 벌점 최소 간격(재부과 금지)으로 해석.
% DDS-004 도로/단속 코드 매핑은 아래 주석과 함께 검증 필요(실차 측정 신호에 범례 없음).
DDS_startScore    = 100;
DDS_penaltyScore  = 1.0;   % 변경된 DDS-001~004: 벌점 1점
DDS_bonusScore    = 0.5;   % 변경된 DDS-005: 가점 0.5점
DDS_rmsCooldownS  = 2.0;
DDS_rmsGoodS      = 12.0;  % 2초 RMS 기준 시간의 6배
DDS_thwGoodS      = 18.0;  % THW 위반 판정 3초의 6배
DDS_speedBadS     = 3.0;
DDS_speedGoodS    = 18.0;  % 과속 판정 3초의 6배
DDS_rmsCooldownN  = round(DDS_rmsCooldownS/Ts);
DDS_rmsGoodN      = round(DDS_rmsGoodS/Ts);
DDS_thwGoodN      = round(DDS_thwGoodS/Ts);
DDS_speedBadN     = round(DDS_speedBadS/Ts);
DDS_speedGoodN    = round(DDS_speedGoodS/Ts);
DDS_window        = false(N,1);
DDS_window(i_start:i_end) = true;
DDS_time          = double(Time(1:N)); DDS_time = DDS_time(:);
DDS_timeGood      = [true; abs(diff(DDS_time)-Ts) <= 0.5*Ts & diff(DDS_time)>0];
DDS_speedKmh      = double(CAN_TX_VEHICLE_SPEED_CALC(1:N))*3.6;
DDS_speedKmh      = DDS_speedKmh(:);
DDS_speedValid    = isfinite(DDS_speedKmh) & DDS_speedKmh>=0 & DDS_timeGood & DDS_window;

% DDS-001: 차선 Quality는 양쪽 2 이상이며, RMS 유효창/주행 조건도 필요.
DDS_timeWindowOK = (movsum(double(~DDS_timeGood),[LKAS_rmsWin-1 0]) == 0);
DDS_rmsGoodInput  = DDS_window & DDS_timeWindowOK & LKAS_valid(:) & ...
                    LKAS_rmsEligible(:) & isfinite(LKAS_steerRMS(:));
DDS_rmsBad        = DDS_rmsGoodInput & (LKAS_steerRMS(:) >  LKAS_rmsLimit);
DDS_rmsGood       = DDS_rmsGoodInput & (LKAS_steerRMS(:) <= LKAS_rmsLimit);
DDS_penRms        = false(N,1);
rmsRising = find(DDS_rmsBad & ~[false;DDS_rmsBad(1:end-1)]);
lastRmsPenalty = -Inf;
for rr = rmsRising(:)'
    if (rr-lastRmsPenalty) >= DDS_rmsCooldownN
        DDS_penRms(rr) = true;
        lastRmsPenalty = rr;
    end
end
DDS_posRms = false(N,1);
DDS_rise = find(diff([false;DDS_rmsGood;false]) == 1);
DDS_fall = find(diff([false;DDS_rmsGood;false]) == -1)-1;
DDS_long = (DDS_fall-DDS_rise+1) >= DDS_rmsGoodN;
DDS_posRms(DDS_rise(DDS_long)+DDS_rmsGoodN-1) = true;

% DDS-002: 30km/h 이상과 FCW 타깃/통신 정상 상태를 적용.
% 3초 THW 미준수 이벤트는 기존 FCW의 연속 구간 최초 1회 판정 결과 재사용.
DDS_penTHW = logical(fcw_notcnt_ev(:)) & DDS_window;
DDS_fcwDanger = DDS_window & logical(fcw_act(:)) & (fcw_risk(:) == 3);
DDS_penDanger = DDS_fcwDanger & ~[false;DDS_fcwDanger(1:end-1)];
DDS_thwGood  = DDS_window & logical(fcw_act(:)) & ...
               isfinite(fcw_thw(:)) & fcw_thw(:)>=1.5;
DDS_posTHW  = false(N,1);
DDS_rise = find(diff([false;DDS_thwGood;false]) == 1);
DDS_fall = find(diff([false;DDS_thwGood;false]) == -1)-1;
DDS_long = (DDS_fall-DDS_rise+1) >= DDS_thwGoodN;
DDS_posTHW(DDS_rise(DDS_long)+DDS_thwGoodN-1) = true;

% DDS-003: CSW-004 완료 커브별 부족량 >0이면 -1, 아니면 0점.
% 연속된 '감속 부족 없는 완료 커브'가 2개 되면 +0.5 (사용자 명시 예외, 한 연속 성공 묶음에 1회).
DDS_penCurve = false(N,1);
DDS_posCurve = false(N,1);
DDS_cleanCurveStreak = 0;
DDS_cleanCurveRewarded = false;
for cc = 1:numel(CSW_enIndex)
    ii = CSW_enIndex(cc);
    if CSW_warnCol(cc)
        DDS_penCurve(ii) = true;
        DDS_cleanCurveStreak = 0;
        DDS_cleanCurveRewarded = false;
    else
        DDS_cleanCurveStreak = DDS_cleanCurveStreak+1;
        if DDS_cleanCurveStreak >= 2 && ~DDS_cleanCurveRewarded
            DDS_posCurve(ii) = true;
            DDS_cleanCurveRewarded = true;
        end
    end
end
% CSW 점수는 완료 이벤트에서만 0점/-1점, 나머지 시간은 NaN (CSW-005).
CSW_score(:) = NaN;
CSW_score(CSW_eventEnd) = -DDS_penaltyScore * double(CSW_warning(CSW_eventEnd));

% DDS-004 도로 유형 코드 매핑 (데이터에서 관측된 1/2/6, 사양서 코드 정의 별도 확인 필요).
% 추정 매핑: 1=고속도로 110km/h, 2=국도 80km/h, 6=일반도로 60km/h.
% 매핑 확인 전까지 수치가 잠정적이라는 경고를 출력한다.
DDS_useTentativeRoadMapping = true; % 도로 등급 코드 정의와 다르면 false/매핑 수정
DDS_roadClass = double(CurRoad_Class(1:N)); DDS_roadClass = DDS_roadClass(:);
DDS_roadLimit = nan(N,1);
if DDS_useTentativeRoadMapping
    DDS_roadLimit(DDS_roadClass==1) = 110;
    DDS_roadLimit(DDS_roadClass==2) = 80;
    DDS_roadLimit(DDS_roadClass==6) = 60;
end
DDS_roadValid = DDS_speedValid & isfinite(DDS_roadLimit);
DDS_speedBad = DDS_roadValid & (DDS_speedKmh > DDS_roadLimit);
DDS_speedGood = DDS_roadValid & (DDS_speedKmh <= DDS_roadLimit);
DDS_penSpeed = false(N,1);
DDS_rise = find(diff([false;DDS_speedBad;false])==1);
DDS_fall = find(diff([false;DDS_speedBad;false])==-1)-1;
DDS_long = (DDS_fall-DDS_rise+1) >= DDS_speedBadN;
DDS_penSpeed(DDS_rise(DDS_long)+DDS_speedBadN-1) = true;
DDS_posSpeed = false(N,1);
DDS_rise = find(diff([false;DDS_speedGood;false])==1);
DDS_fall = find(diff([false;DDS_speedGood;false])==-1)-1;
DDS_long = (DDS_fall-DDS_rise+1) >= DDS_speedGoodN;
DDS_posSpeed(DDS_rise(DDS_long)+DDS_speedGoodN-1) = true;

% 단속카메라: NextWarn_Type==1, NextWarn_Spd 코드는 10km/h 단위(8=>80 등)로 '가정'.
% NextWarn_Dist가 0으로 처음 진입한 시점에만 통과한 것으로 판정한다.
% 31m 등 0에 도달하지 않은 경우 실제 통과가 확인되지 않으므로 감점하지 않는다.
DDS_useTentativeCameraCodes = true; % 내비게이션 DBC 확인 후 유지/수정
DDS_cameraType = double(NextWarn_Type(1:N)); DDS_cameraType = DDS_cameraType(:);
DDS_cameraCode = double(NextWarn_Spd(1:N)); DDS_cameraCode = DDS_cameraCode(:);
DDS_cameraDist = double(NextWarn_Dist(1:N)); DDS_cameraDist = DDS_cameraDist(:);
DDS_cameraLimit = nan(N,1);
DDS_cameraActive = false(N,1);
if DDS_useTentativeCameraCodes
    DDS_cameraActive = DDS_speedValid & (DDS_cameraType==1) & ...
        ismember(DDS_cameraCode,[8 10 11]) & (DDS_cameraDist>=0) & (DDS_cameraDist<1023);
    DDS_cameraLimit(DDS_cameraActive) = DDS_cameraCode(DDS_cameraActive)*10;
end
DDS_cameraAtZero = DDS_cameraActive & (DDS_cameraDist == 0);
DDS_cameraPass = DDS_cameraAtZero & ~[false;DDS_cameraAtZero(1:end-1)];
DDS_penCamera = DDS_cameraPass & (DDS_speedKmh > DDS_cameraLimit);

% 이벤트 목록: 각 이벤트 시각의 증감점은 같은 10ms에 발생해도 별도 기록.
DDS_EventIds = {'DDS-001';'DDS-002';'DDS-002';'DDS-003';'DDS-004';'DDS-004'; ...
                'DDS-005';'DDS-005';'DDS-005';'DDS-005'};
DDS_EventNames = {'조향 RMS 초과';'THW 3초 미준수';'위험 단계 진입'; ...
                  '커브 감속 부족';'도로 제한속도 3초 초과';'단속 카메라 과속'; ...
                  '조향 RMS 정상 12초';'THW 정상 18초';'연속 정상 커브 2개';'제한속도 준수 18초'};
DDS_flags = {DDS_penRms;DDS_penTHW;DDS_penDanger;DDS_penCurve;DDS_penSpeed;DDS_penCamera; ...
             DDS_posRms;DDS_posTHW;DDS_posCurve;DDS_posSpeed};
DDS_points = [-DDS_penaltyScore*ones(6,1); DDS_bonusScore*ones(4,1)];
DDS_delta = zeros(N,1);
DDS_count = zeros(numel(DDS_flags),1);
DDS_allIndex = zeros(0,1);
DDS_allReq = cell(0,1);
DDS_allName = cell(0,1);
DDS_allDelta = zeros(0,1);
for dd = 1:numel(DDS_flags)
    ids = find(DDS_flags{dd} & DDS_window);
    DDS_count(dd) = numel(ids);
    DDS_delta(ids) = DDS_delta(ids) + DDS_points(dd);
    DDS_allIndex = [DDS_allIndex;ids];
    DDS_allReq = [DDS_allReq;repmat(DDS_EventIds(dd),numel(ids),1)];
    DDS_allName = [DDS_allName;repmat(DDS_EventNames(dd),numel(ids),1)];
    DDS_allDelta = [DDS_allDelta;repmat(DDS_points(dd),numel(ids),1)];
end
DDS_score = nan(N,1);
DDS_score(i_start) = max(0,min(100,DDS_startScore+DDS_delta(i_start)));
for dd = i_start+1:i_end
    DDS_score(dd) = max(0,min(100,DDS_score(dd-1)+DDS_delta(dd)));
end
score = DDS_score;  % Figure 1 기존 점수 표시 변수와 연결
DDS_EventTable = table(DDS_allIndex,DDS_time(DDS_allIndex),DDS_allReq,DDS_allName, ...
    DDS_allDelta,DDS_score(DDS_allIndex), ...
    'VariableNames',{'Index','Time_s','ReqID','Event','Delta','ScoreAfter'});
if ~isempty(DDS_EventTable)
    DDS_EventTable = sortrows(DDS_EventTable,{'Index','ReqID'});
end
DDS_TotalPenalties = sum(DDS_count(1:6));
DDS_TotalBonuses = sum(DDS_count(7:10));
DDS_finalScore = DDS_score(i_end);
assert(all(isfinite(DDS_score(i_start:i_end))) && ...
       all(DDS_score(i_start:i_end)>=0 & DDS_score(i_start:i_end)<=100), ...
       'DDS: 점수 0~100 범위 검사 실패');
assert(all(DDS_penCurve == CSW_warning), 'DDS-003: 커브 감점과 CSW 경고 불일치');
assert(all(DDS_penTHW <= logical(fcw_notcnt_ev(:))), 'DDS-002: THW 카운트 불일치');
assert(all(DDS_penRms <= DDS_rmsBad), 'DDS-001: RMS 감점 조건 불일치');
assert(all(DDS_penSpeed <= DDS_speedBad), 'DDS-004: 과속 감점 조건 불일치');

fprintf('\n================ DDS 운전자 점수 ================\n');
fprintf('초기 %.1f점 => 최종 %.1f/100점\n',DDS_startScore,DDS_finalScore);
fprintf('DDS-001: RMS 초과 -%d회 / 정상 +%d회\n',DDS_count(1),DDS_count(7));
fprintf('DDS-002: THW 미준수 -%d회 / 위험 진입 -%d회 / 안전 THW +%d회\n', ...
    DDS_count(2),DDS_count(3),DDS_count(8));
fprintf('DDS-003: 감속 부족 -%d회 / 2회 연속 정상 커브 +%d회\n',DDS_count(4),DDS_count(9));
fprintf('DDS-004: 도로 과속 -%d회 / 카메라 과속 -%d회 / 제한속도 준수 +%d회\n', ...
    DDS_count(5),DDS_count(6),DDS_count(10));
fprintf('총 감점 %d건 / 가점 %d건 (중복 유형은 별개 이벤트)\n',DDS_TotalPenalties,DDS_TotalBonuses);
fprintf('도로 코드 1/2/6 -> 110/80/60, 카메라 타입1/속도코드x10은 잠정 매핑입니다.\n');
fprintf('카메라 통과 확인(거리 0 진입) %d건; 접근만 한 지점은 감점 제외.\n',nnz(DDS_cameraPass));
fprintf('상세 이력: DDS_EventTable / 시간별 점수: DDS_score 또는 score\n');
if ~isempty(DDS_EventTable)
    disp(DDS_EventTable(1:min(30,height(DDS_EventTable)),:));
end
fprintf('===============================================\n\n');

%% 실행 로그 및 이벤트 시작/종료 시각 계산 -- Figure/재생보다 먼저 출력
% 이벤트 1회는 'false -> true' 이후 연속 활성 구간으로 정의.
% +/-3이 도중에 부호만 바뀌어도 LKAS_simActive가 유지되면 같은 1회로 셈.
analysisMask = false(N,1);
analysisMask(i_start:i_end) = true;

%% LKAS-002: 1초 이내 같은 방향 경고 재발생은 하나의 이벤트로 병합
% 1) LKAS_warningL/R: 실제 경고가 ON인 10ms 샘플만 true (화면/작동 판단에 사용)
% 2) LKAS_warningL_merged/R_merged: EVENT 집계 전용. 짧은 OFF 구간도 true로 채움
% 차선 Quality 무효, 방향지시등 작동, 기록 시간 단절을 사이에 두고 병합하지 않습니다.
% 좌/우 경고는 독립적인 이벤트로 집계합니다.
LKAS_rawWarn = {logical(LKAS_warningL(:)) & analysisMask; ...
                logical(LKAS_warningR(:)) & analysisMask};
LKAS_turnBlock = {logical(LKAS_turnLeft(:)); logical(LKAS_turnRight(:))};
LKAS_mergedWarn = LKAS_rawWarn;
LKAS_rawWarnCount = zeros(2,1);
for side = 1:2
    rawSig = LKAS_rawWarn{side};
    rawEdges = diff([false; rawSig; false]);
    rawStarts = find(rawEdges == 1);
    rawEnds = find(rawEdges == -1) - 1;
    LKAS_rawWarnCount(side) = numel(rawStarts);
    groupedSig = rawSig;
    for r = 2:numel(rawStarts)
        prevEnd = rawEnds(r-1);
        nextStart = rawStarts(r);
        between = prevEnd+1 : nextStart-1;
        timeSpan = double(Time(prevEnd:nextStart));
        timeSpan = timeSpan(:);
        isContinuous = all(isfinite(timeSpan)) && ...
                       all(abs(diff(timeSpan)-Ts) <= 0.5*Ts);
        gapSeconds = double(Time(nextStart)) - double(Time(prevEnd));
        isValidGap = all(LKAS_valid(between)) && ...
                     ~any(LKAS_turnBlock{side}(between));
        if isContinuous && isValidGap && gapSeconds <= LKAS_warnMergeSec + 1e-9
            groupedSig(between) = true; % 집계 전용: 실제 경고 신호에는 영향 없음
        end
    end
    LKAS_mergedWarn{side} = groupedSig;
end
LKAS_warningL_merged = LKAS_mergedWarn{1};
LKAS_warningR_merged = LKAS_mergedWarn{2};
assert(all(LKAS_warningL_merged(LKAS_rawWarn{1})), 'LKAS: 좌측 원래 경고가 병합 후 사라졌습니다.');
assert(all(LKAS_warningR_merged(LKAS_rawWarn{2})), 'LKAS: 우측 원래 경고가 병합 후 사라졌습니다.');

eventNames = {'모델 LKAS 조향 개입';'실차 좌측 이탈 경고'; ...
              '실차 우측 이탈 경고';'차선 인식 무효'; ...
              '실차 조향 RMS 1.2deg 초과'};
% 좌/우 이탈 경고만 1초 이벤트 병합 결과를 사용하고, 조향 모델/RMS 등은 원본대로 집계.
eventSignals = {LKAS_simActive & analysisMask; ...
                LKAS_warningL_merged; ...
                LKAS_warningR_merged; ...
                LKAS_sensorWarn & analysisMask; ...
                LKAS_rmsOver & analysisMask};
eventStarts = cell(numel(eventNames),1);
eventEnds   = cell(numel(eventNames),1);
eventCount  = zeros(numel(eventNames),1);
eventTypeCol = cell(0,1);
eventStartCol = zeros(0,1);
eventEndCol = zeros(0,1);
eventDurCol = zeros(0,1);    % 첫 시작~마지막 종료를 포함한 병합 구간 길이
% 특히 좌/우 경고는 병합 구간 내 실제 ON 시간과 전체 구간 길이가 다를 수 있습니다.
eventActiveCol = zeros(0,1); % 실제 ON이었던 샘플만 합산한 시간
eventSampStartCol = zeros(0,1);
eventSampEndCol = zeros(0,1);
for q = 1:numel(eventNames)
    eventRiseFall = diff([false; logical(eventSignals{q}(:)); false]);
    st = find(eventRiseFall == 1);
    en = find(eventRiseFall == -1) - 1;
    eventStarts{q} = st;
    eventEnds{q} = en;
    eventCount(q) = numel(st);
    if ~isempty(st)
        eventTypeCol = [eventTypeCol; repmat(eventNames(q),numel(st),1)];
        eventStartCol = [eventStartCol; double(Time(st))];
        eventEndCol = [eventEndCol; double(Time(en))];
        eventDurCol = [eventDurCol; double(Time(en)-Time(st)+Ts)];
        if q == 2
            eventRawActive = LKAS_rawWarn{1};
        elseif q == 3
            eventRawActive = LKAS_rawWarn{2};
        else
            eventRawActive = logical(eventSignals{q}(:));
        end
        activeCum = [0;cumsum(double(eventRawActive))];
        eventActiveCol = [eventActiveCol; (activeCum(en+1)-activeCum(st))*Ts];
        eventSampStartCol = [eventSampStartCol; double(st)];
        eventSampEndCol = [eventSampEndCol; double(en)];
    end
end
LKAS_EventTable = table(eventTypeCol,eventStartCol,eventEndCol,eventDurCol,eventActiveCol, ...
    eventSampStartCol,eventSampEndCol, ...
    'VariableNames',{'Event','Start_s','End_s','Duration_s','Active_s','Start_Index','End_Index'});
LKAS_EventTable = sortrows(LKAS_EventTable,'Start_s');

validSim = LKAS_valid & analysisMask & isfinite(LKAS_simCenterErr) & isfinite(LKAS_centerErr);
fprintf('\n=============== LKAS 이벤트 실행 로그 ===============\n');
fprintf('분석 시간: %.2f ~ %.2f초 (%.1f분)\n', ...
    Time(i_start),Time(i_end),(Time(i_end)-Time(i_start))/60);
fprintf('모델 LKAS 조향 개입: %d회\n',eventCount(1));
fprintf('실차 좌측 차선 이탈 경고: 원시 %d회 -> 1초 병합 %d회\n', ...
        LKAS_rawWarnCount(1),eventCount(2));
fprintf('실차 우측 차선 이탈 경고: 원시 %d회 -> 1초 병합 %d회\n', ...
        LKAS_rawWarnCount(2),eventCount(3));
assert(eventCount(2) <= LKAS_rawWarnCount(1) && eventCount(3) <= LKAS_rawWarnCount(2), ...
       'LKAS: 병합 후 경고 횟수가 증가했습니다.');
fprintf('차선 인식 무효 연속 구간: %d회\n',eventCount(4));
fprintf('차선 유효 비율: %.2f%%\n',100*mean(LKAS_valid(i_start:i_end)));
fprintf('LKAS-003: 0.5~3Hz / 2초 RMS, 기준 %.1f도 이하\n',LKAS_rmsLimit);
fprintf('LKAS-003 평가 가능 샘플: %d개 / 초과 연속 구간: %d회 / 초과 샘플: %d개\n', ...
    sum(LKAS_rmsEligible(i_start:i_end)), eventCount(5), ...
    sum(LKAS_rmsOver(i_start:i_end)));
if ~any(LKAS_rmsEligible(i_start:i_end))
    fprintf('LKAS-003 실차 로그 흔들림: 평가 불가 (주행/센서 유효 구간 없음)\n');
elseif eventCount(5) == 0
    fprintf('LKAS-003 실차 로그 흔들림: PASS (초과 구간 없음)\n');
else
    fprintf('LKAS-003 실차 로그 흔들림: FAIL (%d개 초과 구간)\n',eventCount(5));
end
if any(validSim)
    origRmse = sqrt(mean(LKAS_centerErr(validSim).^2));
    simRmse = sqrt(mean(LKAS_simCenterErr(validSim).^2));
    fprintf('차로 중심 오차 RMS: 실차 로그 %.3fm / 가정 모델 %.3fm\n', ...
            origRmse, simRmse);
end
fprintf('이벤트별 시작/끝/지속 시간은 Workspace의 LKAS_EventTable에서 전체 확인 가능.\n');
if ~isempty(LKAS_EventTable)
    fprintf('--- 시간순 이벤트 처음 최대 30건 ---\n');
    disp(LKAS_EventTable(1:min(height(LKAS_EventTable),30),:));
end
fprintf('주의: LKAS-003 RMS는 기록된 실차 SAS_Angle 기준이며 가상 조향 모델의 성능을 뜻하지 않습니다.\n');
fprintf('주의: 모델 차량 결과는 임의 차량 응답 가정에 따른 시뮬레이션입니다.\n');
fprintf('=====================================================\n\n');

%% Figure 1: 기존 BASE 4x2 배치 유지
scrsz = get(0,'ScreenSize');
figMain = figure(1); clf(figMain);
set(figMain,'Name','Figure 1 - ADAS + LKAS 차량/GPS 재생','NumberTitle','off', ...
    'Position',[scrsz(3)/20 scrsz(4)/10 scrsz(3)*19/20 scrsz(4)*7/10]);

% 상단: 차선 및 주변 객체
ax1 = subplot(4,2,[1,2]);
hold(ax1,'on'); grid(ax1,'on');
% 전방 차선 표시 확대 모드
LKAS_zoomView = true;     % false로 바꾸면 기존 전체 도로 보기
if LKAS_zoomView
    xlim(ax1,[-20 50]); ylim(ax1,[-4 4]);
else
    xlim(ax1,[-100 120]); ylim(ax1,[-10 10]);
end
hL   = plot(ax1,nan,nan);
hR   = plot(ax1,nan,nan);
hRvr = plot(ax1,nan,nan,'g','LineWidth',2);
hLvr = plot(ax1,nan,nan,'g','LineWidth',2);
hRad = plot(ax1,nan,nan,'r--','LineWidth',2);
tL   = text(ax1,3, 3,'');
tR   = text(ax1,3,-3,'');
text(ax1,0.02,0.93,'운전 점수','Units','normalized','FontSize',10,'VerticalAlignment','top');
hScore = text(ax1,0.02,0.80,sprintf('%.1f / 100',score(i_start)),'Units','normalized','FontSize',22,'FontWeight','bold','VerticalAlignment','top');
hInfo  = text(ax1,0.02,0.18,'','Units','normalized','FontSize',10,'VerticalAlignment','top');
set(hInfo,'Position',[0.02 0.10 0],'FontSize',9,'VerticalAlignment','bottom')   % LKAS 상태 글자가 그래프 아래로 잘리지 않게 왼쪽 아래 안쪽에 맞춤
patch(ax1,vx,vy,'k','FaceColor','none','EdgeColor','k');  % 실제 로그 차량
hTgt = gobjects(1,nTgt);
for k = 1:nTgt
    hTgt(k) = patch(ax1,nan(1,4),nan(1,4),'r','FaceColor','none','EdgeColor','r');
end

% GPS: 전체 경로 + 최근 경로 + 검정 실차 차량 (좌표가 계속 갱신됨)
ax2 = subplot(4,2,[3,5,7]);
hold(ax2,'on'); grid(ax2,'on');
gpsDrawIdx = idx:20:N;  % 배경은 0.2초 간격만 그려 가볍게 유지
% GPS 경로 중 0 / NaN / Inf 표본은 지도에 그리지 않음.
gpsLonRoute = double(PosLon(gpsDrawIdx));
gpsLatRoute = double(PosLat(gpsDrawIdx));
gpsRouteOK = isfinite(gpsLonRoute) & isfinite(gpsLatRoute) ...
           & gpsLonRoute ~= 0 & gpsLatRoute ~= 0;
gpsLonRoute(~gpsRouteOK) = NaN;
gpsLatRoute(~gpsRouteOK) = NaN;
hGpsRoute = plot(ax2,gpsLonRoute,gpsLatRoute, ...
    'Color',[0.75 0.75 0.75],'LineWidth',0.8);
% 원래 BASE처럼 전체 GPS 경로를 한눈에 보여주는 초기/기본 화면.
% 축을 고정하므로 애니메이션 중 지도 확대/축소가 반복되지 않음.
if any(gpsRouteOK)
    gpsMinLon = min(gpsLonRoute(gpsRouteOK));
    gpsMaxLon = max(gpsLonRoute(gpsRouteOK));
    gpsMinLat = min(gpsLatRoute(gpsRouteOK));
    gpsMaxLat = max(gpsLatRoute(gpsRouteOK));
    gpsSpanLon = max(gpsMaxLon-gpsMinLon, 1e-5);
    gpsSpanLat = max(gpsMaxLat-gpsMinLat, 1e-5);
    xlim(ax2,[gpsMinLon-gpsSpanLon*gpsMapPadRatio, ...
              gpsMaxLon+gpsSpanLon*gpsMapPadRatio]);
    ylim(ax2,[gpsMinLat-gpsSpanLat*gpsMapPadRatio, ...
              gpsMaxLat+gpsSpanLat*gpsMapPadRatio]);
end
plot(ax2,PosLon(idx),PosLat(idx),'rd','LineWidth',1.5);
gpsAvailable = find(isfinite(PosLat) & isfinite(PosLon) & ...
                   PosLat ~= 0 & PosLon ~= 0);
if ~isempty(gpsAvailable)
    gpsLastIdx = gpsAvailable(end);
    plot(ax2,PosLon(gpsLastIdx),PosLat(gpsLastIdx),'bd','LineWidth',1.5);
end
hGpsTrail = plot(ax2,nan,nan,'Color',[0.92 0.48 0.10],'LineWidth',2.2);
hCur = plot(ax2,PosLon(idx),PosLat(idx),'ko', ...
    'MarkerSize',8,'MarkerFaceColor','k','LineWidth',1.5);
hGpsInfo = text(ax2,0.02,0.98,'','Units','normalized', ...
    'VerticalAlignment','top','FontSize',10,'BackgroundColor','w');
xlabel(ax2,'Longitude (deg)'); ylabel(ax2,'Latitude (deg)');
title(ax2,'GPS 실제 차량 이동 경로');
% 기본은 전체 GPS 경로 고정. 필요할 때만 gpsFollow=true로 주변 추적 사용.
nextGpsViewTime = -Inf;

% LKAS: 요청에 맞춰 중복된 '모델 좌/우' 그래프 제거.
% 로그에서 검출한 왼쪽/오른쪽 차선 여유 거리 + 속도별 경고 기준만 표시.
ax3 = subplot(4,2,4);
hold(ax3,'on'); grid(ax3,'on');
hDistL = plot(ax3,nan,nan,'b','LineWidth',1.5);
hDistR = plot(ax3,nan,nan,'r','LineWidth',1.5);
hDistTh = plot(ax3,nan,nan,'k--','LineWidth',1.2);
yline(ax3,0,':','차선 접촉');
ylabel(ax3,'차선 여유 거리 (m)');
xlabel(ax3,'기록 시간 (s)');
title(ax3,'LKAS 차선 여유 거리');
legend(ax3,{'왼쪽 차선','오른쪽 차선','경고 기준'},'Location','northeast');
ylim(ax3,[-0.5 1.5]);
hLKASinfo = text(ax3,0.02,0.98,'','Units','normalized', ...
    'FontSize',9,'VerticalAlignment','top','BackgroundColor','w');
set(hLKASinfo,'Position',[0.02 0.93 0],'Margin',1)   % 글자 상자가 그래프 위로 삐져나오지 않게 아래로 내림

% FCW Figure 1 표시: 기존 FCW 원본처럼 THW/TTC 2개 축
ax4 = subplot(4,2,6);                       % 기존 FCW 칸을 좌우로 나눔: 왼쪽 THW(ax4), 오른쪽 TTC(ax4b)
fcw_pos = get(ax4,'Position');
set(ax4,'Position',[fcw_pos(1) fcw_pos(2) fcw_pos(3)*0.44 fcw_pos(4)])
ax4b = axes('Position',[fcw_pos(1)+fcw_pos(3)*0.56 fcw_pos(2) fcw_pos(3)*0.44 fcw_pos(4)]);
fcw_lvl     = {'없음','주의','경고','위험'};
fcw_thw_max = 3;                            % THW 그래프 세로축 상한 [s] (넘는 값은 상한에 붙여서 표시)
fcw_ttc_max = 7;                           % TTC 그래프 세로축 상한 [s]
fcw_thw_ref = [1.0 1.5];                    % THW 판정 기준 [s]: 경고 1.0 / 주의 1.5
fcw_ttc_ref = [3.5 5.0];                    % TTC 판정 기준 [s]: 위험 3.5 / 경고 5.0
fcw_bg_norm = [1 1 1];                      % 배경색: 평상시 흰색
fcw_bg_warn = [1 0.88 0.88];                % 배경색: 경고 발령 중 연한 빨강
fcw_bg_nrx  = [0.85 0.85 0.85];             % 배경색: 신호 미수신 회색

title(ax4,'FCW - THW [s]'); grid(ax4,'on'); hold(ax4,'on')
xlim(ax4,[-10 0]); ylim(ax4,[0 fcw_thw_max]); yticks(ax4,[0 fcw_thw_ref fcw_thw_max]); set(ax4,'FontSize',7)
for fcw_j = 1:numel(fcw_thw_ref)
    plot(ax4,[-10 0],fcw_thw_ref([fcw_j fcw_j]),':','Color',[0.5 0.5 0.5],'LineWidth',0.8);
end
hFcwThw  = plot(ax4,nan,nan,'r','LineWidth',1.5);
hFcwTxtL = text(ax4,0.02,0.97,'','Units','normalized','FontSize',7,'VerticalAlignment','top');
hFcwNrx  = text(ax4,0.5,0.5,'신호 미수신','Units','normalized','HorizontalAlignment','center','FontSize',10,'FontWeight','bold','Visible','off');

title(ax4b,'FCW - TTC [s]'); grid(ax4b,'on'); hold(ax4b,'on')
xlim(ax4b,[-10 0]); ylim(ax4b,[0 fcw_ttc_max]); yticks(ax4b,[0 fcw_ttc_ref fcw_ttc_max]); set(ax4b,'FontSize',7)
for fcw_j = 1:numel(fcw_ttc_ref)
    plot(ax4b,[-10 0],fcw_ttc_ref([fcw_j fcw_j]),':','Color',[0.5 0.5 0.5],'LineWidth',0.8);
end
hFcwTtc  = plot(ax4b,nan,nan,'r','LineWidth',1.5);
hFcwTxtR = text(ax4b,0.02,0.97,'','Units','normalized','FontSize',7,'VerticalAlignment','top');


% CSW 그래프는 완성된 커브 이벤트/횡가속도를 표시.
ax5 = subplot(4,2,8);
hold(ax5,'on'); grid(ax5,'on');
hCSWay = plot(ax5,nan,nan,'b','LineWidth',1.25);
hCSWstartTh = yline(ax5,CSW_startTh,'r--','시작 0.6');
hCSWendTh = yline(ax5,CSW_endTh,'k:','종료 0.4');
hCSWwarn = plot(ax5,nan,nan,'rv','MarkerFaceColor','r','MarkerSize',6);
hCSWpass = plot(ax5,nan,nan,'go','MarkerFaceColor','g','MarkerSize',5);
ylabel(ax5,'|평균 횡가속도| (m/s^2)');
xlabel(ax5,'기록 시간 (s)');
title(ax5,sprintf('CSW: 완료 %d / 감속 부족 %d회',CSW_completedCount,CSW_warnCount));
hCSWinfo = text(ax5,0.02,0.96,'','Units','normalized', ...
    'VerticalAlignment','top','FontSize',8,'BackgroundColor','w');
set(hCSWinfo,'Position',[0.02 0.93 0],'Margin',1)   % 글자 상자가 그래프 위로 삐져나오지 않게 아래로 내림


%% Figure 2 삭제: 사용자 요청에 따라 성능 비교 Figure를 만들지 않음
plotIdx = i_start:i_step:i_end;  % Figure 3 이벤트 타임라인 전용

%% Figure 3: 전체 구간 이벤트 타임라인 / 1분당 횟수 (재생 시작 전에 표시)
figEvents = figure(3); clf(figEvents);
set(figEvents,'Name','Figure 3 - LKAS 작동/경고/조향각 RMS', ...
    'NumberTitle','off','Position',[90 65 1250 900]);
% 그래프는 다운샘플을 사용하되, 10ms로 발생한 짧은 이벤트를 놓치지 않도록
% 모든 ON/OFF 및 토크 부호 전환의 앞뒤 샘플을 추가.
changeIdx = find(diff(LKAS_torqueReq) ~= 0 | ...
                 diff(double(LKAS_warningL)) ~= 0 | ...
                 diff(double(LKAS_warningR)) ~= 0 | ...
                 diff(double(LKAS_valid)) ~= 0 | ...
                 diff(double(LKAS_rmsOver)) ~= 0) + 1;
timelineIdx = [plotIdx(:);changeIdx(:);changeIdx(:)-1];
timelineIdx = timelineIdx(timelineIdx >= i_start & timelineIdx <= i_end);
timelineIdx = unique(timelineIdx);

axE1 = subplot(5,1,1);
stairs(axE1,Time(timelineIdx),LKAS_torqueReq(timelineIdx),'Color',[0.1 0.55 0.25], ...
       'LineWidth',1); grid(axE1,'on');
ylim(axE1,[-3.5 3.5]);
% 모델 토크 요청은 -3, 0, +3 중 하나이며, 눈금도 요청 크기에 맞춰 고정.
set(axE1,'YTick',[-3 0 3],'YTickLabel',{'-3','0','+3'});
ylabel(axE1,'조향 토크 요청 (±3, 임의 단위)');
title(axE1,sprintf('모델 LKAS 조향 개입: %d회 (연속 활성 구간 기준)',eventCount(1)));

axE2 = subplot(5,1,2); hold(axE2,'on'); grid(axE2,'on');
stairs(axE2,Time(timelineIdx),double(LKAS_warningL(timelineIdx)),'b');
stairs(axE2,Time(timelineIdx),double(LKAS_warningR(timelineIdx)),'r');
ylim(axE2,[-0.2 1.3]); ylabel(axE2,'실제 경고 ON/OFF');
title(axE2,'LKAS-002: 원시 경고 표시 / 1초 이내 같은 방향 재발생은 횟수만 병합');
legend(axE2,{sprintf('좌측 %d회',eventCount(2)), ...
             sprintf('우측 %d회',eventCount(3))},'Location','northeast');

axE3 = subplot(5,1,3); hold(axE3,'on'); grid(axE3,'on');
stairs(axE3,Time(timelineIdx),double(LKAS_valid(timelineIdx)),'Color',[0.25 0.25 0.25]);
ylim(axE3,[-0.2 1.3]); ylabel(axE3,'Quality 유효');
title(axE3,'양쪽 Quality >= 2이면 1, 아니면 0');
% LKAS-003: 곡선 주행의 절대 조향각이 아닌 0.5~3Hz 흔들림 RMS를 검증.
axE4 = subplot(5,1,4); hold(axE4,'on'); grid(axE4,'on');
plot(axE4,Time(timelineIdx),LKAS_rmsVisible(timelineIdx), ...
    'Color',[0.58 0.20 0.68], 'LineWidth',1.0);
rmsFailTrace = LKAS_rmsVisible(timelineIdx);
rmsFailTrace(~LKAS_rmsOver(timelineIdx)) = NaN;
plot(axE4,Time(timelineIdx),rmsFailTrace,'r','LineWidth',1.6);
yline(axE4,LKAS_rmsLimit,'r--','1.2deg 기준');
ylabel(axE4,'최근 2초 RMS (deg)');
title(axE4,sprintf('LKAS-003: 실차 조향 0.5~3Hz RMS / 초과 %d회',eventCount(5)));
legend(axE4,{'실차 조향 RMS','기준 초과 구간','1.2deg 기준'},'Location','northeast');
linkaxes([axE1 axE2 axE3 axE4],'x');
xlim(axE1,[Time(i_start) Time(i_end)]);

axE5 = subplot(5,1,5); grid(axE5,'on');
minuteEdges = Time(i_start):60:(Time(i_end)+60);
if numel(minuteEdges) < 2
    minuteEdges = [Time(i_start),Time(i_end)+Ts];
end
minuteCenters = (minuteEdges(1:end-1)+minuteEdges(2:end))/2;
interventionPerMinute = histcounts(Time(eventStarts{1}),minuteEdges);
leftWarnPerMinute = histcounts(Time(eventStarts{2}),minuteEdges);
rightWarnPerMinute = histcounts(Time(eventStarts{3}),minuteEdges);
rmsFailPerMinute = histcounts(Time(eventStarts{5}),minuteEdges);
bar(axE5,minuteCenters,[interventionPerMinute(:), ...
    leftWarnPerMinute(:),rightWarnPerMinute(:),rmsFailPerMinute(:)],'grouped');
xlim(axE5,[Time(i_start) Time(i_end)]);
ylabel(axE5,'이벤트 수'); xlabel(axE5,'기록 시간 (초)');
legend(axE5,{'모델 조향 개입','실차 좌측 경고','실차 우측 경고','실차 RMS 초과'}, ...
       'Location','northeast');
title(axE5,'1분 구간별 새로 시작한 이벤트 횟수');
drawnow; % 전체 이벤트 그래프를 사용자에게 먼저 보여줌
fprintf('[LKAS 5/5] Figure 1/3 생성 완료. Figure 2는 제거함.\n');

%% Figure 4: CSW 전체 커브/등급/감속/경고 시간별 요약 (Figure 3과 독립)
% 요구사항 CSW-001~005 판단 결과만 시각화. 기존 CSW 판단식/점수/LKAS 로직은 변경하지 않음.
% 주의: 커브 등급은 종료된 유효 커브에 대해 사후 확정된 값임.
%       진행 중 또는 무효로 폐기된 커브는 등급/경고/감속 비교에 포함하지 않음.
figCSW = figure(4); clf(figCSW);
set(figCSW,'Name','Figure 4 - CSW 커브/감속/경고 전체 타임라인', ...
    'NumberTitle','off','Position',[120 50 1250 920]);

% 전체 횡가속도는 간격을 줄여 시각화하되, 완료 커브 경계는 반드시 포함.
cswEdgeIdx = [CSW_stIndex(:); CSW_enIndex(:); ...
              max(i_start, CSW_stIndex(:)-1); min(i_end, CSW_enIndex(:)+1)];
cswPlotIdx = unique([plotIdx(:); cswEdgeIdx]);
cswPlotIdx = cswPlotIdx(cswPlotIdx >= i_start & cswPlotIdx <= i_end);
cswPlotTime = CSW_time(cswPlotIdx);
cswGradeTrace = CSW_grade(cswPlotIdx);   % 미확정/무효 구간은 0

% ① 0.5초 평균 횡가속도 절댓값 / 진입(0.6) 및 종료(0.4) 기준
axC1 = subplot(5,1,1); hold(axC1,'on'); grid(axC1,'on');
plot(axC1,cswPlotTime,CSW_ay(cswPlotIdx),'Color',[0.12 0.43 0.78], ...
    'LineWidth',0.85);
yline(axC1,CSW_startTh,'r--','시작 0.6');
yline(axC1,CSW_endTh,'k:','종료 0.4');
if CSW_completedCount > 0
    plot(axC1,CSW_startS,CSW_ay(CSW_stIndex),'go','MarkerSize',4, ...
        'MarkerFaceColor','g');
    plot(axC1,CSW_endS,CSW_ay(CSW_enIndex),'rv','MarkerSize',5, ...
        'MarkerFaceColor','r');
end
ylabel(axC1,'|a_y| (m/s^2)');
title(axC1,sprintf('CSW-001: 0.5초 평균 횡가속도 / 완료 %d회 / 폐기 %d회', ...
    CSW_completedCount, CSW_discarded));

% ② 구간별 등급 (커브 끝난 뒤 소급해서 표시). 0은 비커브/무효임.
axC2 = subplot(5,1,2); hold(axC2,'on'); grid(axC2,'on');
stairs(axC2,cswPlotTime,double(cswGradeTrace),'Color',[0.54 0.26 0.69], ...
    'LineWidth',1.3);
set(axC2,'YTick',[0 1 2 3], ...
    'YTickLabel',{'없음','작은','중간','큰'});
ylim(axC2,[-0.25 3.35]);
ylabel(axC2,'커브 등급');
title(axC2,sprintf('CSW-002: 작은 %d / 중간 %d / 큰 %d회 (완료된 커브만)', ...
    sum(CSW_gradeCol==1),sum(CSW_gradeCol==2),sum(CSW_gradeCol==3)));

% ③ 커브 종료 시점별 실제 감속량과 요구 감속량 비교
% CSW-003 작은 커브 필요 감속 -5km/h는 요구사항 원문 그대로 유지.
axC3 = subplot(5,1,3); hold(axC3,'on'); grid(axC3,'on');
plot(axC3,CSW_endS,CSW_actualCol,'o','MarkerSize',6, ...
    'MarkerFaceColor',[0.10 0.54 0.34], ...
    'MarkerEdgeColor',[0.10 0.54 0.34],'LineStyle','none');
plot(axC3,CSW_endS,CSW_requiredCol,'s','MarkerSize',6, ...
    'MarkerFaceColor',[0.86 0.45 0.07], ...
    'MarkerEdgeColor',[0.86 0.45 0.07],'LineStyle','none');
yline(axC3,0,':');
ylabel(axC3,'감속량 (km/h)');
legend(axC3,{'실제 감속량','필요 감속량'},'Location','northeast');
title(axC3,'CSW-003: 커브 종료 시각의 실제 감속량 vs 등급별 필요 감속량');

% ④ CSW-004: 완료된 이벤트 결과. 경고는 종료 시점에만 발생(10ms 펄스).
% 전체 시간에서 펄스가 너무 가늘어 보이지 않도록 종료 시점 마커로 표시.
axC4 = subplot(5,1,4); hold(axC4,'on'); grid(axC4,'on');
plot(axC4,CSW_endS(~CSW_warnCol),zeros(nnz(~CSW_warnCol),1),'go', ...
    'MarkerSize',6,'MarkerFaceColor','g','LineStyle','none');
plot(axC4,CSW_endS(CSW_warnCol),ones(nnz(CSW_warnCol),1),'rv', ...
    'MarkerSize',7,'MarkerFaceColor','r','LineStyle','none');
set(axC4,'YTick',[0 1],'YTickLabel',{'정상','감속 부족'});
ylim(axC4,[-0.35 1.35]);
ylabel(axC4,'종료 결과');
title(axC4,sprintf('CSW-004: 감속 부족 경고 %d회 / 정상 %d회', ...
    CSW_warnCount, CSW_completedCount-CSW_warnCount));
legend(axC4,{'감속 기준 충족','감속 부족 경고'},'Location','northeast');

% 분석 구간의 시간 축을 동기화해서 한 시각의 4가지 지표를 함께 확대 가능.
linkaxes([axC1 axC2 axC3 axC4],'x');
xlim(axC1,[CSW_time(i_start) CSW_time(i_end)]);

% ⑤ 1분별 완료 커브 등급/경고 횟수. 경고는 완료 커브의 부분집합이므로 별도 표시.
axC5 = subplot(5,1,5); hold(axC5,'on'); grid(axC5,'on');
cswMinuteEdges = CSW_time(i_start):60:(CSW_time(i_end)+60);
if numel(cswMinuteEdges) < 2
    cswMinuteEdges = [CSW_time(i_start),CSW_time(i_end)+Ts];
end
cswMinuteCenters = (cswMinuteEdges(1:end-1)+cswMinuteEdges(2:end))/2;
cswSmallMinute = histcounts(CSW_endS(CSW_gradeCol==1),cswMinuteEdges);
cswMiddleMinute = histcounts(CSW_endS(CSW_gradeCol==2),cswMinuteEdges);
cswLargeMinute = histcounts(CSW_endS(CSW_gradeCol==3),cswMinuteEdges);
cswWarningMinute = histcounts(CSW_endS(CSW_warnCol),cswMinuteEdges);
bar(axC5,cswMinuteCenters,[cswSmallMinute(:) cswMiddleMinute(:) ...
    cswLargeMinute(:) cswWarningMinute(:)],'grouped');
xlim(axC5,[CSW_time(i_start) CSW_time(i_end)]);
ylabel(axC5,'완료 횟수'); xlabel(axC5,'실차 기록 시간 (s)');
legend(axC5,{'작은 커브','중간 커브','큰 커브','감속 부족 경고'}, ...
    'Location','northeast');
title(axC5,'1분 단위 커브 완료/경고 횟수 (경고는 커브 이벤트에 중복 집계)');

% Figure 4에 그린 이벤트 수와 CSW_EventTable의 일치 여부 확인.
assert(sum(cswSmallMinute)+sum(cswMiddleMinute)+sum(cswLargeMinute) == ...
       CSW_completedCount,'Figure 4: 커브 완료 건수 집계 불일치');
assert(sum(cswWarningMinute) == CSW_warnCount, ...
       'Figure 4: 경고 건수 집계 불일치');
CSW_MinuteTable = table(cswMinuteEdges(1:end-1)',cswMinuteEdges(2:end)', ...
    cswSmallMinute(:),cswMiddleMinute(:),cswLargeMinute(:),cswWarningMinute(:), ...
    'VariableNames',{'Start_s','End_s','Small','Medium','Large','Warning'});
drawnow;
fprintf('[CSW Figure 4] 커브 등급/감속/경고/분당 집계 그래프 생성 완료.\n');
fprintf('[CSW Figure 4] 상세 이벤트: CSW_EventTable / 분당 집계: CSW_MinuteTable\n');
fprintf('[GUI] Figure 1/3/4 생성 완료. Figure 2는 사용하지 않음.\n');

%% Figure 5: FCW 6항목 검증 (두 번째 첨부 코드)
% FCW 검증
fv_match_pass = 50;                 % 카메라 거리 5 m 이내 일치율 합격선 [%]
fv_tol_d      = 5;                  % 거리 일치 허용 오차 [m]
fv_step       = 20;                 % 산점도 표시용 솎기 간격 (판정·수치는 전체 프레임 기준)
fv_ok_col     = [0 0.5 0];
fv_ng_col     = [0.8 0 0];
fv_pf         = {'불합격','합격'};
fv_after      = ((1:fcw_N)' >= i_start) & ((1:fcw_N)' <= i_end);

fv_scr = get(0,'ScreenSize');
fv_fig = figure(5); clf(fv_fig);
set(fv_fig,'Name','Figure 5 - FCW 검증','NumberTitle','off', ...
    'Position',[fv_scr(3)/20 fv_scr(4)/10 fv_scr(3)*18/20 fv_scr(4)*7/10]);

% --- 요구 1: 타깃 판정 (신뢰도 2 이상, 횡방향 위치 1.5 m 이내) + 10 ms 주기
fv_q     = double(min(qual_l(1:fcw_N), qual_r(1:fcw_N)));
fv_t     = Time(1:fcw_N);
fv_dt_ng = sum(abs(diff(fv_t) - Ts) > Ts/20);                                   % 10 ms 에서 0.5 ms 넘게 벗어난 샘플 수
fv_c1_ng = sum(fcw_tgt & ~((abs(fcw_latPos) <= 1.5) & (fv_q >= 2)));            % 판정됐는데 조건 미충족
fv_c2_ng = sum(~fcw_tgt & (abs(fcw_latPos) <= 1.5) & (fv_q >= 2) & (fcw_dist < fcw_dist_max));   % 조건 충족인데 누락
fv_ok1   = (fv_dt_ng == 0) && (fv_c1_ng == 0) && (fv_c2_ng == 0);

subplot(2,3,1); hold on; grid on
fv_p   = find(fv_after & (fcw_dist < fcw_dist_max));
fv_p   = fv_p(1:fv_step:end);
fv_jit = mod(fv_p,7)/7*0.3 - 0.15;                                              % 이산값(신뢰도)이 겹치지 않게 살짝 흩뿌림
fv_in  = fcw_tgt(fv_p);
plot(fcw_latPos(fv_p(~fv_in)), fv_q(fv_p(~fv_in)) + fv_jit(~fv_in), '.', 'Color',[0.75 0.75 0.75], 'MarkerSize',4, 'DisplayName','내 차로 아님');
plot(fcw_latPos(fv_p(fv_in)),  fv_q(fv_p(fv_in))  + fv_jit(fv_in),  '.', 'Color',[0 0.35 0.8],    'MarkerSize',4, 'DisplayName','내 차로 전방 차량');
xlim([-6 6]); ylim([-0.5 3.5]); yticks(0:3)
plot([-1.5 -1.5],[-0.5 3.5],'r--','HandleVisibility','off');
plot([ 1.5  1.5],[-0.5 3.5],'r--','HandleVisibility','off');
plot([-6 6],[1.5 1.5],'r--','HandleVisibility','off');                          % 신뢰도 2 이상 / 미만 경계
xlabel('횡방향 위치 [m]'); ylabel('신뢰도 (좌·우 중 낮은 값)'); set(gca,'FontSize',8)
legend('Location','southeast','FontSize',7);
title({sprintf('요구1 타깃 판정: %s', fv_pf{fv_ok1+1}), ...
       sprintf('판정 오류 %d건 / 누락 %d건, 10ms 이탈 %d개', fv_c1_ng, fv_c2_ng, fv_dt_ng)}, ...
       'Color', fv_ok1*fv_ok_col + ~fv_ok1*fv_ng_col, 'FontSize',9);

% --- 요구 2: 위험도 3단계 (30 km/h 이상, THW·TTC·거리 기준)
fv_chk  = max([1*(fcw_act & (fcw_thw < 1.5)), ...
               2*(fcw_act & ((fcw_thw < 1.0) | (fcw_ttc < 5.0))), ...
               3*(fcw_act & ((fcw_ttc < 3.5) | (fcw_dist < 5)))], [], 2);       % 요구 문장대로 다시 계산
fv_mis  = sum(fv_chk ~= fcw_risk);
fv_slow = sum((fcw_risk > 0) & (fcw_speed < fcw_v_min));                           % 30 km/h 미만인데 위험도가 나온 프레임
fv_ok2  = (fv_mis == 0) && (fv_slow == 0);

subplot(2,3,2); hold on; grid on
fv_xmaxH = 5;  fv_ymaxT = 15;
fv_a  = find(fcw_act);
fv_a  = fv_a(mod(fv_a,fv_step) == 0 | fcw_risk(fv_a) >= 2);
fv_hx = min(fcw_thw(fv_a), fv_xmaxH);
fv_ty = min(fcw_ttc(fv_a), fv_ymaxT);
fv_rc = [0.80 0.80 0.80; 0.95 0.75 0.10; 0.95 0.45 0.10; 0.80 0 0];             % 위험도 0~3 색
fv_rn = {'없음','주의','경고','위험'};
for fv_j = 0:3
    fv_m = (fcw_risk(fv_a) == fv_j);
    plot(fv_hx(fv_m), fv_ty(fv_m), '.', 'Color', fv_rc(fv_j+1,:), 'MarkerSize',4, 'DisplayName', fv_rn{fv_j+1});
end
fv_5 = find(fcw_act & (fcw_dist < 5));
plot(min(fcw_thw(fv_5),fv_xmaxH), min(fcw_ttc(fv_5),fv_ymaxT), 'ks', 'MarkerSize',5, 'DisplayName','거리 5m 미만');
xlim([0 fv_xmaxH]); ylim([0 fv_ymaxT])
plot([1.0 1.0],[0 fv_ymaxT],'k:','HandleVisibility','off');
plot([1.5 1.5],[0 fv_ymaxT],'k:','HandleVisibility','off');
plot([0 fv_xmaxH],[3.5 3.5],'k:','HandleVisibility','off');
plot([0 fv_xmaxH],[5.0 5.0],'k:','HandleVisibility','off');
xlabel('THW [s] (5초 초과는 5에 표시)'); ylabel('TTC [s] (15초 초과·접근 아님은 15에 표시)'); set(gca,'FontSize',8)
legend('Location','northeast','FontSize',7);
title({sprintf('요구2 위험도 3단계: %s', fv_pf{fv_ok2+1}), ...
       sprintf('재계산 불일치 %d프레임, 30km/h 미만 판정 %d프레임', fv_mis, fv_slow)}, ...
       'Color', fv_ok2*fv_ok_col + ~fv_ok2*fv_ng_col, 'FontSize',9);

% --- 요구 3: 안전거리 미준수 (THW 1.5초 미만이 3초 이상)
fv_d3  = (fcw_e - fcw_s + 1) * Ts;                                              % THW 1.5초 미만 구간별 지속시간 [s]
fv_n3  = sum(fv_d3 >= 3);
fv_ok3 = (fv_n3 == fcw_distNotCnt);

subplot(2,3,3); hold on; grid on
if isempty(fv_d3)
    text(0.5,0.5,'THW 1.5초 미만 구간 없음','Units','normalized','HorizontalAlignment','center');
else
    bar(fv_d3, 'FaceColor',[0.7 0.7 0.7]);
    fv_d3b = fv_d3;  fv_d3b(fv_d3 < 3) = NaN;
    bar(fv_d3b, 'FaceColor',[0.85 0.2 0.2]);                                    % 3초 이상(미준수 1건으로 기록)
    plot([0 numel(fv_d3)+1],[3 3],'k--');
    xlim([0 numel(fv_d3)+1]); ylim([0 max([fv_d3; 3.5])*1.1])
end
xlabel('THW 1.5초 미만 구간 번호'); ylabel('지속시간 [s]'); set(gca,'FontSize',8)
title({sprintf('요구3 안전거리 미준수: %s', fv_pf{fv_ok3+1}), ...
       sprintf('%d구간 중 3초 이상 %d건 (기록 %d건)', numel(fv_d3), fv_n3, fcw_distNotCnt)}, ...
       'Color', fv_ok3*fv_ok_col + ~fv_ok3*fv_ng_col, 'FontSize',9);

% --- 요구 3: 카메라 측정값과 거리 5 m 이내 일치 (합격선 fv_match_pass %)
fv_ok4 = isfinite(fcw_distMatch) && (100*fcw_distMatch >= fv_match_pass);

subplot(2,3,4); hold on; grid on
fv_cm = find(fcw_cmp);
fv_cm = fv_cm(1:fv_step:end);
plot(fcw_camDist(fv_cm), fcw_dist(fv_cm), '.', 'Color',[0 0.35 0.8], 'MarkerSize',4, 'DisplayName','프레임');
plot([0 150],[0 150],'k-','DisplayName','완전 일치');
plot([0 150],[0 150]+fv_tol_d,'r--','DisplayName','±5 m');
plot([0 150],[0 150]-fv_tol_d,'r--','HandleVisibility','off');
xlim([0 150]); ylim([0 150])
xlabel('카메라 측정 거리 [m]'); ylabel('퓨전 타깃 거리 [m]'); set(gca,'FontSize',8)
legend('Location','northwest','FontSize',7);
title({sprintf('요구3 카메라 거리 일치: %s', fv_pf{fv_ok4+1}), ...
       sprintf('5m 이내 %.1f%% (합격선 %d%%), 비교 %d프레임', 100*fcw_distMatch, fv_match_pass, sum(fcw_cmp))}, ...
       'Color', fv_ok4*fv_ok_col + ~fv_ok4*fv_ng_col, 'FontSize',9);

% --- 요구 3: 양산 FCW 출력과 시간 1.0초 이내 일치 (양산 FCW 시작 시점 주변 ±3초)
fv_ok5 = ~isempty(fcw_prod_s) && all(fcw_match);

subplot(2,3,5); hold on; grid on
if isempty(fcw_prod_s)
    text(0.5,0.5,'양산 FCW 시작 없음 (판정 불가)','Units','normalized','HorizontalAlignment','center');
    fv_t5 = '판정 불가';  fv_s5 = '양산 FCW 시작 0건';
else
    fv_o = fcw_prod_s(1);
    fv_k = max(fv_o-300,1):min(fv_o+300,fcw_N);
    fv_x = (fv_k - fv_o) * Ts;
    patch([-1 1 1 -1],[-0.2 -0.2 3.4 3.4],[1 0.9 0.5],'FaceAlpha',0.4,'EdgeColor','none','DisplayName','±1.0초 일치 창');
    stairs(fv_x, fcw_risk(fv_k), 'b', 'LineWidth',1.5, 'DisplayName','내 위험도');
    stairs(fv_x, 3*double(fcw_prodStatus(fv_k) > 0), 'r--', 'LineWidth',1.5, 'DisplayName','양산 FCW (켜짐=3으로 표시)');
    fv_oo = fcw_our_s(abs(fcw_our_s - fv_o) <= fcw_hold_n);
    plot((fv_oo - fv_o)*Ts, 2*ones(size(fv_oo)), 'bv', 'MarkerFaceColor','b', 'DisplayName','내 경고 시작');
    xlim([-3 3]); ylim([-0.2 3.4]); yticks(0:3); yticklabels(fv_rn)
    fv_t5 = fv_pf{fv_ok5+1};
    fv_s5 = sprintf('양산 FCW 시작 %d건 중 %d건 일치 (첫 번째만 표시)', numel(fcw_match), sum(fcw_match));
end
xlabel('양산 FCW 시작 기준 시간 [s]'); set(gca,'FontSize',8)
legend('Location','southwest','FontSize',7);
title({sprintf('요구3 양산 FCW 일치: %s', fv_t5), fv_s5}, ...
       'Color', fv_ok5*fv_ok_col + ~fv_ok5*fv_ng_col, 'FontSize',9);

% --- 요구 4: 위험도가 주의 이상이면 단계별 경고를 최소 1.0초 발령
fv_we  = find(diff([fcw_w; 0]) == -1);
fv_nw  = fv_we - fcw_ep_s + 1;                                                  % 경고 구간별 지속 샘플 수
fv_dw  = fv_nw * Ts;
fv_cut = (fv_we < fcw_N) & fcw_nrx(min(fv_we+1, fcw_N));                        % 미수신 때문에 도중에 끊긴 경고
fv_unw = sum(fcw_warn < fcw_risk);                                              % 위험도보다 낮은 단계로 발령된 프레임
fv_ok6 = all(fv_nw(~fv_cut) >= fcw_hold_n) && (fv_unw == 0);

subplot(2,3,6); hold on; grid on
if isempty(fv_dw)
    text(0.5,0.5,'경고 발령 없음','Units','normalized','HorizontalAlignment','center');
else
    bar(fv_dw, 'FaceColor',[0.3 0.55 0.85]);
    if any(fv_cut), fv_dwc = fv_dw;  fv_dwc(~fv_cut) = NaN;  bar(fv_dwc, 'FaceColor',[0.6 0.6 0.6]); end   % 회색 = 미수신으로 중단
    plot([0 numel(fv_dw)+1],[1 1],'r--');
    xlim([0 numel(fv_dw)+1]); ylim([0 max([fv_dw; 1.2])*1.1])
end
xlabel('경고 발령 번호 (회색: 미수신으로 중단)'); ylabel('지속시간 [s]'); set(gca,'FontSize',8)
fv_dwn = fv_dw(~fv_cut);
if isempty(fv_dwn), fv_min6 = NaN; else, fv_min6 = min(fv_dwn); end
title({sprintf('요구4 경고 최소 1.0초: %s', fv_pf{fv_ok6+1}), ...
       sprintf('%d회 중 %d회 통과 (최소 %.2f초), 미수신 중단 %d회 제외, 미발령 %d프레임', numel(fv_dw)-sum(fv_cut), sum(fv_nw(~fv_cut) >= fcw_hold_n), fv_min6, sum(fv_cut), fv_unw)}, ...
       'Color', fv_ok6*fv_ok_col + ~fv_ok6*fv_ng_col, 'FontSize',9);

fv_okAll = [fv_ok1 fv_ok2 fv_ok3 fv_ok4 fv_ok5 fv_ok6];
if exist('sgtitle','file')
    sgtitle(sprintf('FCW 검증: 항목 %d개 중 %d개 합격', numel(fv_okAll), sum(fv_okAll)));
end
drawnow

fprintf('--- FCW 검증 ---\n');
fprintf('요구1 타깃 판정 / 10ms 주기   %s\n', fv_pf{fv_ok1+1});
fprintf('요구2 위험도 3단계            %s\n', fv_pf{fv_ok2+1});
fprintf('요구3 안전거리 미준수         %s\n', fv_pf{fv_ok3+1});
fprintf('요구3 카메라 거리 일치        %s (%.1f %%, 합격선 %d %%)\n', fv_pf{fv_ok4+1}, 100*fcw_distMatch, fv_match_pass);
fprintf('요구3 양산 FCW 일치           %s\n', fv_t5);
fprintf('요구4 경고 최소 1.0초         %s\n', fv_pf{fv_ok6+1});
fprintf('[FCW] Figure 5 검증 출력 완료.\n');
% FCW 검증 end



%% Figure 6: DDS-001~005 점수 추이/이벤트 수 (Figure 1/3/4/5 변경 없음)
figDDS = figure(6); clf(figDDS);
set(figDDS,'Name','Figure 6 - 운전자 점수 100점 / 감점 / 가점', ...
    'NumberTitle','off','Position',[130 90 1200 780]);
axD1 = subplot(3,1,1); hold(axD1,'on'); grid(axD1,'on');
ddsPlotIdx = unique([i_start:i_step:i_end,find(DDS_delta~=0)']);
ddsPlotIdx = ddsPlotIdx(ddsPlotIdx>=i_start & ddsPlotIdx<=i_end);
plot(axD1,DDS_time(ddsPlotIdx),DDS_score(ddsPlotIdx),'Color',[0.10 0.43 0.75],'LineWidth',1.25);
ylim(axD1,[0 101]); ylabel(axD1,'점수 (0~100)');
title(axD1,sprintf('DDS 운전자 점수: 시작 100점 / 최종 %.1f점',DDS_finalScore));

axD2 = subplot(3,1,2); hold(axD2,'on'); grid(axD2,'on');
negIdx = find(DDS_delta<0 & DDS_window);
posIdx = find(DDS_delta>0 & DDS_window);
plot(axD2,DDS_time(negIdx),DDS_delta(negIdx),'rv','MarkerSize',5,'MarkerFaceColor','r');
plot(axD2,DDS_time(posIdx),DDS_delta(posIdx),'g^','MarkerSize',5,'MarkerFaceColor','g');
yline(axD2,0,'k:'); ylabel(axD2,'순 점수 변화');
legend(axD2,{'순 감점','순 가점'},'Location','best');
title(axD2,'점수 변동 이벤트 (동시 발생 시 순변화로 표시)');
linkaxes([axD1 axD2],'x');
xlim(axD1,[DDS_time(i_start) DDS_time(i_end)]);

axD3 = subplot(3,1,3); hold(axD3,'on'); grid(axD3,'on');
ddsMinuteEdges = DDS_time(i_start):60:(DDS_time(i_end)+60);
if numel(ddsMinuteEdges)<2
    ddsMinuteEdges = [DDS_time(i_start),DDS_time(i_end)+Ts];
end
ddsMinuteCenters = (ddsMinuteEdges(1:end-1)+ddsMinuteEdges(2:end))/2;
negativeEvents = DDS_EventTable.Delta < 0;
positiveEvents = DDS_EventTable.Delta > 0;
DDS_penMinute = histcounts(DDS_EventTable.Time_s(negativeEvents),ddsMinuteEdges);
DDS_posMinute = histcounts(DDS_EventTable.Time_s(positiveEvents),ddsMinuteEdges);
bar(axD3,ddsMinuteCenters,[DDS_penMinute(:),DDS_posMinute(:)],'grouped');
legend(axD3,{'감점 건수','가점 건수'},'Location','best');
xlim(axD3,[DDS_time(i_start) DDS_time(i_end)]);
xlabel(axD3,'기록 시간 (s)'); ylabel(axD3,'건수');
title(axD3,'1분당 감점·가점 발생 횟수');
DDS_MinuteTable = table(ddsMinuteEdges(1:end-1)',ddsMinuteEdges(2:end)', ...
    DDS_penMinute(:),DDS_posMinute(:), ...
    'VariableNames',{'Start_s','End_s','PenaltyCount','BonusCount'});
assert(sum(DDS_penMinute)==DDS_TotalPenalties && sum(DDS_posMinute)==DDS_TotalBonuses, ...
       'DDS: 분당 이벤트 수 합계가 DDS_EventTable과 다릅니다.');
drawnow;
fprintf('[DDS Figure 6] 점수 추이/이벤트/분당 가감점 그래프 완료.\n');

% 메인 Figure 활성화. LKAS Figure 3, CSW Figure 4, FCW Figure 5, DDS Figure 6 유지.
figure(figMain);

%% 재생: 10ms 계산 결과를 GUI 재생 프레임만 건너뛰어 표시
if runPlayback
fprintf('[GUI] 재생 시작: %d개 프레임 (화면은 매 프레임 갱신, LKAS 계산 10ms 유지)\n', ...
        numel(i_start:playStep:i_end));
for i = i_start:playStep:i_end
    if ~isgraphics(hCur), break, end
    if mod(i-i_start,playStep*300)==0
        fprintf('[GUI] 재생 %.1f%% (t = %.1fs)\n',100*(i-i_start)/(i_end-i_start),Time(i));
    end

    % Quality 무효/NaN이면 차선 그래프를 그리지 않음 (오염 데이터 전파 방지)
    if ~LKAS_valid(i) || ~isfinite(vr_l(i)) || ~isfinite(vr_r(i))
        set([hL hR hLvr hRvr],'XData',nan,'YData',nan);
        x_l_vr = [];
        x_r_vr = [];
    else
        x_l_vr = 0:0.5:min(max(vr_l(i),0),120);
        x_r_vr = 0:0.5:min(max(vr_r(i),0),120);
    end
    pl = [c3_l(i) c2_l(i) c1_l(i) c0_l(i)];
    pr = [c3_r(i) c2_r(i) c1_r(i) c0_r(i)];
    if LKAS_valid(i)
        set(hL,   'XData',x_temp, 'YData',-polyval(pl,x_temp));
        set(hR,   'XData',x_temp, 'YData',-polyval(pr,x_temp));
        set(hLvr, 'XData',x_l_vr, 'YData',-polyval(pl,x_l_vr));
        set(hRvr, 'XData',x_r_vr, 'YData',-polyval(pr,x_r_vr));
    end
    set(hRad, 'XData',x_temp, 'YData',c2_radar(i)*x_temp.^2);
    set(tL,'String',num2str(qual_l(i)));
    set(tR,'String',num2str(qual_r(i)));

    for k = 1:nTgt
        tgtX = PosX(i,k);
        tgtY = PosY(i,k);
        % 0/200m는 미검출 또는 표시 범위 밖 센티널 값으로 쓰이는 경우가 있어 숨긴다.
        if isfinite(tgtX) && isfinite(tgtY) && tgtX > 0 && tgtX < 120 && abs(tgtY) < 30
            set(hTgt(k),'XData',vx + tgtX,'YData',vy - tgtY,'Visible','on');
        else
            set(hTgt(k),'Visible','off');
        end
    end
    % GPS 실차: 검정 마커가 기록된 경로를 따라 이동
    lonNow = double(PosLon(i));
    latNow = double(PosLat(i));
    gpsOK = isfinite(lonNow) && isfinite(latNow) && lonNow ~= 0 && latNow ~= 0;
    if gpsOK
        set(hCur,'XData',lonNow,'YData',latNow,'Visible','on');
        % 과거 5초의 실제 GPS 이동 궤적을 표시하여 이동 방향을 쉽게 확인
        trailStep = max(1, round(0.2/Ts));
        jTrail = max(i_start,i-round(5/Ts)):trailStep:i;
        jTrail = unique([jTrail i]);
        trailValid = isfinite(PosLon(jTrail)) & isfinite(PosLat(jTrail)) ...
                    & PosLon(jTrail)~=0 & PosLat(jTrail)~=0;
        set(hGpsTrail,'XData',PosLon(jTrail(trailValid)), ...
                      'YData',PosLat(jTrail(trailValid)));

        % 지도를 추적하는 경우에만 필요한 미터-위경도 변환 값
        metersPerLon = 111320*max(cosd(latNow),0.1);
        metersPerLat = 111320;
        % 일정 시간동안 지도 범위를 고정하여 차량이 실제로 전진하는 모습 표시
        if gpsFollow && Time(i)>=nextGpsViewTime
            viewEnd = min(i_end, i+round(gpsViewSeconds/Ts));
            iView = unique([i:playStep:viewEnd viewEnd]);
            lonView = double(PosLon(iView));
            latView = double(PosLat(iView));
            okView = isfinite(lonView)&isfinite(latView)&lonView~=0&latView~=0;
            if any(okView)
                lonMargin = gpsFollowMarginM/metersPerLon;
                latMargin = gpsFollowMarginM/metersPerLat;
                xlim(ax2,[min(lonView(okView))-lonMargin, max(lonView(okView))+lonMargin]);
                ylim(ax2,[min(latView(okView))-latMargin, max(latView(okView))+latMargin]);
            end
            nextGpsViewTime = Time(i)+gpsViewSeconds;
        end
        set(hGpsInfo,'String',sprintf('t = %.1fs | 검정: 실차 | %.0f km/h', ...
            Time(i),LKAS_speedKmh(i)));
    else
        set(hCur,'Visible','off');
        if gpsOriginalN < i
            set(hGpsInfo,'String',sprintf('t=%.1fs | GPS 신호 미제공 (차선/객체 영상은 재생 중)',Time(i)));
        else
            set(hGpsInfo,'String','GPS 좌표 없음 (차선/객체 영상은 재생 중)');
        end
    end
    % 상단 화면의 검정 차량은 실차 좌표계 원점에 고정 (차선이 상대적으로 이동).
    % 최종 점수 기준 미확정: 임시 점수 출력하지 않음
    set(hScore,'String',sprintf('%.1f / 100',score(i)));

    % 현재 LKAS 상태
    if LKAS_sensorWarn(i)
        LKAS_stateText = '차선 인식 실패';
    elseif LKAS_simActive(i)
        LKAS_stateText = '조향 보정 요청';
    elseif LKAS_simWarningL(i)
        LKAS_stateText = '좌측 이탈 경고';
    elseif LKAS_simWarningR(i)
        LKAS_stateText = '우측 이탈 경고';
    else
        LKAS_stateText = '정상 / READY';
    end
    set(hInfo,'String',sprintf('LKAS: %s\n토크 요청: %+.2f / 최대 3', ...
        LKAS_stateText,LKAS_torqueReq(i)));

    % 최근 10초만 LKAS subplot에 갱신 (전체 신호를 매 프레임 다시 그리지 않음)
    past = max(i_start, i - round(10/Ts));
    j = unique([past:i_step:i i]);
    set(hDistL,'XData',Time(j),'YData',LKAS_dL(j));
    set(hDistR,'XData',Time(j),'YData',LKAS_dR(j));
    set(hDistTh,'XData',Time(j),'YData',LKAS_warnDist(j));
    xlim(ax3,[max(Time(i_start),Time(i)-10), Time(i)+0.1]);
    set(hLKASinfo,'String',sprintf('%s | 차속 %.1fkm/h\n조향 요청 %+.0f | 경고 거리 %.2fm', ...
        LKAS_stateText,LKAS_speedKmh(i),LKAS_torqueReq(i),LKAS_warnDist(i)));

    % FCW (원본 THW/TTC 표시 유지; 10ms 판정값을 화면 갱신 주기마다 출력)
    if fcw_nrx(i)
        % 신호 미수신: 그래프는 비우고 회색 배경과 안내 문구만 표시
        set(ax4,'Color',fcw_bg_nrx);  set(ax4b,'Color',fcw_bg_nrx)
        set(hFcwThw,'XData',nan,'YData',nan)
        set(hFcwTtc,'XData',nan,'YData',nan)
        set(hFcwTxtL,'String','');  set(hFcwTxtR,'String','')
        set(hFcwNrx,'Visible','on')
    else
        set(hFcwNrx,'Visible','off')
        if fcw_warn(i) > 0                                       % 경고 발령 중이면 연한 빨강 배경
            set(ax4,'Color',fcw_bg_warn);  set(ax4b,'Color',fcw_bg_warn)
        else
            set(ax4,'Color',fcw_bg_norm);  set(ax4b,'Color',fcw_bg_norm)
        end

        fcw_k     = unique([max(i-fcw_win+1,1):max(1,round(.05/Ts)):i i]);
        fcw_show  = fcw_tgt(fcw_k) & ~fcw_nrx(fcw_k);            % 내 차로 타깃이 있고 신호가 정상인 구간만 선으로 표시
        fcw_thw_p = min(fcw_thw(fcw_k), fcw_thw_max);  fcw_thw_p(~fcw_show) = NaN;
        fcw_ttc_p = min(fcw_ttc(fcw_k), fcw_ttc_max);  fcw_ttc_p(~fcw_show) = NaN;
        set(hFcwThw,'XData',(fcw_k-i)*Ts,'YData',fcw_thw_p)
        set(hFcwTtc,'XData',(fcw_k-i)*Ts,'YData',fcw_ttc_p)

        set(hFcwTxtL,'String',sprintf('위험도 %s\n미준수 %d', fcw_lvl{fcw_risk(i)+1}, fcw_notcnt_cum(i)))
        if fcw_tgt(i)
            set(hFcwTxtR,'String',sprintf('거리 %.0f m (위험 5m 미만)', fcw_dist(i)))
        else
            set(hFcwTxtR,'String','거리 - (내 차로 타깃 없음)')
        end
    end
    % FCW end

    % CSW: 횡가속도와 완료 이벤트를 마지막 10초 구간에 표시.
    % 경고는 종료 10ms에 한 번만 발생하므로 이벤트 마커로 누락 없이 표시.
    set(hCSWay,'XData',CSW_time(j),'YData',CSW_ay(j));
    cswWarnEvents = (CSW_enIndex >= past & CSW_enIndex <= i) & CSW_warnCol;
    cswPassEvents = (CSW_enIndex >= past & CSW_enIndex <= i) & ~CSW_warnCol;
    set(hCSWwarn,'XData',CSW_endS(cswWarnEvents), ...
        'YData',CSW_ay(CSW_enIndex(cswWarnEvents)));
    set(hCSWpass,'XData',CSW_endS(cswPassEvents), ...
        'YData',CSW_ay(CSW_enIndex(cswPassEvents)));
    xlim(ax5,[max(CSW_time(i_start),CSW_time(i)-10),CSW_time(i)+0.1]);
    aRecent = CSW_ay(j);
    aRecent = aRecent(isfinite(aRecent));
    shownEventPeaks = CSW_ay(CSW_enIndex(cswWarnEvents | cswPassEvents));
    if isempty(aRecent)
        cswMaxY = 1.7;
    else
        cswMaxY = max(1.7,max(aRecent)+0.15);
    end
    if ~isempty(shownEventPeaks)
        cswMaxY = max(cswMaxY,max(shownEventPeaks)+0.15);
    end
    ylim(ax5,[0 cswMaxY]);
    cswVisibleEvent = find(CSW_enIndex <= i,1,'last');
    % 커브 진행 중에는 최대 횡가속도 등급과 감속 부족이 아직 확정되지 않는다.
    % CSW_grade는 완료 이벤트에 소급해서 기록되므로 실시간 확정값처럼 표시하지 않는다.
    if CSW_curve(i)
        gradeText = '커브 진행 중 (등급 종료 후 확정)';
    elseif ~CSW_inputValid(i)
        gradeText = '평가 제외 (속도/Quality/측정값 확인)';
    else
        gradeText = '커브 아님';
    end
    if ~isempty(cswVisibleEvent) && CSW_enIndex(cswVisibleEvent) >= past
        ev = cswVisibleEvent;
        if CSW_warnCol(ev)
            resultText = '감속 부족';
        else
            resultText = '기준 만족';
        end
        % 등급은 종료 시점에 확정되어, 완료된 최근 이벤트에서만 표시한다.
        confirmedGradeText = CSW_gradeNames{CSW_gradeCol(ev)};
        set(hCSWinfo,'String',sprintf('%s | 최근 %s: %s\n실제 %.1f / 필요 %.1f km/h', ...
            gradeText,confirmedGradeText,resultText, ...
            CSW_actualCol(ev),CSW_requiredCol(ev)));
    else
        set(hCSWinfo,'String',gradeText);
    end

    % limitrate는 빠른 루프에서 대부분의 화면 갱신을 건너뛸 수 있어 사용하지 않음
    drawnow
    if frame_delay > 0
        pause(frame_delay)
    end
end
fprintf('[GUI] 재생 종료. Figure 1 애니메이션 / Figure 3 LKAS / Figure 4 CSW / Figure 5 FCW / Figure 6 운전자 점수 확인.\n');
else
fprintf('[GUI] 빠른 결과 확인 모드: 재생 생략 (runPlayback=true로 애니메이션 활성화)\n');
end