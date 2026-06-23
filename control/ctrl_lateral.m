function [deltaAdd, ctrlState] = ctrl_lateral(yawRateRef, yawRate, slipAngle, vx, ctrlState, CTRL, LIM, dt)
%CTRL_LATERAL 횡방향 통합 제어기
%
% AFS : yaw rate error 기반 보조 조향
% ESC : slip angle beta 제한용 yaw moment 생성
%
% 출력:
% deltaAdd.steerAngle : 추가 조향각 [rad]
% deltaAdd.yawMoment  : 요구 yaw moment [Nm]

%% 0. 상태 변수 초기화
if ~isfield(ctrlState, 'intError')
    ctrlState.intError = 0;
end

if ~isfield(ctrlState, 'prevError')
    ctrlState.prevError = 0;
end

if ~isfield(ctrlState, 'prevSteer')
    ctrlState.prevSteer = 0;
end

%% 1. yaw rate error 계산
% yawRateRef : 목표 yaw rate
% yawRate    : 실제 yaw rate
e = yawRateRef - yawRate;

%% 2. deadband 제거
% A4 sideSlipMax 점수 손실 방지를 위해 deadband를 제거한다.
% 즉, yaw rate error를 그대로 PID에 사용한다.
e_eff = e;

%% 3. PID 제어기로 AFS 보조 조향각 계산
ctrlState.intError = ctrlState.intError + e_eff * dt;

% anti-windup
ctrlState.intError = max(-CTRL.LAT.intMax, ...
                    min( CTRL.LAT.intMax, ctrlState.intError));

de = (e_eff - ctrlState.prevError) / max(dt, 1e-6);

% gain 보정
% 기존 CTRL.LAT gain을 직접 바꾸지 않고 여기서만 보정
Kp_eff = 1.20 * CTRL.LAT.Kp;
Ki_eff = 1.00 * CTRL.LAT.Ki;
Kd_eff = 1.40 * CTRL.LAT.Kd;

delta_pid = Kp_eff * e_eff ...
          + Ki_eff * ctrlState.intError ...
          + Kd_eff * de;

%% 4. 속도에 따른 gain scheduling
% 고속에서는 조향 보조가 너무 커지면 불안정해질 수 있으므로 줄임
v_ref = 20;  % [m/s], 약 72 km/h

speedScale = min(1.2, max(0.4, v_ref / max(vx, 1)));

delta_cmd = speedScale * delta_pid;

%% 5. AFS 보조 조향각 제한
% A1/D1 안정성과 A3 응답의 균형을 위해 3도로 제한
deltaMaxAFS = deg2rad(3);

delta_cmd = max(-deltaMaxAFS, min(deltaMaxAFS, delta_cmd));

%% 6. 조향 rate limit
maxStep = LIM.MAX_STEER_RATE * dt;

delta_cmd = ctrlState.prevSteer + ...
    max(-maxStep, min(maxStep, delta_cmd - ctrlState.prevSteer));

%% 7. slip angle beta limiter
% beta가 3도보다 커지면 ESC yaw moment를 건다.
beta_th = deg2rad(3);

K_beta = 60000;   % [Nm/rad]
MzMax  = 9000;    % [Nm]

if abs(slipAngle) > beta_th
    beta_excess = abs(slipAngle) - beta_th;

    % slipAngle이 +이면 반대 방향 yaw moment
    Mz = -K_beta * sign(slipAngle) * beta_excess;

    % 속도가 높을수록 ESC 효과를 조금 키움
    escScale = min(2.0, max(0.5, vx / 20));
    Mz = escScale * Mz;
else
    Mz = 0;
end

Mz = max(-MzMax, min(MzMax, Mz));

%% 8. 출력
deltaAdd.steerAngle = delta_cmd;
deltaAdd.yawMoment  = Mz;

%% 9. 상태 업데이트
ctrlState.prevError = e_eff;
ctrlState.prevSteer = delta_cmd;

end