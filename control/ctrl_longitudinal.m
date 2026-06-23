function [forceCmd, ctrlState] = ctrl_longitudinal(vxRef, vx, ax, ctrlState, CTRL, LIM, dt)
%CTRL_LONGITUDINAL 종방향 제어기
% B1/D1에서 ABS 역할 수행
%
% 핵심:
% 시나리오 브레이크는 이미 들어가 있으므로,
% wheel slip이 커질 때 brakeRatio를 음수로 출력해서 브레이크를 빼준다.

%% 0. 상태 변수 초기화
if ~isfield(ctrlState, 'prevRelief')
    ctrlState.prevRelief = 0;
end

if ~isfield(ctrlState, 'wheelSlip')
    ctrlState.wheelSlip = zeros(4,1);
end

slip = ctrlState.wheelSlip(:);

if numel(slip) ~= 4
    slip = zeros(4,1);
end

%% 1. 기본 출력
% 추가 제동력은 넣지 않는다.
% B1 시나리오 자체가 이미 브레이크를 걸고 있기 때문.
forceCmd.Fx_total = 0;

%% 2. ABS slip 판단
kappaTarget = 0.12;

% 네 바퀴 중 가장 큰 slip 사용
slipAbsMax = max(abs(slip));

% 제동 상황 판단
isBraking = (ax < -0.3) || (vx < vxRef - 0.5);

%% 3. slip이 크면 brake relief 비율 생성
% relief = 0이면 브레이크 그대로
% relief = 1이면 브레이크를 거의 전부 빼는 방향
relief = 0;

if isBraking && vx > 2.0

    if slipAbsMax > 0.50
        relief = 0.90;
    elseif slipAbsMax > 0.35
        relief = 0.75;
    elseif slipAbsMax > 0.25
        relief = 0.60;
    elseif slipAbsMax > 0.18
        relief = 0.40;
    elseif slipAbsMax > kappaTarget
        relief = 0.25;
    else
        relief = 0.00;
    end

end

%% 4. relief rate limit
% 너무 급격히 브레이크를 빼면 jerk가 커질 수 있으므로 rate limit 적용
reliefRate = 8.0;  % [1/s]
maxStep = reliefRate * dt;

relief = ctrlState.prevRelief + ...
    max(-maxStep, min(maxStep, relief - ctrlState.prevRelief));

relief = max(0, min(0.95, relief));

%% 5. 출력
% brakeRatio를 음수로 둔다.
% ctrl_coordinator에서 이 값을 보고 brake torque를 감소시킨다.
forceCmd.brakeRatio = -relief;

%% 6. 상태 업데이트
ctrlState.prevRelief = relief;

end