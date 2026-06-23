function actuatorCmd = ctrl_coordinator(latCmd, lonCmd, verCmd, vx, VEH, CTRL, LIM)
%CTRL_COORDINATOR
% lateral / longitudinal / vertical controller 명령을 실제 actuator 명령으로 변환
%
% actuatorCmd.steerAngle   : AFS 보조 조향각 [rad]
% actuatorCmd.brakeTorque  : 4륜 추가 브레이크 토크 [Nm], [FL; FR; RL; RR]
% actuatorCmd.dampingCoeff : 4륜 감쇠 계수 [Ns/m]

%% 0. 기본값
brakeAdd = zeros(4,1);   % [FL; FR; RL; RR]

%% 1. AFS 조향 명령
if isfield(latCmd, 'steerAngle')
    steerCmd = latCmd.steerAngle;
else
    steerCmd = 0;
end

steerCmd = max(-LIM.MAX_STEER_ANGLE, min(LIM.MAX_STEER_ANGLE, steerCmd));

%% 2. 종방향 제동 명령 분배
% lonCmd.Fx_total < 0 이면 제동 요구
if isfield(lonCmd, 'Fx_total') && lonCmd.Fx_total < 0

    Fx_brake = abs(lonCmd.Fx_total);  % 총 제동력 [N]
    T_total  = Fx_brake * VEH.rw;     % 총 제동 토크 [Nm]

    % 전륜 60%, 후륜 40%
    T_front = 0.60 * T_total;
    T_rear  = 0.40 * T_total;

    brakeAdd(1) = brakeAdd(1) + T_front / 2;  % FL
    brakeAdd(2) = brakeAdd(2) + T_front / 2;  % FR
    brakeAdd(3) = brakeAdd(3) + T_rear  / 2;  % RL
    brakeAdd(4) = brakeAdd(4) + T_rear  / 2;  % RR
end
%% 2-1. ABS brake relief
% ctrl_longitudinal에서 brakeRatio < 0 이 오면
% 시나리오 브레이크를 줄이는 방향으로 추가 brake torque를 음수로 넣는다.
if isfield(lonCmd, 'brakeRatio') && lonCmd.brakeRatio < 0

    reliefRatio = abs(lonCmd.brakeRatio);

    % per-wheel 최대 브레이크 토크 기준으로 감소량 계산
    T_relief = reliefRatio * LIM.MAX_BRAKE_TRQ;

    brakeAdd = brakeAdd - T_relief * ones(4,1);
end
%% 3. ESC yaw moment를 좌우 브레이크 차이로 변환
% latCmd.yawMoment > 0 : 반시계방향 yaw moment 요구
if isfield(latCmd, 'yawMoment')
    Mz = latCmd.yawMoment;
else
    Mz = 0;
end

% 너무 작은 값은 무시
if abs(Mz) < 1
    Mz = 0;
end

% 앞/뒤 axle 분배
ratioFront = 0.60;
ratioRear  = 0.40;

tf = max(VEH.track_f, 1e-3);
tr = max(VEH.track_r, 1e-3);

% yaw moment [Nm]를 brake torque [Nm] 차이로 변환
% 힘 차이 * track = yaw moment
% brake torque = longitudinal tire force * wheel radius
dT_front = ratioFront * Mz * VEH.rw / tf;
dT_rear  = ratioRear  * Mz * VEH.rw / tr;

% 부호 규칙:
% 양의 Mz가 필요하면 왼쪽 브레이크를 키우고 오른쪽을 줄이는 방향으로 둔다.
brakeAdd(1) = brakeAdd(1) + dT_front;  % FL
brakeAdd(2) = brakeAdd(2) - dT_front;  % FR
brakeAdd(3) = brakeAdd(3) + dT_rear;   % RL
brakeAdd(4) = brakeAdd(4) - dT_rear;   % RR

%% 4. 브레이크 토크 제한
% 여기서는 scenario brake에 더해질 "추가분"이라 음수도 허용
% 최종 brake_total은 run_icc_scenario 안에서 0~MAX로 다시 제한됨
brakeAdd = max(-LIM.MAX_BRAKE_TRQ, min(LIM.MAX_BRAKE_TRQ, brakeAdd));

%% 5. 수직 감쇠 명령
if isempty(verCmd)
    dampingCmd = 1500 * ones(4,1);
else
    dampingCmd = verCmd(:);
end

if numel(dampingCmd) ~= 4
    dampingCmd = 1500 * ones(4,1);
end

if isfield(CTRL, 'VER')
    dampingCmd = max(CTRL.VER.cMin, min(CTRL.VER.cMax, dampingCmd));
end

%% 6. 출력
actuatorCmd.steerAngle   = steerCmd;
actuatorCmd.brakeTorque  = brakeAdd;
actuatorCmd.dampingCoeff = dampingCmd;

end