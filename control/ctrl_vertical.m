function [dampingCmd, ctrlState] = ctrl_vertical(suspState, ctrlState, CTRL, dt)
%CTRL_VERTICAL CDC vertical controller
% Semi-active skyhook + roll/pitch stabilization
%
% Output:
% dampingCmd = [FL; FR; RL; RR] damping coefficient [Ns/m]

%% 0. parameter
cMin = CTRL.VER.cMin;
cMax = CTRL.VER.cMax;

if isfield(CTRL.VER, 'skyGain')
    cSky = CTRL.VER.skyGain;
else
    cSky = 2500;
end

cNom = 1500;

%% 1. input check
if ~isfield(suspState, 'zs_dot') || ~isfield(suspState, 'zu_dot')
    dampingCmd = cNom * ones(4,1);
    return;
end

zs_dot = suspState.zs_dot(:);
zu_dot = suspState.zu_dot(:);

if numel(zs_dot) ~= 4 || numel(zu_dot) ~= 4
    dampingCmd = cNom * ones(4,1);
    return;
end

if isfield(suspState, 'zs')
    zs = suspState.zs(:);
else
    zs = zeros(4,1);
end

if isfield(suspState, 'zu')
    zu = suspState.zu(:);
else
    zu = zeros(4,1);
end

if numel(zs) ~= 4
    zs = zeros(4,1);
end

if numel(zu) ~= 4
    zu = zeros(4,1);
end

%% 2. relative motion
% wheel order: [FL; FR; RL; RR]
zrel     = zs - zu;
zrel_dot = zs_dot - zu_dot;

%% 3. on-off skyhook
dampingCmd = cMin * ones(4,1);

for i = 1:4
    % skyhook condition:
    % sprung mass velocity and suspension relative velocity have same sign
    if zs_dot(i) * zrel_dot(i) > 0
        dampingCmd(i) = max(cSky, cNom);
    else
        dampingCmd(i) = cMin;
    end
end

%% 4. roll stabilization
% left wheels: FL, RL = 1,3
% right wheels: FR, RR = 2,4
leftDisp  = mean(zrel([1 3]));
rightDisp = mean(zrel([2 4]));

leftVel   = mean(zrel_dot([1 3]));
rightVel  = mean(zrel_dot([2 4]));

rollProxy     = leftDisp - rightDisp;
rollRateProxy = leftVel  - rightVel;

% roll이 크면 전체적으로 감쇠를 올림
rollLevel = abs(rollProxy) / 0.03 + abs(rollRateProxy) / 0.30;
rollLevel = max(0, min(1, rollLevel));

rollBoost = rollLevel * 1800;

dampingCmd = dampingCmd + rollBoost;

%% 5. pitch stabilization
% front wheels: FL, FR = 1,2
% rear wheels : RL, RR = 3,4
frontDisp = mean(zrel([1 2]));
rearDisp  = mean(zrel([3 4]));

frontVel = mean(zrel_dot([1 2]));
rearVel  = mean(zrel_dot([3 4]));

pitchProxy     = frontDisp - rearDisp;
pitchRateProxy = frontVel  - rearVel;

pitchLevel = abs(pitchProxy) / 0.04 + abs(pitchRateProxy) / 0.40;
pitchLevel = max(0, min(1, pitchLevel));

pitchBoost = pitchLevel * 1000;

dampingCmd = dampingCmd + pitchBoost;

%% 6. smoothing
if ~isfield(ctrlState, 'prevDamping')
    ctrlState.prevDamping = cNom * ones(4,1);
end

prev = ctrlState.prevDamping(:);

if numel(prev) ~= 4
    prev = cNom * ones(4,1);
end

% damping rate limit
dampingRate = 15000;   % [Ns/m/s]
maxStep = dampingRate * dt;

for i = 1:4
    dampingCmd(i) = prev(i) + ...
        max(-maxStep, min(maxStep, dampingCmd(i) - prev(i)));
end

%% 7. saturation
dampingCmd = max(cMin, min(cMax, dampingCmd));

%% 8. update state
ctrlState.prevDamping = dampingCmd;

end