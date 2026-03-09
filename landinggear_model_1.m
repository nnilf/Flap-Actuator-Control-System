%% FACS MBSE: Requirements-led model + verification matrix
% Adapted from Landing Gear Model for Flap Actuator Control System

clear; clc; close all;
rng(42); % reproducibility

%% ==========================================================
%  SECTION A — REQUIREMENTS
%  ==========================================================
REQ = table( ...
    ["REQ-F-01"; "REQ-NF-01"; "REQ-NF-02"], ...
    ["Flaps shall deploy to target within +/-0.5 deg."; ...
     "System must respond within 50ms (0.05s)."; ...
     "Transition to ERROR_LOCK if asymmetry > 2 deg."], ...
    ["FinalAngle_deg"; "ResponseTime_sec"; "FinalState"], ...
    ["<="; "<="; "=="], ...
    [20.5; 0.05; 2], ... % Note: Target is 20, max accepted is 20.5. State 2 = ERROR_LOCK.
    ["SingleRun"; "SingleRun"; "SingleRun"], ...
    ["Functional tolerance"; "Performance timing"; "Safety fault injection"], ...
    'VariableNames', {'ID','Statement','Metric','Operator','Threshold','Scope','Notes'} ...
);

%% ==========================================================
%  SECTION B — MODEL PARAMETERS (SCEN-02: Asymmetry Fault)
%  ==========================================================
SCEN.name = "SCEN-02: Asymmetry Fault Injection";

% System Inputs
SCEN.targetAngle = 20.0;     % degrees (Valid command)
SCEN.inputTime_sec = 0.1;    % time when pilot sends command

% Flap Mechanics (Injecting the fault here)
SCEN.leftSpeed_degPerSec = 10.0;  % Normal speed
SCEN.rightSpeed_degPerSec = 7.0;  % FAULT: Right flap is moving slower

% Thresholds
SCEN.asymmThreshold = 2.0;   % degrees
SCEN.tolerance = 0.5;        % degrees

%% ==========================================================
%  SECTION C — SIMULATION SETTINGS
%  ==========================================================
SIM.dt = 0.005;        % 5ms timestep (High resolution for FACS)
SIM.maxTime_sec = 5.0; % 5 second simulation

%% ==========================================================
%  SECTION D — RUN SIMULATION 
%  ==========================================================
[evidence, timeLog, leftLog, rightLog, stateLog, asymmLog] = simulateOneRun(SCEN, SIM);

%% ==========================================================
%  SECTION E — VERIFY REQUIREMENTS
%  ==========================================================
V = verifyRequirements(REQ, evidence);

disp("=== Evidence (Simulation Output) ===");
disp(struct2table(evidence));
disp("=== Verification Matrix ===");
disp(V);

%% ==========================================================
%  SECTION F — PLOTS
%  ==========================================================
% Plot 1: Flap Position & Asymmetry over time
figure('Name', 'FACS Kinematics', 'Position', [100, 100, 800, 400]);
subplot(2,1,1);
plot(timeLog, leftLog, 'b', 'LineWidth', 1.5); hold on;
plot(timeLog, rightLog, 'r', 'LineWidth', 1.5);
yline(SCEN.targetAngle, 'k--', 'Target Angle');
ylabel('Angle (deg)'); title('Flap Deployment (SCEN-02 Asymmetry Fault)');
legend('Left Flap', 'Right Flap', 'Location', 'northwest'); grid on;

subplot(2,1,2);
plot(timeLog, asymmLog, 'c', 'LineWidth', 2); hold on; 
yline(SCEN.asymmThreshold, 'r--', '2^\circ Limit');
xlabel('Time (sec)'); ylabel('Asymmetry (deg)'); grid on;

% Plot 2: FSM State Transitions
figure('Name', 'FSM States');
plot(timeLog, stateLog, 'LineWidth', 2);
yticks([0 1 2]); yticklabels({'IDLE', 'MOVING', 'ERROR\_LOCK'});
xlabel('Time (sec)'); title('FSM State Transitions');
grid on; ylim([-0.5 2.5]);

%% ==========================================================
%  Local Functions
% ==========================================================

function [evidence, timeLog, leftLog, rightLog, stateLog, asymmLog] = simulateOneRun(scen, SIM)
    % Initialize State (0 = IDLE, 1 = MOVING, 2 = ERROR_LOCK)
    currentState = 0; 
    
    t = 0;
    leftAngle = 0;
    rightAngle = 0;
    responseTime = NaN; % Track when system reacted
    
    % Arrays for logging (for plots)
    steps = ceil(SIM.maxTime_sec / SIM.dt);
    timeLog = zeros(steps, 1);
    leftLog = zeros(steps, 1);
    rightLog = zeros(steps, 1);
    stateLog = zeros(steps, 1);
    asymmLog = zeros(steps, 1);
    
    idx = 1;
    
    while t < SIM.maxTime_sec
        % Calculate current asymmetry
        asymmetry = abs(leftAngle - rightAngle);
        
        % FSM LOGIC
        switch currentState
            case 0 % IDLE
                % If command received and valid
                if t >= scen.inputTime_sec && scen.targetAngle <= 35
                    currentState = 1; % Transition to MOVING
                    responseTime = t - scen.inputTime_sec; 
                end
                
            case 1 % MOVING
                % Move flaps
                leftAngle = leftAngle + (scen.leftSpeed_degPerSec * SIM.dt);
                rightAngle = rightAngle + (scen.rightSpeed_degPerSec * SIM.dt);
                
                % SAFETY CHECK: Asymmetry threshold (REQ-NF-02)
                if asymmetry > scen.asymmThreshold
                    currentState = 2; % Transition to ERROR_LOCK
                end
                
                % TARGET CHECK (REQ-F-01)
                if abs(leftAngle - scen.targetAngle) <= scen.tolerance && ...
                   abs(rightAngle - scen.targetAngle) <= scen.tolerance
                    currentState = 0; % Back to IDLE
                end
                
            case 2 % ERROR_LOCK
                % System frozen, wait for manual reset
                % (Flaps stop moving)
        end
        
        % Log data for plotting
        timeLog(idx) = t;
        leftLog(idx) = leftAngle;
        rightLog(idx) = rightAngle;
        stateLog(idx) = currentState;
        asymmLog(idx) = asymmetry;
        
        t = t + SIM.dt;
        idx = idx + 1;
    end
    
    % Package Evidence
    evidence.FinalAngle_deg = leftAngle; % Using left as reference
    evidence.ResponseTime_sec = responseTime;
    evidence.FinalState = currentState; 
end

function V = verifyRequirements(REQ, evidence)
    % (verification logic)
    n = height(REQ);
    Observed = strings(n,1);
    Pass = false(n,1);

    for i = 1:n
        metricName = REQ.Metric{i};
        if ~isfield(evidence, metricName)
            Observed(i) = "MISSING_METRIC";
            Pass(i) = false;
            continue;
        end
        obs = evidence.(metricName);
        Observed(i) = string(obs);
        op = REQ.Operator{i};
        thr = REQ.Threshold(i);

        switch op
            case "<="
                Pass(i) = (obs <= thr);
            case "=="
                Pass(i) = (obs == thr);
            otherwise
                Pass(i) = false;
        end
    end

    V = table(REQ.ID, REQ.Statement, REQ.Metric, Observed, REQ.Operator, REQ.Threshold, Pass, REQ.Scope, REQ.Notes, ...
        'VariableNames', {'ReqID','Statement','Metric','Observed','Operator','Threshold','Pass','Scope','Notes'});
end