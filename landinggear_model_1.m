%% FACS MBSE: Requirements-led model + verification matrix
% Adapted from Landing Gear Model for Flap Actuator Control System

clear; clc; close all;
rng(42); % reproducibility

%% ==========================================================
%  SECTION A — REQUIREMENTS
%  ==========================================================
REQ = table( ...
    ["REQ-F-01"; "REQ-F-02"; "REQ-NF-01"; "REQ-NF-02"; "REQ-NF-03"; "REQ-NF-04"], ...
    ["Target within +/-0.5 deg"; "Return to IDLE when target reached"; "Respond within 50ms"; "ERROR_LOCK if asymmetry > 2 deg"; "Ignore <20ms signal loss"; "Reject commands in ERROR_LOCK"], ...
    ["FinalError_deg"; "FinalState"; "ResponseTime_sec"; "FinalState"; "FalseErrorTrigger"; "StateChangedInLock"], ...
    ["<="; "=="; "<="; "=="; "=="; "=="], ...
    [0.5; 0; 0.05; 2; 0; 0], ...
    ["SingleRun"; "SingleRun"; "SingleRun"; "SingleRun"; "SingleRun"; "SingleRun"], ...
    ["Functional"; "Functional"; "Performance"; "Safety"; "Reliability"; "Regulatory"], ...
    'VariableNames', {'ID','Statement','Metric','Operator','Threshold','Scope','Notes'} ...
);

%% ==========================================================
%  SECTION B & C — SIMULATION LOOP & PARAMETERS
%  ==========================================================
SIM.dt = 0.005;        
SIM.maxTime_sec = 5.0; 

for scen_id = 1:4
    
    SCEN.id = scen_id;
    SCEN.targetAngle = 20.0;     
    SCEN.inputTime_sec = 0.1;    
    SCEN.leftSpeed_degPerSec = 10.0;  
    SCEN.rightSpeed_degPerSec = 10.0; 
    SCEN.asymmThreshold = 2.0;   
    SCEN.tolerance = 0.5;        
    SCEN.startState = 0; % 0 = IDLE
    
    % Clear fields from previous loops to prevent accidental overlaps
    if isfield(SCEN, 'signalDropStart'), SCEN = rmfield(SCEN, 'signalDropStart'); end
    if isfield(SCEN, 'signalDropDuration'), SCEN = rmfield(SCEN, 'signalDropDuration'); end

    switch scen_id
        case 1
            SCEN.name = "SCEN-01: Normal Operation";
        case 2
            SCEN.name = "SCEN-02: Asymmetry Fault Injection";
            SCEN.rightSpeed_degPerSec = 7.0;  % FAULT
        case 3
            SCEN.name = "SCEN-03: 15ms Signal Drop";
            SCEN.signalDropStart = 2.0;       % Drop signal at 2 seconds
            SCEN.signalDropDuration = 0.015;  % 15ms drop
        case 4
            SCEN.name = "SCEN-04: Locked Command Rejection";
            SCEN.startState = 2;              % Force system to start broken
    end

    %% ==========================================================
    %  SECTION D — RUN SIMULATION 
    %  ==========================================================
    [evidence, timeLog, leftLog, rightLog, stateLog, asymmLog] = simulateOneRun(SCEN, SIM);

    %% ==========================================================
    %  SECTION E — VERIFY REQUIREMENTS
    %  ==========================================================
    V = verifyRequirements(REQ, evidence);

    disp("==========================================================");
    disp(SCEN.name);
    disp("==========================================================");
    disp("=== Evidence (Simulation Output) ===");
    disp(struct2table(evidence));
    disp("=== Verification Matrix ===");
    disp(V);

    %% ==========================================================
    %  SECTION F — PLOTS
    %  ==========================================================
    % Create ONE figure window per scenario
    figure('Name', sprintf('Simulation Results - %s', SCEN.name), 'Position', [100+(scen_id*50), 100+(scen_id*50), 1000, 450]);
    
    % Subplot 1: Flap Position (Top Left)
    subplot(2,2,1);
    plot(timeLog, leftLog, 'b', 'LineWidth', 1.5); hold on;
    plot(timeLog, rightLog, 'r', 'LineWidth', 1.5);
    yline(SCEN.targetAngle, 'k--', 'Target Angle');
    ylabel('Angle (deg)'); title(sprintf('Flap Deployment (%s)', SCEN.name));
    legend('Left Flap', 'Right Flap', 'Location', 'northwest'); grid on;

    % Subplot 2: Asymmetry (Bottom Left)
    subplot(2,2,3);
    plot(timeLog, asymmLog, 'c', 'LineWidth', 2); hold on; 
    yline(SCEN.asymmThreshold, 'r--', '2^\circ Limit');
    xlabel('Time (sec)'); ylabel('Asymmetry (deg)'); grid on;

    % Subplot 3: FSM State Transitions (Spans the entire Right Side)
    subplot(2,2,[2, 4]); 
    plot(timeLog, stateLog, 'LineWidth', 2);
    yticks([0 1 2]); yticklabels({'IDLE', 'MOVING', 'ERROR\_LOCK'});
    xlabel('Time (sec)'); title(sprintf('FSM State Transitions (%s)', SCEN.name));
    grid on; ylim([-0.5 2.5]);

end % End of scenario loop

%% ==========================================================
%  Local Functions
% ==========================================================

function [evidence, timeLog, leftLog, rightLog, stateLog, asymmLog] = simulateOneRun(scen, SIM)
    % Initialize State (0 = IDLE, 1 = MOVING, 2 = ERROR_LOCK)
    currentState = scen.startState; 
    
    t = 0;
    leftAngle = 0;
    rightAngle = 0;
    responseTime = NaN; % Track when system reacted
    signalTimer = 0;    % Track how long a signal is lost
    
    % Arrays for logging (for plots)
    steps = ceil(SIM.maxTime_sec / SIM.dt);
    timeLog = zeros(steps, 1);
    leftLog = zeros(steps, 1);
    rightLog = zeros(steps, 1);
    stateLog = zeros(steps, 1);
    asymmLog = zeros(steps, 1);
    
    idx = 1;
    
    % Default evidence flags
    evidence.FalseErrorTrigger = 0; 
    evidence.StateChangedInLock = 0;
    
    while t < SIM.maxTime_sec
        % Calculate current asymmetry
        asymmetry = abs(leftAngle - rightAngle);
        
        % FSM LOGIC
        switch currentState
            case 0 % IDLE
                if t >= scen.inputTime_sec && scen.targetAngle <= 35
                    if abs(leftAngle - scen.targetAngle) > scen.tolerance || abs(rightAngle - scen.targetAngle) > scen.tolerance
                        currentState = 1; 
                        if isnan(responseTime)
                            responseTime = t - scen.inputTime_sec; 
                        end
                    end
                end
                
            case 1 % MOVING
                % Check if signal is currently dropped
                sensorValid = true;
                if isfield(scen, 'signalDropStart') && t >= scen.signalDropStart && t <= (scen.signalDropStart + scen.signalDropDuration)
                    sensorValid = false;
                end
                
                if sensorValid
                    signalTimer = 0; % Reset timer if signal is good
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
                else
                    % Sensor lost: Freeze flaps, count time
                    signalTimer = signalTimer + SIM.dt;
                    if signalTimer >= 0.020 % 20ms threshold
                        currentState = 2;
                        evidence.FalseErrorTrigger = 1; % Failed REQ-NF-03
                    end
                end
                
            case 2 % ERROR_LOCK
                % Test if system improperly accepts commands while locked
                if scen.id == 4 && t == scen.inputTime_sec
                    if currentState ~= 2 
                        evidence.StateChangedInLock = 1; % Failed REQ-NF-04
                    end
                end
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
    evidence.FinalError_deg = abs(leftAngle - scen.targetAngle); 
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