%% MBSE Week 3: Requirements-led model + verification matrix (self-contained)
% Purpose (Week 3): Build an executable model that replaces/augments requirements docs
% Next weeks (4-5): Increase SIM.N + compare scenarios + uncertainty sensitivity

clear; clc; close all;

rng(42); % reproducibility

%% ==========================================================
%  SECTION A — REQUIREMENTS (Learner-editable, with examples)
%  ==========================================================
% Each requirement should be:
% - measurable (a metric)
% - have a threshold
% - have a clear pass rule (<=, >=)
%
% NOTE: Week 3 default uses deterministic run(s). Weeks 4-5 use Monte Carlo.

REQ = table( ...
    ["REQ-01"; "REQ-02"; "REQ-03"], ...
    ["The landing gear shall achieve LOCKED within 8.0 seconds."; ...
     "The landing gear shall end in LOCKED (no fault) under nominal conditions."; ...
     "Fault Injection. The system shall declare FAULT if lock is not achieved within timeout."], ...
    ["DeployTime_sec"; "IsLocked"; "FaultOnTimeout"], ...
    ["<="; "=="; "=="], ...
    [8.0; 1; 1], ...
    ["SingleRun"; "SingleRun"; "SingleRun"], ...
    ["Time-to-lock must meet safety/operational constraints."; ...
     "Nominal scenario should not fault."; ...
     "Safety behaviour: fail-safe if overdue."], ...
    'VariableNames', {'ID','Statement','Metric','Operator','Threshold','Scope','Notes'} ...
);
%REQ = table();

% Example REQ-01 (time constraint)
%REQ.ID{1}          = "REQ-01";
%REQ.Statement{1}   = "The landing gear shall achieve LOCKED within 8.0 seconds.";
%REQ.Metric{1}      = "DeployTime_sec";   % metric name produced by the model
%REQ.Operator{1}    = "<=";               % pass rule
%REQ.Threshold(1)   = 8.0;
%REQ.Scope{1}       = "SingleRun";        % SingleRun (Week 3) or MonteCarlo (Weeks 4-5)
%REQ.Notes{1}       = "Time-to-lock must meet safety/operational constraints.";

% Example REQ-02 (success state)
%REQ.ID{2}          = "REQ-02";
%REQ.Statement{2}   = "The landing gear shall end in LOCKED (no fault) under nominal conditions.";
%REQ.Metric{2}      = "IsLocked";         % boolean metric
%REQ.Operator{2}    = "==";
%REQ.Threshold(2)   = 1;                  % 1 means true for IsLocked
%REQ.Scope{2}       = "SingleRun";
%REQ.Notes{2}       = "Nominal scenario should not fault.";

% Example REQ-03 (optional—design constraint)
%REQ.ID{3}          = "REQ-03";
%REQ.Statement{3}   = "Fault Injection. The system shall declare FAULT if lock is not achieved within timeout.";
%REQ.Metric{3}      = "FaultOnTimeout";   % boolean metric produced by model evidence
%REQ.Operator{3}    = "==";
%REQ.Threshold(3)   = 1;
%REQ.Scope{3}       = "SingleRun";
%REQ.Notes{3}       = "Safety behaviour: fail-safe if overdue.";

%% ==========================================================
%  SECTION B — MODEL PARAMETERS (Learner-editable, with examples)
%  ==========================================================
% Keep it simple for Week 3:
% - one scenario ("nominal design")
% - minimal uncertainty (set variances to 0 for deterministic runs)

SCEN.name = "Nominal Design (Week 3)";

% Physical/behavioural parameters (units kept simple)
SCEN.deployDistance = 1.0;       % normalised distance units to deploy
SCEN.meanSpeed = 0.16;           % distance units per second

% Sensor/logic parameters
SCEN.meanSensorDelay_sec = 0.20; % seconds
SCEN.timeout_sec = 8.0;          % seconds

% Variability controls (Week 3: set to 0 for deterministic; Weeks 4-5: >0)
SCEN.stdSpeed = 0.0;
SCEN.stdSensorDelay_sec = 0.0;

% Random failure hazard (Week 3: 0; Weeks 4-5: small >0)
SCEN.pRandomFailurePerSec = 0.0;

%% ==========================================================
%  SECTION C — SIMULATION SETTINGS (Week 3 modest defaults)
%  ==========================================================
SIM.N = 5;            % Week 3: a handful of runs for development/testing
SIM.dt = 0.05;        % timestep (sec)
SIM.maxTime_sec = 20; % cap

% Week 3 tip: keep N small so learners can debug quickly.
% Weeks 4-5: set N to 10,000+ for Monte Carlo.

%% ==========================================================
%  SECTION D — RUN SIMULATION (produces evidence metrics)
%  ==========================================================
out = runSimulation(SCEN, SIM);

% Build a simple evidence summary for Week 3
evidence = struct();
evidence.DeployTime_sec = out.deployTime_sec(end);   % last run time (or choose first)
evidence.IsLocked       = double(out.isLocked(end)); % 1 if LOCKED else 0
evidence.FaultOnTimeout = double(out.faultOnTimeout(end));

%% ==========================================================
%  SECTION E — VERIFY REQUIREMENTS (traceable matrix)
%  ==========================================================
V = verifyRequirements(REQ, evidence);

disp("=== Evidence (Week 3 development) ===");
disp(struct2table(evidence));
disp("=== Verification Matrix ===");
disp(V);

%% ==========================================================
%  SECTION F — PLOTS (Week 3: simple development visuals)
%  ==========================================================
% Plot 1: Deploy time across runs (helps learners see behaviour)
figure;
plot(out.deployTime_sec, '-o');
xlabel('Run #');
ylabel('Deploy Time (sec)');
title('Deploy Time Across Runs (Development View)');

% Plot 2: End states across runs
figure;
bar(out.isLocked);
xlabel('Run #');
ylabel('IsLocked (1=true)');
title('End State LOCKED Across Runs');

%% ==========================================================
%  OPTIONAL: "Mini report" printing to Command Window
%  ==========================================================
fprintf("\n--- Mini MBSE Report ---\n");
fprintf("Scenario: %s\n", SCEN.name);
fprintf("Runs: %d | dt: %.2f sec\n", SIM.N, SIM.dt);
fprintf("Example evidence used for verification: last run\n");
fprintf("DeployTime_sec: %.2f | IsLocked: %d | FaultOnTimeout: %d\n", ...
    evidence.DeployTime_sec, evidence.IsLocked, evidence.FaultOnTimeout);

% ==========================================================
%  Local Functions
% ==========================================================

function out = runSimulation(scen, SIM)
    N = SIM.N;
    out.deployTime_sec = nan(N,1);
    out.isLocked = false(N,1);
    out.faultOnTimeout = false(N,1);

    for i = 1:N
        [out.isLocked(i), out.deployTime_sec(i), out.faultOnTimeout(i)] = simulateOneRun(scen, SIM.dt, SIM.maxTime_sec);
    end
end

function [isLocked, deployTime_sec, faultOnTimeout] = simulateOneRun(scen, dt, maxTime_sec)
    % Model outputs evidence metrics (MBSE-style "measures of effectiveness")
    state = "DEPLOYING";
    t = 0;
    progress = 0;
    faultOnTimeout = false;

    % Draw uncertain parameters (Week 3: stds are 0 -> deterministic)
    speed = max(0.001, scen.meanSpeed + randn * scen.stdSpeed);
    sensorDelay = max(0, scen.meanSensorDelay_sec + randn * scen.stdSensorDelay_sec);

    while t < maxTime_sec
        % Random fault hazard (Week 3: typically 0)
        if rand < scen.pRandomFailurePerSec * dt
            state = "FAULT";
            break;
        end

        switch state
            case "DEPLOYING"
                progress = progress + speed * dt;

                % Lock condition: distance reached AND sensor delay elapsed
                if progress >= scen.deployDistance && t >= sensorDelay
                    state = "LOCKED";
                    break;
                end

                % Timeout safety behaviour
                if t >= scen.timeout_sec
                    state = "FAULT";
                    faultOnTimeout = true;
                    break;
                end
        end

        t = t + dt;
    end

    isLocked = (state == "LOCKED");
    deployTime_sec = t;
end

function V = verifyRequirements(REQ, evidence)
    % Builds a verification matrix mapping:
    % ReqID -> metric -> observed value -> operator/threshold -> pass/fail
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
            case "<"
                Pass(i) = (obs < thr);
            case ">="
                Pass(i) = (obs >= thr);
            case ">"
                Pass(i) = (obs > thr);
            case "=="
                Pass(i) = (obs == thr);
            otherwise
                Pass(i) = false;
        end
    end

    V = table(REQ.ID, REQ.Statement, REQ.Metric, Observed, REQ.Operator, REQ.Threshold, Pass, REQ.Scope, REQ.Notes, ...
        'VariableNames', {'ReqID','Statement','Metric','Observed','Operator','Threshold','Pass','Scope','Notes'});
end