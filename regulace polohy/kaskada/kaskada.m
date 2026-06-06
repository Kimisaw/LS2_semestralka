clear;
clc;
%% Inicializace přenosů

load("přenosy\P2cap.mat");

P2omega = tf(P2cap);
P2omegaD = P2omega.Denominator{1,1};
P2omegaN = P2omega.Numerator{1,1};
clear P2cap;

P2spd2pos = tf(1, [1 0]);

%% Konverze do formy spracovatelné sisotool:

% Original delay parameters
Ts = 2.5e-4;           % Sample time (seconds)
delay_samples = 2;     % 2 samples delay
delay_sec = delay_samples * Ts;  % 0.0005 seconds

% --- For P1omega (motor) ---
% If P1omega is 1x2 (from Pade), extract first output
if size(P1omega, 1) == 1 && size(P1omega, 2) == 2
    P1omega = P1omega(1, 1);  % Take first input-output pair
end

% Add back the original input delay
P1omega.InputDelay = delay_sec;

% --- For P2omega (load) ---
% If P2omega is 1x2 (from Pade), extract first output
if size(P2omega, 1) == 1 && size(P2omega, 2) == 2
    P2omega = P2omega(1, 1);  % Take first input-output pair
end

% Add back the original input delay
P2omega.InputDelay = delay_sec;
%% Simulink
simulink;
%% Preparace kombinace přenosu