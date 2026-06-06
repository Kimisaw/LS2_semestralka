clear;
clc;
%% Inicializace přenosu

load("přenosy\P2cap.mat");

P2phi = tf(P2cap);
P2phiD = P2phi.Denominator{1,1};
P2phiN = P2phi.Numerator{1,1};
clear P2cap;

%% Konverze do formy spracovatelné sisotool:

% Original delay parameters
Ts = 2.5e-4;           % Sample time (seconds)
delay_samples = 2;     % 2 samples delay
delay_sec = delay_samples * Ts;  % 0.0005 seconds

% --- For P2phi (load) ---
% If P2phi is 1x2 (from Pade), extract first output
if size(P2phi, 1) == 1 && size(P2phi, 2) == 2
    P2phi = P2phi(1, 1);  % Take first input-output pair
end

% Add back the original input delay
P2phi.InputDelay = delay_sec;

s = tf('s');
P2phi = P2phi*(1/s);
%% Sisotool
sisotool(P2phi);
