clear;
clc;
%% Inicializace přenosů

load("přenosy\P1cap.mat");
load("přenosy\P2cap.mat");

P1omega = tf(P1cap);  %momenty na rychlost
P1omegaD = P1omega.Denominator{1,1};
P1omegaN = P1omega.Numerator{1,1};
P2omega = tf(P2cap);
P2omegaD = P2omega.Denominator{1,1};
P2omegaN = P2omega.Numerator{1,1};
clear P1cap;
clear P2cap;

%% Hodnoty
weight = 0.5;
[Kp, Ki, Kd, Tf] = piddata(rych2mom_reg);

%% Simulink
simulink;
%% Preparace kombinace přenosu
Ptot = weight*(P1omega) - (1+weight)*P2omega;
% Remove cancelling poles/zeros
Ptot_min = minreal(Ptot, 1e-4);

% Further reduce to 4th-6th order
Ptot_red = balred(Ptot_min, 4);  % try 4, if unstable try 5 or 6

sisotool(Ptot_red)