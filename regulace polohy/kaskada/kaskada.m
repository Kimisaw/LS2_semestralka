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
weight = 1;
load("regulace polohy\kaskada\rych2momreg.mat");
[Kp, Ki, Kd, Tf] = piddata(C);
%% Simulink
simulink;
%% Preparace kombinace přenosu
Ptot = weight*(P1omega) - (1+weight)*P2omega;
Ptot_min = minreal(Ptot, 1e-4);

% Force SISO (in case of 1x2)
if size(Ptot_min, 1) == 2
    Ptot_min = Ptot_min(1, 1);
end

% Simply remove delay property — no Pade, no compensation
Ptot_min.InputDelay = 0;

% Reduce (now delay-free)
Ptot_red = balred(Ptot_min, 4);

% SISO Tool
sisotool(Ptot_red)