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
Ptot = minreal(Ptot, 1e-4);

% Force SISO
if size(Ptot, 1) > 1 || size(Ptot, 2) > 1
    Ptot = Ptot(1, 1);
end

% Store delay
delay_sec = Ptot.InputDelay;
if delay_sec == 0
    delay_sec = 0.0005;
end

% Remove delay and convert to rational
Ptot.InputDelay = 0;
Ptot = pade(Ptot, 2);

% Force SISO again
if size(Ptot, 1) > 1 || size(Ptot, 2) > 1
    Ptot = Ptot(1, 1);
end

% Reduce order
Ptot_red = balred(Ptot, 4);

% Reapply delay
Ptot_red.InputDelay = delay_sec;

% SISO Tool (works now)
sisotool(Ptot_red)
%% Identifikace P regulatoru pro chybu pozice na omega_ref

time = out.tout;
loadspeed = out.simout;

figure
plot(time,loadspeed);