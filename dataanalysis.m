clear;
clc;

data = readmatrix('mereni.csv');

% Extrakce sloupců
frekvence = 4000;
t = 0:1/frekvence:size(data,1)/frekvence-1/frekvence;
u = data(:,4)-0.1;   % torque
y = detrend(data(:,5));   % rychlost motoru

Ts = t(2) - t(1);

% Create iddata object
data_iddata = iddata(y, u, Ts);


%% Bode comparison

load("P1d.mat")
load("P1.mat")

bode(P1d,P1);
%% Vypocet spoj. prenosu a nul

P1c = d2c(P1d,'tustin');

sys = zpk(P1c);

disp("Nuly:");
for z = sys.Z{1, 1}
    disp(z)
end


disp("Póly:");
for p = sys.P{1, 1}
    disp(p)
end