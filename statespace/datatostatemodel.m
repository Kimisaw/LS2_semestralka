clear;
clc;

data = readmatrix('mereni.csv');

% Extrakce sloupců
frekvence = 4000;
t = 0:1/frekvence:size(data,1)/frekvence-1/frekvence;
u = data(:,4)-0.1;   % torque
y_motor = detrend(data(:,5));   % rychlost motoru
y_load = detrend(data(:,6));

Ts = t(2) - t(1);

% Create iddata object
data_iddata = iddata([y_motor, y_load], u, Ts);

systemIdentification