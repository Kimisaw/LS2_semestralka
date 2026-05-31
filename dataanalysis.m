clear;
clc;

data = readmatrix('mereni.csv');

% Extrakce sloupců
frekvence = 4000;
t = 0:1/frekvence:size(data,1)/frekvence-1/frekvence;
u = data(:,4)-0.1;   % torque
y = detrend(data(:,5));   % rychlost motoru

Ts = t(2) - t(1);

window_size = 5;
y_filtered = medfilt1(y, window_size);
u_filtered = medfilt1(u, window_size);

% Create iddata object
data_iddata = iddata(y_filtered, u_filtered, Ts);


%% 

%load("P1d.mat")
%P1d = tf(P1d.Numerator,P1d.Denominator);

bode(P1d);